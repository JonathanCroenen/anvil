//! Translates joint definitions into the coordinates and relations of a drivetrain.

use super::{Base, Closure, Dof, Member, Motor, limits_si, split_pose};
use crate::convert::SCALE;
use crate::topology::{Link, Topology, Up};
use anvil_core::{Assembly, JointDef, JointKind};
use anyhow::{Result, bail};
use glam::{DQuat, DVec3};
use rapier3d::math::Pose as RPose;
use std::collections::{BTreeMap, BTreeSet};

/// Collects the coordinates and relations of a [`Drivetrain`].
pub(super) struct Builder<'a> {
    assembly: &'a Assembly,
    topology: &'a Topology,
    poses: &'a [RPose],
    pub dofs: Vec<Dof>,
    dofs_of_link: BTreeMap<usize, Vec<usize>>,
    /// Rigid groups moved by the train.
    groups: BTreeSet<usize>,
}

/// One side of a coupling.
struct End {
    group: usize,
    /// The hinge or slider that lets this side move; `None` when it is part of the world.
    up: Option<Up>,
    kind: JointKind,
}

impl<'a> Builder<'a> {
    pub fn new(assembly: &'a Assembly, topology: &'a Topology, poses: &'a [RPose]) -> Self {
        Self {
            assembly,
            topology,
            poses,
            dofs: Vec::new(),
            dofs_of_link: BTreeMap::new(),
            groups: BTreeSet::new(),
        }
    }

    /// Adds the joint of a link and everything between it and the root of its tree. Returns
    /// `false` for a joint that closes a loop, which has no coordinate of its own.
    pub fn add_joint(&mut self, link: usize) -> bool {
        let hangs_from_link = |up: &Option<Up>| up.is_some_and(|up| up.link == link);
        let Some(group) = self.topology.up.iter().position(hangs_from_link) else {
            return false;
        };
        self.add_group(group);
        true
    }

    /// Adds every group whose weight and inertia the motors feel: those carried by the train and
    /// those linked to it by a joint that closes a loop.
    pub fn add_connected(&mut self) {
        let every_group: BTreeSet<usize> = self.topology.group_of.iter().copied().collect();
        loop {
            let known = self.groups.len();
            for &group in &every_group {
                let path = self.topology.path(group);
                if path.iter().any(|up| self.groups.contains(&up.group)) {
                    self.add_group(group);
                }
            }
            for closure in self.closures() {
                for part in [Some(closure.child), closure.parent] {
                    self.add_group(self.topology.group(part));
                }
            }
            if self.groups.len() == known {
                break;
            }
        }
    }

    /// The joints that restrict the train without having a coordinate in it.
    pub fn closures(&self) -> Vec<Closure> {
        let moves = |part: usize| self.groups.contains(&self.topology.group_of[part]);
        self.topology
            .links
            .iter()
            .enumerate()
            .filter(|(index, link)| {
                !link.is_coupling()
                    && link.kind != JointKind::Fixed
                    && !self.dofs_of_link.contains_key(index)
                    && (moves(link.child) || link.parent.is_some_and(moves))
            })
            .map(|(_, link)| {
                // The anchor is expressed on a side that belongs to the train.
                let (child, parent) = match link.parent {
                    Some(parent) if !moves(link.child) => (parent, Some(link.child)),
                    parent => (link.child, parent),
                };
                let (position, rotation) = split_pose(&self.poses[child]);
                let to_child = rotation.inverse();
                Closure {
                    kind: link.kind,
                    parent,
                    child,
                    anchor: to_child * (link.anchor - position),
                    axis: to_child * link.axis,
                }
            })
            .collect()
    }

    /// The bodies moved by the train, and the movable bases they stand on.
    pub fn members(&self) -> (Vec<Member>, Vec<Base>) {
        let parts = || 0..self.assembly.parts.len();
        let group_of = |part: usize| self.topology.group_of[part];
        let mut base_of_group: BTreeMap<usize, usize> = BTreeMap::new();
        let mut bases: Vec<Base> = Vec::new();
        let members = parts()
            .filter(|&part| self.groups.contains(&group_of(part)))
            .map(|body| {
                let root = self.topology.root(group_of(body));
                let base = (root != self.topology.world_group).then(|| {
                    *base_of_group.entry(root).or_insert_with(|| {
                        let welded = parts().filter(|&part| group_of(part) == root);
                        bases.push(Base {
                            parts: welded.collect(),
                        });
                        bases.len() - 1
                    })
                });
                let path = self.topology.path(group_of(body));
                let chain = path
                    .iter()
                    .flat_map(|up| self.dofs_of_link[&up.link].iter().copied())
                    .collect();
                Member { body, chain, base }
            })
            .collect();
        (members, bases)
    }

    fn add_group(&mut self, group: usize) {
        for up in self.topology.path(group) {
            self.add_dofs(up);
        }
        let mut current = group;
        while let Some(up) = self.topology.up[current] {
            self.groups.insert(current);
            current = up.group;
        }
    }

    /// Translates a coupling joint into coefficients over joint coordinates.
    pub fn coupling(&mut self, link: &Link) -> Result<Vec<(usize, f64)>> {
        let def = &self.assembly.joints[link.joint];
        let (driver, driven, ratio) = match link.kind {
            JointKind::Gear => (
                self.end(def, link.parent, JointKind::Revolute)?,
                self.end(def, Some(link.child), JointKind::Revolute)?,
                self.gear_ratio(def, link)?,
            ),
            _ => {
                // Either part may be named first: the hinged one is the pinion.
                let kind = |part| self.up_link(self.topology.group(part)).map(|l| l.kind);
                let child_is_pinion = kind(Some(link.child)) == Some(JointKind::Revolute)
                    && kind(link.parent) != Some(JointKind::Revolute);
                let (pinion, rack) = if child_is_pinion {
                    (Some(link.child), link.parent)
                } else {
                    (link.parent, Some(link.child))
                };
                (
                    self.end(def, pinion, JointKind::Revolute)?,
                    self.end(def, rack, JointKind::Prismatic)?,
                    self.rack_ratio(def, pinion)? * SCALE as f64,
                )
            }
        };

        // Rates are measured relative to the body carrying the inner-most axis: the base for a
        // plain gear pair, the carrier for a planetary stage.
        let carrier = [&driver, &driven]
            .into_iter()
            .filter_map(|end| end.up.map(|up| up.group))
            .max_by_key(|&group| self.topology.path(group).len());
        let Some(carrier) = carrier else {
            return Ok(Vec::new());
        };

        let mut row: BTreeMap<usize, f64> = BTreeMap::new();
        for (end, factor) in [(&driven, 1.0), (&driver, -ratio)] {
            for (dof, coefficient) in self.relative_rate(end, carrier, link.axis, def)? {
                *row.entry(dof).or_default() += coefficient * factor;
            }
        }
        row.retain(|_, c| c.abs() > 1e-12);
        Ok(row.into_iter().collect())
    }

    fn up_link(&self, group: usize) -> Option<&Link> {
        self.topology.up[group].map(|up| &self.topology.links[up.link])
    }

    fn end(&self, def: &JointDef, part: Option<usize>, kind: JointKind) -> Result<End> {
        let group = self.topology.group(part);
        let up = self.topology.up[group];
        if group != self.topology.world_group && self.up_link(group).map(|l| l.kind) != Some(kind) {
            let name = part.map_or("ground", |p| self.assembly.parts[p].name.as_str());
            let needed = match kind {
                JointKind::Revolute => "revolute",
                _ => "prismatic",
            };
            bail!(
                "coupling '{}' needs '{name}' to be mounted on a {needed} joint (or fixed)",
                def.name
            );
        }
        Ok(End { group, up, kind })
    }

    /// Rate of one side relative to the carrier, as coefficients over joint coordinates. It is
    /// positive about the coupling's own axis when that is parallel to the side's axis.
    fn relative_rate(
        &mut self,
        end: &End,
        carrier: usize,
        coupling_axis: DVec3,
        def: &JointDef,
    ) -> Result<Vec<(usize, f64)>> {
        let axis = end
            .up
            .or(self.topology.up[carrier])
            .map(|up| self.topology.links[up.link].axis)
            .unwrap_or(coupling_axis);
        let alignment = axis.dot(coupling_axis);
        let sign = if alignment < -0.5 { -1.0 } else { 1.0 };

        let mut terms = Vec::new();
        for (group, factor) in [(end.group, sign), (carrier, -sign)] {
            self.add_group(group);
            for up in self.topology.path(group) {
                let link = &self.topology.links[up.link];
                if link.kind == JointKind::Spherical {
                    bail!(
                        "coupling '{}' cannot act through the spherical joint '{}'",
                        def.name,
                        self.assembly.joints[link.joint].name
                    );
                }
                if link.kind == end.kind {
                    let dof = self.dofs_of_link[&up.link][0];
                    terms.push((dof, factor * link.axis.dot(axis)));
                }
            }
        }
        Ok(terms)
    }

    fn add_dofs(&mut self, up: Up) {
        if self.dofs_of_link.contains_key(&up.link) {
            return;
        }
        let link = &self.topology.links[up.link];
        let def = &self.assembly.joints[link.joint];
        // The world is always the root of its tree, so the near side is a part.
        let (near, far) = match (up.is_child, link.parent) {
            (false, Some(parent)) => (parent, Some(link.child)),
            _ => (link.child, link.parent),
        };
        let (near_position, near_rotation) = split_pose(&self.poses[near]);
        let (far_position, far_rotation) = far.map_or((DVec3::ZERO, DQuat::IDENTITY), |f| {
            split_pose(&self.poses[f])
        });
        let to_far = far_rotation.inverse();
        let sign = if up.is_child { 1.0 } else { -1.0 };
        let axes = match link.kind {
            JointKind::Spherical => vec![DVec3::X, DVec3::Y, DVec3::Z],
            _ => vec![link.axis],
        };
        let first = self.dofs.len();
        self.dofs.extend(axes.into_iter().map(|axis| {
            Dof {
                link: up.link,
                angular: link.kind != JointKind::Prismatic,
                near,
                far,
                along_joint: up.is_child,
                axis: to_far * axis,
                anchor: to_far * (link.anchor - far_position),
                rest_position: to_far * (near_position - far_position),
                rest_rotation: to_far * near_rotation,
                motor: Motor::of(def).map(|m| Motor {
                    velocity: m.velocity * sign,
                    ..m
                }),
                limits: limits_si(def)
                    .filter(|_| link.kind != JointKind::Spherical)
                    .map(|[low, high]| {
                        if up.is_child {
                            [low, high]
                        } else {
                            [-high, -low]
                        }
                    }),
                value: 0.0,
                planned: 0.0,
            }
        }));
        self.dofs_of_link
            .insert(up.link, (first..self.dofs.len()).collect());
    }

    /// Ratio of a gear pair, derived from the tooth counts of an external mesh when omitted.
    fn gear_ratio(&self, def: &JointDef, link: &Link) -> Result<f64> {
        let teeth = |part: usize| {
            let gear = self.assembly.parts[part].stats.gear.as_ref()?;
            Some(gear.teeth as f64)
        };
        let derived = || Some(-teeth(link.parent?)? / teeth(link.child)?);
        checked_ratio(def, def.gear_ratio.map(f64::from).or_else(derived))
    }

    /// Rack travel per pinion radian in mm, derived from the pitch radius when omitted.
    fn rack_ratio(&self, def: &JointDef, pinion: Option<usize>) -> Result<f64> {
        let derived = || {
            let gear = self.assembly.parts[pinion?].stats.gear.as_ref()?;
            Some(gear.pitch_radius_mm as f64)
        };
        checked_ratio(def, def.gear_ratio.map(f64::from).or_else(derived))
    }
}

fn checked_ratio(def: &JointDef, ratio: Option<f64>) -> Result<f64> {
    match ratio {
        Some(r) if r.is_finite() && r != 0.0 => Ok(r),
        Some(r) => bail!("coupling '{}' has an unusable gear_ratio {r}", def.name),
        None => bail!("coupling '{}' needs a gear_ratio", def.name),
    }
}
