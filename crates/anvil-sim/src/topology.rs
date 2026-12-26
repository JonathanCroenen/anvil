//! Resolves an assembly's joints into rigid groups and a kinematic tree.

use crate::convert::{SCALE, dvec, vector};
use crate::geometry::DisjointSets;
use anvil_core::{Assembly, JointKind};
use anyhow::{Context, Result, bail};
use glam::DVec3;
use std::collections::VecDeque;

/// Name that refers to the immovable world in joint definitions.
const GROUND: &str = "ground";

/// A joint with its part names resolved. `None` stands for the world.
#[derive(Clone, Debug)]
pub(crate) struct Link {
    /// Index into `Assembly::joints`.
    pub joint: usize,
    pub kind: JointKind,
    pub parent: Option<usize>,
    pub child: usize,
    /// World-space anchor at the initial pose, in meters.
    pub anchor: DVec3,
    /// World-space unit axis at the initial pose.
    pub axis: DVec3,
}

impl Link {
    /// Whether the joint is a coupling between two moving parts rather than a mechanical
    /// connection that holds them together.
    pub fn is_coupling(&self) -> bool {
        matches!(self.kind, JointKind::Gear | JointKind::RackAndPinion)
    }
}

/// How a rigid group hangs off its neighbor closer to the root of the kinematic tree.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Up {
    /// Index into [`Topology::links`].
    pub link: usize,
    /// Whether the group holds the joint's child (rather than its parent).
    pub is_child: bool,
    pub group: usize,
}

pub(crate) struct Topology {
    pub links: Vec<Link>,
    /// Rigid group of each part: parts welded by `Fixed` joints share one, and every immovable
    /// part belongs to `world_group`.
    pub group_of: Vec<usize>,
    pub world_group: usize,
    /// Parent link of each group, indexed by group id; `None` for roots.
    pub up: Vec<Option<Up>>,
    /// Whether any joint touches the part.
    pub jointed: Vec<bool>,
}

impl Topology {
    pub fn new(assembly: &Assembly) -> Result<Self> {
        let count = assembly.parts.len();
        let links = resolve_links(assembly)?;

        let world = count;
        let mut sets = DisjointSets::new(count + 1);
        for (i, part) in assembly.parts.iter().enumerate() {
            if part.fixed {
                sets.union(world, i);
            }
        }
        let mut jointed = vec![false; count];
        for link in &links {
            jointed[link.child] = true;
            if let Some(parent) = link.parent {
                jointed[parent] = true;
            }
            if link.kind == JointKind::Fixed {
                sets.union(link.parent.unwrap_or(world), link.child);
            }
        }
        let group_of: Vec<usize> = (0..count).map(|i| sets.find(i)).collect();
        let world_group = sets.find(world);
        let up = build_tree(&links, &group_of, world_group, count + 1);
        Ok(Self {
            links,
            group_of,
            world_group,
            up,
            jointed,
        })
    }

    pub fn group(&self, part: Option<usize>) -> usize {
        part.map_or(self.world_group, |p| self.group_of[p])
    }

    /// Links from the root of the tree down to `group`.
    pub fn path(&self, group: usize) -> Vec<Up> {
        let mut path = Vec::new();
        let mut current = group;
        while let Some(up) = self.up[current] {
            path.push(up);
            current = up.group;
        }
        path.reverse();
        path
    }

    pub fn root(&self, group: usize) -> usize {
        self.path(group).first().map_or(group, |up| up.group)
    }

    /// Whether two different groups are directly connected by a mechanical joint.
    pub fn adjacent(&self, a: usize, b: usize) -> bool {
        self.links.iter().any(|link| {
            let ends = (self.group(link.parent), self.group(Some(link.child)));
            !link.is_coupling() && (ends == (a, b) || ends == (b, a))
        })
    }

    /// Whether two different groups are related by a gear or rack coupling.
    pub fn coupled(&self, a: usize, b: usize) -> bool {
        self.links.iter().any(|link| {
            let ends = (self.group(link.parent), self.group(Some(link.child)));
            link.is_coupling() && (ends == (a, b) || ends == (b, a))
        })
    }

    /// Whether the part stands on its own, so that tilting means falling over: its tree is not
    /// anchored to the world and no hinge above it is meant to rotate.
    pub fn can_tip(&self, part: usize) -> bool {
        let group = self.group_of[part];
        self.root(group) != self.world_group
            && self.path(group).iter().all(|up| {
                !matches!(
                    self.links[up.link].kind,
                    JointKind::Revolute | JointKind::Spherical
                )
            })
    }
}

fn resolve_links(assembly: &Assembly) -> Result<Vec<Link>> {
    let find = |name: &str, joint: &str| -> Result<usize> {
        assembly
            .parts
            .iter()
            .position(|p| p.name == name)
            .with_context(|| {
                let known: Vec<&str> = assembly.parts.iter().map(|p| p.name.as_str()).collect();
                format!("joint '{joint}' refers to unknown part '{name}' (parts: {known:?})")
            })
    };
    let mut links = Vec::with_capacity(assembly.joints.len());
    for (joint, def) in assembly.joints.iter().enumerate() {
        let is_ground =
            def.parent.eq_ignore_ascii_case(GROUND) && assembly.part_by_name(&def.parent).is_none();
        let parent = if is_ground {
            None
        } else {
            Some(find(&def.parent, &def.name)?)
        };
        let child = find(&def.child, &def.name)?;
        if parent == Some(child) {
            bail!("joint '{}' connects '{}' to itself", def.name, def.child);
        }
        let axis = dvec(vector(def.axis)).normalize_or_zero();
        let needs_axis = !matches!(def.kind, JointKind::Fixed | JointKind::Spherical);
        if needs_axis && !(axis.is_finite() && axis.length() > 0.5) {
            bail!("joint '{}' has no usable axis: {:?}", def.name, def.axis);
        }
        let anchor = dvec(vector(def.anchor)) * SCALE as f64;
        if !anchor.is_finite() {
            bail!("joint '{}' has a non-finite anchor", def.name);
        }
        links.push(Link {
            joint,
            kind: def.kind,
            parent,
            child,
            anchor,
            axis,
        });
    }
    Ok(links)
}

/// Breadth-first spanning tree over the mechanical joints, rooted at the world first, then at
/// groups that are nobody's child, then at whatever remains (closed loops).
fn build_tree(
    links: &[Link],
    group_of: &[usize],
    world_group: usize,
    slots: usize,
) -> Vec<Option<Up>> {
    let group = |part: Option<usize>| part.map_or(world_group, |p| group_of[p]);
    let moving: Vec<(usize, &Link)> = links
        .iter()
        .enumerate()
        .filter(|(_, l)| !l.is_coupling() && l.kind != JointKind::Fixed)
        .collect();

    let is_child = |g: usize| moving.iter().any(|(_, l)| group(Some(l.child)) == g);
    let mut seeds = vec![world_group];
    seeds.extend(group_of.iter().copied().filter(|&g| !is_child(g)));
    seeds.extend(group_of.iter().copied());

    let mut up = vec![None; slots];
    let mut visited = vec![false; slots];
    let mut queue = VecDeque::new();
    for seed in seeds {
        if std::mem::replace(&mut visited[seed], true) {
            continue;
        }
        queue.push_back(seed);
        while let Some(current) = queue.pop_front() {
            for &(index, link) in &moving {
                let (parent, child) = (group(link.parent), group(Some(link.child)));
                let (next, next_is_child) = if parent == current {
                    (child, true)
                } else if child == current {
                    (parent, false)
                } else {
                    continue;
                };
                if !std::mem::replace(&mut visited[next], true) {
                    up[next] = Some(Up {
                        link: index,
                        is_child: next_is_child,
                        group: current,
                    });
                    queue.push_back(next);
                }
            }
        }
    }
    up
}
