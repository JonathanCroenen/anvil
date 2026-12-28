//! Watches signed distances between parts while they move.

use super::Plan;
use super::motion::angle_between;
use crate::convert::pose_mm;
use crate::geometry::{Solid, bounds_gap, signed_distance};
use crate::measure::{TOUCHING_MM, is_tight};
use anvil_core::{Assembly, ContactMode, InterferenceEvent, Pose};
use rapier3d::math::Pose as RPose;
use std::collections::BTreeMap;
use std::sync::Arc;

/// Overlap at which parts that move past each other are considered to be jamming.
pub(super) const PENETRATION_MM: f32 = 0.05;
/// Overlap tolerated between parts that rest or push on each other through contact forces, which
/// covers solver compliance and the convex approximation of the collision shapes.
const CONTACT_PENETRATION_MM: f32 = 0.5;

/// How close two parts are supposed to get.
#[derive(Clone, Copy, PartialEq)]
enum Relation {
    /// They keep their clearance: a tight gap is reported.
    Apart,
    /// They stop each other when they meet: a tight gap or an overlap is reported, touching is not.
    Blocking,
    /// Their teeth drive each other: only an overlap is reported.
    Meshing,
    /// One of them is free and may rest on the other: only a significant overlap is reported.
    Resting,
}

impl Relation {
    fn is_event(self, distance: f32, min_clearance_mm: f32) -> bool {
        let overlapping = distance < -TOUCHING_MM;
        let touching = distance.abs() <= TOUCHING_MM;
        match self {
            Self::Apart => is_tight(distance, min_clearance_mm),
            Self::Blocking => is_tight(distance, min_clearance_mm) && !touching,
            Self::Meshing => overlapping,
            Self::Resting => false,
        }
    }
}

#[derive(Clone)]
struct WatchedPair {
    a: usize,
    b: usize,
    relation: Relation,
    /// Overlap beyond which the pair counts as jammed.
    penetration_limit: f32,
    /// Relative pose and result of the previous sample.
    last: Option<(RPose, f32)>,
}

/// The closest that two parts came.
#[derive(Clone, Copy)]
pub(super) struct Closest {
    pub distance: f32,
    pub a: usize,
    pub b: usize,
}

/// The deepest overlap of two jammed parts.
#[derive(Clone, Copy)]
pub(super) struct Jam {
    pub time_s: f32,
    pub depth_mm: f32,
}

/// Tracks signed distances between parts over the course of a test. Clones share the geometry, so
/// that a monitor that has not sampled yet is a cheap template for several runs.
#[derive(Clone, Default)]
pub(super) struct ClearanceMonitor {
    pub names: Vec<String>,
    solids: Arc<Vec<Option<Solid>>>,
    pairs: Vec<WatchedPair>,
    min_clearance_mm: f32,
    pub events: Vec<InterferenceEvent>,
    /// Every jammed pair, lower index first.
    pub jams: BTreeMap<(usize, usize), Jam>,
    /// Closest approach of meshing teeth.
    pub closest_teeth: Option<Closest>,
    /// Closest approach of all other parts. Parts that rest on each other only count when jammed.
    pub closest: Option<Closest>,
}

impl ClearanceMonitor {
    pub fn new(assembly: &Assembly, plan: &Plan) -> Self {
        let topology = &plan.topology;
        let full_contact = plan.test.contact_mode == ContactMode::FullContact;
        let mut pairs = Vec::new();
        for a in 0..plan.parts.len() {
            for b in a + 1..plan.parts.len() {
                if topology.group_of[a] == topology.group_of[b] {
                    continue;
                }
                let is_free = |i: usize| !plan.parts[i].fixed && !topology.jointed[i];
                let pushes_apart = !plan.joint_disabled_contacts.contains(&(a, b));
                let relation = if is_free(a) || is_free(b) {
                    Relation::Resting
                } else if full_contact && pushes_apart {
                    if topology.coupled(topology.group_of[a], topology.group_of[b]) {
                        Relation::Meshing
                    } else {
                        Relation::Blocking
                    }
                } else {
                    Relation::Apart
                };
                pairs.push(WatchedPair {
                    a,
                    b,
                    relation,
                    penetration_limit: if relation == Relation::Resting || pushes_apart {
                        CONTACT_PENETRATION_MM
                    } else {
                        PENETRATION_MM
                    },
                    last: None,
                });
            }
        }
        Self {
            names: plan.parts.iter().map(|p| p.name.clone()).collect(),
            solids: Arc::new(assembly.parts.iter().map(|p| Solid::new(&p.mesh)).collect()),
            pairs,
            min_clearance_mm: plan.test.min_clearance_mm,
            ..Self::default()
        }
    }

    /// Smallest signed distance seen between parts, apart from what is normal for a part resting on
    /// another. No event is ever closer than this.
    pub fn min_clearance_mm(&self) -> Option<f32> {
        [self.closest, self.closest_teeth]
            .into_iter()
            .flatten()
            .map(|c| c.distance)
            .reduce(f32::min)
    }

    pub fn sample(&mut self, time_s: f32, poses: &[Pose]) {
        let poses: Vec<RPose> = poses.iter().map(pose_mm).collect();
        for pair in &mut self.pairs {
            let (Some(a), Some(b)) = (&self.solids[pair.a], &self.solids[pair.b]) else {
                continue;
            };
            let (pose_a, pose_b) = (&poses[pair.a], &poses[pair.b]);
            let closest = match pair.relation {
                Relation::Meshing => &mut self.closest_teeth,
                _ => &mut self.closest,
            };
            let least = closest.map_or(f32::INFINITY, |c| c.distance);
            let relevant = match pair.relation {
                Relation::Resting => 0.0,
                _ => self.min_clearance_mm.max(least),
            };
            if bounds_gap(a, pose_a, b, pose_b) > relevant {
                continue;
            }
            let relative = pose_a.inv_mul(pose_b);
            let distance = match pair.last {
                Some((pose, distance)) if nearly_same(&pose, &relative) => distance,
                _ => signed_distance(a, pose_a, b, pose_b),
            };
            pair.last = Some((relative, distance));

            let jammed = distance < -pair.penetration_limit;
            if jammed {
                let jam = Jam {
                    time_s,
                    depth_mm: -distance,
                };
                let deepest = self.jams.entry((pair.a, pair.b)).or_insert(jam);
                if jam.depth_mm > deepest.depth_mm {
                    *deepest = jam;
                }
            }
            let is_event = jammed || pair.relation.is_event(distance, self.min_clearance_mm);
            if is_event {
                self.events.push(InterferenceEvent {
                    time_s,
                    part_a: self.names[pair.a].clone(),
                    part_b: self.names[pair.b].clone(),
                    signed_distance_mm: distance,
                });
            }
            if (is_event || pair.relation != Relation::Resting) && distance < least {
                *closest = Some(Closest {
                    distance,
                    a: pair.a,
                    b: pair.b,
                });
            }
        }
    }
}

fn nearly_same(a: &RPose, b: &RPose) -> bool {
    (a.translation - b.translation).length() < 1e-4 && angle_between(a.rotation, b.rotation) < 1e-6
}
