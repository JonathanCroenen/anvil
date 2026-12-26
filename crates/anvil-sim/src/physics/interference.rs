//! Watches signed distances between parts while they move.

use super::Plan;
use super::motion::angle_between;
use crate::convert::pose_mm;
use crate::geometry::{Solid, bounds_gap, signed_distance};
use anvil_core::{Assembly, ContactMode, InterferenceEvent, Pose};
use rapier3d::math::Pose as RPose;
use std::collections::BTreeMap;

/// Overlap at which parts that move past each other are considered to be jamming.
pub(super) const PENETRATION_MM: f32 = 0.05;
/// Overlap tolerated between parts that rest or push on each other through contact forces, which
/// covers solver compliance and the convex approximation of the collision shapes.
const CONTACT_PENETRATION_MM: f32 = 0.5;

struct WatchedPair {
    a: usize,
    b: usize,
    /// Whether the parts are expected to touch, e.g. a payload resting on its stand. Only a
    /// significant overlap is reported for them.
    resting: bool,
    /// Overlap beyond which the pair counts as jammed.
    penetration_limit: f32,
    /// Relative pose and result of the previous sample.
    last: Option<(RPose, f32)>,
}

/// Tracks signed distances between parts over the course of a test.
#[derive(Default)]
pub(super) struct ClearanceMonitor {
    pub names: Vec<String>,
    solids: Vec<Option<Solid>>,
    pairs: Vec<WatchedPair>,
    min_clearance_mm: f32,
    pub events: Vec<InterferenceEvent>,
    /// Deepest overlap of every jammed pair.
    pub jams: BTreeMap<(usize, usize), f32>,
    /// Smallest signed distance seen between parts that should stay apart.
    pub min_clearance: Option<(f32, usize, usize)>,
}

impl ClearanceMonitor {
    pub fn new(assembly: &Assembly, plan: &Plan) -> Self {
        let topology = &plan.topology;
        let mut pairs = Vec::new();
        for a in 0..plan.parts.len() {
            for b in a + 1..plan.parts.len() {
                if topology.group_of[a] == topology.group_of[b] {
                    continue;
                }
                let is_free = |i: usize| !plan.parts[i].fixed && !topology.jointed[i];
                let resting = is_free(a) || is_free(b);
                let pushes_apart = plan.test.contact_mode == ContactMode::FullContact
                    && !plan.ignored_contacts.contains(&(a, b))
                    && !topology.adjacent(topology.group_of[a], topology.group_of[b]);
                pairs.push(WatchedPair {
                    a,
                    b,
                    resting,
                    penetration_limit: if resting || pushes_apart {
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
            solids: assembly.parts.iter().map(|p| Solid::new(&p.mesh)).collect(),
            pairs,
            min_clearance_mm: plan.test.min_clearance_mm,
            ..Self::default()
        }
    }

    pub fn sample(&mut self, time_s: f32, poses: &[Pose]) {
        let poses: Vec<RPose> = poses.iter().map(pose_mm).collect();
        for pair in &mut self.pairs {
            let (Some(a), Some(b)) = (&self.solids[pair.a], &self.solids[pair.b]) else {
                continue;
            };
            let (pose_a, pose_b) = (&poses[pair.a], &poses[pair.b]);
            let closest = self.min_clearance.map_or(f32::INFINITY, |(d, _, _)| d);
            let relevant = if pair.resting {
                0.0
            } else {
                self.min_clearance_mm.max(closest)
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
                let deepest = self.jams.entry((pair.a, pair.b)).or_insert(distance);
                *deepest = deepest.min(distance);
            }
            if !pair.resting && distance < closest {
                self.min_clearance = Some((distance, pair.a, pair.b));
            }
            if jammed || (!pair.resting && distance < self.min_clearance_mm) {
                self.events.push(InterferenceEvent {
                    time_s,
                    part_a: self.names[pair.a].clone(),
                    part_b: self.names[pair.b].clone(),
                    signed_distance_mm: distance,
                });
            }
        }
    }
}

fn nearly_same(a: &RPose, b: &RPose) -> bool {
    (a.translation - b.translation).length() < 1e-4 && angle_between(a.rotation, b.rotation) < 1e-6
}
