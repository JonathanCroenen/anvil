//! Watches signed distances between parts while they move.

use super::Plan;
use super::motion::angle_between;
use crate::convert::{SCALE, pose_mm};
use crate::geometry::{Solid, bounds_gap, signed_distance};
use crate::measure::{TOUCHING_MM, is_tight};
use anvil_core::{Assembly, ContactMode, InterferenceEvent, PairClearanceSummary, Pose};
use rapier3d::math::Pose as RPose;
use std::collections::BTreeMap;
use std::sync::Arc;

/// Near-field cull radius (mm) used to populate per-pair clearance summaries without evaluating
/// distant pairs at every step.
const PAIR_SUMMARY_CULL_MM: f32 = 5.0;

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
    /// Explicit per-pair overlap tolerance from `SimTestDef::allow_overlap`, when set.
    allow_overlap: bool,
    /// Whether Rapier contact impulses were enabled between `a` and `b`.
    contact_enabled: bool,
    /// Signed distance at t = 0 (mm), computed lazily the first time this pair passes culling.
    start_distance_mm: Option<f32>,
    /// Smallest signed distance observed across samples (mm).
    min_distance_mm: Option<f32>,
    /// Simulation time (s) at which `min_distance_mm` was observed.
    min_time_s: f32,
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
    initial_poses: Arc<Vec<RPose>>,
    pairs: Vec<WatchedPair>,
    min_clearance_mm: f32,
    /// Total number of clearance snapshots evaluated.
    pub sample_count: usize,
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
        let mut allowances = BTreeMap::new();
        for entry in &plan.test.allow_overlap {
            if let (Some(ia), Some(ib)) = (plan.part_index(&entry.a), plan.part_index(&entry.b)) {
                allowances.insert((ia.min(ib), ia.max(ib)), entry.max_mm);
            }
        }
        let mut pairs = Vec::new();
        for a in 0..plan.parts.len() {
            for b in a + 1..plan.parts.len() {
                if topology.group_of[a] == topology.group_of[b] {
                    continue;
                }
                let is_free = |i: usize| !plan.parts[i].fixed && !topology.jointed[i];
                let pushes_apart = !plan.joint_disabled_contacts.contains(&(a, b));
                let (ga, gb) = (topology.group_of[a], topology.group_of[b]);
                let explicit_contact = plan
                    .explicit_contact_groups
                    .contains(&(ga.min(gb), ga.max(gb)));
                let relation = if is_free(a) || is_free(b) {
                    Relation::Resting
                } else if pushes_apart && (full_contact || explicit_contact) {
                    if full_contact && topology.coupled(ga, gb) {
                        Relation::Meshing
                    } else {
                        Relation::Blocking
                    }
                } else {
                    Relation::Apart
                };
                let allowed = allowances.get(&(a, b)).copied();
                let penetration_limit = allowed.unwrap_or_else(|| {
                    if relation == Relation::Resting || pushes_apart {
                        CONTACT_PENETRATION_MM
                    } else {
                        PENETRATION_MM
                    }
                });
                pairs.push(WatchedPair {
                    a,
                    b,
                    relation,
                    penetration_limit,
                    allow_overlap: allowed.is_some(),
                    contact_enabled: !plan.ignored_contacts.contains(&(a, b)),
                    start_distance_mm: None,
                    min_distance_mm: None,
                    min_time_s: 0.0,
                    last: None,
                });
            }
        }
        let initial_poses = plan
            .parts
            .iter()
            .map(|p| RPose::from_parts(p.start.translation / SCALE, p.start.rotation))
            .collect();
        Self {
            names: plan.parts.iter().map(|p| p.name.clone()).collect(),
            solids: Arc::new(assembly.parts.iter().map(|p| Solid::new(&p.mesh)).collect()),
            initial_poses: Arc::new(initial_poses),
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

    /// Per-pair closest-approach summaries for every pair evaluated during the run, sorted
    /// ascending by `min_distance_mm`.
    pub fn pair_clearances(&self) -> Vec<PairClearanceSummary> {
        let mut summaries: Vec<PairClearanceSummary> = self
            .pairs
            .iter()
            .filter_map(|pair| {
                let min_distance_mm = pair.min_distance_mm?;
                let start_distance_mm = pair.start_distance_mm.unwrap_or(min_distance_mm);
                let start_overlap = (-start_distance_mm).max(0.0);
                let min_overlap = (-min_distance_mm).max(0.0);
                let max_overlap_growth_mm = (min_overlap - start_overlap).max(0.0);
                Some(PairClearanceSummary {
                    part_a: self.names[pair.a].clone(),
                    part_b: self.names[pair.b].clone(),
                    start_distance_mm,
                    min_distance_mm,
                    max_overlap_growth_mm,
                    min_time_s: pair.min_time_s,
                    contact_enabled: pair.contact_enabled,
                })
            })
            .collect();
        summaries.sort_by(|x, y| {
            x.min_distance_mm
                .total_cmp(&y.min_distance_mm)
                .then_with(|| x.part_a.cmp(&y.part_a))
                .then_with(|| x.part_b.cmp(&y.part_b))
        });
        summaries
    }

    pub fn sample(&mut self, time_s: f32, poses: &[Pose]) {
        let is_first = self.sample_count == 0;
        self.sample_count += 1;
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
            let pair_relevant = pair
                .min_distance_mm
                .map_or(PAIR_SUMMARY_CULL_MM, |m| m.min(PAIR_SUMMARY_CULL_MM))
                .max(self.min_clearance_mm);
            let global_relevant = match pair.relation {
                Relation::Resting => 0.0,
                _ => self.min_clearance_mm.max(least),
            };
            let relevant = pair_relevant.max(global_relevant);
            if bounds_gap(a, pose_a, b, pose_b) > relevant {
                continue;
            }
            let relative = pose_a.inv_mul(pose_b);
            let distance = match pair.last {
                Some((pose, distance)) if nearly_same(&pose, &relative) => distance,
                _ => signed_distance(a, pose_a, b, pose_b),
            };
            pair.last = Some((relative, distance));

            if pair.start_distance_mm.is_none() {
                pair.start_distance_mm = Some(if is_first {
                    distance
                } else {
                    signed_distance(
                        a,
                        &self.initial_poses[pair.a],
                        b,
                        &self.initial_poses[pair.b],
                    )
                });
            }
            if pair.min_distance_mm.is_none_or(|m| distance < m) {
                pair.min_distance_mm = Some(distance);
                pair.min_time_s = time_s;
            }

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
            let is_event = jammed
                || (!pair.allow_overlap && pair.relation.is_event(distance, self.min_clearance_mm));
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
