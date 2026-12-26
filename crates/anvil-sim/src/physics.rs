//! Rigid-body simulation of an assembly: joints, gear trains, pushes, tipping sweeps and swept
//! interference checks.

mod contacts;
mod interference;
mod loads;
mod motion;
#[cfg(test)]
mod tests;

use self::contacts::MillimeterContacts;
use self::interference::{ClearanceMonitor, PENETRATION_MM};
use self::loads::contact_loads;
use self::motion::MotionTracker;
use crate::colliders::{BodyMass, PartShape};
use crate::convert::{SCALE, from_dvec, pose_from_meters, pose_mm, pose_to_meters, vector};
use crate::drivetrain::{Drivetrain, Load, MOTOR_DAMPING, Motor, limits_si};
use crate::topology::{Link, Topology};
use anvil_core::{
    Assembly, ContactMode, JointDef, JointKind, PartMotionSummary, Pose, PushDef, SimKeyframe,
    SimResult, SimTestDef, TipSweepEntry,
};
use anyhow::{Context, Result, bail};
use rapier3d::math::{Pose as RPose, Rotation, Vector};
use rapier3d::parry::query;
use rapier3d::prelude::{
    ActiveHooks, ColliderBuilder, ColliderHandle, ColliderSet, FrictionModel, GenericJoint,
    GenericJointBuilder, ImpulseJointHandle, IntegrationParameters, JointAxesMask, JointAxis,
    NarrowPhase, PairFilterContext, PhysicsHooks, PhysicsWorld, RigidBodyBuilder, RigidBodyHandle,
    SharedShape, SolverFlags, SpringCoefficients,
};
use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::sync::Arc;

const GRAVITY: Vector = Vector::new(0.0, 0.0, -9.81);
/// Longest physics step; larger requested steps are subdivided.
const MAX_SUBSTEP_S: f64 = 1.0 / 240.0;
/// Longest time a single [`LiveSim::step`] call advances, so a stalled UI does not fall behind.
const MAX_LIVE_STEP_S: f32 = 0.25;
const MAX_STEPS: f64 = 500_000.0;

/// Evenly spaced playback intervals recorded over a test.
const KEYFRAME_INTERVALS: usize = 45;
/// Instants at which clearances are evaluated over a test.
const CLEARANCE_SAMPLES: usize = 40;

/// Tilt beyond which a free-standing part counts as tipped.
const TIP_TILT_DEG: f32 = 20.0;

/// Runs a physics test and reports motion, stability and clearances.
///
/// The test is `override_test` when given, otherwise the assembly's test called `test_name`,
/// otherwise its first test, otherwise the default test.
pub fn run_simulation(
    assembly: &Assembly,
    test_name: Option<&str>,
    override_test: Option<SimTestDef>,
) -> Result<SimResult> {
    let test = select_test(assembly, test_name, override_test)?;
    let plan = Arc::new(Plan::new(assembly, test)?);
    let test = &plan.test;
    let (steps, dt) = plan.schedule();

    let mut sim = LiveSim::with_pushes(plan.clone(), &test.pushes)?;
    let mut monitor = test
        .check_interference
        .then(|| ClearanceMonitor::new(assembly, &plan));
    let keyframe_steps: BTreeSet<usize> = (0..=KEYFRAME_INTERVALS)
        .map(|k| k * steps / KEYFRAME_INTERVALS)
        .collect();
    let clearance_steps = clearance_steps(steps);

    let mut keyframes = Vec::with_capacity(keyframe_steps.len());
    for step in 0..=steps {
        if step > 0 {
            sim.advance(dt);
        }
        if sim.has_diverged() {
            break;
        }
        if keyframe_steps.contains(&step) {
            keyframes.push(SimKeyframe {
                time_s: sim.time_s(),
                poses: sim.current_poses(),
            });
        }
        if let Some(monitor) = &mut monitor
            && clearance_steps.contains(&step)
        {
            monitor.sample(sim.time_s(), &sim.part_poses());
        }
    }

    let diverged = sim.has_diverged();
    let part_summaries = sim.motion_summaries();
    let tip_sweep = run_tip_sweep(&plan)?;
    let monitor = monitor.unwrap_or_default();
    let tipped = part_summaries.iter().any(|p| p.tipped);
    let passed = !diverged && !tipped && monitor.jams.is_empty();
    let summary = summarize(
        &plan,
        passed,
        diverged,
        &part_summaries,
        &tip_sweep,
        &monitor,
    );
    Ok(SimResult {
        test_name: test.name.clone(),
        duration_s: test.duration_s,
        contact_mode: test.contact_mode,
        passed,
        summary,
        part_summaries,
        tip_sweep,
        interference_events: monitor.events,
        min_observed_clearance_mm: monitor.min_clearance.map(|(d, _, _)| d),
        warnings: Vec::new(),
        expectation_failures: Vec::new(),
        keyframes,
    })
}

/// Prepares an interactive simulation of the same test [`run_simulation`] would run.
pub fn run_live_stepper(
    assembly: &Assembly,
    test_name: Option<&str>,
    override_test: Option<SimTestDef>,
) -> Result<LiveSim> {
    LiveSim::new(assembly, select_test(assembly, test_name, override_test)?)
}

fn select_test(
    assembly: &Assembly,
    test_name: Option<&str>,
    override_test: Option<SimTestDef>,
) -> Result<SimTestDef> {
    if let Some(test) = override_test {
        return Ok(test);
    }
    match test_name {
        Some(name) => assembly
            .tests
            .iter()
            .find(|t| t.name == name)
            .cloned()
            .with_context(|| {
                let known: Vec<&str> = assembly.tests.iter().map(|t| t.name.as_str()).collect();
                format!("no test named '{name}' (available: {known:?})")
            }),
        None => Ok(assembly.tests.first().cloned().unwrap_or_default()),
    }
}

/// Clearance instants spread over the test with a golden-ratio offset inside each interval, so
/// that they do not fall in step with a periodic motion such as tooth passage.
fn clearance_steps(steps: usize) -> BTreeSet<usize> {
    const GOLDEN: f64 = 0.618_033_988_749_895;
    let inner = (0..CLEARANCE_SAMPLES).map(|k| {
        let offset = (k as f64 * GOLDEN).fract();
        ((k as f64 + offset) * steps as f64 / CLEARANCE_SAMPLES as f64) as usize
    });
    inner.chain([0, steps]).collect()
}

// ---------------------------------------------------------------------------------------------
// Plan
// ---------------------------------------------------------------------------------------------

struct PartPlan {
    name: String,
    fixed: bool,
    start: RPose,
    shape: Option<PartShape>,
    mass: BodyMass,
    friction: f32,
    restitution: f32,
    can_tip: bool,
    is_payload: bool,
}

/// Everything about a test that stays the same between runs, resets and sweep levels.
struct Plan {
    test: SimTestDef,
    parts: Vec<PartPlan>,
    joints: Vec<JointDef>,
    topology: Topology,
    train: Option<Drivetrain>,
    /// Pairs of parts (lower index first) that do not push on each other.
    ignored_contacts: HashSet<(usize, usize)>,
    /// Ground height in meters.
    ground_z: Option<f32>,
}

impl Plan {
    fn new(assembly: &Assembly, test: SimTestDef) -> Result<Self> {
        if assembly.parts.is_empty() {
            bail!("the assembly has no parts to simulate");
        }
        for (name, value) in [("duration_s", test.duration_s), ("dt_s", test.dt_s)] {
            if !(value.is_finite() && value > 0.0) {
                bail!("test '{}' needs a positive {name}, got {value}", test.name);
            }
        }
        if f64::from(test.duration_s) / f64::from(test.dt_s) > MAX_STEPS {
            bail!("test '{}' asks for more than {MAX_STEPS} steps", test.name);
        }
        let mut names = HashSet::new();
        if let Some(part) = assembly.parts.iter().find(|p| !names.insert(&p.name)) {
            bail!("part name '{}' is used more than once", part.name);
        }

        let topology = Topology::new(assembly)?;
        let parts: Vec<PartPlan> = assembly
            .parts
            .iter()
            .enumerate()
            .map(|(i, part)| {
                let shape = PartShape::of(part);
                if shape.is_none() {
                    tracing::warn!(part = %part.name, "part has no usable collision geometry");
                }
                let solid = shape
                    .as_ref()
                    .map_or_else(|| SharedShape::ball(SCALE), |s| s.meters.clone());
                PartPlan {
                    name: part.name.clone(),
                    fixed: part.fixed,
                    start: pose_to_meters(&part.initial_pose),
                    mass: BodyMass::of(part, &solid),
                    shape,
                    friction: part.material.friction,
                    restitution: part.material.restitution,
                    can_tip: !part.fixed && topology.can_tip(i),
                    is_payload: part.is_payload,
                }
            })
            .collect();

        let masses: Vec<BodyMass> = parts.iter().map(|p| p.mass).collect();
        let starts: Vec<RPose> = parts.iter().map(|p| p.start).collect();
        let coupled = test.contact_mode != ContactMode::FullContact;
        let train = Drivetrain::new(assembly, &topology, &masses, &starts, coupled)?;
        let ground_z = test.ground_plane.then(|| {
            test.ground_z_mm
                .unwrap_or_else(|| lowest_point_mm(assembly))
                * SCALE
        });
        Ok(Self {
            ignored_contacts: ignored_contacts(&parts, &topology, test.contact_mode),
            joints: assembly.joints.clone(),
            test,
            parts,
            topology,
            train,
            ground_z,
        })
    }

    /// Number of test steps and their exact length, so that they end on the test's duration.
    fn schedule(&self) -> (usize, f64) {
        let duration = f64::from(self.test.duration_s);
        let steps = (duration / f64::from(self.test.dt_s) - 1e-3)
            .ceil()
            .max(1.0);
        (steps as usize, duration / steps)
    }

    fn part_index(&self, name: &str) -> Option<usize> {
        self.parts.iter().position(|p| p.name == name)
    }

    fn resolve_push(&self, push: &PushDef) -> Result<ActivePush> {
        let body = self
            .part_index(&push.target)
            .with_context(|| format!("push targets unknown part '{}'", push.target))?;
        let direction = vector(push.dir).normalize_or_zero();
        if direction == Vector::ZERO || !push.force_n.is_finite() {
            bail!("push on '{}' has no usable direction or force", push.target);
        }
        let start = self.parts[body].start;
        Ok(ActivePush {
            body,
            local_point: push
                .point
                .map(|p| start.inverse_transform_point(vector(p) * SCALE)),
            force: direction * push.force_n,
            start_s: f64::from(push.start_s),
            end_s: f64::from(push.start_s) + f64::from(push.duration_s),
        })
    }

    /// The push a sweep scales: the first one of the test, or a sideways push on the payload (or
    /// else the heaviest free-standing part) when the test has none.
    fn sweep_push(&self) -> Option<PushDef> {
        if let Some(push) = self.test.pushes.first() {
            return Some(push.clone());
        }
        let standing = |i: &usize| self.parts[*i].can_tip;
        let target = (0..self.parts.len())
            .filter(standing)
            .find(|&i| self.parts[i].is_payload)
            .or_else(|| {
                (0..self.parts.len())
                    .filter(standing)
                    .max_by(|&a, &b| self.parts[a].mass.mass.total_cmp(&self.parts[b].mass.mass))
            })?;
        let start_s = (0.2 * self.test.duration_s).min(0.5);
        Some(PushDef {
            target: self.parts[target].name.clone(),
            point: None,
            dir: [1.0, 0.0, 0.0],
            force_n: 1.0,
            start_s,
            duration_s: 0.5,
        })
    }
}

fn lowest_point_mm(assembly: &Assembly) -> f32 {
    let lowest = |payloads: bool| {
        assembly
            .parts
            .iter()
            .filter(|p| payloads || !p.is_payload)
            .flat_map(|p| {
                let pose = pose_mm(&p.initial_pose);
                p.mesh
                    .positions
                    .iter()
                    .map(move |&v| pose.transform_point(vector(v)).z)
            })
            .fold(f32::INFINITY, f32::min)
    };
    [lowest(false), lowest(true)]
        .into_iter()
        .find(|z| z.is_finite())
        .unwrap_or(0.0)
}

/// Pairs that do not push on each other: a joint, coupling or weld already relates them.
fn ignored_contacts(
    parts: &[PartPlan],
    topology: &Topology,
    mode: ContactMode,
) -> HashSet<(usize, usize)> {
    let ordered = |a: usize, b: usize| (a.min(b), a.max(b));
    let mut ignored = HashSet::new();
    for link in &topology.links {
        // Teeth may push on each other, while the two sides of a mechanical joint never do.
        let excludes_contact = !link.is_coupling() || mode != ContactMode::FullContact;
        if let Some(parent) = link.parent.filter(|_| excludes_contact) {
            ignored.insert(ordered(parent, link.child));
        }
    }
    for a in 0..parts.len() {
        for b in a + 1..parts.len() {
            let (ga, gb) = (topology.group_of[a], topology.group_of[b]);
            if ga == gb {
                ignored.insert((a, b));
            } else if topology.adjacent(ga, gb) && start_overlapping(&parts[a], &parts[b]) {
                // A pin and the bore it turns in, modeled as separate parts: the joint already
                // carries the load, and a convex bore would eject the pin.
                ignored.insert((a, b));
            }
        }
    }
    ignored
}

/// Whether the collision shapes overlap at the start by more than the jamming threshold.
fn start_overlapping(a: &PartPlan, b: &PartPlan) -> bool {
    let (Some(shape_a), Some(shape_b)) = (&a.shape, &b.shape) else {
        return false;
    };
    let in_mm = |pose: &RPose| RPose::from_parts(pose.translation / SCALE, pose.rotation);
    query::contact(
        &in_mm(&a.start),
        &*shape_a.millimeters,
        &in_mm(&b.start),
        &*shape_b.millimeters,
        0.0,
    )
    .ok()
    .flatten()
    .is_some_and(|contact| contact.dist < -PENETRATION_MM)
}

// ---------------------------------------------------------------------------------------------
// Live simulation
// ---------------------------------------------------------------------------------------------

#[derive(Clone)]
struct ActivePush {
    body: usize,
    /// Application point in the part's frame (m); the center of mass when absent.
    local_point: Option<Vector>,
    force: Vector,
    start_s: f64,
    end_s: f64,
}

/// Part a collider belongs to; `None` for the ground. Colliders carry their part's index plus one.
fn part_of_collider(colliders: &ColliderSet, collider: ColliderHandle) -> Option<usize> {
    (colliders[collider].user_data as usize).checked_sub(1)
}

/// Suppresses contacts between parts that are related by a joint or coupling.
struct ContactFilter(Arc<Plan>);

impl PhysicsHooks for ContactFilter {
    fn filter_contact_pair(&self, context: &PairFilterContext) -> Option<SolverFlags> {
        let is_dynamic =
            |body: Option<RigidBodyHandle>| body.is_some_and(|b| context.bodies[b].is_dynamic());
        if !is_dynamic(context.rigid_body1) && !is_dynamic(context.rigid_body2) {
            return None;
        }
        let part = |collider| part_of_collider(context.colliders, collider);
        if let (Some(a), Some(b)) = (part(context.collider1), part(context.collider2))
            && self.0.ignored_contacts.contains(&(a.min(b), a.max(b)))
        {
            return None;
        }
        Some(SolverFlags::default())
    }
}

/// A simulation that can be advanced frame by frame and poked interactively.
pub struct LiveSim {
    plan: Arc<Plan>,
    pushes: Vec<ActivePush>,
    pokes: Vec<ActivePush>,
    filter: ContactFilter,
    world: PhysicsWorld,
    bodies: Vec<RigidBodyHandle>,
    /// Joint of every link of the topology; `None` for couplings.
    links: Vec<Option<ImpulseJointHandle>>,
    train: Option<Drivetrain>,
    /// Contact load on every part during the last step.
    loads: Vec<Load>,
    /// Contact load expected to persist into the next step.
    lasting_loads: Vec<Load>,
    trackers: Vec<MotionTracker>,
    /// Pose of every part in meters after the last step that kept all of them finite.
    poses: Vec<RPose>,
    /// Whether any part was poked since the start or the last reset.
    poked: bool,
    diverged: bool,
    time_s: f64,
}

impl LiveSim {
    /// Prepares `test` for interactive stepping; its scripted pushes are applied on schedule.
    pub fn new(assembly: &Assembly, test: SimTestDef) -> Result<Self> {
        let plan = Arc::new(Plan::new(assembly, test)?);
        let pushes = plan.test.pushes.clone();
        Self::with_pushes(plan, &pushes)
    }

    fn with_pushes(plan: Arc<Plan>, pushes: &[PushDef]) -> Result<Self> {
        let pushes = pushes
            .iter()
            .map(|p| plan.resolve_push(p))
            .collect::<Result<Vec<_>>>()?;
        let (world, bodies, links) = build_world(&plan);
        let mut sim = Self {
            filter: ContactFilter(plan.clone()),
            train: plan.train.clone(),
            loads: vec![Load::default(); plan.parts.len()],
            lasting_loads: vec![Load::default(); plan.parts.len()],
            trackers: Vec::new(),
            poses: Vec::new(),
            poked: false,
            diverged: false,
            pokes: Vec::new(),
            time_s: 0.0,
            plan,
            pushes,
            world,
            bodies,
            links,
        };
        sim.start_tracking();
        Ok(sim)
    }

    /// Returns every part to its initial pose at rest and restarts the clock.
    pub fn reset(&mut self) {
        (self.world, self.bodies, self.links) = build_world(&self.plan);
        self.train = self.plan.train.clone();
        self.loads.fill(Load::default());
        self.lasting_loads.fill(Load::default());
        self.pokes.clear();
        self.poked = false;
        self.diverged = false;
        self.time_s = 0.0;
        self.start_tracking();
    }

    /// Advances the simulation by `dt_s` seconds (at most 0.25 s per call). Pokes applied since
    /// the previous call act during this one. A simulation that [has diverged](Self::has_diverged)
    /// stands still.
    pub fn step(&mut self, dt_s: f32) {
        if dt_s.is_finite() && dt_s > 0.0 {
            self.advance(f64::from(dt_s.min(MAX_LIVE_STEP_S)));
            self.pokes.clear();
        }
    }

    /// Pushes a part with a world-space force (N) at a world-space point (mm) for the duration of
    /// the next [`LiveSim::step`]. Returns `false` when the part is unknown or cannot move.
    pub fn apply_poke(
        &mut self,
        part_name: &str,
        world_point_mm: [f32; 3],
        force_n: [f32; 3],
    ) -> bool {
        let point = vector(world_point_mm) * SCALE;
        let force = vector(force_n);
        let Some(body) = self.plan.part_index(part_name) else {
            return false;
        };
        let movable = !self.plan.parts[body].fixed && !self.diverged;
        if !movable || !point.is_finite() || !force.is_finite() {
            return false;
        }
        let pose = self.world.bodies[self.bodies[body]].position();
        self.pokes.push(ActivePush {
            body,
            local_point: Some(pose.inverse_transform_point(point)),
            force,
            start_s: f64::NEG_INFINITY,
            end_s: f64::INFINITY,
        });
        self.poked = true;
        true
    }

    /// World pose (mm) of every part, keyed by part name.
    pub fn current_poses(&self) -> BTreeMap<String, Pose> {
        self.plan
            .parts
            .iter()
            .map(|p| p.name.clone())
            .zip(self.part_poses())
            .collect()
    }

    /// Simulated time since the start or the last reset.
    pub fn time_s(&self) -> f32 {
        self.time_s as f32
    }

    /// Motion of every part so far, in assembly order.
    pub fn motion_summaries(&self) -> Vec<PartMotionSummary> {
        self.plan
            .parts
            .iter()
            .zip(&self.trackers)
            .zip(self.part_poses())
            .map(|((part, tracker), final_pose)| PartMotionSummary {
                name: part.name.clone(),
                max_tilt_deg: tracker.max_tilt_deg,
                max_displacement_mm: tracker.max_displacement_m / SCALE,
                total_rotation_deg: tracker.total_rotation_deg(),
                final_pose,
                tipped: part.can_tip && (tracker.fell || tracker.max_tilt_deg > TIP_TILT_DEG),
            })
            .collect()
    }

    /// Whether the motion became unstable. Every part then stays at its last finite pose until the
    /// next [`LiveSim::reset`].
    pub fn has_diverged(&self) -> bool {
        self.diverged
    }

    fn part_poses(&self) -> Vec<Pose> {
        self.poses.iter().map(pose_from_meters).collect()
    }

    fn advance(&mut self, dt: f64) {
        let substeps = (dt / MAX_SUBSTEP_S - 1e-3).ceil().max(1.0);
        for _ in 0..substeps as usize {
            if self.diverged {
                break;
            }
            self.substep(dt / substeps);
        }
    }

    fn substep(&mut self, dt: f64) {
        let bodies = &mut self.world.bodies;
        for &handle in &self.bodies {
            bodies[handle].reset_forces(false);
            bodies[handle].reset_torques(false);
        }
        let mid = self.time_s + 0.5 * dt;
        for push in self.pushes.iter().chain(&self.pokes) {
            if !(push.start_s..push.end_s).contains(&mid) {
                continue;
            }
            let body = &mut bodies[self.bodies[push.body]];
            match push.local_point {
                Some(local) => {
                    let point = body.position().transform_point(local);
                    body.add_force_at_point(push.force, point, true);
                }
                None => body.add_force(push.force, true),
            }
        }
        if let Some(train) = &self.train {
            train.drive(
                &mut self.world,
                &self.bodies,
                &self.links,
                &self.lasting_loads,
                dt,
            );
        }
        self.world.integration_parameters.dt = dt as f32;
        self.world.step_with_events(&self.filter, &());
        if let Some(train) = &mut self.train {
            let colliders = &self.world.colliders;
            let part_of = |collider| part_of_collider(colliders, collider);
            let loads = contact_loads(&self.world, self.bodies.len(), part_of, dt);
            self.lasting_loads = std::iter::zip(&self.loads, &loads)
                .map(|(previous, current)| Load::lasting(previous, current))
                .collect();
            self.loads = loads;
            train.correct(&mut self.world.bodies, &self.bodies);
        }
        if !self.is_sound() {
            self.diverged = true;
            return;
        }
        self.time_s += dt;
        self.track();
    }

    fn start_tracking(&mut self) {
        self.trackers = self
            .plan
            .parts
            .iter()
            .map(|part| MotionTracker::new(&part.start, from_dvec(part.mass.com)))
            .collect();
        self.track();
    }

    /// Whether every body came out of the last step with a finite pose and velocity.
    fn is_sound(&self) -> bool {
        let finite = self.bodies.iter().all(|&b| {
            let body = &self.world.bodies[b];
            body.position().is_finite() && body.linvel().is_finite() && body.angvel().is_finite()
        });
        // Rapier disables a body that got a non-finite state and puts it back at its last valid
        // pose, so that only its report tells that something went wrong.
        finite && self.world.quarantine().is_empty()
    }

    fn track(&mut self) {
        let bodies = self.bodies.iter().map(|&b| &self.world.bodies[b]);
        self.poses = bodies.map(|body| *body.position()).collect();
        let floor = self.plan.ground_z;
        let pushed = self.poked || self.pushes.iter().any(|p| p.start_s <= self.time_s);
        for (tracker, pose) in self.trackers.iter_mut().zip(&self.poses) {
            tracker.update(pose, floor, pushed);
        }
    }
}

type World = (
    PhysicsWorld,
    Vec<RigidBodyHandle>,
    Vec<Option<ImpulseJointHandle>>,
);

/// Creates the bodies in part order and the joints in link order.
fn build_world(plan: &Plan) -> World {
    let mut world = PhysicsWorld {
        gravity: if plan.test.gravity {
            GRAVITY
        } else {
            Vector::ZERO
        },
        integration_parameters: integration_parameters(),
        narrow_phase: NarrowPhase::with_query_dispatcher(MillimeterContacts::new(
            plan.parts.iter().filter_map(|part| part.shape.as_ref()),
        )),
        ..PhysicsWorld::default()
    };

    let ground = world.insert_body(RigidBodyBuilder::fixed());
    if let Some(z) = plan.ground_z {
        let plane = ColliderBuilder::new(SharedShape::halfspace(Vector::Z))
            .translation(Vector::new(0.0, 0.0, z))
            .friction(plan.test.ground_friction);
        world.insert_collider(plane, Some(ground));
    }

    let filtered: HashSet<usize> = plan
        .ignored_contacts
        .iter()
        .flat_map(|&(a, b)| [a, b])
        .collect();
    let bodies: Vec<RigidBodyHandle> = plan
        .parts
        .iter()
        .enumerate()
        .map(|(i, part)| {
            let body = if part.fixed {
                RigidBodyBuilder::fixed()
            } else {
                // Sleeping would freeze slow creep and pre-tipping motion.
                RigidBodyBuilder::dynamic()
                    .additional_mass_properties(part.mass.to_rapier())
                    .allow_fast_rotation(plan.topology.jointed[i])
                    .can_sleep(false)
            };
            let handle = world.insert_body(body.pose(part.start));
            if let Some(shape) = &part.shape {
                let hooks = if filtered.contains(&i) {
                    ActiveHooks::FILTER_CONTACT_PAIRS
                } else {
                    ActiveHooks::empty()
                };
                let collider = ColliderBuilder::new(shape.meters.clone())
                    .density(0.0)
                    .friction(part.friction)
                    .restitution(part.restitution)
                    .active_hooks(hooks)
                    .user_data(i as u128 + 1);
                world.insert_collider(collider, Some(handle));
            }
            world.bodies[handle].recompute_mass_properties_from_colliders(&world.colliders);
            handle
        })
        .collect();

    let links = plan
        .topology
        .links
        .iter()
        .enumerate()
        .map(|(index, link)| {
            let driven_by_train = plan.train.as_ref().is_some_and(|t| t.drives(index));
            let joint = rapier_joint(plan, link, driven_by_train)?;
            let parent = link.parent.map_or(ground, |p| bodies[p]);
            Some(world.insert_impulse_joint(parent, bodies[link.child], joint))
        })
        .collect();
    (world, bodies, links)
}

/// Solver settings for objects a few centimeters in size.
fn integration_parameters() -> IntegrationParameters {
    /// Typical feature size in meters; scales the solver's distance tolerances.
    const LENGTH_UNIT: f32 = 0.05;
    IntegrationParameters {
        length_unit: LENGTH_UNIT,
        normalized_max_linear_velocity: 400.0 / LENGTH_UNIT,
        // Friction under a sliding part needs these to stay balanced: with fewer, small errors turn
        // the part sideways until it trips over its own edge.
        num_solver_iterations: 16,
        num_internal_pgs_iterations: 2,
        contact_softness: SpringCoefficients::new(120.0, 10.0),
        static_contact_softness: SpringCoefficients::new(120.0, 10.0),
        // Reused contacts would hide the small drifts that decide whether a stand tips.
        contact_recycling: false,
        warmstart_joints: true,
        friction_model: FrictionModel::Coulomb,
        ..IntegrationParameters::default()
    }
}

/// The movable part of a link, or the lighter one when both can move.
fn lighter_side(plan: &Plan, link: &Link) -> usize {
    link.parent
        .filter(|&parent| {
            let (parent, child) = (&plan.parts[parent], &plan.parts[link.child]);
            !parent.fixed && (child.fixed || parent.mass.mass < child.mass.mass)
        })
        .unwrap_or(link.child)
}

/// Builds the Rapier joint for a mechanical link; couplings have none.
fn rapier_joint(plan: &Plan, link: &Link, driven_by_train: bool) -> Option<GenericJoint> {
    let (locked, axis) = match link.kind {
        JointKind::Fixed => (JointAxesMask::LOCKED_FIXED_AXES, None),
        JointKind::Revolute => (JointAxesMask::LOCKED_REVOLUTE_AXES, Some(JointAxis::AngX)),
        JointKind::Prismatic => (JointAxesMask::LOCKED_PRISMATIC_AXES, Some(JointAxis::LinX)),
        JointKind::Spherical => (JointAxesMask::LOCKED_SPHERICAL_AXES, None),
        JointKind::Gear | JointKind::RackAndPinion => return None,
    };
    let def = &plan.joints[link.joint];
    let anchor = match link.kind {
        // A slider may be anchored anywhere. Pulling at the center of mass keeps its motor from
        // working against the joint's angular constraints, which Rapier resolves only slowly.
        JointKind::Prismatic => {
            let slider = &plan.parts[lighter_side(plan, link)];
            slider.start.transform_point(from_dvec(slider.mass.com))
        }
        _ => from_dvec(link.anchor),
    };
    let frame = RPose::from_parts(
        anchor,
        Rotation::from_rotation_arc(Vector::X, from_dvec(link.axis).normalize_or(Vector::X)),
    );
    let local = |part: Option<usize>| {
        part.map_or(RPose::IDENTITY, |p| plan.parts[p].start)
            .inv_mul(&frame)
    };
    let mut joint = GenericJointBuilder::new(locked)
        .local_frame1(local(link.parent))
        .local_frame2(local(Some(link.child)))
        .contacts_enabled(false);
    if let Some(axis) = axis {
        if let Some([low, high]) = limits_si(def) {
            let full_turn = axis == JointAxis::AngX && high.max(-low) >= std::f64::consts::PI;
            if full_turn {
                if !driven_by_train {
                    tracing::warn!(joint = %def.name, "limits beyond ±180° are not enforced");
                }
            } else {
                joint = joint.limits(axis, [low as f32, high as f32]);
            }
        }
        if let Some(motor) = Motor::of(def).filter(|_| !driven_by_train) {
            joint = joint
                .motor_velocity(axis, motor.velocity as f32, MOTOR_DAMPING)
                .motor_max_force(axis, motor.max_force as f32);
        }
    }
    Some(joint.build())
}

// ---------------------------------------------------------------------------------------------
// Tipping sweep
// ---------------------------------------------------------------------------------------------

fn run_tip_sweep(plan: &Arc<Plan>) -> Result<Vec<TipSweepEntry>> {
    let forces = plan.test.sweep_forces_n.as_deref().unwrap_or_default();
    if forces.is_empty() {
        return Ok(Vec::new());
    }
    let Some(push) = plan.sweep_push() else {
        tracing::warn!("tipping sweep skipped: no free-standing part to push");
        return Ok(Vec::new());
    };
    let (steps, dt) = plan.schedule();
    forces
        .iter()
        .map(|&force_n| {
            let mut pushes = plan.test.pushes.clone();
            let scaled = PushDef {
                force_n,
                ..push.clone()
            };
            match pushes.first_mut() {
                Some(first) => *first = scaled,
                None => pushes.push(scaled),
            }
            let mut sim = LiveSim::with_pushes(plan.clone(), &pushes)?;
            for _ in 0..steps {
                sim.advance(dt);
                if sim.has_diverged() {
                    break;
                }
            }
            let standing: Vec<PartMotionSummary> = sim
                .motion_summaries()
                .into_iter()
                .zip(&plan.parts)
                .filter(|(_, part)| part.can_tip)
                .map(|(summary, _)| summary)
                .collect();
            Ok(TipSweepEntry {
                force_n,
                // A run that blew up never showed that the parts can take the push.
                tipped: sim.has_diverged() || standing.iter().any(|p| p.tipped),
                max_tilt_deg: standing.iter().map(|p| p.max_tilt_deg).fold(0.0, f32::max),
                max_displacement_mm: standing
                    .iter()
                    .map(|p| p.max_displacement_mm)
                    .fold(0.0, f32::max),
            })
        })
        .collect()
}

// ---------------------------------------------------------------------------------------------
// Reporting
// ---------------------------------------------------------------------------------------------

fn summarize(
    plan: &Plan,
    passed: bool,
    diverged: bool,
    parts: &[PartMotionSummary],
    sweep: &[TipSweepEntry],
    monitor: &ClearanceMonitor,
) -> String {
    let test = &plan.test;
    let mode = match test.contact_mode {
        ContactMode::Hybrid => "hybrid",
        ContactMode::KinematicCoupled => "kinematic_coupled",
        ContactMode::FullContact => "full_contact",
    };
    let mut lines = vec![format!(
        "{} '{}' ({:.2} s, {mode})",
        if passed { "PASS" } else { "FAIL" },
        test.name,
        test.duration_s
    )];
    if diverged {
        lines.push("the simulation became unstable and was stopped early".into());
    }

    let tipped: Vec<String> = parts
        .iter()
        .filter(|p| p.tipped)
        .map(|p| format!("{} (tilt {:.0}°)", p.name, p.max_tilt_deg))
        .collect();
    if !tipped.is_empty() {
        lines.push(format!("tipped or fell: {}", tipped.join(", ")));
    } else if let Some((_, p)) = plan
        .parts
        .iter()
        .zip(parts)
        .filter(|(plan, _)| plan.can_tip)
        .max_by(|a, b| a.1.max_tilt_deg.total_cmp(&b.1.max_tilt_deg))
    {
        lines.push(format!(
            "free-standing parts stayed up (largest tilt {:.1}° on {})",
            p.max_tilt_deg, p.name
        ));
    }

    for (&(a, b), depth) in &monitor.jams {
        lines.push(format!(
            "{} and {} overlap by up to {:.2} mm",
            monitor.names[a], monitor.names[b], -depth
        ));
    }
    if let Some((distance, a, b)) = monitor.min_clearance {
        let verdict = if distance < test.min_clearance_mm {
            format!(", below the {:.2} mm target", test.min_clearance_mm)
        } else {
            String::new()
        };
        lines.push(format!(
            "smallest clearance {distance:.2} mm between {} and {}{verdict}",
            monitor.names[a], monitor.names[b]
        ));
    }

    if let Some(first) = sweep
        .iter()
        .filter(|e| e.tipped)
        .min_by(|a, b| a.force_n.total_cmp(&b.force_n))
    {
        lines.push(format!("push sweep: tips at {} N", first.force_n));
    } else if let Some(last) = sweep.iter().max_by(|a, b| a.force_n.total_cmp(&b.force_n)) {
        lines.push(format!("push sweep: stable up to {} N", last.force_n));
    }
    lines.join("; ")
}
