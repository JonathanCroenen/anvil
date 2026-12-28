//! Rigid-body simulation of an assembly: joints, gear trains, pushes, force sweeps and swept
//! interference checks.

mod contacts;
mod drag;
mod interference;
mod loads;
mod motion;
mod report;
#[cfg(test)]
mod tests;
mod verdict;

use self::contacts::{BodyReach, MillimeterContacts};
use self::drag::SpringDrag;
use self::interference::{ClearanceMonitor, PENETRATION_MM};
use self::loads::contact_loads;
use self::motion::{MotionTracker, MotorTracker};
use self::report::{movable, summarize};
use self::verdict::{Judge, Run};
pub use self::verdict::SimCheckHook;
use crate::colliders::{BodyMass, PartShape};
use crate::convert::{SCALE, dvec, from_dvec, pose_from_meters, pose_mm, pose_to_meters, vector};
use crate::drivetrain::{Drivetrain, Load, MOTOR_DAMPING, Motor, limits_si};
use crate::topology::{Link, Topology};
use anvil_core::{
    Assembly, ContactMode, ForceSweepEntry, JointDef, JointKind, MotionExpectation,
    OverlapAllowance, PartMotionSummary, Pose, PushDef, SimKeyframe, SimResolvedInfo, SimResult,
    SimTestDef,
};
use anyhow::{Context, Result, anyhow, bail};
use rapier3d::math::{Pose as RPose, Rotation, Vector};
use rapier3d::parry::query;
use rapier3d::prelude::{
    ActiveHooks, ColliderBuilder, ColliderHandle, ColliderSet, FrictionModel, GenericJoint,
    GenericJointBuilder, ImpulseJointHandle, IntegrationParameters, JointAxesMask, JointAxis,
    MotorModel, NarrowPhase, PairFilterContext, PhysicsHooks, PhysicsWorld, RigidBodyBuilder,
    RigidBodyHandle, RigidBodyType, SharedShape, SolverFlags, SpringCoefficients,
};
use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::sync::Arc;
use std::time::{Duration, Instant};

const GRAVITY: Vector = Vector::new(0.0, 0.0, -9.81);
/// Longest physics step; larger requested steps are subdivided.
const MAX_SUBSTEP_S: f64 = 1.0 / 240.0;
/// Longest time a single [`LiveSim::step`] call advances, so a stalled UI does not fall behind.
const MAX_LIVE_STEP_S: f32 = 0.25;
const MAX_STEPS: f64 = 500_000.0;

/// Evenly spaced playback intervals recorded over a test.
const KEYFRAME_INTERVALS: usize = 45;
/// Default internal golden-ratio clearance samples (plus endpoints `0` and `steps` => 42 total).
const CLEARANCE_SAMPLES: usize = 40;
const MIN_CLEARANCE_SAMPLES: usize = 2;
const MAX_CLEARANCE_SAMPLES: usize = 2000;

/// Wall-clock limit of a run and the instant at which it is reached.
type Deadline = Option<(Duration, Instant)>;

/// Settings of [`run_simulation_with_options`].
#[derive(Default)]
pub struct SimRunOptions<'a> {
    /// Longest wall-clock time that the run may take, its force sweep and `check()` included.
    pub timeout: Option<Duration>,
    /// Evaluates the `check()` of the test. A test that has one cannot run without it.
    pub check_hook: Option<SimCheckHook<'a>>,
}

/// Runs a physics test and reports motion, clearances, failed assertions and motors that did not get
/// anywhere.
///
/// The test is `override_test` when given, otherwise the assembly's test called `test_name`,
/// otherwise its first test, otherwise the default test.
pub fn run_simulation(
    assembly: &Assembly,
    test_name: Option<&str>,
    override_test: Option<SimTestDef>,
) -> Result<SimResult> {
    run_simulation_with_timeout(assembly, test_name, override_test, None)
}

/// Like [`run_simulation`], but aborts with an error if wall-clock execution exceeds `timeout`.
pub fn run_simulation_with_timeout(
    assembly: &Assembly,
    test_name: Option<&str>,
    override_test: Option<SimTestDef>,
    timeout: Option<Duration>,
) -> Result<SimResult> {
    let options = SimRunOptions {
        timeout,
        check_hook: None,
    };
    run_simulation_with_options(assembly, test_name, override_test, options)
}

/// Like [`run_simulation`], with a wall-clock limit and support for tests that have a `check()`.
///
/// The status of the result is that of the test itself; every force of a sweep has its own.
pub fn run_simulation_with_options(
    assembly: &Assembly,
    test_name: Option<&str>,
    override_test: Option<SimTestDef>,
    options: SimRunOptions<'_>,
) -> Result<SimResult> {
    let deadline = options.timeout.map(|limit| (limit, Instant::now() + limit));
    let test = select_test(assembly, test_name, override_test)?;
    if test.check.is_some() && options.check_hook.is_none() {
        bail!(
            "test '{}' has a check() function, which needs a JavaScript check hook to run \
             (SimRunOptions::check_hook)",
            test.name
        );
    }
    let plan = Arc::new(Plan::new_with_deadline(assembly, test, deadline)?);
    let test = &plan.test;
    let params = assembly
        .params
        .iter()
        .map(|p| (p.name.clone(), p.value))
        .collect();
    let judge = Judge {
        params: &params,
        check_hook: options.check_hook,
        deadline,
    };

    let mut sim = LiveSim::with_pushes(plan.clone(), &test.pushes)?;
    let profile = tracing::enabled!(tracing::Level::DEBUG);
    if profile {
        sim.world.physics_pipeline.counters.enable();
    }
    // An unused monitor, which every run copies.
    let watch = if test.check_interference {
        ClearanceMonitor::new(assembly, &plan)
    } else {
        ClearanceMonitor::default()
    };
    let mut monitor = watch.clone();
    let (steps, _) = plan.schedule();
    let keyframe_steps: BTreeSet<usize> = (0..=KEYFRAME_INTERVALS)
        .map(|k| k * steps / KEYFRAME_INTERVALS)
        .collect();
    let mut keyframes = Vec::with_capacity(keyframe_steps.len());
    run_schedule(&mut sim, &mut monitor, deadline, |step, sim| {
        if keyframe_steps.contains(&step) {
            keyframes.push(SimKeyframe {
                time_s: sim.time_s(),
                poses: sim.current_poses(),
            });
        }
    })?;
    if profile {
        log_solver_counters(&sim, steps);
    }

    let run = Run::finished(&sim, &monitor, None);
    let (status, failures) = judge.evaluate_run_status(&run)?;
    let Run {
        parts: part_summaries,
        mut warnings,
        ..
    } = run;
    let force_sweep = run_force_sweep(&plan, &watch, &judge, &mut warnings)?;
    let mut result = SimResult {
        test_name: test.name.clone(),
        duration_s: test.duration_s,
        contact_mode: test.contact_mode,
        status,
        diverged: sim.has_diverged(),
        summary: String::new(),
        part_summaries,
        force_sweep,
        interference_events: Vec::new(),
        min_observed_clearance_mm: monitor.min_clearance_mm(),
        pair_clearances: monitor.pair_clearances(),
        clearance_snapshots: monitor.sample_count,
        resolved: plan.resolved.clone(),
        warnings,
        failures,
        keyframes,
    };
    result.summary = summarize(&plan, &result, &monitor);
    result.interference_events = monitor.events;
    Ok(result)
}

/// Takes a simulation from the start of its test to the end, or to where it diverges. Calls
/// `record` at the start and after every step, and samples clearances now and then.
fn run_schedule(
    sim: &mut LiveSim,
    monitor: &mut ClearanceMonitor,
    deadline: Deadline,
    mut record: impl FnMut(usize, &LiveSim),
) -> Result<()> {
    let plan = sim.plan.clone();
    let test = &plan.test;
    let (steps, dt) = plan.schedule();
    let clearance_steps = clearance_steps(steps, test.clearance_samples);
    for step in 0..=steps {
        if step > 0 {
            sim.advance_with_deadline(dt, deadline, step, steps)?;
        }
        if sim.has_diverged() {
            break;
        }
        record(step, sim);
        if test.check_interference && clearance_steps.contains(&step) {
            monitor.sample(sim.time_s(), &sim.part_poses());
            if let Some((limit, end)) = deadline
                && Instant::now() >= end
            {
                bail!(
                    "simulation '{}' timed out after {:.1} s during clearance check ({:.2}/{:.2} s simulated); \
                     raise timeout_s, shorten duration_s, or disable check_interference",
                    test.name,
                    limit.as_secs_f32(),
                    sim.time_s(),
                    test.duration_s
                );
            }
        }
    }
    Ok(())
}

fn log_solver_counters(sim: &LiveSim, steps: usize) {
    let pairs = || sim.world.narrow_phase.contact_pairs();
    let manifolds = || pairs().flat_map(|pair| pair.manifolds());
    tracing::debug!(
        steps,
        total_manifolds = manifolds().count(),
        active_manifolds = manifolds().filter(|m| !m.points.is_empty()).count(),
        active_points = manifolds().map(|m| m.points.len()).sum::<usize>(),
        "rapier last-step counters:\n{}",
        sim.world.physics_pipeline.counters
    );
}

/// Prepares an interactive simulation of the same test [`run_simulation`] would run.
pub fn run_live_stepper(
    assembly: &Assembly,
    test_name: Option<&str>,
    override_test: Option<SimTestDef>,
) -> Result<LiveSim> {
    LiveSim::new(assembly, select_test(assembly, test_name, override_test)?)
}

/// Prepares an interactive simulation with joint motors optionally disabled so the user can grab
/// or flick motorized mechanisms (such as meshing gears) freely by hand.
pub fn run_live_stepper_with_motors(
    assembly: &Assembly,
    test_name: Option<&str>,
    override_test: Option<SimTestDef>,
    motors_enabled: bool,
) -> Result<LiveSim> {
    let mut test = select_test(assembly, test_name, override_test)?;
    if !motors_enabled {
        test.motors = Some(false);
    }
    LiveSim::new(assembly, test)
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

/// The assembly as the test sees it: with its `fixed_parts` pinned and, when it switches the motors
/// off, without drives. A motor that holds its joint at zero velocity acts as a brake or a detent
/// rather than a drive and stays.
fn with_test_overrides<'a>(
    assembly: &'a Assembly,
    test: &SimTestDef,
) -> Result<Cow<'a, Assembly>> {
    let mut assembly = Cow::Borrowed(assembly);
    for name in &test.fixed_parts {
        let Some(index) = assembly.parts.iter().position(|p| p.name == *name) else {
            let known: Vec<&str> = assembly.parts.iter().map(|p| p.name.as_str()).collect();
            bail!(
                "fixed_parts of test '{}' names unknown part '{name}' (parts: {known:?})",
                test.name
            );
        };
        if !assembly.parts[index].fixed {
            assembly.to_mut().parts[index].fixed = true;
        }
    }
    let is_drive = |joint: &JointDef| joint.motor_velocity.is_some_and(|v| v != 0.0);
    if test.motors == Some(false) && assembly.joints.iter().any(is_drive) {
        for joint in &mut assembly.to_mut().joints {
            if is_drive(joint) {
                joint.motor_velocity = None;
            }
        }
    }
    Ok(assembly)
}

/// Clearance instants spread over the test with a golden-ratio offset inside each interval, so
/// that they do not fall in step with a periodic motion such as tooth passage.
fn clearance_steps(steps: usize, requested: Option<usize>) -> BTreeSet<usize> {
    const GOLDEN: f64 = 0.618_033_988_749_895;
    let inner_count = requested
        .map(|n| n.saturating_sub(2))
        .unwrap_or(CLEARANCE_SAMPLES);
    if inner_count == 0 {
        return BTreeSet::from([0, steps]);
    }
    let inner = (0..inner_count).map(|k| {
        let offset = ((k + 1) as f64 * GOLDEN).fract();
        ((k as f64 + offset) * steps as f64 / inner_count as f64) as usize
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
    is_free_standing: bool,
    is_payload: bool,
}

/// Everything about a test that stays the same between runs, resets and sweep levels.
struct Plan {
    test: SimTestDef,
    parts: Vec<PartPlan>,
    joints: Vec<JointDef>,
    topology: Topology,
    train: Option<Drivetrain>,
    /// Pairs of parts (lower index first) that do not push on each other in Rapier's contact solver.
    ignored_contacts: HashSet<(usize, usize)>,
    /// Pairs whose contact is disabled by a physical joint, coupling, weld, or starting overlap
    /// (used by `ClearanceMonitor` to apply the strict penetration limit).
    joint_disabled_contacts: HashSet<(usize, usize)>,
    /// Ordered part pairs explicitly opted into physical contact via `JointDef::contacts`.
    explicit_contact_pairs: HashSet<(usize, usize)>,
    /// Static setup warnings collected once for the test (e.g. unsupported joint limits, collider fallbacks).
    warnings: Vec<String>,
    /// Resolved physics setup reported alongside simulation results.
    resolved: SimResolvedInfo,
    /// Resolved world gravity vector in m/s².
    gravity: Vector,
    /// Ground height in meters.
    ground_z: Option<f32>,
    /// Whether the mechanism works through contact alone, so that the parts of it must not give way
    /// under the forces they pass on.
    stiff_contacts: bool,
    /// Whether any joint lets parts move relative to each other.
    articulated: bool,
}

impl Plan {
    fn new(assembly: &Assembly, test: SimTestDef) -> Result<Self> {
        Self::new_with_deadline(assembly, test, None)
    }

    fn new_with_deadline(
        assembly: &Assembly,
        test: SimTestDef,
        deadline: Deadline,
    ) -> Result<Self> {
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
        if let Some(expected) = test.expect.iter().find(|e| !names.contains(&e.part)) {
            bail!("expectation refers to unknown part '{}'", expected.part);
        }
        for expected in &test.expect {
            validate_expectation(expected)?;
        }
        validate_allow_overlap(&test.allow_overlap, &names)?;
        if let Some(samples) = test.clearance_samples
            && !(MIN_CLEARANCE_SAMPLES..=MAX_CLEARANCE_SAMPLES).contains(&samples)
        {
            bail!(
                "test '{}' clearance_samples must be between {MIN_CLEARANCE_SAMPLES} and {MAX_CLEARANCE_SAMPLES}, got {samples}",
                test.name
            );
        }
        if let Some(g) = test.gravity_mps2
            && !g.iter().all(|c| c.is_finite())
        {
            bail!(
                "test '{}' gravity_mps2 must contain three finite numbers, got {g:?}",
                test.name
            );
        }
        let gravity = if !test.gravity {
            Vector::ZERO
        } else {
            test.gravity_mps2.map(vector).unwrap_or(GRAVITY)
        };
        for joint in &assembly.joints {
            if joint.contacts
                && !matches!(
                    joint.kind,
                    JointKind::Revolute | JointKind::Prismatic | JointKind::Spherical
                )
            {
                bail!(
                    "joint '{}': contacts: true is only supported on revolute, prismatic, and spherical joints",
                    joint.name
                );
            }
            validate_joint_passive(joint)?;
        }
        let assembly = &*with_test_overrides(assembly, &test)?;

        let topology = Topology::new(assembly)?;
        let mut parts = Vec::with_capacity(assembly.parts.len());
        let mut colliders = BTreeMap::new();
        let mut warnings = Vec::new();
        for (i, part) in assembly.parts.iter().enumerate() {
            if let Some((limit, end)) = deadline
                && Instant::now() >= end
            {
                bail!(
                    "simulation '{}' timed out after {:.1} s while building colliders (part {}/{}: '{}'); \
                     raise timeout_s or simplify dense colliders",
                    test.name,
                    limit.as_secs_f32(),
                    i + 1,
                    assembly.parts.len(),
                    part.name
                );
            }
            let built = PartShape::build(part);
            colliders.insert(part.name.clone(), built.actual_kind.to_string());
            if let Some(warning) = built.warning {
                tracing::warn!(part = %part.name, "{warning}");
                warnings.push(warning);
            }
            let shape = built.shape;
            let solid = shape
                .as_ref()
                .map_or_else(|| SharedShape::ball(SCALE), |s| s.meters.clone());
            parts.push(PartPlan {
                name: part.name.clone(),
                fixed: part.fixed,
                start: pose_to_meters(&part.initial_pose),
                mass: BodyMass::of(part, &solid),
                shape,
                friction: part.material.friction,
                restitution: part.material.restitution,
                is_free_standing: !part.fixed && topology.is_free_standing(i),
                is_payload: part.is_payload,
            });
        }

        let masses: Vec<BodyMass> = parts.iter().map(|p| p.mass).collect();
        let starts: Vec<RPose> = parts.iter().map(|p| p.start).collect();
        let coupled = test.contact_mode != ContactMode::FullContact;
        let articulated = topology.links.iter().any(|l| l.kind != JointKind::Fixed);
        let train = Drivetrain::new(assembly, &topology, &masses, &starts, coupled)?;
        let ground_z_mm = test
            .ground_plane
            .then(|| test.ground_z_mm.unwrap_or_else(|| lowest_point_mm(assembly)));
        let ground_z = ground_z_mm.map(|z| z * SCALE);
        let explicit_contact_pairs = explicit_contact_pairs(&assembly.joints, &topology);
        let joint_disabled_contacts = joint_disabled_contacts(
            &parts,
            &assembly.joints,
            &topology,
            test.contact_mode,
            &explicit_contact_pairs,
        );
        let ignored_contacts = ignored_contacts(
            &parts,
            &topology,
            test.contact_mode,
            &joint_disabled_contacts,
            &explicit_contact_pairs,
        );
        warnings.extend(joint_setup_warnings(
            &assembly.joints,
            &topology,
            train.as_ref(),
        ));
        let mut ignored_contact_pairs: Vec<[String; 2]> = ignored_contacts
            .iter()
            .map(|&(a, b)| {
                let (na, nb) = (&parts[a].name, &parts[b].name);
                if na <= nb {
                    [na.clone(), nb.clone()]
                } else {
                    [nb.clone(), na.clone()]
                }
            })
            .collect();
        ignored_contact_pairs.sort();
        let default_motor_limits: Vec<String> = assembly
            .joints
            .iter()
            .filter(|j| Motor::of(j).is_some() && j.motor_max_force.is_none())
            .map(|j| j.name.clone())
            .collect();
        let mut plan = Self {
            ignored_contacts,
            joint_disabled_contacts,
            explicit_contact_pairs,
            warnings,
            resolved: SimResolvedInfo {
                colliders,
                ignored_contact_pairs,
                default_motor_limits,
                sweep_push: None,
                ground_z_mm,
                gravity_mps2: gravity.to_array(),
            },
            gravity,
            joints: assembly.joints.clone(),
            test,
            parts,
            topology,
            train,
            ground_z,
            stiff_contacts: !coupled && articulated,
            articulated,
        };
        if plan
            .test
            .sweep_forces_n
            .as_deref()
            .is_some_and(|forces| !forces.is_empty())
        {
            plan.resolved.sweep_push = plan.sweep_push();
        }
        Ok(plan)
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
        let standing = |i: &usize| self.parts[*i].is_free_standing;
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

/// Rejects an expectation that no motion, or every motion, would meet.
fn validate_expectation(expected: &MotionExpectation) -> Result<()> {
    let part = &expected.part;
    let limits = [
        ("min_travel_mm", expected.min_travel_mm),
        ("max_travel_mm", expected.max_travel_mm),
        ("min_rotation_deg", expected.min_rotation_deg),
        ("max_rotation_deg", expected.max_rotation_deg),
        ("max_tilt_deg", expected.max_tilt_deg),
    ];
    if limits.iter().all(|(_, limit)| limit.is_none()) {
        let names = limits.map(|(name, _)| name).join(", ");
        bail!("expectation for part '{part}' needs at least one limit ({names})");
    }
    for (name, limit) in limits {
        if let Some(limit) = limit.filter(|v| !(v.is_finite() && *v >= 0.0)) {
            bail!("expectation for part '{part}' needs a {name} of at least 0, got {limit}");
        }
    }
    let [min_travel, max_travel, min_rotation, max_rotation, _] = limits;
    for pair in [(min_travel, max_travel), (min_rotation, max_rotation)] {
        if let ((min_name, Some(min)), (max_name, Some(max))) = pair
            && min > max
        {
            bail!("expectation for part '{part}' has {min_name} {min} above {max_name} {max}");
        }
    }
    Ok(())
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

fn validate_allow_overlap(
    entries: &[OverlapAllowance],
    names: &HashSet<&String>,
) -> Result<()> {
    let mut seen = HashSet::new();
    for entry in entries {
        if !names.contains(&entry.a) {
            bail!("allow_overlap refers to unknown part '{}'", entry.a);
        }
        if !names.contains(&entry.b) {
            bail!("allow_overlap refers to unknown part '{}'", entry.b);
        }
        if entry.a == entry.b {
            bail!("allow_overlap lists part '{}' against itself", entry.a);
        }
        if !(entry.max_mm.is_finite() && entry.max_mm >= 0.0) {
            bail!(
                "allow_overlap for ('{}', '{}') needs a finite max_mm >= 0, got {}",
                entry.a,
                entry.b,
                entry.max_mm
            );
        }
        let key = if entry.a <= entry.b {
            (entry.a.as_str(), entry.b.as_str())
        } else {
            (entry.b.as_str(), entry.a.as_str())
        };
        if !seen.insert(key) {
            bail!(
                "allow_overlap lists pair ('{}', '{}') more than once",
                entry.a,
                entry.b
            );
        }
    }
    Ok(())
}

/// Ordered `(parent, child)` part pairs connected by a mechanical joint whose `contacts` flag is `true`.
fn explicit_contact_pairs(joints: &[JointDef], topology: &Topology) -> HashSet<(usize, usize)> {
    let ordered = |a: usize, b: usize| (a.min(b), a.max(b));
    let mut pairs = HashSet::new();
    for link in &topology.links {
        if !link.is_coupling()
            && joints[link.joint].contacts
            && let Some(parent) = link.parent
        {
            pairs.insert(ordered(parent, link.child));
        }
    }
    pairs
}

/// Pairs that do not push on each other because a physical joint, coupling, weld, or initial
/// overlap already relates them.
fn joint_disabled_contacts(
    parts: &[PartPlan],
    joints: &[JointDef],
    topology: &Topology,
    mode: ContactMode,
    explicit_pairs: &HashSet<(usize, usize)>,
) -> HashSet<(usize, usize)> {
    let ordered = |a: usize, b: usize| (a.min(b), a.max(b));
    let mut ignored = HashSet::new();
    for link in &topology.links {
        // Teeth may push on each other in `FullContact`; mechanical joints suppress parent-child
        // contact by default unless `contacts: true` was declared on the joint.
        let excludes_contact = if link.is_coupling() {
            mode != ContactMode::FullContact
        } else {
            !joints[link.joint].contacts
        };
        if let Some(parent) = link.parent.filter(|_| excludes_contact) {
            ignored.insert(ordered(parent, link.child));
        }
    }
    for a in 0..parts.len() {
        for b in a + 1..parts.len() {
            let (ga, gb) = (topology.group_of[a], topology.group_of[b]);
            if ga == gb {
                ignored.insert((a, b));
            } else if !explicit_pairs.contains(&(a, b))
                && topology.adjacent(ga, gb)
                && start_overlapping(&parts[a], &parts[b])
            {
                // A pin and the bore it turns in, modeled as separate parts: the joint already
                // carries the load, and a convex bore would eject the pin.
                ignored.insert((a, b));
            }
        }
    }
    ignored
}

/// All pairs ignored by Rapier's contact filter. In `KinematicCoupled`, inter-part contact impulses
/// among jointed and fixed-vs-jointed mechanism parts are also disabled so kinematic previews run
/// without contact solver interference, while free bodies, payloads, and explicit `contacts: true`
/// joints keep normal contact.
fn ignored_contacts(
    parts: &[PartPlan],
    topology: &Topology,
    mode: ContactMode,
    joint_disabled: &HashSet<(usize, usize)>,
    explicit_pairs: &HashSet<(usize, usize)>,
) -> HashSet<(usize, usize)> {
    let mut ignored = joint_disabled.clone();
    if mode == ContactMode::KinematicCoupled {
        for a in 0..parts.len() {
            for b in a + 1..parts.len() {
                if explicit_pairs.contains(&(a, b)) {
                    continue;
                }
                let mech_pair = (topology.jointed[a] && topology.jointed[b])
                    || (parts[a].fixed && topology.jointed[b])
                    || (parts[b].fixed && topology.jointed[a]);
                if mech_pair {
                    ignored.insert((a, b));
                }
            }
        }
    }
    ignored
}

fn joint_has_passive(def: &JointDef) -> bool {
    def.stiffness.is_some()
        || def.damping.is_some()
        || def.rest_pos.is_some()
        || def.friction.is_some()
}

fn validate_joint_passive(joint: &JointDef) -> Result<()> {
    let has_passive = joint_has_passive(joint);
    if has_passive && !matches!(joint.kind, JointKind::Revolute | JointKind::Prismatic) {
        bail!(
            "joint '{}': stiffness, damping, rest_pos, and friction are only supported on revolute and prismatic joints",
            joint.name
        );
    }
    for (field, value) in [
        ("stiffness", joint.stiffness),
        ("damping", joint.damping),
        ("friction", joint.friction),
    ] {
        if let Some(v) = value
            && !(v.is_finite() && v >= 0.0)
        {
            bail!(
                "joint '{}': {field} must be finite and >= 0, got {v}",
                joint.name
            );
        }
    }
    if let Some(rest) = joint.rest_pos {
        if !rest.is_finite() {
            bail!("joint '{}': rest_pos must be finite, got {rest}", joint.name);
        }
        if !joint.stiffness.is_some_and(|k| k > 0.0) {
            bail!("joint '{}': rest_pos requires stiffness > 0", joint.name);
        }
    }
    if joint.motor_velocity.is_some() && has_passive {
        bail!(
            "joint '{}': motor_velocity cannot be combined with stiffness, damping, rest_pos, or friction",
            joint.name
        );
    }
    Ok(())
}

/// Static joint-configuration warnings collected once per test plan.
fn joint_setup_warnings(
    joints: &[JointDef],
    topology: &Topology,
    train: Option<&Drivetrain>,
) -> Vec<String> {
    let mut warnings = Vec::new();
    for (link_idx, link) in topology.links.iter().enumerate() {
        let def = &joints[link.joint];
        let driven_by_train = train.is_some_and(|t| t.drives(link_idx));
        match link.kind {
            JointKind::Revolute => {
                if !driven_by_train
                    && let Some([low, high]) = limits_si(def)
                    && high.max(-low) >= std::f64::consts::PI
                {
                    warnings.push(format!(
                        "joint '{}': revolute limits [{:.2}, {:.2}] rad reach or exceed ±π and are not enforced",
                        def.name, low, high
                    ));
                }
                if driven_by_train && joint_has_passive(def) {
                    warnings.push(format!(
                        "joint '{}': passive spring/damping/friction is overridden because this joint is driven by a coupled or motorized drivetrain chain",
                        def.name
                    ));
                }
            }
            JointKind::Prismatic => {
                if driven_by_train && joint_has_passive(def) {
                    warnings.push(format!(
                        "joint '{}': passive spring/damping/friction is overridden because this joint is driven by a coupled or motorized drivetrain chain",
                        def.name
                    ));
                }
            }
            JointKind::Spherical => {
                if def.limits.is_some() {
                    warnings.push(format!(
                        "joint '{}': limits on spherical joints are ignored",
                        def.name
                    ));
                }
                if def.motor_velocity.is_some() {
                    warnings.push(format!(
                        "joint '{}': motor_velocity on spherical joints is ignored",
                        def.name
                    ));
                }
            }
            _ => {}
        }
    }
    warnings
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

/// A simulation that can be advanced frame by frame, and whose parts can be poked and dragged.
pub struct LiveSim {
    plan: Arc<Plan>,
    pushes: Vec<ActivePush>,
    pokes: Vec<ActivePush>,
    drags: Vec<SpringDrag>,
    filter: ContactFilter,
    world: PhysicsWorld,
    bodies: Vec<RigidBodyHandle>,
    reach: BodyReach,
    /// Joint of every link of the topology; `None` for couplings.
    links: Vec<Option<ImpulseJointHandle>>,
    train: Option<Drivetrain>,
    /// Contact load on every part during the last step. Not kept up with stiff contacts, which the
    /// train leaves to Rapier.
    loads: Vec<Load>,
    /// Contact load expected to persist into the next step.
    lasting_loads: Vec<Load>,
    trackers: Vec<MotionTracker>,
    motors: Vec<MotorTracker>,
    /// Pose of every part in meters after the last step that kept all of them finite.
    poses: Vec<RPose>,
    /// World-space velocities (m/s of the center of mass, and rad/s) that belong to `poses`.
    linvels: Vec<Vector>,
    angvels: Vec<Vector>,
    /// Parts temporarily pinned in place by the user during live interaction (cleared on reset).
    pinned_bodies: BTreeSet<usize>,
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
        let (world, bodies, links, reach) = build_world(&plan);
        let mut sim = Self {
            filter: ContactFilter(plan.clone()),
            train: plan.train.clone(),
            loads: vec![Load::default(); plan.parts.len()],
            lasting_loads: vec![Load::default(); plan.parts.len()],
            trackers: Vec::new(),
            motors: Vec::new(),
            poses: Vec::new(),
            linvels: Vec::new(),
            angvels: Vec::new(),
            diverged: false,
            pokes: Vec::new(),
            drags: Vec::new(),
            pinned_bodies: BTreeSet::new(),
            time_s: 0.0,
            plan,
            pushes,
            world,
            bodies,
            reach,
            links,
        };
        sim.start_tracking();
        Ok(sim)
    }

    /// Returns every part to its initial pose at rest and restarts the clock.
    pub fn reset(&mut self) {
        (self.world, self.bodies, self.links, self.reach) = build_world(&self.plan);
        self.train = self.plan.train.clone();
        self.loads.fill(Load::default());
        self.lasting_loads.fill(Load::default());
        self.pokes.clear();
        self.drags.clear();
        self.pinned_bodies.clear();
        self.diverged = false;
        self.time_s = 0.0;
        self.start_tracking();
    }

    /// Advances the simulation by `dt_s` seconds (at most 0.25 s per call). Pokes and drags applied
    /// since the previous call act during this one. A simulation that
    /// [has diverged](Self::has_diverged) stands still.
    pub fn step(&mut self, dt_s: f32) {
        if dt_s.is_finite() && dt_s > 0.0 {
            self.advance(f64::from(dt_s.min(MAX_LIVE_STEP_S)));
            self.pokes.clear();
            self.drags.clear();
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
        let Some(body) = self.movable(part_name) else {
            return false;
        };
        if !point.is_finite() || !force.is_finite() {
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
        true
    }

    /// Pulls a point of a part (mm, in the part's frame) towards a world-space target (mm) with a
    /// damped spring for the duration of the next [`LiveSim::step`]. Call it before every step for
    /// as long as the part is held; a repeated call for the same point replaces the previous one.
    ///
    /// A damping ratio of 1 suits the mass of the part: moving freely, it stops at the target
    /// without overshoot. The force is limited to 25 N, or three times the weight of a heavier
    /// part, and to an acceleration that light parts can take. Returns `false` when the part is
    /// unknown or cannot move, when a point is not finite, or when the stiffness or the damping
    /// ratio is negative or not finite.
    pub fn apply_spring_drag(
        &mut self,
        part_name: &str,
        local_anchor_mm: [f32; 3],
        target_world_mm: [f32; 3],
        stiffness_n_per_m: f32,
        damping_ratio: f32,
    ) -> bool {
        let Some(body) = self.movable(part_name) else {
            return false;
        };
        let usable = |v: f32| v.is_finite() && v >= 0.0;
        let points = [local_anchor_mm, target_world_mm].map(vector);
        if !points.iter().all(|p| p.is_finite())
            || !usable(stiffness_n_per_m)
            || !usable(damping_ratio)
        {
            return false;
        }
        let [anchor, target] = points.map(|p| dvec(p) * f64::from(SCALE));
        self.drags
            .retain(|drag| drag.body != body || drag.anchor != anchor);
        self.drags.push(SpringDrag {
            body,
            anchor,
            target,
            stiffness: f64::from(stiffness_n_per_m),
            damping_ratio: f64::from(damping_ratio),
        });
        true
    }

    /// The point in a part's frame (mm) that is now at a world-space point (mm), such as the one to
    /// hold on to for [`LiveSim::apply_spring_drag`]. `None` when the part is unknown or the point
    /// is not finite.
    pub fn world_to_local(&self, part_name: &str, world_point_mm: [f32; 3]) -> Option<[f32; 3]> {
        let pose = self.world_pose_mm(part_name)?;
        let local = pose.inverse_transform_point(vector(world_point_mm));
        local.is_finite().then(|| local.to_array())
    }

    /// Where a point in a part's frame (mm) is now in world space (mm). `None` when the part is
    /// unknown or the point is not finite.
    pub fn local_to_world(&self, part_name: &str, local_point_mm: [f32; 3]) -> Option<[f32; 3]> {
        let pose = self.world_pose_mm(part_name)?;
        let world = pose.transform_point(vector(local_point_mm));
        world.is_finite().then(|| world.to_array())
    }

    fn world_pose_mm(&self, part_name: &str) -> Option<RPose> {
        let pose = self.poses[self.plan.part_index(part_name)?];
        Some(RPose::from_parts(pose.translation / SCALE, pose.rotation))
    }

    /// Temporarily pins or unpins a movable part in place during interactive stepping, like
    /// holding a housing steady with one hand while manipulating a hinged part with the other.
    ///
    /// Returns `false` if the part is unknown or permanently fixed by the script/test.
    pub fn set_pinned(&mut self, part_name: &str, pinned: bool) -> bool {
        let Some(idx) = self.plan.part_index(part_name) else {
            return false;
        };
        if self.plan.parts[idx].fixed || self.diverged {
            return false;
        }
        let body = &mut self.world.bodies[self.bodies[idx]];
        if pinned {
            body.set_body_type(RigidBodyType::Fixed, true);
            body.set_linvel(Vector::ZERO, true);
            body.set_angvel(Vector::ZERO, true);
            self.pinned_bodies.insert(idx);
        } else {
            body.set_body_type(RigidBodyType::Dynamic, true);
            body.wake_up(true);
            self.pinned_bodies.remove(&idx);
        }
        true
    }

    /// Whether `part_name` is currently temporarily pinned by the user in this live session.
    pub fn is_user_pinned(&self, part_name: &str) -> bool {
        self.plan
            .part_index(part_name)
            .is_some_and(|idx| self.pinned_bodies.contains(&idx))
    }

    /// Names of all parts currently temporarily pinned by the user.
    pub fn user_pinned_parts(&self) -> Vec<&str> {
        self.pinned_bodies
            .iter()
            .map(|&idx| self.plan.parts[idx].name.as_str())
            .collect()
    }

    /// Releases every temporary user pin, making those parts dynamic again.
    pub fn unpin_all(&mut self) {
        let pinned: Vec<usize> = std::mem::take(&mut self.pinned_bodies).into_iter().collect();
        for idx in pinned {
            let body = &mut self.world.bodies[self.bodies[idx]];
            body.set_body_type(RigidBodyType::Dynamic, true);
            body.wake_up(true);
        }
    }

    /// Index of a part that forces can move.
    fn movable(&self, part_name: &str) -> Option<usize> {
        self.plan.part_index(part_name).filter(|&body| {
            !self.plan.parts[body].fixed && !self.pinned_bodies.contains(&body) && !self.diverged
        })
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
        let parts = self.plan.parts.iter().zip(&self.trackers).enumerate();
        parts
            .map(|(i, (part, tracker))| {
                let (linvel, angvel) = (self.linvels[i], self.angvels[i]);
                tracker.summarize(&part.name, &self.poses[i], linvel, angvel)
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

    fn advance_with_deadline(
        &mut self,
        dt: f64,
        deadline: Deadline,
        step: usize,
        total_steps: usize,
    ) -> Result<()> {
        let substeps = (dt / MAX_SUBSTEP_S - 1e-3).ceil().max(1.0);
        for _ in 0..substeps as usize {
            if let Some((limit, end)) = deadline
                && Instant::now() >= end
            {
                bail!(
                    "simulation '{}' timed out after {:.1} s ({:.2}/{:.2} s simulated, step {}/{}); \
                     raise timeout_s, shorten duration_s, or simplify dense colliders",
                    self.plan.test.name,
                    limit.as_secs_f32(),
                    self.time_s(),
                    self.plan.test.duration_s,
                    step,
                    total_steps
                );
            }
            if self.diverged {
                break;
            }
            self.substep(dt / substeps);
        }
        Ok(())
    }

    /// Updates each body's per-step speculative contact reach (mm) from its linear + angular
    /// velocity and active drives, so stationary bodies keep a tight contact margin while moving
    /// or driven bodies receive Rapier's full prediction distance.
    fn update_body_reach(&self, dt: f64) {
        let dt_f = dt as f32;
        let full_all = self.plan.stiff_contacts;
        let mid = self.time_s + 0.5 * dt;
        for (i, part) in self.plan.parts.iter().enumerate() {
            if part.fixed || self.pinned_bodies.contains(&i) {
                self.reach.set(i, 0.0);
                continue;
            }
            let driven = full_all
                || self.drags.iter().any(|d| d.body == i)
                || self
                    .pushes
                    .iter()
                    .chain(&self.pokes)
                    .any(|p| p.body == i && (p.start_s..p.end_s).contains(&mid))
                || self.plan.topology.links.iter().any(|l| {
                    let j = &self.plan.joints[l.joint];
                    (l.child == i || l.parent == Some(i))
                        && (Motor::of(j).is_some() || j.stiffness.is_some_and(|k| k > 0.0))
                });
            if driven {
                self.reach.set(i, f32::INFINITY);
                continue;
            }
            let body = &self.world.bodies[self.bodies[i]];
            let radius_mm = part.shape.as_ref().map_or(0.0, |s| s.bounding_radius_mm);
            let lin_mm_s = body.linvel().length() / SCALE;
            let ang_mm_s = body.angvel().length() * radius_mm;
            let reach_mm = 2.5 * (lin_mm_s + ang_mm_s) * dt_f;
            self.reach.set(i, reach_mm);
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
        let mut temp_drag_anchors: Vec<(RigidBodyHandle, ImpulseJointHandle)> =
            Vec::with_capacity(self.drags.len());
        for drag in &self.drags {
            let handle = self.bodies[drag.body];
            let mass = &self.plan.parts[drag.body].mass;
            let jointed = self
                .plan
                .topology
                .links
                .iter()
                .any(|link| link.child == drag.body || link.parent == Some(drag.body));
            let (anchor_body, joint, ang_damp) = {
                let body = &mut self.world.bodies[handle];
                body.wake_up(true);
                let (anchor_body, joint) = drag.build_constraint(body, mass, jointed);
                let ang_damp = drag.angular_damping(body, mass, dt);
                (anchor_body, joint, ang_damp)
            };
            self.world.bodies[handle].add_torque(ang_damp, true);
            let anchor_handle = self.world.bodies.insert(anchor_body);
            let joint_handle = self
                .world
                .impulse_joints
                .insert(anchor_handle, handle, joint, true);
            temp_drag_anchors.push((anchor_handle, joint_handle));
        }
        let stiff = self.plan.stiff_contacts;
        if let Some(train) = &mut self.train {
            let loads = (!stiff).then_some(&self.lasting_loads[..]);
            train.drive(&mut self.world, &self.bodies, &self.links, loads, dt);
        }
        let parameters = &mut self.world.integration_parameters;
        parameters.dt = dt as f32;
        if stiff {
            parameters.contact_softness = stiffest_contact(parameters);
        }
        self.update_body_reach(dt);
        self.world.step_with_events(&self.filter, &());
        for (anchor_handle, joint_handle) in temp_drag_anchors {
            self.world.impulse_joints.remove(joint_handle, false);
            self.world.remove_body(anchor_handle);
        }
        if let Some(train) = &mut self.train {
            if !stiff {
                let colliders = &self.world.colliders;
                let part_of = |collider| part_of_collider(colliders, collider);
                let loads = contact_loads(&self.world, self.bodies.len(), part_of, dt);
                self.lasting_loads = std::iter::zip(&self.loads, &loads)
                    .map(|(previous, current)| Load::lasting(previous, current))
                    .collect();
                self.loads = loads;
            }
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
        let links = self.plan.topology.links.iter();
        self.motors = links
            .filter(|link| Motor::of(&self.plan.joints[link.joint]).is_some())
            .map(|link| MotorTracker::new(link, |part| self.plan.parts[part].start))
            .collect();
        self.linvels = vec![Vector::ZERO; self.bodies.len()];
        self.angvels = vec![Vector::ZERO; self.bodies.len()];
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

    /// Records the state of a sound simulation.
    fn track(&mut self) {
        let bodies = self.bodies.iter().map(|&b| &self.world.bodies[b]);
        self.poses = bodies.map(|body| *body.position()).collect();
        for (i, &handle) in self.bodies.iter().enumerate() {
            let body = &self.world.bodies[handle];
            self.linvels[i] = body.linvel();
            self.angvels[i] = body.angvel();
        }
        for (tracker, pose) in self.trackers.iter_mut().zip(&self.poses) {
            tracker.update(pose);
        }
        for motor in &mut self.motors {
            motor.update(&self.poses);
        }
    }
}

type World = (
    PhysicsWorld,
    Vec<RigidBodyHandle>,
    Vec<Option<ImpulseJointHandle>>,
    BodyReach,
);

/// Creates the bodies in part order and the joints in link order.
fn build_world(plan: &Plan) -> World {
    let reach = BodyReach::new(plan.parts.len());
    let mut world = PhysicsWorld {
        gravity: plan.gravity,
        integration_parameters: integration_parameters(plan.stiff_contacts, plan.articulated),
        narrow_phase: NarrowPhase::with_query_dispatcher(MillimeterContacts::new(
            plan.parts
                .iter()
                .enumerate()
                .filter_map(|(i, part)| part.shape.as_ref().map(|shape| (i, shape))),
            reach.clone(),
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
            let body = if part.fixed && plan.stiff_contacts {
                // Rapier has one contact softness for fixed bodies and another for all others. A
                // kinematic body at rest is as immovable as a fixed one but gets the stiff one.
                RigidBodyBuilder::kinematic_velocity_based().can_sleep(false)
            } else if part.fixed {
                RigidBodyBuilder::fixed()
            } else {
                // Sleeping would freeze slow creep and the onset of tipping.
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
            let (joint, aux_friction) = rapier_joint(plan, link, driven_by_train)?;
            let parent = link.parent.map_or(ground, |p| bodies[p]);
            let handle = world.insert_impulse_joint(parent, bodies[link.child], joint);
            if let Some(aux) = aux_friction {
                world.insert_impulse_joint(parent, bodies[link.child], aux);
            }
            Some(handle)
        })
        .collect();
    (world, bodies, links, reach)
}

/// Damping ratio of contacts. Far above critical, so that overlap is pushed out without a bounce.
const CONTACT_DAMPING_RATIO: f32 = 10.0;

/// Solver settings for objects a few centimeters in size. The ground is always somewhat compliant:
/// Rapier solves few points of a round foot at a time, and on a stiff ground the foot would wobble
/// from one to the next and tip too early.
fn integration_parameters(stiff_contacts: bool, articulated: bool) -> IntegrationParameters {
    /// Typical feature size in meters; scales the solver's distance tolerances.
    const LENGTH_UNIT: f32 = 0.05;
    let compliant = SpringCoefficients::new(120.0, CONTACT_DAMPING_RATIO);
    IntegrationParameters {
        length_unit: LENGTH_UNIT,
        normalized_max_linear_velocity: 400.0 / LENGTH_UNIT,
        // Friction under a sliding part needs these to stay balanced: with fewer, small errors turn
        // the part sideways until it trips over its own edge. More of them can make a motor or a
        // stop on the joint of a small part unstable, so that a mechanism only gets more when it
        // works through contact alone.
        num_solver_iterations: match (stiff_contacts, articulated) {
            (true, _) => 32,
            (false, true) => 16,
            (false, false) => 24,
        },
        num_internal_pgs_iterations: 2,
        contact_softness: compliant,
        static_contact_softness: compliant,
        // Reused contacts would hide the small drifts that decide whether a stand tips.
        contact_recycling: false,
        warmstart_joints: true,
        friction_model: FrictionModel::Coulomb,
        ..IntegrationParameters::default()
    }
}

/// The stiffest contact that the solver keeps stable. A contact acts like a spring that gives way
/// under a static load by an amount that depends on its frequency and on the mass of the parts, and
/// that is large for parts of a few grams. The frequency can go up to a quarter of the rate at which
/// the solver iterates.
fn stiffest_contact(parameters: &IntegrationParameters) -> SpringCoefficients<f32> {
    let rate = parameters.num_solver_iterations as f32 / parameters.dt;
    SpringCoefficients::new(0.25 * rate, CONTACT_DAMPING_RATIO)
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

/// Builds the Rapier joint for a mechanical link (plus an optional auxiliary zero-locked-axes
/// joint enforcing passive Coulomb friction alongside a spring/damper); couplings have none.
fn rapier_joint(
    plan: &Plan,
    link: &Link,
    driven_by_train: bool,
) -> Option<(GenericJoint, Option<GenericJoint>)> {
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
    let frame1 = local(link.parent);
    let frame2 = local(Some(link.child));
    let mut joint = GenericJointBuilder::new(locked)
        .local_frame1(frame1)
        .local_frame2(frame2)
        .contacts_enabled(def.contacts);
    let mut aux_friction = None;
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
        } else if !driven_by_train {
            let (k_si, c_si, rest_si, f_si) = match link.kind {
                JointKind::Revolute => (
                    def.stiffness.unwrap_or(0.0),
                    def.damping.unwrap_or(0.0),
                    def.rest_pos.unwrap_or(0.0),
                    def.friction.unwrap_or(0.0),
                ),
                JointKind::Prismatic => (
                    def.stiffness.unwrap_or(0.0) * 1000.0,
                    def.damping.unwrap_or(0.0) * 1000.0,
                    def.rest_pos.unwrap_or(0.0) * SCALE,
                    def.friction.unwrap_or(0.0),
                ),
                _ => (0.0, 0.0, 0.0, 0.0),
            };
            let has_spring_damper = k_si > 0.0 || c_si > 0.0;
            if has_spring_damper {
                joint = joint
                    .motor_model(axis, MotorModel::ForceBased)
                    .set_motor(axis, rest_si, 0.0, k_si, c_si);
            }
            if f_si > 0.0 {
                if has_spring_damper {
                    // Attach a zero-locked-axes companion joint so Rapier's implicit PGS solver
                    // enforces spring + damping + static/kinetic Coulomb friction simultaneously.
                    aux_friction = Some(
                        GenericJointBuilder::new(JointAxesMask::empty())
                            .local_frame1(frame1)
                            .local_frame2(frame2)
                            .contacts_enabled(def.contacts)
                            .motor_model(axis, MotorModel::ForceBased)
                            .motor_velocity(axis, 0.0, MOTOR_DAMPING)
                            .motor_max_force(axis, f_si)
                            .build(),
                    );
                } else {
                    joint = joint
                        .motor_model(axis, MotorModel::ForceBased)
                        .motor_velocity(axis, 0.0, MOTOR_DAMPING)
                        .motor_max_force(axis, f_si);
                }
            }
        }
    }
    Some((joint.build(), aux_friction))
}

// ---------------------------------------------------------------------------------------------
// Force sweep
// ---------------------------------------------------------------------------------------------

/// Repeats the test with the push of the sweep at every one of its forces and judges each run on its
/// own. Adds to `warnings` when there is nothing to push.
fn run_force_sweep(
    plan: &Arc<Plan>,
    watch: &ClearanceMonitor,
    judge: &Judge<'_>,
    warnings: &mut Vec<String>,
) -> Result<Vec<ForceSweepEntry>> {
    let forces = plan.test.sweep_forces_n.as_deref().unwrap_or_default();
    if forces.is_empty() {
        return Ok(Vec::new());
    }
    let Some(push) = plan.sweep_push() else {
        warnings.push(
            "force sweep skipped: the test has no pushes and no free-standing part to push".into(),
        );
        return Ok(Vec::new());
    };
    let sweep = forces.iter().map(|&force_n| {
        let mut pushes = plan.test.pushes.clone();
        let scaled = PushDef {
            force_n,
            ..push.clone()
        };
        match pushes.first_mut() {
            Some(first) => *first = scaled,
            None => pushes.push(scaled),
        }
        run_sweep_force(plan, watch.clone(), judge, &pushes, force_n)
            .map_err(|error| anyhow!("force sweep at {force_n} N: {error:#}"))
    });
    sweep.collect()
}

fn run_sweep_force(
    plan: &Arc<Plan>,
    mut monitor: ClearanceMonitor,
    judge: &Judge<'_>,
    pushes: &[PushDef],
    force_n: f32,
) -> Result<ForceSweepEntry> {
    let mut sim = LiveSim::with_pushes(plan.clone(), pushes)?;
    run_schedule(&mut sim, &mut monitor, judge.deadline, |_, _| {})?;
    let run = Run::finished(&sim, &monitor, Some(force_n));
    let (status, failures) = judge.evaluate_run_status(&run)?;
    let largest = |value: fn(&PartMotionSummary) -> f32| {
        movable(plan, &run.parts).map(value).fold(0.0, f32::max)
    };
    Ok(ForceSweepEntry {
        force_n,
        status,
        diverged: sim.has_diverged(),
        max_tilt_deg: largest(|p| p.max_tilt_deg),
        max_displacement_mm: largest(|p| p.max_displacement_mm),
        failures,
    })
}
