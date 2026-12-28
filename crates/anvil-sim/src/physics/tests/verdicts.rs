//! The status of a test: its assertions, jams and divergence, for the test and for its force sweep.

use super::*;
use anvil_core::{ParamDef, SimCheckInput, SimCheckOutcome};
use std::cell::RefCell;

const DIVERGED: &str = "simulation diverged (non-finite rigid-body state)";

fn outcome(passed: bool, messages: &[&str]) -> Result<SimCheckOutcome> {
    Ok(SimCheckOutcome {
        passed,
        messages: messages.iter().map(|m| m.to_string()).collect(),
    })
}

fn run_with(scene: &Assembly, test: SimTestDef, hook: SimCheckHook) -> Result<SimResult> {
    let options = SimRunOptions {
        check_hook: Some(hook),
        ..SimRunOptions::default()
    };
    run_simulation_with_options(scene, None, Some(test), options)
}

fn block_scene() -> Assembly {
    assembly(vec![tall_block()], vec![])
}

fn short_test() -> SimTestDef {
    SimTestDef {
        duration_s: 0.2,
        ..SimTestDef::default()
    }
}

fn checked(test: SimTestDef) -> SimTestDef {
    SimTestDef {
        check: Some("(res) => true".into()),
        ..test
    }
}

/// A test whose push spins the part beyond what a float can hold.
fn diverging_test() -> SimTestDef {
    let mut low = push("base", [1.0, 0.0, 0.0], f32::MAX);
    low.point = Some([0.0; 3]);
    SimTestDef {
        pushes: vec![low],
        duration_s: 1.0,
        ..SimTestDef::default()
    }
}

/// A slider on a rail that ends in a long post, which the rail lets it sink into, with a push that
/// takes the slider only a part of the way.
fn slider_before_a_post() -> (Assembly, SimTestDef) {
    let mut post = part("post", box_mesh([25.0, -10.0, -10.0], [500.0, 10.0, 10.0]));
    post.fixed = true;
    let mut slider = part("slider", box_mesh([-5.0; 3], [5.0; 3]));
    slider.stats.mass_g = 1.0;
    let mut rail = joint("rail", JointKind::Prismatic, "post", "slider");
    rail.axis = [1.0, 0.0, 0.0];
    let test = SimTestDef {
        pushes: vec![push("slider", [1.0, 0.0, 0.0], 1.0e-5)],
        ..mechanism_test()
    };
    (assembly(vec![post, slider], vec![rail]), test)
}

/// What every result has to satisfy, whatever its status.
fn assert_status_matches_failures(result: &SimResult) {
    assert_eq!(result.is_failed(), !result.failures.is_empty());
    for entry in &result.force_sweep {
        assert_eq!(entry.status.is_failed(), !entry.failures.is_empty());
    }
    assert!(
        result.summary.starts_with(result.status.label()),
        "{}",
        result.summary
    );
}

#[test]
fn run_without_assertions_completes_even_when_a_part_topples() {
    let test = SimTestDef {
        pushes: vec![push("block", [1.0, 0.0, 0.0], 2.0)],
        ..SimTestDef::default()
    };
    assert!(test.check_interference);
    let result = run_simulation(&block_scene(), None, Some(test)).unwrap();
    assert!(motion(&result, "block").max_tilt_deg > 80.0);
    assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);
    assert_status_matches_failures(&result);
}

#[test]
fn expectations_decide_between_passed_and_failed() {
    for (force_n, status) in [(0.02, SimStatus::Passed), (2.0, SimStatus::Failed)] {
        let test = SimTestDef {
            pushes: vec![push("block", [1.0, 0.0, 0.0], force_n)],
            expect: vec![upright("block")],
            ..SimTestDef::default()
        };
        let result = run_simulation(&block_scene(), None, Some(test)).unwrap();
        assert_eq!(result.status, status, "{}", result.summary);
        assert_status_matches_failures(&result);
    }
}

#[test]
fn check_hook_decides_the_status() {
    let run = |hook: SimCheckHook| {
        let result = run_with(&block_scene(), checked(short_test()), hook).unwrap();
        assert_status_matches_failures(&result);
        result
    };
    let passed = run(&|_, _, _| outcome(true, &[]));
    assert_eq!(passed.status, SimStatus::Passed, "{}", passed.summary);

    let explained = run(&|_, _, _| outcome(false, &["too slow", "too far"]));
    assert_eq!(explained.failures, ["too slow", "too far"]);
    assert!(
        explained.summary.contains("too slow; too far"),
        "{}",
        explained.summary
    );

    let bare = run(&|_, _, _| outcome(false, &[]));
    assert_eq!(bare.failures, ["check() returned false"]);

    let broken = run(&|_, _, _| Err(anyhow!("x is not defined").context("line 1")));
    assert_eq!(broken.failures, ["check() error: line 1: x is not defined"]);
}

#[test]
fn check_and_expectations_both_have_to_hold() {
    let test = SimTestDef {
        expect: vec![MotionExpectation {
            min_travel_mm: Some(50.0),
            ..expecting("block")
        }],
        ..checked(short_test())
    };
    let agreeing = run_with(&block_scene(), test.clone(), &|_, _, _| outcome(true, &[]));
    assert_eq!(agreeing.unwrap().failures.len(), 1);
    let refusing = run_with(&block_scene(), test, &|_, _, _| outcome(false, &["no"]));
    let failures = refusing.unwrap().failures;
    assert!(
        failures[0].starts_with("'block' moved") && failures[1] == "no",
        "{failures:?}"
    );
}

#[test]
fn check_receives_the_telemetry_the_parameters_and_the_warnings() {
    let mut scene = coupled_cylinders(-0.5, 3.0);
    scene.joints[0].motor_max_force = Some(0.0);
    scene.params = vec![ParamDef {
        name: "ratio".into(),
        default: 1.0,
        value: 0.5,
        min: None,
        max: None,
        step: None,
        unit: None,
        description: None,
    }];
    let calls = RefCell::new(Vec::new());
    let hook = |source: &str, input: &SimCheckInput, timeout: Duration| {
        calls
            .borrow_mut()
            .push((source.to_string(), input.clone(), timeout));
        outcome(true, &[])
    };
    let test = checked(SimTestDef {
        duration_s: 0.2,
        ..mechanism_test()
    });
    let result = run_with(&scene, test, &hook).unwrap();
    let calls = calls.into_inner();
    let [(source, input, timeout)] = &calls[..] else {
        panic!("{} calls", calls.len());
    };
    assert_eq!(source, "(res) => true");
    assert_eq!(*timeout, Duration::from_secs(1));
    assert_eq!(input.sweep_force_n, None);
    assert_eq!(input.params["ratio"], 0.5);
    assert_eq!(
        input.parts.keys().collect::<Vec<_>>(),
        ["drive", "driven"],
        "keyed by name"
    );
    assert_eq!(input.warnings.len(), 1);
    assert_eq!(input.warnings, result.warnings);
    assert_eq!(
        input.min_observed_clearance_mm,
        result.min_observed_clearance_mm
    );
}

#[test]
fn time_for_the_check_is_limited_by_the_deadline() {
    let limit = Duration::from_millis(900);
    let hook = |_: &str, _: &SimCheckInput, timeout: Duration| {
        assert!(!timeout.is_zero() && timeout < limit, "{timeout:?}");
        outcome(true, &[])
    };
    let test = checked(SimTestDef {
        duration_s: 0.01,
        ..SimTestDef::default()
    });
    let options = SimRunOptions {
        timeout: Some(limit),
        check_hook: Some(&hook),
    };
    let result = run_simulation_with_options(&block_scene(), None, Some(test.clone()), options);
    assert!(result.unwrap().is_passed());

    // A run that ends right at the deadline leaves no time for the check.
    let sim = LiveSim::new(&block_scene(), test).unwrap();
    let judge = Judge {
        params: &Default::default(),
        check_hook: Some(&|_, _, _| panic!("called after the deadline")),
        deadline: Some((limit, Instant::now())),
    };
    let monitor = ClearanceMonitor::default();
    let error = judge.evaluate_run_status(&Run::finished(&sim, &monitor, None));
    let message = error.unwrap_err().to_string();
    assert!(message.contains("timed out"), "{message}");
}

#[test]
fn diverged_run_fails_for_that_reason_alone_and_stays_finite() {
    let test = SimTestDef {
        expect: vec![MotionExpectation {
            min_travel_mm: Some(1.0e6),
            ..expecting("base")
        }],
        ..checked(diverging_test())
    };
    let scene = assembly(vec![wide_base()], vec![]);
    let hook: SimCheckHook = &|_, _, _| panic!("a diverged run has no telemetry to check");
    let result = run_with(&scene, test, hook).unwrap();
    assert!(result.diverged);
    assert_eq!(result.status, SimStatus::Failed);
    assert_eq!(result.failures, [DIVERGED]);
    assert_eq!(result.summary.matches("diverged").count(), 1);
    assert_status_matches_failures(&result);

    let base = motion(&result, "base");
    let velocities = [base.final_linvel_mm_s, base.final_angvel_deg_s];
    assert!(velocities.iter().flatten().all(|v| v.is_finite()));
    let json = serde_json::to_string(&result).unwrap();
    let read: SimResult = serde_json::from_str(&json).unwrap();
    assert_eq!(read.failures, result.failures);
    assert_eq!(
        read.part_summaries[0].final_linvel_mm_s,
        base.final_linvel_mm_s
    );
}

#[test]
fn diverged_live_sim_keeps_the_last_finite_velocities() {
    let scene = assembly(vec![wide_base()], vec![]);
    let test = SimTestDef {
        ground_plane: false,
        ..SimTestDef::default()
    };
    let mut sim = LiveSim::new(&scene, test).unwrap();
    assert_eq!(sim.motion_summaries()[0].final_linvel_mm_s, [0.0; 3]);
    for _ in 0..6 {
        sim.step(1.0 / 60.0);
    }
    let before = sim.motion_summaries()[0].final_linvel_mm_s;
    assert!((before[2] + 981.0).abs() < 5.0, "{before:?}");
    assert!(sim.apply_poke("base", [0.0; 3], [f32::MAX, 0.0, 0.0]));
    sim.step(1.0 / 240.0);
    assert!(sim.has_diverged());
    assert_eq!(sim.motion_summaries()[0].final_linvel_mm_s, before);
}

#[test]
fn jam_fails_the_test_whatever_its_check_says() {
    let mut scene = gear_pair(0.2);
    scene.joints[2].gear_ratio = Some(-0.5);
    let test = checked(mechanism_test());
    let result = run_with(&scene, test, &|_, input, _| {
        assert!(!input.interference_events.is_empty());
        outcome(true, &[])
    })
    .unwrap();
    let [jam] = &result.failures[..] else {
        panic!("{:?}", result.failures);
    };
    assert!(
        jam.starts_with("interference jam between 'drive' and 'driven' ("),
        "{jam}"
    );
    assert_eq!(result.summary.matches(jam.as_str()).count(), 1);
    assert_eq!(result.summary.matches("jam").count(), 1);
    assert_status_matches_failures(&result);

    // The reason names the deepest overlap and when it occurred.
    let deepest = result
        .interference_events
        .iter()
        .min_by(|a, b| a.signed_distance_mm.total_cmp(&b.signed_distance_mm))
        .unwrap();
    let expected = format!(
        "({:.2} mm overlap at {:.2} s)",
        -deepest.signed_distance_mm, deepest.time_s
    );
    assert!(jam.ends_with(&expected), "{jam} vs {expected}");
}

#[test]
fn check_without_a_hook_is_an_error_except_for_live_playback() {
    let scene = block_scene();
    // A second of stepping would take longer than the timeout, whose error is a different one.
    let test = checked(SimTestDef {
        duration_s: 1.0,
        ..SimTestDef::default()
    });
    for timeout in [None, Some(Duration::ZERO)] {
        let error = run_simulation_with_timeout(&scene, None, Some(test.clone()), timeout);
        let message = error.unwrap_err().to_string();
        assert!(message.contains("check hook"), "{message}");
    }
    let mut sim = LiveSim::new(&scene, test).unwrap();
    sim.step(1.0 / 60.0);
    assert!(sim.time_s() > 0.0);
}

#[test]
fn unusable_expectations_are_errors() {
    let bound = |set: fn(&mut MotionExpectation)| {
        let mut expected = expecting("block");
        set(&mut expected);
        expected
    };
    let cases = [
        (expecting("block"), "at least one limit"),
        (bound(|e| e.max_tilt_deg = Some(f32::NAN)), "max_tilt_deg"),
        (
            bound(|e| e.max_travel_mm = Some(f32::INFINITY)),
            "max_travel_mm",
        ),
        (
            bound(|e| e.min_rotation_deg = Some(-1.0)),
            "min_rotation_deg",
        ),
        (
            bound(|e| (e.min_travel_mm, e.max_travel_mm) = (Some(2.0), Some(1.0))),
            "min_travel_mm 2 above max_travel_mm 1",
        ),
        (
            bound(|e| (e.min_rotation_deg, e.max_rotation_deg) = (Some(2.0), Some(1.0))),
            "min_rotation_deg 2 above max_rotation_deg 1",
        ),
    ];
    for (expected, text) in cases {
        let test = SimTestDef {
            // An earlier usable expectation does not hide a later one.
            expect: vec![upright("block"), expected],
            ..short_test()
        };
        let error = run_simulation(&block_scene(), None, Some(test.clone())).unwrap_err();
        let message = error.to_string();
        assert!(
            message.contains(text) && message.contains("'block'"),
            "{message}"
        );
        assert!(LiveSim::new(&block_scene(), test).is_err());
    }
    let equal = bound(|e| (e.min_travel_mm, e.max_travel_mm) = (Some(0.0), Some(0.0)));
    let test = SimTestDef {
        expect: vec![equal],
        ..short_test()
    };
    assert!(LiveSim::new(&block_scene(), test).is_ok());
}

#[test]
fn sweep_judges_every_force_on_its_own() {
    let forces = RefCell::new(Vec::new());
    let hook = |_: &str, input: &SimCheckInput, _: Duration| {
        forces.borrow_mut().push(input.sweep_force_n);
        let tilt = input.parts["block"].max_tilt_deg;
        outcome(tilt < 20.0, &["it topples"])
    };
    let test = SimTestDef {
        pushes: vec![push("block", [1.0, 0.0, 0.0], 0.05)],
        // The order of the forces is up to the test.
        sweep_forces_n: Some(vec![2.0, 0.05]),
        ..checked(SimTestDef::default())
    };
    let result = run_with(&block_scene(), test, &hook).unwrap();
    assert_eq!(forces.into_inner(), [None, Some(2.0), Some(0.05)]);
    assert_eq!(result.status, SimStatus::Passed, "{}", result.summary);
    let expected = [SimStatus::Failed, SimStatus::Passed];
    assert_eq!(sweep_statuses(&result), expected);
    assert_eq!(result.force_sweep[0].failures, ["it topples"]);
    assert!(
        result
            .summary
            .contains("force sweep: passed at 0.05 N; failed at 2 N"),
        "{}",
        result.summary
    );
    assert_status_matches_failures(&result);
}

#[test]
fn passing_sweep_does_not_rescue_a_failed_test() {
    let test = SimTestDef {
        pushes: vec![push("block", [1.0, 0.0, 0.0], 2.0)],
        sweep_forces_n: Some(vec![0.05]),
        expect: vec![upright("block")],
        ..SimTestDef::default()
    };
    let result = run_simulation(&block_scene(), None, Some(test)).unwrap();
    assert_eq!(result.status, SimStatus::Failed, "{}", result.summary);
    assert_eq!(sweep_statuses(&result), [SimStatus::Passed]);
}

#[test]
fn jam_during_a_sweep_fails_only_that_force() {
    let (scene, test) = slider_before_a_post();
    let test = SimTestDef {
        sweep_forces_n: Some(vec![1.0e-5, 1.0e-3, 1.0e-5]),
        ..test
    };
    let result = run_simulation(&scene, None, Some(test.clone())).unwrap();
    assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);
    let (done, fail) = (SimStatus::Completed, SimStatus::Failed);
    // The last run does not inherit the jam of the one before.
    assert_eq!(
        sweep_statuses(&result),
        [done, fail, done],
        "{:?}",
        result.force_sweep
    );
    let jammed = &result.force_sweep[1];
    assert!(
        jammed.failures[0].contains("interference jam between 'post' and 'slider'"),
        "{jammed:?}"
    );
    assert!(!jammed.diverged);
    assert_status_matches_failures(&result);

    let unwatched = SimTestDef {
        check_interference: false,
        ..test
    };
    let result = run_simulation(&scene, None, Some(unwatched)).unwrap();
    assert_eq!(sweep_statuses(&result), [done; 3]);
    assert_eq!(result.min_observed_clearance_mm, None);
    assert!(
        result
            .summary
            .contains("force sweep: 0.00001 to 0.001 N gave tilts of 0.0 to 0.0°"),
        "{}",
        result.summary
    );
}

#[test]
fn sweep_with_nothing_to_push_is_called_out() {
    let mut fixed = tall_block();
    fixed.fixed = true;
    let hinged = coupled_cylinders(-0.5, 3.0);
    for scene in [assembly(vec![fixed], vec![]), hinged] {
        let test = SimTestDef {
            sweep_forces_n: Some(vec![1.0]),
            ..short_test()
        };
        let result = run_simulation(&scene, None, Some(test)).unwrap();
        assert!(result.force_sweep.is_empty());
        let [warning] = &result.warnings[..] else {
            panic!("{:?}", result.warnings);
        };
        assert!(warning.contains("force sweep skipped"), "{warning}");
        assert!(result.summary.contains(warning), "{}", result.summary);
        assert_eq!(result.status, SimStatus::Completed, "{}", result.summary);
    }
}

#[test]
fn sweep_stops_at_the_deadline() {
    let scene = block_scene();
    let test = SimTestDef {
        sweep_forces_n: Some(vec![0.05]),
        ..short_test()
    };
    let plan = Arc::new(Plan::new(&scene, test).unwrap());
    let judge = Judge {
        params: &Default::default(),
        check_hook: None,
        deadline: Some((Duration::from_secs(1), Instant::now())),
    };
    let watch = ClearanceMonitor::new(&scene, &plan);
    let error = run_force_sweep(&plan, &watch, &judge, &mut Vec::new()).unwrap_err();
    let message = error.to_string();
    assert!(
        message.contains("force sweep at 0.05 N") && message.contains("timed out"),
        "{message}"
    );
}

#[test]
fn sweep_reports_the_motion_of_guided_parts_too() {
    let mut hinge = joint("hinge", JointKind::Revolute, "ground", "lid");
    hinge.axis = [0.0, 1.0, 0.0];
    let scene = assembly(
        vec![part("lid", box_mesh([0.0, -5.0, 0.0], [40.0, 5.0, 4.0]))],
        vec![hinge],
    );
    let test = SimTestDef {
        pushes: vec![push("lid", [0.0, 0.0, 1.0], 0.0)],
        sweep_forces_n: Some(vec![0.0, 0.001]),
        ..mechanism_test()
    };
    let result = run_simulation(&scene, None, Some(test)).unwrap();
    let [still, lifted] = &result.force_sweep[..] else {
        panic!("{:?}", result.force_sweep);
    };
    assert_eq!((still.max_tilt_deg, still.max_displacement_mm), (0.0, 0.0));
    assert!(
        lifted.max_tilt_deg > 5.0 && lifted.max_displacement_mm > 1.0,
        "{lifted:?}"
    );
}

#[test]
fn kinematic_coupled_disables_mechanism_stop_contacts_unlike_hybrid() {
    let mut base = part("base", box_mesh([-20.0, -20.0, 0.0], [20.0, 20.0, 5.0]));
    base.fixed = true;
    let mut stop = part("stop", box_mesh([12.0, 4.0, 5.0], [22.0, 14.0, 20.0]));
    stop.fixed = true;
    let arm = part("arm", box_mesh([0.0, -4.0, 8.0], [20.0, 2.0, 14.0]));
    let mut hinge = joint("hinge", JointKind::Revolute, "base", "arm");
    hinge.anchor = [0.0, -1.0, 11.0];
    hinge.axis = [0.0, 0.0, 1.0];
    hinge.motor_velocity = Some(3.0);
    hinge.motor_max_force = Some(0.01);
    let scene = assembly(vec![base, stop, arm], vec![hinge]);

    let run = |mode: ContactMode| {
        let test = SimTestDef {
            duration_s: 0.6,
            contact_mode: mode,
            check_interference: false,
            ..mechanism_test()
        };
        let res = run_simulation(&scene, None, Some(test)).unwrap();
        res.part_summaries
            .into_iter()
            .find(|p| p.name == "arm")
            .unwrap()
            .total_rotation_deg
    };

    let hybrid_deg = run(ContactMode::Hybrid);
    let kinematic_deg = run(ContactMode::KinematicCoupled);
    assert!(
        hybrid_deg < 35.0,
        "Hybrid should block arm against fixed stop, turned {hybrid_deg:.1}°"
    );
    assert!(
        kinematic_deg > 70.0,
        "KinematicCoupled should pass through fixed stop, turned {kinematic_deg:.1}°"
    );
}

#[test]
fn unsupported_joint_limits_and_spherical_motors_emit_warnings_once() {
    let mut base = part("base", box_mesh([-20.0, -20.0, 0.0], [20.0, 20.0, 5.0]));
    base.fixed = true;
    let arm = part("arm", box_mesh([0.0, -3.0, 8.0], [20.0, 3.0, 14.0]));
    let ball = part("ball", box_mesh([-20.0, -3.0, 8.0], [-10.0, 3.0, 14.0]));
    let mut wide_hinge = joint("wide_hinge", JointKind::Revolute, "base", "arm");
    wide_hinge.anchor = [0.0, 0.0, 11.0];
    wide_hinge.axis = [0.0, 0.0, 1.0];
    wide_hinge.limits = Some([-3.5, 3.5]);
    let mut socket = joint("socket", JointKind::Spherical, "base", "ball");
    socket.anchor = [-10.0, 0.0, 11.0];
    socket.limits = Some([-0.5, 0.5]);
    socket.motor_velocity = Some(1.0);
    let scene = assembly(vec![base, arm, ball], vec![wide_hinge, socket]);

    let seen_in_check = std::cell::RefCell::new(Vec::<String>::new());
    let hook = |_src: &str, input: &SimCheckInput, _t: Duration| {
        *seen_in_check.borrow_mut() = input.warnings.clone();
        Ok(SimCheckOutcome {
            passed: true,
            messages: Vec::new(),
        })
    };
    let test = SimTestDef {
        duration_s: 0.2,
        check_interference: false,
        check: Some("(res) => true".into()),
        sweep_forces_n: Some(vec![0.1, 0.2]),
        pushes: vec![push("arm", [0.0, 1.0, 0.0], 0.1)],
        ..mechanism_test()
    };
    let result = run_simulation_with_options(
        &scene,
        None,
        Some(test),
        SimRunOptions {
            timeout: None,
            check_hook: Some(&hook),
        },
    )
    .unwrap();
    assert_eq!(result.warnings.len(), 3, "{:?}", result.warnings);
    assert!(result.warnings.iter().any(|w| w.contains("wide_hinge") && w.contains("±π")));
    assert!(result.warnings.iter().any(|w| w.contains("socket") && w.contains("limits")));
    assert!(result.warnings.iter().any(|w| w.contains("socket") && w.contains("motor_velocity")));
    assert_eq!(seen_in_check.borrow().len(), 3);

    // A train-driven revolute joint enforces wide limits via the drivetrain, so it emits no warning.
    let mut base2 = part("base", box_mesh([-30.0, -30.0, 0.0], [30.0, 30.0, 5.0]));
    base2.fixed = true;
    let g1 = part("g1", box_mesh([-5.0, -5.0, 8.0], [5.0, 5.0, 14.0]));
    let g2 = part("g2", box_mesh([15.0, -5.0, 8.0], [25.0, 5.0, 14.0]));
    let mut j1 = joint("shaft_a", JointKind::Revolute, "base", "g1");
    j1.anchor = [0.0, 0.0, 11.0];
    j1.axis = [0.0, 0.0, 1.0];
    j1.limits = Some([-4.0, 4.0]);
    j1.motor_velocity = Some(2.0);
    let mut j2 = joint("shaft_b", JointKind::Revolute, "base", "g2");
    j2.anchor = [20.0, 0.0, 11.0];
    j2.axis = [0.0, 0.0, 1.0];
    let mut gear = joint("mesh", JointKind::Gear, "g1", "g2");
    gear.anchor = [10.0, 0.0, 11.0];
    gear.axis = [0.0, 0.0, 1.0];
    gear.gear_ratio = Some(-1.0);
    let geared = assembly(vec![base2, g1, g2], vec![j1, j2, gear]);
    let geared_res = run_simulation(
        &geared,
        None,
        Some(SimTestDef {
            duration_s: 0.2,
            check_interference: false,
            ..mechanism_test()
        }),
    )
    .unwrap();
    assert!(
        !geared_res.warnings.iter().any(|w| w.contains("±π")),
        "train-driven joint enforces wide limits and should not warn: {:?}",
        geared_res.warnings
    );
}
