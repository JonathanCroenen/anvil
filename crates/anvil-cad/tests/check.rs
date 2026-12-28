//! Tests of the `check(res, params)` predicate of simulation tests, through the public API.

use anvil_cad::{evaluate_script, evaluate_sim_check, scripting_api_reference, validate_sim_check};
use anvil_core::{
    ContactMode, InterferenceEvent, PairClearanceSummary, ParamOverrides, PartMotionSummary, Pose,
    SimCheckInput, SimCheckOutcome, SimResolvedInfo,
};
use std::collections::BTreeMap;
use std::time::{Duration, Instant};

const TIMEOUT: Duration = Duration::from_secs(5);

fn motion(name: &str, max_tilt_deg: f32) -> PartMotionSummary {
    PartMotionSummary {
        name: name.into(),
        start_pose: Pose::default(),
        final_pose: Pose::default(),
        start_com_mm: [0.0, 0.0, 10.0],
        final_com_mm: [1.0, 0.0, 9.5],
        delta_position_world_mm: [1.0, 0.0, -0.5],
        delta_position_local_mm: [1.0, 0.0, -0.5],
        max_displacement_mm: 1.2,
        delta_rotation_world_deg: [0.0; 3],
        delta_rotation_local_deg: [0.0; 3],
        net_rotation_axis_world: [0.0; 3],
        net_rotation_axis_local: [0.0; 3],
        net_rotation_deg: 0.0,
        total_rotation_deg: 0.0,
        max_tilt_deg,
        min_com_z_mm: 9.0,
        max_com_z_mm: 10.0,
        final_linvel_mm_s: [0.0; 3],
        final_angvel_deg_s: [0.0; 3],
    }
}

fn input() -> SimCheckInput {
    SimCheckInput {
        test_name: "rolls".into(),
        duration_s: 2.0,
        contact_mode: ContactMode::Hybrid,
        sweep_force_n: None,
        parts: BTreeMap::from([
            ("brush".into(), motion("brush", 42.5)),
            ("stand".into(), motion("stand", 1.5)),
        ]),
        interference_events: vec![InterferenceEvent {
            time_s: 0.5,
            part_a: "brush".into(),
            part_b: "stand".into(),
            signed_distance_mm: 0.1,
        }],
        min_observed_clearance_mm: None,
        pair_clearances: vec![PairClearanceSummary {
            part_a: "brush".into(),
            part_b: "stand".into(),
            start_distance_mm: 0.2,
            min_distance_mm: 0.1,
            max_overlap_growth_mm: 0.0,
            min_time_s: 0.5,
            contact_enabled: true,
        }],
        clearance_snapshots: 42,
        resolved: SimResolvedInfo {
            colliders: BTreeMap::from([
                ("brush".into(), "convex_hull".into()),
                ("stand".into(), "vhacd".into()),
            ]),
            ignored_contact_pairs: Vec::new(),
            default_motor_limits: Vec::new(),
            sweep_push: None,
            ground_z_mm: Some(0.0),
            gravity_mps2: [0.0, 0.0, -9.81],
        },
        warnings: vec!["careful".into()],
        params: ParamOverrides::from([("angle".into(), 65.0), ("width".into(), 40.0)]),
    }
}

fn run(check: &str) -> anyhow::Result<SimCheckOutcome> {
    evaluate_sim_check(check, &input(), TIMEOUT)
}

fn assert_passes(check: &str) {
    match run(check) {
        Ok(outcome) => assert_eq!(outcome, passed(), "{check}"),
        Err(e) => panic!("{check}\n{e:#}"),
    }
}

fn assert_fails(check: &str, messages: &[&str]) {
    let outcome = run(check).unwrap_or_else(|e| panic!("{check}\n{e:#}"));
    assert!(!outcome.passed, "{check}");
    assert_eq!(outcome.messages, messages, "{check}");
}

fn assert_error(check: &str, expected: &[&str]) {
    let message = match run(check) {
        Ok(outcome) => panic!("{check}\nexpected an error, got {outcome:?}"),
        Err(e) => format!("{e:#}"),
    };
    assert_contains(check, &message, expected);
}

fn assert_contains(context: &str, message: &str, expected: &[&str]) {
    for text in expected {
        assert!(
            message.contains(text),
            "{text:?} is missing for {context}:\n{message}"
        );
    }
}

fn passed() -> SimCheckOutcome {
    SimCheckOutcome {
        passed: true,
        messages: Vec::new(),
    }
}

// ── Parsing ─────────────────────────────────────────────────────────

const VALID_FORMS: &[&str] = &[
    "() => true",
    "res => true",
    "(res, params) => true",
    "(res) => { return true; }",
    "function (res) { return true; }",
    "function check(res, params) { return true; }",
    "(function (res) { return true; })",
    "check(res) { return true; }",
    "check(res, params) {\n  // comment\n  return true;\n}",
    "check(res, f = x => x) { return true; }",
    "'check'(res) { return true; }",
    "['check'](res) { return true; }",
    "default(res) { return true; }",
    "function(res) { return true; } // trailing comment",
    "res => true // trailing comment",
    "check(res) { return true; } // trailing comment",
    "/* leading */ (res) => true",
    "({ parts }, { angle }) => parts.stand.max_tilt_deg < angle",
];

#[test]
fn every_function_form_is_validated_trimmed_and_callable() {
    for form in VALID_FORMS {
        let padded = format!("\n  {form}\n\t");
        let source = validate_sim_check(&padded).unwrap_or_else(|e| panic!("{form}\n{e:#}"));
        assert_eq!(source, *form);
        assert_passes(&source);
        assert_passes(&padded);
    }
}

#[test]
fn anything_but_one_synchronous_function_is_rejected() {
    let cases: &[(&str, &[&str])] = &[
        ("", &["empty source"]),
        (" \n\t ", &["empty source"]),
        ("// nothing here", &["check must be a single function"]),
        ("1 + 1", &["must be a function", "got number"]),
        ("'res => true'", &["must be a function", "got string"]),
        ("({ check(res) { return true; } })", &["got object"]),
        ("async (res) => true", &["synchronous", "AsyncFunction"]),
        ("async function (res) {}", &["synchronous", "AsyncFunction"]),
        ("async check(res) {}", &["synchronous", "AsyncFunction"]),
        (
            "function* (res) { yield true; }",
            &["synchronous", "GeneratorFunction"],
        ),
        (
            "*check(res) { yield true; }",
            &["synchronous", "GeneratorFunction"],
        ),
        (
            "async function* (res) { yield true; }",
            &["synchronous", "AsyncGeneratorFunction"],
        ),
        ("Math.max", &["native or bound function"]),
        ("(res => true).bind(null)", &["native or bound function"]),
        (
            "function max() {\n    [native code]\n}",
            &["native or bound function"],
        ),
        (
            "a(res) { return true; }, b(res) { return true; }",
            &["check must be a single function"],
        ),
        ("(res) => { return true", &["SyntaxError"]),
        (
            "(res) => {\n  return 1 +;\n}",
            &["SyntaxError", "at line 2"],
        ),
        // The method form parses up to line 3, the expression form only up to line 1.
        (
            "check(res) {\n  const a = 1;\n  return 1 +;\n}",
            &["SyntaxError", "at line 3"],
        ),
        ("while (true) {}", &["SyntaxError"]),
        ("someFunction", &["ReferenceError", "isolated sandbox"]),
    ];
    for (source, expected) in cases {
        let message = match validate_sim_check(source) {
            Ok(_) => panic!("{source:?} was accepted"),
            Err(e) => format!("{e:#}"),
        };
        assert_contains(source, &message, expected);
        assert_error(source, expected);
    }
}

#[test]
fn validation_does_not_call_the_function_and_is_time_limited() {
    validate_sim_check("(res) => { while (true) {} }").unwrap();
    validate_sim_check("(res) => missing.value").unwrap();

    let start = Instant::now();
    let error = validate_sim_check("(() => { while (true) {} })()").unwrap_err();
    assert_eq!(error.to_string(), "timed out after 1.00 s");
    assert!(start.elapsed() < Duration::from_secs(5));
}

// ── Return values ───────────────────────────────────────────────────

#[test]
fn passing_and_failing_return_values() {
    assert_passes("() => true");
    assert_passes("() => []");
    assert_passes("() => ({ passed: true })");
    assert_passes("() => ({ passed: true, message: 'fine', messages: ['a'] })");
    assert_passes("() => ({ passed: true, message: undefined, messages: null })");

    assert_fails("() => false", &["check() returned false"]);
    assert_fails("() => 'too far'", &["too far"]);
    assert_fails("() => '  too far\\n'", &["too far"]);
    assert_fails("() => ['one', ' two ']", &["one", "two"]);
    let default = "check() returned { passed: false }";
    assert_fails("() => ({ passed: false })", &[default]);
    assert_fails("() => ({ passed: false, messages: [] })", &[default]);
    assert_fails("() => ({ passed: false, message: 'm' })", &["m"]);
    assert_fails(
        "() => ({ passed: false, messages: ['a', 'b'] })",
        &["a", "b"],
    );
    assert_fails(
        "() => ({ passed: false, message: 'm', messages: ['a', 'b'] })",
        &["m", "a", "b"],
    );
}

#[test]
fn unusable_return_values_are_errors() {
    let cases: &[(&str, &[&str])] = &[
        (
            "() => ''",
            &[
                "check() returned an empty string; return true to pass or a non-empty reason to fail",
            ],
        ),
        ("() => '  \\n'", &["returned an empty string"]),
        (
            "() => {}",
            &["check() returned undefined; return true to pass, false or a reason string to fail"],
        ),
        ("() => null", &["check() returned null;"]),
        ("() => 1", &["check() returned number;"]),
        ("() => 0.5", &["check() returned number;"]),
        ("() => 10n", &["check() returned"]),
        ("() => Symbol('x')", &["check() returned symbol;"]),
        ("() => () => true", &["check() returned function;"]),
        (
            "() => ['ok', 3]",
            &["non-empty strings", "number at index 1"],
        ),
        ("() => [null]", &["non-empty strings", "null at index 0"]),
        ("() => ['ok', ' ']", &["an empty string at index 1"]),
        ("() => [true]", &["bool at index 0"]),
        ("() => ({})", &["`passed` is undefined"]),
        ("() => ({ passed: 1 })", &["`passed` is number"]),
        ("() => ({ passed: 'yes' })", &["`passed` is string"]),
        ("() => Promise.resolve(true)", &["`passed` is undefined"]),
        ("() => ({ passed: false, message: '' })", &["`message`"]),
        ("() => ({ passed: false, message: 3 })", &["`message`"]),
        ("() => ({ passed: true, message: '' })", &["`message`"]),
        (
            "() => ({ passed: false, messages: 'a' })",
            &["`messages`", "array", "got string"],
        ),
        (
            "() => ({ passed: false, messages: ['a', ''] })",
            &["`messages`", "an empty string at index 1"],
        ),
        (
            "() => ({ get passed() { throw new Error('getter'); } })",
            &["getter"],
        ),
        ("(res) => res", &["res has no property \"passed\""]),
    ];
    for (check, expected) in cases {
        assert_error(check, expected);
    }
}

// ── Inputs ──────────────────────────────────────────────────────────

#[test]
fn check_reads_telemetry_and_params() {
    assert_passes(
        r#"(res, params) => {
          const { stand, brush } = res.parts;
          return stand.max_tilt_deg === 1.5 && brush.max_tilt_deg === 42.5
            && stand.name === "stand"
            && stand.start_com_mm[2] - stand.min_com_z_mm === 1
            && stand.start_pose.rotation[3] === 1
            && res.test_name === "rolls" && res.duration_s === 2
            && res.contact_mode === "hybrid"
            && res.sweep_force_n === null && res.min_observed_clearance_mm === null
            && res.interference_events[0].part_b === "stand"
            && res.warnings.length === 1
            && params.angle === 65 && params.width === 40;
        }"#,
    );

    let swept = SimCheckInput {
        sweep_force_n: Some(2.5),
        min_observed_clearance_mm: Some(0.1),
        ..input()
    };
    let check =
        "(res) => `${res.sweep_force_n} N, ${res.min_observed_clearance_mm} mm of clearance`";
    let outcome = evaluate_sim_check(check, &swept, TIMEOUT).unwrap();
    assert_eq!(outcome.messages, ["2.5 N, 0.1 mm of clearance"]);
}

#[test]
fn unknown_properties_throw_with_the_valid_names() {
    let cases: &[(&str, &[&str])] = &[
        (
            "(res) => res.parts.stand.max_tilt < 20",
            &[
                "TypeError: res.parts[\"stand\"] has no property \"max_tilt\"",
                "max_tilt_deg",
                "at line 1",
            ],
        ),
        (
            "(res) => !res.parts.stand.tipped",
            &["no property \"tipped\"", "net_rotation_deg"],
        ),
        (
            "(res) => res.part_summaries.length > 0",
            &["res has no property \"part_summaries\"", "parts, "],
        ),
        (
            "(res) => res.parts.stnad.max_tilt_deg < 20",
            &["res.parts has no property \"stnad\"", "brush, stand"],
        ),
        (
            "(res, params) => params.angel > 3",
            &["params has no property \"angel\"", "angle, width"],
        ),
        (
            "(res) => res.params.angle > 3",
            &["res has no property \"params\""],
        ),
        (
            "(res) => res.diverged === false",
            &["res has no property \"diverged\""],
        ),
        (
            "({ parts: { stand: { tilt } } }) => tilt < 3",
            &["no property \"tilt\""],
        ),
    ];
    for (check, expected) in cases {
        assert_error(check, expected);
    }

    let no_params = SimCheckInput {
        params: ParamOverrides::new(),
        ..input()
    };
    let error = evaluate_sim_check("(res, params) => params.angle > 3", &no_params, TIMEOUT);
    assert_contains(
        "no params",
        &error.unwrap_err().to_string(),
        &["valid properties: none"],
    );
}

#[test]
fn strict_inputs_support_reflection_and_serialization() {
    assert_passes(
        r#"(res, params) => {
          const names = [];
          for (const name in res.parts) names.push(name);
          const parsed = JSON.parse(JSON.stringify({ res, params }));
          const copy = { ...res.parts.stand };
          return names.join() === "brush,stand"
            && Object.keys(res.parts).join() === "brush,stand"
            && Object.values(res.parts).every((p) => p.max_displacement_mm < 2)
            && Object.entries(params).length === 2
            && "stand" in res.parts && !("ghost" in res.parts)
            && res.parts.hasOwnProperty("stand") && !Object.hasOwn(res, "params")
            && `${res}` === "[object Object]" && res.parts.toString() === "[object Object]"
            && res[Symbol.iterator] === undefined
            && parsed.res.parts.stand.max_tilt_deg === 1.5 && parsed.params.angle === 65
            && copy.max_tilt_deg === 1.5;
        }"#,
    );
}

#[test]
fn part_names_that_match_object_internals_stay_readable() {
    let names = ["__proto__", "constructor", "toString", "left arm", "1"];
    let parts = names.map(|name| (name.to_string(), motion(name, 3.0)));
    let input = SimCheckInput {
        parts: BTreeMap::from(parts),
        ..input()
    };
    let check = r#"(res) => ["__proto__", "constructor", "toString", "left arm", "1"]
        .every((n) => res.parts[n].name === n) && Object.keys(res.parts).length === 5"#;
    assert_eq!(
        evaluate_sim_check(check, &input, TIMEOUT).unwrap(),
        passed()
    );
}

// ── Sandbox ─────────────────────────────────────────────────────────

#[test]
fn console_is_silent_and_the_host_is_out_of_reach() {
    assert_passes(
        "(res) => { for (const f of ['log', 'warn', 'error', 'info', 'debug']) console[f]('x', res); return true; }",
    );
    assert_passes(
        "() => ['box', 'param', 'assembly', 'props', 'importStl', 'require', 'fetch', 'std', 'os']
          .every((name) => !(name in globalThis))",
    );
}

#[test]
fn reference_errors_point_at_the_params_argument() {
    assert_error(
        "(res) => {\n  const p = res.parts.stand;\n  return p.max_tilt_deg < angle;\n}",
        &[
            "ReferenceError: angle is not defined",
            "at line 3",
            "isolated sandbox",
            "second argument `check(res, params)`",
        ],
    );
    let other = run("() => { throw new Error('boom'); }").unwrap_err();
    assert_contains("Error", &other.to_string(), &["boom"]);
    assert!(!other.to_string().contains("sandbox"), "{other}");
    assert_error("() => { throw 'text'; }", &["uncaught text"]);
}

#[test]
fn endless_checks_time_out() {
    let timeout = Duration::from_millis(150);
    for check in [
        "() => { while (true) {} }",
        "() => { while (true) { try { while (true) {} } catch {} } }",
        "() => ({ get passed() { while (true) {} } })",
        "() => { throw { toJSON() { while (true) {} } }; }",
    ] {
        let start = Instant::now();
        let error = evaluate_sim_check(check, &input(), timeout).unwrap_err();
        assert_eq!(error.to_string(), "timed out after 0.15 s", "{check}");
        assert!(start.elapsed() < Duration::from_secs(5), "{check}");
    }
}

#[test]
fn memory_and_stack_are_limited() {
    assert_error(
        "() => { const a = []; while (true) a.push('x'.repeat(1000) + a.length); }",
        &["out of memory"],
    );
    assert_error("function f() { return f() + 1; }", &["stack"]);
}

#[test]
fn evaluations_do_not_share_state() {
    let check = "() => { globalThis.runs = (globalThis.runs ?? 0) + 1; return runs === 1; }";
    assert_passes(check);
    assert_passes(check);
}

// ── `.test()` option ────────────────────────────────────────────────

fn script_checks(script: &str) -> Vec<Option<String>> {
    let assembly = evaluate_script(script, &ParamOverrides::new());
    let assembly = assembly.unwrap_or_else(|e| panic!("{script}\n{e:#}"));
    assembly.tests.into_iter().map(|t| t.check).collect()
}

#[test]
fn test_option_accepts_functions_and_source_strings() {
    let checks = script_checks(
        r#"
        const shadowed = (res) => true;
        shadowed.toString = () => "nonsense";
        assembly()
          .part("a", cube(1))
          .test("arrow", { check: (res, params) => res.parts.a.max_tilt_deg < 5 })
          .test("function", { check: function (res) { return true; } })
          .test("named", { check: function named(res) { return true; } })
          .test("method", { check(res) { return true; } })
          .test("method_default", { check(res, f = x => x) { return f(true); } })
          .test("quoted", { 'check'(res) { return true; } })
          .test("computed", { ['check'](res) { return true; } })
          .test("shadowed", { check: shadowed })
          .test("string", { check: "  (res) => true // fine\n" })
          .test("method_string", { check: "check(res) { return true; }" })
          .test("undefined", { check: undefined })
          .test("null", { check: null })
          .test("absent");
        "#,
    );
    let expected = [
        Some("(res, params) => res.parts.a.max_tilt_deg < 5"),
        Some("function (res) { return true; }"),
        Some("function named(res) { return true; }"),
        Some("check(res) { return true; }"),
        Some("check(res, f = x => x) { return f(true); }"),
        Some("'check'(res) { return true; }"),
        Some("['check'](res) { return true; }"),
        Some("(res) => true"),
        Some("(res) => true // fine"),
        Some("check(res) { return true; }"),
        None,
        None,
        None,
    ];
    let checks: Vec<_> = checks.iter().map(Option::as_deref).collect();
    assert_eq!(checks, expected);
}

#[test]
fn test_option_rejects_everything_else() {
    let cases: &[(&str, &[&str])] = &[
        ("5", &["`check` must be a function or a string", "got 5"]),
        ("true", &["`check` must be a function or a string"]),
        ("{}", &["`check` must be a function or a string", "object"]),
        ("[() => true]", &["`check` must be a function", "array"]),
        ("''", &["empty source"]),
        ("'1 + 1'", &["must be a function", "got number"]),
        ("'(res) => {'", &["SyntaxError"]),
        ("async (res) => true", &["AsyncFunction"]),
        ("function* (res) {}", &["GeneratorFunction"]),
        ("Math.max", &["native or bound function"]),
        ("cube", &["native or bound function"]),
        ("((res) => true).bind(null)", &["native or bound function"]),
    ];
    for (check, expected) in cases {
        let script = format!("assembly().part('a', cube(1)).test('t', {{ check: {check} }});");
        let message = match evaluate_script(&script, &ParamOverrides::new()) {
            Ok(_) => panic!("{check} was accepted"),
            Err(e) => e.to_string(),
        };
        assert_contains(check, &message, &["test(\"t\")"]);
        assert_contains(check, &message, expected);
    }
}

#[test]
fn checks_from_a_script_run_on_telemetry() {
    let checks = script_checks(
        r#"
        const limit = param("angle", 65);
        assembly()
          .part("stand", cube(1))
          .test("params", { check: (res, params) => res.parts.stand.max_tilt_deg < params.angle })
          .test("closure", { check: (res) => res.parts.stand.max_tilt_deg < limit });
        "#,
    );
    assert_passes(checks[0].as_deref().unwrap());
    assert_error(
        checks[1].as_deref().unwrap(),
        &["ReferenceError", "limit", "second argument"],
    );
}

#[test]
fn reference_example_runs_and_every_input_field_is_documented() {
    let section = scripting_api_reference()
        .split("### Test results and `check`")
        .nth(1)
        .and_then(|rest| rest.split("\n`.scene(").next())
        .unwrap();
    let example = section.split("```text").nth(1).unwrap();
    let example = example.split("```").next().unwrap();
    let checks = script_checks(&format!(
        "assembly().part('stand', cube(1)).part('brush', cube(1)){example}"
    ));
    let check = checks[0].as_deref().unwrap();

    let mut input = input();
    input.params = ParamOverrides::from([("max_stand_tilt".into(), 2.0)]);
    let evaluate = |input: &SimCheckInput| evaluate_sim_check(check, input, TIMEOUT).unwrap();
    assert_eq!(evaluate(&input), passed());
    input.parts.get_mut("brush").unwrap().min_com_z_mm = 2.0;
    assert_eq!(evaluate(&input).messages, ["brush dropped 8.0 mm"]);
    input.parts.get_mut("stand").unwrap().max_tilt_deg = 9.0;
    assert_eq!(evaluate(&input).messages, ["stand tilted 9.0 deg"]);

    let json = serde_json::to_value(&input).unwrap();
    let fields = |value: &serde_json::Value| -> Vec<String> {
        value.as_object().unwrap().keys().cloned().collect()
    };
    let documented = [
        fields(&json),
        fields(&json["parts"]["stand"]),
        fields(&json["interference_events"][0]),
        fields(&json["pair_clearances"][0]),
        fields(&json["resolved"]),
    ];
    for field in documented.concat() {
        assert!(section.contains(&field), "`{field}` is not documented");
    }
}

#[test]
fn nested_telemetry_proxy_catches_typos_and_allows_proxied_arrays() {
    assert_error(
        "(res) => res.parts.stand.final_com_mm.z < 100 ? 'fell' : true",
        &["TypeError", "final_com_mm", "\"z\"", "indices 0..2"],
    );
    assert_error(
        "(res) => res.parts.stand.final_pose.position.z < 100 ? 'fell' : true",
        &["TypeError", "final_pose.position", "\"z\""],
    );
    assert_error(
        "(res) => res.parts.stand.final_com_mm[3] === 0",
        &["TypeError", "final_com_mm", "\"3\"", "indices 0..2"],
    );
    assert_error(
        "(res) => res.interference_events[0].part_c === 'x'",
        &["TypeError", "interference_events[0]", "\"part_c\""],
    );
    // Returning a proxied array directly from `res` still follows the array return contract.
    let mut no_warnings = input();
    no_warnings.warnings.clear();
    assert_eq!(
        evaluate_sim_check("(res) => res.warnings", &no_warnings, TIMEOUT).unwrap(),
        passed()
    );
    let mut with_warning = input();
    with_warning.warnings = vec!["motor stalled".into()];
    assert_eq!(
        evaluate_sim_check("(res) => res.warnings", &with_warning, TIMEOUT).unwrap(),
        SimCheckOutcome {
            passed: false,
            messages: vec!["motor stalled".into()],
        }
    );
    assert_eq!(
        evaluate_sim_check(
            "(res) => ({ passed: false, messages: res.warnings })",
            &with_warning,
            TIMEOUT
        )
        .unwrap(),
        SimCheckOutcome {
            passed: false,
            messages: vec!["motor stalled".into()],
        }
    );
    // Trailing semicolons are accepted on string check expressions.
    assert_passes("(res) => true;");
    assert_passes("function(res) { return res.parts.stand.final_com_mm[2] > 0; };");
}

#[test]
fn class_constructors_are_rejected_and_reference_hint_is_scoped() {
    let err = validate_sim_check("class A {}").unwrap_err().to_string();
    assert!(err.contains("class constructor"), "{err}");

    let err = evaluate_sim_check(
        "(res) => { const y = x; let x = 1; return y === 1; }",
        &input(),
        TIMEOUT,
    )
    .unwrap_err()
    .to_string();
    assert!(err.contains("ReferenceError"), "{err}");
    assert!(
        !err.contains("second argument"),
        "TDZ ReferenceError should not suggest reading params: {err}"
    );
}

#[test]
fn object_returns_reject_unknown_keys_after_checking_passed() {
    assert_error(
        "(res) => ({ passed: false, reason: 'tilted' })",
        &["unknown key", "\"reason\"", "passed, message, messages"],
    );
    assert_error(
        "(res) => ({ passed: true, extra: 1 })",
        &["unknown key", "\"extra\"", "passed, message, messages"],
    );
    // Strict proxy on `res` fires on `passed` before key inspection.
    assert_error("(res) => res", &["res has no property \"passed\""]);
}
