//! End-to-end tests invoking the compiled `anvil` CLI binary.

use std::path::PathBuf;
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

fn anvil_bin() -> &'static str {
    env!("CARGO_BIN_EXE_anvil")
}

fn example_path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(name)
}

fn temp_dir(label: &str) -> PathBuf {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let dir = std::env::temp_dir().join(format!(
        "anvil_bin_test_{label}_{}_{nanos}",
        std::process::id()
    ));
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

#[test]
fn binary_check_and_sim_emit_clean_json_stdout() {
    let stand = example_path("phone_stand.js");
    let check_out = Command::new(anvil_bin())
        .args(["check", stand.to_str().unwrap(), "--json"])
        .output()
        .expect("run anvil check");
    assert!(
        check_out.status.success(),
        "stderr: {}",
        String::from_utf8_lossy(&check_out.stderr)
    );
    let report: serde_json::Value =
        serde_json::from_slice(&check_out.stdout).expect("stdout must be pure valid JSON");
    assert_eq!(report["fits_bed"], true);

    let gears = example_path("meshing_gears.js");
    let sim_out = Command::new(anvil_bin())
        .args(["sim", gears.to_str().unwrap(), "--json"])
        .output()
        .expect("run anvil sim");
    assert!(
        sim_out.status.success(),
        "stderr: {}",
        String::from_utf8_lossy(&sim_out.stderr)
    );
    let sim: serde_json::Value =
        serde_json::from_slice(&sim_out.stdout).expect("stdout must be pure valid JSON");
    assert_eq!(sim["status"], "passed");
    assert_eq!(sim["diverged"], false);
}

#[test]
fn binary_render_and_export_write_valid_artifacts() {
    let dir = temp_dir("render_export");
    let stand = example_path("phone_stand.js");
    let png_path = dir.join("stand.png");
    let stl_path = dir.join("stand.stl");

    let render_out = Command::new(anvil_bin())
        .args([
            "render",
            stand.to_str().unwrap(),
            "--ortho",
            "--out",
            png_path.to_str().unwrap(),
            "--width",
            "200",
            "--height",
            "150",
        ])
        .output()
        .expect("run anvil render");
    assert!(
        render_out.status.success(),
        "stderr: {}",
        String::from_utf8_lossy(&render_out.stderr)
    );
    let png = std::fs::read(&png_path).unwrap();
    assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));

    let export_out = Command::new(anvil_bin())
        .args([
            "export",
            stand.to_str().unwrap(),
            "--layout",
            "print",
            "--spacing",
            "8",
            "--out",
            stl_path.to_str().unwrap(),
        ])
        .output()
        .expect("run anvil export");
    assert!(
        export_out.status.success(),
        "stderr: {}",
        String::from_utf8_lossy(&export_out.stderr)
    );
    assert!(String::from_utf8_lossy(&export_out.stdout).contains("Print layout"));
    let stl = std::fs::read(&stl_path).unwrap();
    assert!(stl.len() > 84);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn binary_check_fails_for_intrinsic_defects_and_opt_in_rules() {
    let dir = temp_dir("check_exit");
    let stand = example_path("phone_stand.js");
    let overlapping = dir.join("overlapping.js");
    std::fs::write(
        &overlapping,
        r#"assembly("o").part("a", box(10, 10, 10)).part("b", box(10, 10, 10).translate(5, 0, 0));"#,
    )
    .unwrap();
    let suspended = dir.join("suspended.js");
    std::fs::write(
        &suspended,
        r#"assembly("p").part("base", box(20, 20, 4)).part("lid", box(10, 10, 4).translate(5, 5, 10));"#,
    )
    .unwrap();

    // Overlapping parts exit 0 by default (advisory warnings printed), and exit 1 with --fail-on clearance.
    let ok = Command::new(anvil_bin())
        .args(["check", overlapping.to_str().unwrap()])
        .output()
        .unwrap();
    assert_eq!(ok.status.code(), Some(0), "{ok:?}");
    let ok_json = Command::new(anvil_bin())
        .args(["check", overlapping.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert_eq!(ok_json.status.code(), Some(0));
    let ok_report: serde_json::Value = serde_json::from_slice(&ok_json.stdout).unwrap();
    assert_eq!(ok_report["clearances"][0]["relation"], "unrelated");

    for args in [
        vec!["check", stand.to_str().unwrap(), "--bed", "50,50,50"],
        vec![
            "check",
            overlapping.to_str().unwrap(),
            "--fail-on",
            "clearance",
        ],
        vec![
            "check",
            suspended.to_str().unwrap(),
            "--print-mode",
            "in-place",
        ],
    ] {
        let text = Command::new(anvil_bin()).args(&args).output().unwrap();
        assert_eq!(text.status.code(), Some(1), "{args:?}");
        let stdout = String::from_utf8_lossy(&text.stdout);
        assert!(stdout.contains("Check failed:"), "{args:?}: {stdout}");

        let json = Command::new(anvil_bin())
            .args(&args)
            .arg("--json")
            .output()
            .unwrap();
        assert_eq!(json.status.code(), Some(1), "{args:?}");
        let report: serde_json::Value =
            serde_json::from_slice(&json.stdout).expect("stdout must stay pure JSON");
        assert!(report["parts"].is_array());
    }

    // --print-mode in-place combined with --auto-orient is rejected.
    let conflict = Command::new(anvil_bin())
        .args([
            "check",
            suspended.to_str().unwrap(),
            "--print-mode",
            "in-place",
            "--auto-orient",
        ])
        .output()
        .unwrap();
    assert!(!conflict.status.success());
    assert!(
        String::from_utf8_lossy(&conflict.stderr).contains("in-place"),
        "{conflict:?}"
    );

    // Wide two-part layout fits individually (exit 0) but fails with --fail-on layout (exit 1).
    let wide = dir.join("wide.js");
    std::fs::write(
        &wide,
        r#"assembly("w").part("a", box(40, 20, 4)).part("b", box(40, 20, 4).translate(80, 0, 0));"#,
    )
    .unwrap();
    let wide_ok = Command::new(anvil_bin())
        .args(["check", wide.to_str().unwrap(), "--bed", "100,100,100"])
        .output()
        .unwrap();
    assert_eq!(wide_ok.status.code(), Some(0), "{wide_ok:?}");
    assert!(String::from_utf8_lossy(&wide_ok.stdout).contains("[LAYOUT EXCEEDS BED]"));
    let wide_fail = Command::new(anvil_bin())
        .args([
            "check",
            wide.to_str().unwrap(),
            "--bed",
            "100,100,100",
            "--fail-on",
            "layout",
        ])
        .output()
        .unwrap();
    assert_eq!(wide_fail.status.code(), Some(1), "{wide_fail:?}");
    assert!(String::from_utf8_lossy(&wide_fail.stdout).contains("Check failed:"));

    // --auto-orient flattens a tilted plate onto the bed cleanly.
    let tilted = dir.join("tilted.js");
    std::fs::write(
        &tilted,
        r#"assembly("t").part("plate", box(60, 40, 4).rotate(30, 0, 0));"#,
    )
    .unwrap();
    let oriented = Command::new(anvil_bin())
        .args(["check", tilted.to_str().unwrap(), "--auto-orient", "--json"])
        .output()
        .unwrap();
    assert_eq!(oriented.status.code(), Some(0), "{oriented:?}");
    let oriented_json: serde_json::Value = serde_json::from_slice(&oriented.stdout).unwrap();
    assert!(
        oriented_json["parts"][0]["overhang_area_mm2"]
            .as_f64()
            .unwrap()
            < 1.0
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn binary_sim_fails_and_explains_missed_expectations() {
    let dir = temp_dir("sim_exit");
    let script = dir.join("still.js");
    std::fs::write(
        &script,
        r#"assembly("s")
            .part("base", box(40, 40, 5), { fixed: true })
            .part("slider", box(10, 10, 10).translate(15, 15, 6))
            .joint({
              name: "rail", kind: "prismatic", parent: "base", child: "slider",
              anchor: [20, 20, 5], axis: [1, 0, 0], motor_velocity: 20, motor_max_force: 0,
            })
            .test("slide", {
              duration_s: 0.5, gravity: false,
              expect: [{ part: "slider", min_travel_mm: 5 }],
            });"#,
    )
    .unwrap();
    let sim = |extra: &[&str]| {
        let mut command = Command::new(anvil_bin());
        let out = command.arg("sim").arg(&script).args(extra).output();
        let out = out.unwrap();
        assert_eq!(out.status.code(), Some(1), "{out:?}");
        String::from_utf8(out.stdout).unwrap()
    };
    let text = sim(&[]);
    assert!(
        text.contains("\nFailures (1):\n  ! 'slider' moved"),
        "{text}"
    );
    assert!(
        text.contains("\nWarnings (1):\n  ! motor on joint 'rail'"),
        "{text}"
    );

    let result: serde_json::Value = serde_json::from_str(&sim(&["--json"])).unwrap();
    assert_eq!(result["status"], "failed");
    for key in ["failures", "warnings"] {
        assert_eq!(result[key].as_array().unwrap().len(), 1, "{result}");
    }

    // Exploratory run without assertions prints [DONE] and exits 0.
    let open_script = dir.join("exploratory.js");
    std::fs::write(
        &open_script,
        r#"assembly("e")
            .part("block", box(20, 20, 20).placeOnZ(0))
            .test("drop", { duration_s: 0.2, check_interference: false })
            .test("custom_pass", {
              duration_s: 0.2,
              check_interference: false,
              check(res) { return res.parts.block.max_tilt_deg < 5; },
            });"#,
    )
    .unwrap();
    let done = Command::new(anvil_bin())
        .args(["sim", open_script.to_str().unwrap(), "--test", "drop"])
        .output()
        .unwrap();
    assert_eq!(done.status.code(), Some(0), "{done:?}");
    let done_text = String::from_utf8(done.stdout).unwrap();
    assert!(done_text.starts_with("[DONE]"), "{done_text}");

    let passed = Command::new(anvil_bin())
        .args(["sim", open_script.to_str().unwrap(), "--test", "custom_pass"])
        .output()
        .unwrap();
    assert_eq!(passed.status.code(), Some(0), "{passed:?}");
    let passed_text = String::from_utf8(passed.stdout).unwrap();
    assert!(passed_text.starts_with("[PASS]"), "{passed_text}");

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn binary_rejects_unknown_params_and_out_of_range_settings() {
    let stand = example_path("phone_stand.js");
    let stand = stand.to_str().unwrap();
    for (args, reason) in [
        (vec!["check", stand, "--param", "widht=80"], "widht"),
        (vec!["sim", stand, "--param", "widht=80"], "widht"),
        (vec!["check", stand, "--nozzle", "-1"], "greater than 0"),
        (vec!["check", stand, "--overhang", "120"], "below 90"),
        (vec!["check", stand, "--clearance", "NaN"], "finite"),
        (vec!["guide", stand, "--param", "widht=80"], "widht"),
        (
            vec!["stress", stand, "--part", "lid", "--force", "0,-10,0"],
            "unknown part 'lid'",
        ),
        (
            vec!["stress", stand, "--part", "stand", "--force", "0,-10"],
            "three finite numbers",
        ),
        (
            vec!["stress", stand, "--part", "stand", "--force", "0,0,0"],
            "other than zero",
        ),
        (
            vec!["export", stand, "--out", "/dev/null", "--spacing", "-2"],
            "must not be negative",
        ),
        (
            vec!["render", stand, "--out", "/dev/null", "--section-offset", "5"],
            "--section-axis",
        ),
    ] {
        let out = Command::new(anvil_bin()).args(&args).output().unwrap();
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert!(!out.status.success(), "{args:?}");
        assert!(stderr.contains(reason), "{args:?}: {stderr}");
        assert!(out.stdout.is_empty(), "{args:?}");
    }
}

#[test]
fn binary_stress_prints_a_summary_or_json_and_writes_a_heatmap() {
    let dir = temp_dir("stress");
    let stand = example_path("phone_stand.js");
    let png_path = dir.join("heat.png");
    let stress = |force: &str, extra: &[&str]| {
        let mut command = Command::new(anvil_bin());
        command.arg("stress").arg(&stand);
        command.args(["--part", "stand", "--force", force]);
        let out = command.args(extra).output().unwrap();
        assert!(out.status.success(), "{out:?}");
        String::from_utf8(out.stdout).unwrap()
    };

    let text = stress("0,-10,0", &["--out", png_path.to_str().unwrap()]);
    assert!(text.starts_with("[SAFE] `stand` (PLA, 25% infill)"), "{text}");
    assert!(text.contains(&format!("Heatmap -> {}", png_path.display())), "{text}");
    let png = std::fs::read(&png_path).unwrap();
    assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));
    std::fs::remove_file(&png_path).unwrap();

    let json = stress("0,-10,0", &["--json", "--out", png_path.to_str().unwrap()]);
    let report: serde_json::Value = serde_json::from_str(&json).expect("pure JSON on stdout");
    assert_eq!(report["part"], "stand");
    assert!(report["max_stress_mpa"].as_f64().unwrap() > 0.0);
    assert!(report["safety_factor"].as_f64().unwrap() > 1.5);
    assert!(png_path.exists());

    let overloaded = stress("0,1000,0", &[]);
    assert!(overloaded.starts_with("[FAILS]"), "{overloaded}");
    assert!(overloaded.contains("\nWarnings ("), "{overloaded}");

    // --min-sf raises the target safety factor and flags marginal parts.
    let strict = stress("0,-10,0", &["--min-sf", "50"]);
    assert!(strict.starts_with("[MARGINAL]"), "{strict}");
    assert!(strict.contains("Warnings ("), "{strict}");

    // Low-confidence multi-member portal prints [UNRELIABLE] instead of [SAFE] and emits pure JSON.
    let frame = dir.join("portal.js");
    std::fs::write(
        &frame,
        r#"
const left = box(6, 10, 60);
const right = box(6, 10, 60).translate(34, 0, 0);
const top = box(40, 10, 6).translate(0, 0, 60);
assembly("portal").part("frame", left.union(right).union(top));
"#,
    )
    .unwrap();
    let frame_text = Command::new(anvil_bin())
        .args([
            "stress",
            frame.to_str().unwrap(),
            "--part",
            "frame",
            "--force",
            "0,-5,0",
            "--support",
            "min_z",
        ])
        .output()
        .unwrap();
    assert!(frame_text.status.success(), "{frame_text:?}");
    let frame_stdout = String::from_utf8(frame_text.stdout).unwrap();
    assert!(frame_stdout.starts_with("[UNRELIABLE]"), "{frame_stdout}");
    let frame_json = Command::new(anvil_bin())
        .args([
            "stress",
            frame.to_str().unwrap(),
            "--part",
            "frame",
            "--force",
            "0,-5,0",
            "--support",
            "min_z",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(frame_json.status.success(), "{frame_json:?}");
    let frame_report: serde_json::Value =
        serde_json::from_slice(&frame_json.stdout).expect("pure JSON on stdout");
    assert_eq!(frame_report["confidence"], "low");

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn binary_guide_prints_markdown_or_json_and_writes_a_file() {
    let dir = temp_dir("guide");
    let gears = example_path("meshing_gears.js");
    let md_path = dir.join("GUIDE.md");
    let guide = |extra: &[&str]| {
        let mut command = Command::new(anvil_bin());
        let out = command.arg("guide").arg(&gears).args(extra).output();
        let out = out.unwrap();
        assert!(out.status.success(), "{out:?}");
        String::from_utf8(out.stdout).unwrap()
    };

    let markdown = guide(&[]);
    assert!(markdown.starts_with("# meshing_gears"), "{markdown}");
    assert!(markdown.contains("## Assembly Steps"), "{markdown}");

    let status = guide(&["--out", md_path.to_str().unwrap()]);
    assert!(status.contains("3 steps"), "{status}");
    assert_eq!(std::fs::read_to_string(&md_path).unwrap(), markdown);

    let json = guide(&["--json"]);
    let json: serde_json::Value = serde_json::from_str(&json).expect("pure JSON on stdout");
    assert_eq!(json["markdown"], markdown);
    assert_eq!(json["steps"].as_array().unwrap().len(), 3);

    let _ = std::fs::remove_dir_all(&dir);
}
