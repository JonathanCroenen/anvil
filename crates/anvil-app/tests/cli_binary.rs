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
    assert_eq!(sim["passed"], true);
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
    let stl = std::fs::read(&stl_path).unwrap();
    assert!(stl.len() > 84);

    let _ = std::fs::remove_dir_all(&dir);
}
