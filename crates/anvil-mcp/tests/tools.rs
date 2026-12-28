//! Drives every tool on the example designs, without a GUI.

mod common;

use anvil_core::{
    ContactMode, ExportFormat, ExportLayout, MotionExpectation, ParamOverrides, PrintabilityReport,
    PushDef, SimTestDef, StressResolution,
};
use anvil_mcp::requests::*;
use anvil_mcp::{AnvilMcpServer, McpConfig, serve_stdio};
use anvil_render::SectionPlane;
use common::*;
use rmcp::handler::server::wrapper::Parameters;
use serde_json::{Value, json};
use std::path::Path;

/// A slab on a post, whose underside needs support.
const MUSHROOM: &str = r#"
const slab = box(40, 40, 5, { centered: true }).translate(0, 0, 22);
assembly("mushroom").part("mushroom", cylinder(5, 20).union(slab));
"#;

async fn loaded(script: &str) -> AnvilMcpServer {
    let server = server(None);
    set_script(&server, script).await;
    server
}

async fn set_script(server: &AnvilMcpServer, script: &str) -> Value {
    let request = SetScriptRequest {
        script: script.into(),
        params: None,
    };
    json(server.set_script(Parameters(request)).await)
}

fn names(list: &Value) -> Vec<&str> {
    let items = list.as_array().unwrap().iter();
    items.map(|item| item["name"].as_str().unwrap()).collect()
}

fn param<'a>(design: &'a Value, name: &str) -> &'a Value {
    let params = design["params"].as_array().unwrap();
    params.iter().find(|p| p["name"] == name).unwrap()
}

#[tokio::test]
async fn api_reference_has_the_workflow_and_the_scripting_api() {
    let result = server(None).get_api_reference(defaults()).await.unwrap();
    let text = &result.content[0].as_text().unwrap().text;
    assert!(text.contains(anvil_cad::scripting_api_reference()));
    let tools = AnvilMcpServer::new(&McpConfig::default());
    let tools = rmcp::ServerHandler::get_info(&tools).instructions.unwrap() + text;
    for step in [
        "get_api_reference",
        "set_script",
        "render_views",
        "measure",
        "analyze_printability",
        "run_simulation",
        "export_model",
    ] {
        assert!(tools.contains(step), "{step} is not explained");
    }
}

#[tokio::test]
async fn set_script_summarizes_the_design() {
    let server = server(None);
    let stand = set_script(&server, PHONE_STAND).await;
    assert_eq!(stand["name"], "phone_stand");
    assert_eq!(stand["bridge_synced"], false);
    assert!(stand.get("warnings").is_none());
    let width = param(&stand, "width");
    let expected = json!({
        "name": "width", "default": 72.0, "value": 72.0, "min": 50.0, "max": 110.0, "step": 2.0,
        "unit": "mm", "description": "Stand width",
    });
    assert_eq!(*width, expected);

    assert_eq!(names(&stand["parts"]), ["stand", "phone"]);
    let (part, phone) = (&stand["parts"][0], &stand["parts"][1]);
    assert_eq!(part["material"], "PLA");
    assert_eq!(part["infill"], 0.25);
    assert_eq!(part["color"], "#3b82f6");
    assert_eq!(part["is_payload"], false);
    assert_eq!(part["stats"]["watertight"], true);
    assert_eq!(part["stats"]["size_mm"][0], 72.0);
    assert_eq!(phone["is_payload"], true);
    assert_eq!(phone["stats"]["mass_g"], 200.0);
    assert_eq!(names(&stand["tests"]), ["tip_stability"]);

    let gears = set_script(&server, MESHING_GEARS).await;
    assert_eq!(gears["name"], "meshing_gears");
    assert_eq!(names(&gears["joints"]).len(), 3);
    assert_eq!(gears["parts"][0]["fixed"], true);
    assert_eq!(gears["parts"][1]["stats"]["gear"]["teeth"], 16);
}

#[tokio::test]
async fn failing_script_names_the_line_and_keeps_the_design() {
    let server = loaded(PLATE).await;
    let request = SetScriptRequest {
        script: "const a = 1;\nboxx(a);".into(),
        params: None,
    };
    let message = error(server.set_script(Parameters(request)).await);
    assert!(message.contains("boxx") && message.contains("line 2"));
    let state = json(server.get_state(defaults()).await);
    assert_eq!(state["assembly"]["name"], "plate");
    assert_eq!(state["script"], PLATE);
}

#[tokio::test]
async fn load_script_file_reads_from_disk() {
    let server = server(None);
    let request = LoadScriptFileRequest {
        path: example_path("phone_stand.js"),
        params: Some([("width".to_string(), 90.0)].into()),
    };
    let design = json(server.load_script_file(Parameters(request)).await);
    assert_eq!(design["name"], "phone_stand");
    assert_eq!(param(&design, "width")["value"], 90.0);

    let request = LoadScriptFileRequest {
        path: example_path("missing.js"),
        params: None,
    };
    let message = error(server.load_script_file(Parameters(request)).await);
    assert!(message.contains("missing.js"));
}

#[tokio::test]
async fn load_script_file_rejects_non_js_large_and_non_regular_files() {
    let server = server(None);
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join("script_safety");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();

    // Non-.js file (e.g., .env) must be rejected without echoing its contents.
    let env_file = dir.join(".env");
    std::fs::write(&env_file, "SECRET_API_TOKEN=super_secret_value\n").unwrap();
    let message = error(
        server
            .load_script_file(Parameters(LoadScriptFileRequest {
                path: env_file.to_str().unwrap().into(),
                params: None,
            }))
            .await,
    );
    assert!(message.contains(".js"), "{message}");
    assert!(!message.contains("super_secret_value"), "{message}");

    // Oversized .js file (> 2 MiB) must be rejected.
    let big_file = dir.join("huge.js");
    std::fs::write(&big_file, vec![b' '; 2 * 1024 * 1024 + 1]).unwrap();
    let message = error(
        server
            .load_script_file(Parameters(LoadScriptFileRequest {
                path: big_file.to_str().unwrap().into(),
                params: None,
            }))
            .await,
    );
    assert!(message.contains("size limit"), "{message}");

    // Directory with .js extension must be rejected.
    let dir_js = dir.join("folder.js");
    std::fs::create_dir_all(&dir_js).unwrap();
    let message = error(
        server
            .load_script_file(Parameters(LoadScriptFileRequest {
                path: dir_js.to_str().unwrap().into(),
                params: None,
            }))
            .await,
    );
    assert!(message.contains("regular file"), "{message}");

    // Non-regular device file via symlink must be rejected without hanging or OOM.
    #[cfg(unix)]
    {
        let zero_link = dir.join("zero.js");
        std::os::unix::fs::symlink("/dev/zero", &zero_link).unwrap();
        let message = error(
            server
                .load_script_file(Parameters(LoadScriptFileRequest {
                    path: zero_link.to_str().unwrap().into(),
                    params: None,
                }))
                .await,
        );
        assert!(message.contains("regular file"), "{message}");
    }

    // Uppercase .JS extension is accepted.
    let upper_js = dir.join("PLATE.JS");
    std::fs::write(&upper_js, PLATE).unwrap();
    let design = json(
        server
            .load_script_file(Parameters(LoadScriptFileRequest {
                path: upper_js.to_str().unwrap().into(),
                params: None,
            }))
            .await,
    );
    assert_eq!(design["name"], "plate");
}

#[tokio::test]
async fn update_params_merges_or_resets() {
    let server = loaded(PLATE).await;
    let update = async |params: &[(&str, f64)], reset_others| {
        let request = UpdateParamsRequest {
            params: params.iter().map(|(k, v)| (k.to_string(), *v)).collect(),
            reset_others,
        };
        server.update_params(Parameters(request)).await
    };
    let values = |design: &Value| {
        ["width", "height"].map(|name| param(design, name)["value"].as_f64().unwrap())
    };

    let design = json(update(&[("width", 60.0)], None).await);
    assert_eq!(values(&design), [60.0, 5.0]);
    assert_eq!(design["parts"][0]["stats"]["size_mm"][0], 60.0);
    let design = json(update(&[("height", 8.0)], None).await);
    assert_eq!(values(&design), [60.0, 8.0]);
    let design = json(update(&[("height", 9.0)], Some(true)).await);
    assert_eq!(values(&design), [40.0, 9.0]);

    let design = json(update(&[("width", 500.0)], None).await);
    assert_eq!(values(&design), [80.0, 9.0]);
    assert!(design["warnings"][0].as_str().unwrap().contains("limited"));

    let message = error(update(&[("widht", 30.0)], None).await);
    assert!(message.contains("widht") && message.contains("width"));
    let state = json(server.get_state(defaults()).await);
    assert_eq!(values(&state["assembly"]), [80.0, 9.0]);
}

#[tokio::test]
async fn design_params_are_normalized_so_warnings_do_not_repeat() {
    let server = server(None);
    let initial = json(
        server
            .set_script(Parameters(SetScriptRequest {
                script: PLATE.into(),
                params: Some(
                    [("widht".to_string(), 10.0), ("width".to_string(), 500.0)].into(),
                ),
            }))
            .await,
    );
    let warnings = initial["warnings"].as_array().unwrap();
    assert_eq!(warnings.len(), 2, "{warnings:?}");

    let state = json(server.get_state(defaults()).await);
    assert_eq!(state["params"], json!({ "width": 80.0 }));

    let updated = json(
        server
            .update_params(Parameters(UpdateParamsRequest {
                params: [("height".to_string(), 8.0)].into(),
                reset_others: None,
            }))
            .await,
    );
    assert!(updated.get("warnings").is_none(), "{updated}");
    assert_eq!(param(&updated, "width")["value"], 80.0);
    assert_eq!(param(&updated, "height")["value"], 8.0);
}

#[tokio::test]
async fn tools_ask_for_a_design_first() {
    let server = server(None);
    let export = ExportModelRequest {
        path: output_path("nothing.stl").to_str().unwrap().into(),
        ..Default::default()
    };
    for result in [
        server.render_views(defaults()).await,
        server.measure(defaults()).await,
        server.analyze_printability(defaults()).await,
        server.run_simulation(defaults()).await,
        server.update_params(defaults()).await,
        server.export_model(Parameters(export)).await,
    ] {
        assert!(error(result).contains("set_script"));
    }
    let state = json(server.get_state(defaults()).await);
    assert_eq!(state["assembly"], Value::Null);
    assert_eq!(state["gui_connected"], false);
}

#[tokio::test]
async fn measure_reports_pairs_and_totals() {
    let server = loaded(MESHING_GEARS).await;
    let all = json(server.measure(defaults()).await);
    assert_eq!(all["clearances"].as_array().unwrap().len(), 3);
    assert_eq!(all["parts"].as_array().unwrap().len(), 3);
    assert_eq!(all["bounds_mm"], all["printable_bounds_mm"]);
    let masses = all["parts"].as_array().unwrap().iter();
    let sum: f64 = masses.map(|p| p["mass_g"].as_f64().unwrap()).sum();
    let total = all["total_printable_mass_g"].as_f64().unwrap();
    assert!((sum - total).abs() < 0.01, "{sum} != {total}");

    let pair = async |a: &str, b: Option<&str>, min_clearance_mm| {
        let request = MeasureRequest {
            part_a: Some(a.into()),
            part_b: b.map(Into::into),
            min_clearance_mm,
            ..Default::default()
        };
        server.measure(Parameters(request)).await
    };
    let mesh = json(pair("gear_drive", Some("gear_driven"), Some(0.01)).await);
    let gap = mesh["clearance"]["signed_distance_mm"].as_f64().unwrap();
    assert!((0.05..1.0).contains(&gap), "the teeth are {gap} mm apart");
    assert_eq!(mesh["clearance"]["status"], "ok");
    assert_eq!(names(&mesh["parts"]), ["gear_drive", "gear_driven"]);
    let strict = json(pair("gear_drive", Some("gear_driven"), Some(2.0)).await);
    assert_eq!(strict["clearance"]["status"], "tight");

    assert!(error(pair("gear_drive", None, None).await).contains("part_b"));
    let message = error(pair("gear_drive", Some("lid"), None).await);
    assert!(message.contains("lid") && message.contains("base_plate"));
}

#[tokio::test]
async fn payloads_do_not_count_as_printed() {
    let server = loaded(PHONE_STAND).await;
    let all = json(server.measure(defaults()).await);
    assert_ne!(all["bounds_mm"], all["printable_bounds_mm"]);
    let stand = &all["parts"][0]["mass_g"];
    assert_eq!(all["total_printable_mass_g"], *stand);
}

#[tokio::test]
async fn printability_attaches_an_overhang_heatmap() {
    let server = loaded(PHONE_STAND).await;
    let (report, images) = unpack(server.analyze_printability(defaults()).await);
    let parsed: PrintabilityReport = serde_json::from_value(report.clone()).unwrap();
    assert!(parsed.fits_bed);
    assert_eq!(parsed.bed_size_mm, [220.0; 3]);
    assert_eq!(parsed.parts.len(), 1, "the phone is not printed");
    assert!(report.get("heatmap_error").is_none(), "{report}");
    let [heatmap] = &images[..] else {
        panic!("expected one image, got {}", images.len());
    };
    assert_eq!(heatmap.size, [1024, 384]);
    // The stand prints without support, unlike a slab on a post.
    let hot = |png: &Png| png.count(|r, _, b| r > 150 && r > b + 100);
    assert_eq!(parsed.parts[0].overhang_area_mm2, 0.0);
    set_script(&server, MUSHROOM).await;
    let (report, mushroom) = unpack(server.analyze_printability(defaults()).await);
    assert!(report["parts"][0]["overhang_area_mm2"].as_f64().unwrap() > 1000.0);
    let (marked, baseline) = (hot(&mushroom[0]), hot(heatmap));
    assert!(marked > baseline + 5000, "{marked} pixels are marked");

    let request = AnalyzePrintabilityRequest {
        bed_size_mm: Some([30.0; 3]),
        render_heatmap: Some(false),
        ..Default::default()
    };
    let small_bed = json(server.analyze_printability(Parameters(request)).await);
    assert_eq!(small_bed["fits_bed"], false);
    let request = AnalyzePrintabilityRequest {
        overhang_angle_deg: Some(120.0),
        ..Default::default()
    };
    let message = error(server.analyze_printability(Parameters(request)).await);
    assert!(message.contains("overhang_angle_deg"));
}

#[tokio::test]
async fn render_views_defaults_to_a_contact_sheet() {
    let server = loaded(MESHING_GEARS).await;
    let (json, images) = unpack(server.render_views(defaults()).await);
    let expected = json!([{
        "views": ["iso", "front", "right", "top"], "width": 1024, "height": 768,
    }]);
    assert_eq!(json["images"], expected);
    assert_eq!(images.len(), 1);
    assert_eq!(images[0].size, [1024, 768]);
    let orange = images[0].count(|r, _, b| r > b + 80);
    assert!(orange > 5000, "the drive gear covers {orange} pixels");
}

#[tokio::test]
async fn render_views_returns_single_images_and_saves_them() {
    let server = loaded(PLATE).await;
    let directory = Path::new(env!("CARGO_TARGET_TMPDIR")).join("render_views/nested");
    let _ = std::fs::remove_dir_all(&directory);
    let request = RenderViewsRequest {
        views: Some(vec!["front".into(), "top".into()]),
        contact_sheet: Some(false),
        width: Some(320),
        height: Some(200),
        show_grid: Some(false),
        save_to_path: Some(directory.join("plate.png").to_str().unwrap().into()),
        ..Default::default()
    };
    let (json, images) = unpack(server.render_views(Parameters(request)).await);
    assert_eq!(images.len(), 2);
    for (i, view) in ["front", "top"].into_iter().enumerate() {
        assert_eq!(json["images"][i]["views"], json!([view]));
        assert_eq!(images[i].size, [320, 200]);
        let path = directory.join(format!("plate_{view}.png"));
        assert_eq!(json["images"][i]["saved_to"], path.to_str().unwrap());
        let saved = Png::decode(&std::fs::read(path).unwrap());
        assert!(saved.pixels == images[i].pixels);
    }
    let red = |i: usize| images[i].count(|r, _, b| r > b + 80);
    assert!(red(1) > red(0), "the plate is widest from above");
}

#[tokio::test]
async fn render_views_supports_cameras_sections_and_highlights() {
    let server = loaded(PLATE).await;
    let render = async |request: RenderViewsRequest| {
        let request = RenderViewsRequest {
            width: Some(320),
            show_grid: Some(false),
            ..request
        };
        server.render_views(Parameters(request)).await
    };
    let camera = |distance: f32| RenderViewsRequest {
        custom_camera: Some(CustomCamera {
            eye: [0.0, -distance, distance],
            target: [0.0; 3],
        }),
        ..Default::default()
    };
    let red = |png: &Png| png.count(|r, _, b| r > b + 80);
    let (json, near) = unpack(render(camera(60.0)).await);
    assert_eq!(json["images"][0]["views"], json!(["custom"]));
    assert_eq!(near[0].size, [320, 240]);
    let (_, far) = unpack(render(camera(200.0)).await);
    assert!(red(&near[0]) > 4 * red(&far[0]));

    let (_, cut) = unpack(
        render(RenderViewsRequest {
            section_plane: Some(SectionPlane::new([1.0, 0.0, 0.0], 0.0)),
            ..camera(60.0)
        })
        .await,
    );
    assert!(red(&cut[0]) < red(&near[0]) * 3 / 4);

    let unknown = render(RenderViewsRequest {
        highlight_part: Some("lid".into()),
        ..Default::default()
    });
    assert!(error(unknown.await).contains("lid"));
}

#[tokio::test]
async fn simulation_of_the_gears_reports_telemetry_and_keyframes() {
    let server = loaded(MESHING_GEARS).await;
    let (sim, images) = unpack(server.run_simulation(defaults()).await);
    assert_eq!(sim["test_name"], "gear_drive_test");
    assert_eq!(sim["contact_mode"], "hybrid");
    assert_eq!(sim["status"], "passed", "{}", sim["summary"]);
    assert_eq!(sim["diverged"], false);
    assert_eq!(sim["bridge_synced"], false);
    assert!(sim.get("keyframes").is_none());
    assert!(sim.get("passed").is_none());
    assert_eq!(sim["part_summaries"].as_array().unwrap().len(), 3);
    let shown = sim["keyframe_times_shown_s"].as_array().unwrap();
    assert_eq!(shown.len(), 4);
    assert_eq!((&shown[0], &shown[3]), (&json!(0.0), &json!(2.0)));
    assert!(sim["keyframe_count"].as_u64().unwrap() > 4);

    assert_eq!(images.len(), 1);
    assert_eq!(images[0].size, [1024, 768]);
    let cell = |x, y| images[0].crop([x, y], [511, 383]);
    assert!(cell(0, 0) != cell(513, 385), "the gears turn");

    let state = json(server.get_state(defaults()).await);
    assert_eq!(state["last_simulation"]["test_name"], "gear_drive_test");
    set_script(&server, PLATE).await;
    let state = json(server.get_state(defaults()).await);
    assert_eq!(state["last_simulation"], Value::Null);
}

#[tokio::test]
async fn simulation_of_the_stand_sweeps_forces() {
    let server = loaded(PHONE_STAND).await;
    let request = RunSimulationRequest {
        test_name: Some("tip_stability".into()),
        keyframe_count: Some(2),
        view: Some("right".into()),
        width: Some(640),
        ..Default::default()
    };
    let (sim, images) = unpack(server.run_simulation(Parameters(request)).await);
    assert_eq!(sim["status"], "passed", "{}", sim["summary"]);
    let sweep = sim["force_sweep"].as_array().unwrap();
    assert_eq!(sweep.len(), 4);
    assert_eq!(sweep[0]["status"], "passed");
    assert_eq!(sweep[3]["status"], "failed");
    assert!(sim.get("tip_sweep").is_none());
    assert_eq!(sim["part_summaries"][1]["name"], "phone");
    assert!(sim["part_summaries"][1]["start_com_mm"].is_array());
    assert!(sim["part_summaries"][1]["delta_rotation_local_deg"].is_array());
    assert!(sim["part_summaries"][1]["net_rotation_axis_local"].is_array());
    assert_eq!(images[0].size, [640, 240]);
}

#[tokio::test]
async fn simulation_stops_at_its_timeout() {
    let server = loaded(PLATE).await;
    let run = async |timeout_s: f32| {
        let request = RunSimulationRequest {
            timeout_s: Some(timeout_s),
            render_keyframes: Some(false),
            ..Default::default()
        };
        server.run_simulation(Parameters(request)).await
    };
    let message = error(run(1.0e-6).await);
    assert!(message.contains("timed out"), "{message}");
    let state = json(server.get_state(defaults()).await);
    assert_eq!(state["last_simulation"], Value::Null);
    for timeout_s in [20.0, f32::MAX] {
        assert_eq!(json(run(timeout_s).await)["test_name"], "rest");
    }
}

#[tokio::test]
async fn simulation_accepts_an_override_and_rejects_bad_requests() {
    let server = loaded(PLATE).await;
    let request = RunSimulationRequest {
        override_test: Some(SimTestDef {
            name: "shove".into(),
            duration_s: 0.3,
            contact_mode: ContactMode::FullContact,
            pushes: vec![PushDef {
                target: "plate".into(),
                point: None,
                dir: [1.0, 0.0, 0.0],
                force_n: 1.0,
                start_s: 0.0,
                duration_s: 0.2,
            }],
            ..Default::default()
        }),
        render_keyframes: Some(false),
        ..Default::default()
    };
    let sim = json(server.run_simulation(Parameters(request)).await);
    assert_eq!(sim["test_name"], "shove");
    assert_eq!(sim["contact_mode"], "full_contact");
    let moved = &sim["part_summaries"][0]["max_displacement_mm"];
    assert!(moved.as_f64().unwrap() > 1.0, "{moved}");

    let bad_test = RunSimulationRequest {
        test_name: Some("flight".into()),
        ..Default::default()
    };
    let message = error(server.run_simulation(Parameters(bad_test)).await);
    assert!(message.contains("flight") && message.contains("rest"));
    let bad_view = RunSimulationRequest {
        view: Some("inside".into()),
        ..Default::default()
    };
    let message = error(server.run_simulation(Parameters(bad_view)).await);
    assert!(message.contains("inside"));

    // Providing both test_name and override_test must be rejected.
    let both = RunSimulationRequest {
        test_name: Some("rest".into()),
        override_test: Some(SimTestDef::default()),
        render_keyframes: Some(false),
        ..Default::default()
    };
    let message = error(server.run_simulation(Parameters(both)).await);
    assert!(
        message.contains("test_name") && message.contains("override_test"),
        "{message}"
    );

    // Out-of-range keyframe_count is rejected, even when render_keyframes is false.
    for count in [0, 9] {
        let bad_count = RunSimulationRequest {
            keyframe_count: Some(count),
            render_keyframes: Some(false),
            ..Default::default()
        };
        let message = error(server.run_simulation(Parameters(bad_count)).await);
        assert!(message.contains("keyframe_count"), "{message}");
    }

    for timeout_s in [0.0, -1.0, f32::NAN, f32::INFINITY] {
        let bad_timeout = RunSimulationRequest {
            timeout_s: Some(timeout_s),
            ..Default::default()
        };
        let message = error(server.run_simulation(Parameters(bad_timeout)).await);
        assert!(message.contains("timeout_s"), "{message}");
    }

    // Non-divisible keyframe sheet dimensions must match the requested width x height exactly.
    let exact = RunSimulationRequest {
        keyframe_count: Some(8),
        width: Some(501),
        height: Some(501),
        ..Default::default()
    };
    let (_, images) = unpack(server.run_simulation(Parameters(exact)).await);
    assert_eq!(images[0].size, [501, 501]);
}

#[tokio::test]
async fn export_writes_stl_and_3mf() {
    let server = loaded(PHONE_STAND).await;
    let export = async |path: &Path, format, include_payloads| {
        let request = ExportModelRequest {
            path: path.to_str().unwrap().into(),
            format,
            include_payloads,
            ..Default::default()
        };
        server.export_model(Parameters(request)).await
    };

    let path = output_path("stand.stl");
    let stl = json(export(&path, None, None).await);
    let bytes = std::fs::read(&path).unwrap();
    let expected = json!({
        "path": path.to_str().unwrap(), "format": "stl", "layout": "assembled",
        "bytes_written": bytes.len(), "part_count": 1, "all_watertight": true,
    });
    assert_eq!(stl, expected);
    let triangles = u32::from_le_bytes(bytes[80..84].try_into().unwrap());
    assert_eq!(bytes.len(), 84 + 50 * triangles as usize);

    let path = output_path("stand.3MF");
    let threemf = json(export(&path, None, Some(true)).await);
    assert_eq!(threemf["format"], "3mf");
    assert_eq!(threemf["part_count"], 2);
    assert!(std::fs::read(&path).unwrap().starts_with(b"PK"));

    let path = output_path("stand.model");
    assert!(error(export(&path, None, None).await).contains("format"));
    assert!(error(export(&path, Some(ExportFormat::Stl), None).await).contains(".stl"));
    assert!(!path.exists());

    // Conflicting CAD extension and dotfiles are rejected even with explicit format.
    let conflict = output_path("stand.3mf");
    assert!(error(export(&conflict, Some(ExportFormat::Stl), None).await).contains(".stl"));
    assert!(!conflict.exists());
    let dotfile = output_path(".bashrc");
    assert!(error(export(&dotfile, Some(ExportFormat::Stl), None).await).contains(".stl"));
    assert!(!dotfile.exists());

    // Extensionless stem with explicit format gets the matching extension appended.
    let stem = output_path("stand_explicit");
    let expected_stl = output_path("stand_explicit.stl");
    let res = json(export(&stem, Some(ExportFormat::Stl), None).await);
    assert_eq!(res["path"], expected_stl.to_str().unwrap());
    assert!(expected_stl.exists());

    // Trailing separators, missing file names and existing directories are rejected.
    for bad in ["out/", ".", "..", "/"] {
        let req = ExportModelRequest {
            path: bad.into(),
            format: Some(ExportFormat::Stl),
            include_payloads: None,
            ..Default::default()
        };
        assert!(server.export_model(Parameters(req)).await.is_err(), "{bad}");
    }
    let existing_dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join("export_dir_check.stl");
    std::fs::create_dir_all(&existing_dir).unwrap();
    assert!(export(&existing_dir, Some(ExportFormat::Stl), None).await.is_err());
}

#[tokio::test]
async fn export_without_printed_parts_is_an_error() {
    let server = loaded(r#"assembly("a").payload("p", cube(5));"#).await;
    let path = output_path("payload.stl");
    let request = ExportModelRequest {
        path: path.to_str().unwrap().into(),
        ..Default::default()
    };
    let message = error(server.export_model(Parameters(request)).await);
    assert!(message.contains("include_payloads"));
    assert!(!path.exists());
}

#[tokio::test]
async fn initial_script_is_loaded() {
    let server = server(None);
    let path = example_path("meshing_gears.js");
    server.load_initial_script(Path::new(&path)).await.unwrap();
    let state = json(server.get_state(defaults()).await);
    assert_eq!(state["assembly"]["name"], "meshing_gears");
    let missing = server.load_initial_script(Path::new("missing.js")).await;
    assert!(missing.is_err());
}

#[test]
fn server_future_can_run_on_any_runtime_thread() {
    fn assert_send<T: Send>(_: T) {}
    assert_send(serve_stdio(McpConfig::default()));
}

#[tokio::test]
async fn set_script_reports_collider_kind_for_preserved_and_sliced_gears() {
    let script = r#"
const intact = spurGear({ teeth: 12, module: 2, thickness: 6, bore: 4 })
  .add(cylinder(5, 10));
const sliced = spurGear({ teeth: 12, module: 2, thickness: 6, bore: 4 })
  .sub(box(8, 8, 10).translate(10, -4, -2));
assembly("gear_colliders")
  .part("intact", intact)
  .part("sliced", sliced.translate(35, 0, 0));
"#;
    let server = server(None);
    let design = set_script(&server, script).await;
    assert_eq!(design["parts"][0]["collider_kind"], "compound_convex");
    assert_eq!(
        design["parts"][0]["stats"]["collider_kind"],
        "compound_convex"
    );
    assert_eq!(design["parts"][1]["collider_kind"], "auto_vhacd");
    assert_eq!(design["parts"][1]["stats"]["collider_kind"], "auto_vhacd");
}

#[tokio::test]
async fn render_views_and_simulation_support_orthographic_projection() {
    let server = loaded(MESHING_GEARS).await;
    let request = RenderViewsRequest {
        views: Some(vec!["iso".into(), "top".into()]),
        width: Some(400),
        orthographic: Some(true),
        ..Default::default()
    };
    let (meta, images) = unpack(server.render_views(Parameters(request)).await);
    assert_eq!(meta["images"][0]["views"], json!(["iso", "top"]));
    assert_eq!(images.len(), 1);
    assert_eq!(images[0].size, [400, 150]);
    let orange = images[0].count(|r, _, b| r > b + 80);
    assert!(orange > 500, "orthographic render shows the drive gear ({orange} px)");

    let sim_request = RunSimulationRequest {
        keyframe_count: Some(2),
        width: Some(400),
        orthographic: Some(true),
        ..Default::default()
    };
    let (_, sim_images) = unpack(server.run_simulation(Parameters(sim_request)).await);
    assert_eq!(sim_images.len(), 1);
    assert_eq!(sim_images[0].size, [400, 150]);
}

/// Returns `[[min_x, max_x], [min_y, max_y], [min_z, max_z]]` across every vertex of a binary STL.
fn stl_extents(bytes: &[u8]) -> [[f32; 2]; 3] {
    let triangles = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
    assert_eq!(bytes.len(), 84 + 50 * triangles);
    assert!(triangles > 0);
    let mut min = [f32::INFINITY; 3];
    let mut max = [f32::NEG_INFINITY; 3];
    for t in 0..triangles {
        let base = 84 + t * 50;
        for v in 0..3 {
            let off = base + 12 + v * 12;
            for axis in 0..3 {
                let c = f32::from_le_bytes(
                    bytes[off + axis * 4..off + (axis + 1) * 4]
                        .try_into()
                        .unwrap(),
                );
                min[axis] = min[axis].min(c);
                max[axis] = max[axis].max(c);
            }
        }
    }
    [
        [min[0], max[0]],
        [min[1], max[1]],
        [min[2], max[2]],
    ]
}

#[tokio::test]
async fn export_model_print_layout_drops_parts_to_z0_and_validates_spacing() {
    let stacked = r#"
assembly("stacked")
  .part("base", box(30, 20, 5))
  .part("upper", box(15, 15, 10).translate(5, 2, 20));
"#;
    let server = loaded(stacked).await;

    let stl_path = output_path("stacked_print.stl");
    let stl_res = json(
        server
            .export_model(Parameters(ExportModelRequest {
                path: stl_path.to_str().unwrap().into(),
                format: Some(ExportFormat::Stl),
                include_payloads: None,
                layout: Some(ExportLayout::Print),
                part_spacing_mm: Some(6.0),
                auto_orient: None,
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(stl_res["layout"], "print");
    assert_eq!(stl_res["auto_orient"], true);
    assert_eq!(stl_res["part_count"], 2);
    let stl_bytes = std::fs::read(&stl_path).unwrap();
    let [[min_x, max_x], [min_y, max_y], [min_z, max_z]] = stl_extents(&stl_bytes);
    assert!(min_z.abs() < 1e-3, "expected min_z = 0, got {min_z}");
    assert!(
        (max_z - 10.0).abs() < 1e-3,
        "expected upper part dropped to Z=0..10 (max_z=10), got {max_z}"
    );
    let span_x = max_x - min_x;
    let span_y = max_y - min_y;
    assert!(
        span_x >= 30.0 + 15.0 + 5.9 || span_y >= 20.0 + 15.0 + 5.9,
        "expected parts packed with 6 mm spacing, got span=({span_x}, {span_y})"
    );

    let threemf_assembled_path = output_path("stacked_assembled.3mf");
    let assembled_3mf_res = json(
        server
            .export_model(Parameters(ExportModelRequest {
                path: threemf_assembled_path.to_str().unwrap().into(),
                format: Some(ExportFormat::ThreeMf),
                include_payloads: None,
                layout: Some(ExportLayout::Assembled),
                part_spacing_mm: None,
                auto_orient: None,
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(assembled_3mf_res["layout"], "assembled");
    assert!(assembled_3mf_res.get("auto_orient").is_none());

    let threemf_path = output_path("stacked_print.3mf");
    let threemf_res = json(
        server
            .export_model(Parameters(ExportModelRequest {
                path: threemf_path.to_str().unwrap().into(),
                format: Some(ExportFormat::ThreeMf),
                include_payloads: None,
                layout: Some(ExportLayout::Print),
                part_spacing_mm: None,
                auto_orient: None,
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(threemf_res["layout"], "print");
    assert_eq!(threemf_res["auto_orient"], true);
    assert_eq!(threemf_res["part_count"], 2);
    let print_3mf_bytes = std::fs::read(&threemf_path).unwrap();
    assert!(print_3mf_bytes.starts_with(b"PK"));
    assert_ne!(
        print_3mf_bytes,
        std::fs::read(&threemf_assembled_path).unwrap()
    );

    for bad_spacing in [-1.0, f32::NAN, f32::INFINITY] {
        let bad_path = output_path("bad_spacing.stl");
        let msg = error(
            server
                .export_model(Parameters(ExportModelRequest {
                    path: bad_path.to_str().unwrap().into(),
                    format: Some(ExportFormat::Stl),
                    include_payloads: None,
                    layout: Some(ExportLayout::Print),
                    part_spacing_mm: Some(bad_spacing),
                    auto_orient: None,
                    ..Default::default()
                }))
                .await,
        );
        assert!(msg.contains("part_spacing_mm"), "{msg}");
        assert!(!bad_path.exists());
    }
}

#[tokio::test]
async fn printability_on_meshing_gears_renders_labeled_underside_and_bottom_heatmap() {
    let server = loaded(MESHING_GEARS).await;
    let (report, images) = unpack(server.analyze_printability(defaults()).await);
    assert!(report.get("heatmap_error").is_none(), "{report}");
    assert_eq!(report["heatmap_views"], json!(["underside", "bottom"]));
    let [heatmap] = &images[..] else {
        panic!("expected one heatmap image, got {}", images.len());
    };
    assert_eq!(heatmap.size, [1024, 384]);
    let left_cell = heatmap.crop([0, 0], [511, 384]);
    let right_cell = heatmap.crop([513, 0], [511, 384]);
    assert!(left_cell != right_cell, "underside and bottom views differ");

    // Multi-part print layout moves upper parts out from behind a wide base plate so overhangs
    // on their undersides remain visible in the heatmap.
    let hidden_overhang = r#"
const plate = box(80, 80, 4, { centered: true }).placeOnZ(0);
const slab = box(40, 40, 5, { centered: true }).translate(0, 0, 22);
const mushroom = cylinder(5, 20).union(slab).translate(0, 0, 6);
assembly("stacked_overhang")
  .part("base", plate)
  .part("mushroom", mushroom);
"#;
    set_script(&server, hidden_overhang).await;
    let (stacked_report, stacked_images) = unpack(server.analyze_printability(defaults()).await);
    assert!(stacked_report.get("heatmap_error").is_none(), "{stacked_report}");
    let hot = stacked_images[0].count(|r, _, b| r > 150 && r > b + 100);
    assert!(
        hot > 2000,
        "expected upper part's overhang to remain visible in print-layout heatmap ({hot} px)"
    );
}

#[tokio::test]
async fn simulation_surfaces_expectation_failures_and_stalled_motor_warnings() {
    let server = loaded(PLATE).await;
    let failed = json(
        server
            .run_simulation(Parameters(RunSimulationRequest {
                override_test: Some(SimTestDef {
                    name: "unreachable_travel".into(),
                    duration_s: 0.2,
                    expect: vec![MotionExpectation {
                        part: "plate".into(),
                        min_travel_mm: Some(50.0),
                        max_travel_mm: None,
                        min_rotation_deg: None,
                        max_rotation_deg: None,
                        max_tilt_deg: None,
                    }],
                    ..Default::default()
                }),
                render_keyframes: Some(false),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(failed["status"], "failed");
    assert_eq!(failed["diverged"], false);
    let failures = failed["failures"].as_array().unwrap();
    assert_eq!(failures.len(), 1, "{failures:?}");
    assert!(failures[0].as_str().unwrap().contains("plate"));

    let stalled_script = r#"
assembly("stalled_motor")
  .part("base", box(40, 40, 5, { centered: true }).placeOnZ(0), { fixed: true })
  .part("stop", box(10, 10, 15).translate(10, 0, 5), { fixed: true })
  .part("arm", box(15, 6, 6).translate(0, -6, 8))
  .joint({
    name: "drive",
    kind: "revolute",
    parent: "base",
    child: "arm",
    anchor: [0, -3, 11],
    axis: [0, 0, 1],
    motor_velocity: 3.0,
    motor_max_force: 0.005,
  })
  .test("stall", {
    duration_s: 0.6,
    gravity: false,
    ground_plane: false,
    check_interference: false,
    contact_mode: "full_contact",
  });
"#;
    let server = loaded(stalled_script).await;
    let sim = json(
        server
            .run_simulation(Parameters(RunSimulationRequest {
                render_keyframes: Some(false),
                ..Default::default()
            }))
            .await,
    );
    let warnings = sim["warnings"].as_array().unwrap();
    assert!(!warnings.is_empty(), "expected motor stall warning, got {sim}");
    assert!(
        warnings
            .iter()
            .any(|w| w.as_str().unwrap_or("").contains("drive")),
        "{warnings:?}"
    );
}

#[tokio::test]
async fn measure_applies_fp32_clearance_tolerance() {
    let script = r#"
assembly("gap_boundary")
  .part("a", box(10, 10, 10))
  .part("b", box(10, 10, 10).translate(10 + 0.2 - 0.00005, 0, 0))
  .part("c", box(10, 10, 10).translate(0, 10 + 0.198, 0));
"#;
    let server = loaded(script).await;

    let ok_pair = json(
        server
            .measure(Parameters(MeasureRequest {
                part_a: Some("a".into()),
                part_b: Some("b".into()),
                min_clearance_mm: Some(0.2),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(ok_pair["clearance"]["status"], "ok", "{ok_pair}");

    let tight_pair = json(
        server
            .measure(Parameters(MeasureRequest {
                part_a: Some("a".into()),
                part_b: Some("c".into()),
                min_clearance_mm: Some(0.2),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(tight_pair["clearance"]["status"], "tight", "{tight_pair}");

    let all = json(
        server
            .measure(Parameters(MeasureRequest {
                part_a: None,
                part_b: None,
                min_clearance_mm: Some(0.2),
                ..Default::default()
            }))
            .await,
    );
    let clearances = all["clearances"].as_array().unwrap();
    let ab = clearances
        .iter()
        .find(|c| c["part_a"] == "a" && c["part_b"] == "b")
        .unwrap();
    assert_eq!(ab["status"], "ok", "{ab}");
}

#[tokio::test]
async fn analyze_stress_returns_report_and_heatmap_png() {
    let server = loaded(PHONE_STAND).await;
    let saved = output_path("stress_stand.png");
    let (report, images) = unpack(
        server
            .analyze_stress(Parameters(AnalyzeStressRequest {
                part: Some("stand".into()),
                force_n: Some([0.0, 10.0, 0.0]),
                width: Some(640),
                height: Some(320),
                save_to_path: Some(saved.to_string_lossy().into_owned()),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(report["part"], "stand");
    assert_eq!(report["method"], anvil_core::STRESS_METHOD);
    assert_eq!(report["confidence"], "approximate");
    assert!(
        !report["assumptions"].as_array().unwrap().is_empty(),
        "{report}"
    );
    assert_eq!(report["support_source"], "bed_contact");
    assert!(!report["load_source"].as_str().unwrap().is_empty(), "{report}");
    assert!(report["max_stress_mpa"].as_f64().unwrap() > 0.1, "{report}");
    assert!(report["safety_factor"].as_f64().unwrap() > 1.0, "{report}");
    assert!(
        report["layer_safety_factor"].as_f64().unwrap() > 0.5,
        "{report}"
    );
    assert!(report["max_deflection_mm"].as_f64().unwrap() > 0.0, "{report}");
    assert!(report["max_layer_shear_mpa"].as_f64().is_some(), "{report}");
    assert_eq!(images.len(), 1);
    assert_eq!(images[0].size, [640, 320]);
    assert!(saved.is_file());

    // Custom min_safety_factor raises the warning threshold and is echoed in the report.
    let strict = json(
        server
            .analyze_stress(Parameters(AnalyzeStressRequest {
                part: Some("stand".into()),
                force_n: Some([0.0, 10.0, 0.0]),
                min_safety_factor: Some(50.0),
                render_heatmap: Some(false),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(strict["min_safety_factor"], 50.0);
    assert!(
        strict["warnings"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| w.as_str().unwrap_or("").contains("50")),
        "{strict}"
    );

    let bad_sf = error(
        server
            .analyze_stress(Parameters(AnalyzeStressRequest {
                part: Some("stand".into()),
                force_n: Some([0.0, 10.0, 0.0]),
                min_safety_factor: Some(0.0),
                render_heatmap: Some(false),
                ..Default::default()
            }))
            .await,
    );
    assert!(bad_sf.contains("min_safety_factor"), "{bad_sf}");

    // Error cases: unknown part and zero force.
    let err = error(
        server
            .analyze_stress(Parameters(AnalyzeStressRequest {
                part: Some("missing".into()),
                force_n: Some([1.0, 0.0, 0.0]),
                render_heatmap: Some(false),
                ..Default::default()
            }))
            .await,
    );
    assert!(err.contains("missing"), "{err}");

    let err = error(
        server
            .analyze_stress(Parameters(AnalyzeStressRequest {
                part: Some("stand".into()),
                force_n: Some([0.0, 0.0, 0.0]),
                render_heatmap: Some(false),
                ..Default::default()
            }))
            .await,
    );
    assert!(err.contains("force"), "{err}");
}

#[tokio::test]
async fn get_build_guide_handles_auto_and_explicit_bom_steps() {
    // Auto-generated steps on meshing_gears.js
    let server = loaded(MESHING_GEARS).await;
    let md_path = output_path("gears_guide.md");
    let png_path = output_path("gears_steps.png");
    let (guide, images) = unpack(
        server
            .get_build_guide(Parameters(GetBuildGuideRequest {
                render_steps: Some(true),
                width: Some(640),
                height: Some(480),
                save_markdown_to: Some(md_path.to_string_lossy().into_owned()),
                save_image_to: Some(png_path.to_string_lossy().into_owned()),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(guide["printed_parts"].as_array().unwrap().len(), 3);
    assert_eq!(guide["steps"].as_array().unwrap().len(), 3);
    assert!(guide["markdown"].as_str().unwrap().contains("base_plate"));
    assert_eq!(images.len(), 1);
    assert_eq!(images[0].size, [640, 480]);
    assert!(md_path.is_file());
    assert!(png_path.is_file());

    // Explicit BOM + steps + props
    let scripted = r#"
const base = box(60, 40, 6);
const bearing = props.bearing608().translate(0, 0, 6);
assembly("spinner")
  .part("base", base, { fixed: true })
  .part("bearing_holder", cylinder(13, 8).sub(cylinder(11, 10)).translate(0, 0, 6))
  .payload("bearing", bearing, { mass_g: 12 })
  .bom("608ZZ Bearing", 1, { spec: "8x22x7 mm" })
  .bom("M3x12 SHCS", 2, { spec: "ISO 4762", notes: "mounts base" })
  .step("Prepare base", { parts: ["base"], instruction: "Place base flat on bench." })
  .step("Press bearing collar", {
    parts: ["bearing_holder"],
    hardware: ["1x 608ZZ Bearing"],
    instruction: "Press the 608ZZ bearing into the holder and glue onto the base.",
  });
"#;
    let server = loaded(scripted).await;
    let (guide, images) = unpack(
        server
            .get_build_guide(Parameters(GetBuildGuideRequest {
                render_steps: Some(true),
                width: Some(640),
                height: Some(320),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(guide["hardware_bom"].as_array().unwrap().len(), 2);
    assert_eq!(guide["steps"].as_array().unwrap().len(), 2);
    assert_eq!(guide["steps"][1]["title"], "Press bearing collar");
    assert!(
        guide["markdown"]
            .as_str()
            .unwrap()
            .contains("608ZZ Bearing")
    );
    assert_eq!(images.len(), 1);
    assert_eq!(images[0].size, [640, 320]);

    // Reject non-.md markdown path.
    let err = error(
        server
            .get_build_guide(Parameters(GetBuildGuideRequest {
                render_steps: Some(false),
                save_markdown_to: Some("guide.txt".into()),
                ..Default::default()
            }))
            .await,
    );
    assert!(err.contains("Markdown"), "{err}");
}

#[tokio::test]
async fn export_model_print_layout_auto_orients_tilted_plate_flat_onto_z0() {
    let script = r#"
const tilted = box(40, 20, 4, { centered: true }).rotate(35, 0, 0).translate(0, 0, 25);
const prop = box(10, 10, 6, { centered: true }).translate(0, 0, 40);
assembly("tilted_plate")
  .part("plate", tilted)
  .payload("prop", prop, { mass_g: 20 });
"#;
    let server = loaded(script).await;

    // Default print layout auto-orients the 4 mm thick tilted plate flat onto Z = 0..4.
    let auto_path = output_path("tilted_auto.stl");
    let auto_res = json(
        server
            .export_model(Parameters(ExportModelRequest {
                path: auto_path.to_str().unwrap().into(),
                format: Some(ExportFormat::Stl),
                layout: Some(ExportLayout::Print),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(auto_res["layout"], "print");
    assert_eq!(auto_res["auto_orient"], true);
    let [_, _, [min_z, max_z]] = stl_extents(&std::fs::read(&auto_path).unwrap());
    assert!(min_z.abs() < 1e-2, "expected min_z = 0, got {min_z}");
    assert!(
        (max_z - 4.0).abs() < 0.2,
        "expected tilted plate auto-oriented flat to height 4 mm, got {max_z}"
    );

    // Explicit auto_orient: false drops the tilted plate without rotating it flat.
    let raw_path = output_path("tilted_no_orient.stl");
    let raw_res = json(
        server
            .export_model(Parameters(ExportModelRequest {
                path: raw_path.to_str().unwrap().into(),
                format: Some(ExportFormat::Stl),
                layout: Some(ExportLayout::Print),
                auto_orient: Some(false),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(raw_res["auto_orient"], false);
    let [_, _, [raw_min_z, raw_max_z]] = stl_extents(&std::fs::read(&raw_path).unwrap());
    assert!(raw_min_z.abs() < 1e-2, "expected min_z = 0, got {raw_min_z}");
    assert!(
        raw_max_z > 12.0,
        "expected unoriented tilted plate to stay tall (> 12 mm), got {raw_max_z}"
    );

    // Including payloads keeps the printable plate rotated flat and packs the payload alongside.
    let payload_path = output_path("tilted_with_payload.stl");
    let payload_res = json(
        server
            .export_model(Parameters(ExportModelRequest {
                path: payload_path.to_str().unwrap().into(),
                format: Some(ExportFormat::Stl),
                include_payloads: Some(true),
                layout: Some(ExportLayout::Print),
                part_spacing_mm: Some(6.0),
                auto_orient: Some(true),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(payload_res["part_count"], 2);
    assert_eq!(payload_res["auto_orient"], true);
    let [[min_x, max_x], [min_y, max_y], [p_min_z, p_max_z]] =
        stl_extents(&std::fs::read(&payload_path).unwrap());
    assert!(p_min_z.abs() < 1e-2, "expected min_z = 0, got {p_min_z}");
    assert!(
        (p_max_z - 6.0).abs() < 0.2,
        "expected flat plate (4 mm) + payload (6 mm) max_z = 6 mm, got {p_max_z}"
    );
    assert!(
        (max_x - min_x) >= 40.0 + 10.0 + 5.5 || (max_y - min_y) >= 20.0 + 10.0 + 5.5,
        "expected plate and payload packed side-by-side"
    );
}

#[tokio::test]
async fn analyze_stress_supports_resolution_ghost_hide_opacity_and_colorbar() {
    let script = r##"
assembly("shrouded_bracket")
  .part("bracket", box(10, 40, 10).translate(-5, 0, 0), { color: "#808080" })
  .part("cover", box(50, 50, 30).translate(-25, -5, -1), { color: "#ff00ff" })
  .part("side_block", box(12, 12, 12).translate(30, 0, 0), { color: "#00ff00" });
"##;
    let server = loaded(script).await;

    let (fast_report, fast_images) = unpack(
        server
            .analyze_stress(Parameters(AnalyzeStressRequest {
                part: Some("bracket".into()),
                force_n: Some([0.0, 0.0, -15.0]),
                support: Some(anvil_core::SupportMode::MinY),
                resolution: Some(StressResolution::Fast),
                width: Some(640),
                height: Some(320),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(fast_report["part"], "bracket");
    assert!(fast_report["max_stress_mpa"].as_f64().unwrap() > 0.1);
    assert_eq!(fast_images[0].size, [640, 320]);

    // Bottom 28 px legend strip contains blue, green and red stops of the 5-stop colorbar.
    let strip = fast_images[0].crop([0, 320 - 28], [640, 28]);
    let blue_px = strip
        .iter()
        .filter(|[r, g, b]| *b > 140 && *r < 70 && *g < 110)
        .count();
    let green_px = strip
        .iter()
        .filter(|[r, g, b]| *g > 200 && *r > 130 && *b < 80)
        .count();
    let red_px = strip
        .iter()
        .filter(|[r, g, b]| *r > 210 && *g < 60 && *b < 60)
        .count();
    assert!(
        blue_px > 20 && green_px > 20 && red_px > 20,
        "expected 5-stop colorbar stops in bottom strip, got blue={blue_px}, green={green_px}, red={red_px}"
    );

    let (fine_report, ghost_images) = unpack(
        server
            .analyze_stress(Parameters(AnalyzeStressRequest {
                part: Some("bracket".into()),
                force_n: Some([0.0, 0.0, -15.0]),
                support: Some(anvil_core::SupportMode::MinY),
                resolution: Some(StressResolution::Fine),
                ghost_parts: Some(vec!["cover".into()]),
                width: Some(640),
                height: Some(320),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(fine_report["part"], "bracket");
    assert!(fine_report["max_stress_mpa"].as_f64().unwrap() > 0.1);

    let (_, hide_images) = unpack(
        server
            .analyze_stress(Parameters(AnalyzeStressRequest {
                part: Some("bracket".into()),
                force_n: Some([0.0, 0.0, -15.0]),
                support: Some(anvil_core::SupportMode::MinY),
                resolution: Some(StressResolution::Fast),
                hide_parts: Some(vec!["cover".into()]),
                width: Some(640),
                height: Some(320),
                ..Default::default()
            }))
            .await,
    );

    // Hiding the magenta cover removes magenta pixels compared to ghosting it, and auto-ghosting
    // ghosts side_block unlike explicit ghost_parts: ["cover"] which leaves side_block solid.
    let magenta = |png: &Png| {
        png.crop([0, 0], [640, 292])
            .into_iter()
            .filter(|[r, g, b]| *r as i32 > *g as i32 + 20 && *b as i32 > *g as i32 + 20)
            .count()
    };
    assert!(
        magenta(&ghost_images[0]) > magenta(&hide_images[0]) + 100,
        "expected ghosted cover ({}) to tint more pixels than hidden cover ({})",
        magenta(&ghost_images[0]),
        magenta(&hide_images[0])
    );
    assert_ne!(
        fast_images[0].pixels, ghost_images[0].pixels,
        "auto-ghosting and explicit ghost_parts should produce distinct renders"
    );
}

#[tokio::test]
async fn get_build_guide_honors_step_camera_view_and_part_motion() {
    // Stacked red-top / blue-bottom block so "top" sees red and "bottom" sees blue.
    let script = r##"
assembly("view_and_motion")
  .part("bottom_layer", box(40, 40, 6, { centered: true }).translate(0, 0, 3), { color: "#0000ff" })
  .part("top_layer", box(40, 40, 6, { centered: true }).translate(0, 0, 9), { color: "#ff0000" })
  .step("Inspect top", {
    parts: ["bottom_layer", "top_layer"],
    instruction: "Look from above.",
    view: "top",
  })
  .step("Inspect bottom", {
    parts: ["bottom_layer", "top_layer"],
    instruction: "Look from below.",
    view: "bottom",
  })
  .step("Tilt and offset", {
    parts: ["top_layer"],
    instruction: "Shift the top layer aside.",
    view: { yaw_deg: 45, pitch_deg: 25 },
    part_motion: {
      top_layer: { to_offset_mm: [30, 0, 0], to_rot_deg: [0, 25, 0], pivot_mm: [0, 0, 9] },
      bottom_layer: { opacity: 0.5 },
    },
  });
"##;
    let server = loaded(script).await;
    let (guide, images) = unpack(
        server
            .get_build_guide(Parameters(GetBuildGuideRequest {
                render_steps: Some(true),
                width: Some(640),
                height: Some(480),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(guide["steps"].as_array().unwrap().len(), 3);
    assert_eq!(images.len(), 1);
    assert_eq!(images[0].size, [640, 480]);

    // 3 steps -> 2x2 grid: cell 0 is top-left ("top" view), cell 1 is top-right ("bottom" view).
    let step1 = images[0].crop([0, 0], [319, 239]);
    let step2 = images[0].crop([321, 0], [319, 239]);
    assert_ne!(step1, step2, "per-step top and bottom views must differ");

    let red_count = |pixels: &[[u8; 3]]| {
        pixels
            .iter()
            .filter(|[r, g, b]| *r as i32 > *b as i32 + 80 && *r as i32 > *g as i32 + 50)
            .count()
    };
    let blue_count = |pixels: &[[u8; 3]]| {
        pixels
            .iter()
            .filter(|[r, g, b]| *b as i32 > *r as i32 + 80 && *b as i32 > *g as i32 + 50)
            .count()
    };
    assert!(
        red_count(&step1) > blue_count(&step1) + 500,
        "step 1 (top view) should be dominated by red top_layer (red={}, blue={})",
        red_count(&step1),
        blue_count(&step1)
    );
    assert!(
        blue_count(&step2) > red_count(&step2) + 500,
        "step 2 (bottom view) should be dominated by blue bottom_layer (red={}, blue={})",
        red_count(&step2),
        blue_count(&step2)
    );

    // Verify part_motion visibly moves a part compared to the same step without part_motion.
    let base_motion_script = r##"
assembly("motion_check")
  .part("p", box(20, 20, 10, { centered: true }).translate(0, 0, 5), { color: "#ff0000" })
  .step("Still", { parts: ["p"], instruction: "Still.", view: "top" })
  .step("Moved", {
    parts: ["p"],
    instruction: "Moved.",
    view: "top",
    part_motion: { p: { to_offset_mm: [25, 0, 0], to_rot_deg: [0, 0, 45] } },
  });
"##;
    set_script(&server, base_motion_script).await;
    let (_, motion_images) = unpack(
        server
            .get_build_guide(Parameters(GetBuildGuideRequest {
                render_steps: Some(true),
                width: Some(640),
                height: Some(240),
                ..Default::default()
            }))
            .await,
    );
    // Compare interior regions excluding the top-left "STEP 1"/"STEP 2" label plate.
    let still_body = motion_images[0].crop([0, 40], [319, 200]);
    let moved_body = motion_images[0].crop([321, 40], [319, 200]);
    assert_ne!(
        still_body, moved_body,
        "part_motion offset/rotation must visibly change the rendered step cell"
    );
}

/// A cantilever whose `lift` param moves it up, with cases and tests that stage it.
const STAGED: &str = r##"
const lift = param("lift", 0, { min: 0, max: 40 });
const design = assembly("staged")
  .part("beam", box(60, 10, 10).translate(0, 0, lift), { color: "#808080" })
  .part("cover", box(10, 10, 10).translate(0, 30, 0))
  .stress("press", { part: "beam", force_n: [0, 0, -10], support: "min_x", resolution: "fast" })
  .stress("lifted", {
    part: "beam", force_n: [0, 0, -20], support: "min_x", resolution: "fast",
    hide_parts: ["cover"], params: { lift: 30 },
  })
  .test("lifted_rest", { duration_s: 0.1, ground_plane: false, gravity: false, params: { lift: 30 } })
  .test("rest", { duration_s: 0.1, ground_plane: false, gravity: false });
if (lift < 35) {
  design
    .stress("vanishing", { part: "beam", force_n: [0, 0, -1], params: { lift: 40 } })
    .test("vanishing", { duration_s: 0.1, params: { lift: 40 } });
}
"##;

fn number(value: &Value) -> f64 {
    value
        .as_f64()
        .unwrap_or_else(|| panic!("{value} is not a number"))
}

async fn stress(server: &AnvilMcpServer, request: AnalyzeStressRequest) -> Value {
    let request = AnalyzeStressRequest {
        render_heatmap: Some(false),
        ..request
    };
    json(server.analyze_stress(Parameters(request)).await)
}

#[tokio::test]
async fn design_summaries_list_the_stress_cases() {
    let server = server(None);
    let expected = ["press", "lifted", "vanishing"];
    let design = set_script(&server, STAGED).await;
    assert_eq!(names(&design["stress_cases"]), expected);
    let case = &design["stress_cases"][1];
    assert_eq!(case["load"]["part"], "beam");
    assert_eq!(case["load"]["force_n"], json!([0.0, 0.0, -20.0]));
    assert_eq!(case["params"], json!({ "lift": 30.0 }));
    let state = json(server.get_state(defaults()).await);
    assert_eq!(names(&state["assembly"]["stress_cases"]), expected);

    let request = UpdateParamsRequest {
        params: [("lift".to_string(), 38.0)].into(),
        reset_others: None,
    };
    let lifted = json(server.update_params(Parameters(request)).await);
    assert_eq!(names(&lifted["stress_cases"]), ["press", "lifted"]);
}

#[tokio::test]
async fn analyze_stress_runs_declared_cases_with_overrides() {
    let server = loaded(STAGED).await;
    let first = stress(&server, Default::default()).await;
    assert_eq!(first["stress_name"], "press");
    assert_eq!(first["part"], "beam");
    assert_eq!(first["force_n"], json!([0.0, 0.0, -10.0]));
    assert!(first.get("params_applied").is_none());
    let named = AnalyzeStressRequest {
        stress_name: Some("press".into()),
        ..Default::default()
    };
    assert_eq!(stress(&server, named.clone()).await, first);

    // Given fields replace those of the case, and the others stay.
    let stronger = AnalyzeStressRequest {
        force_n: Some([0.0, 0.0, -20.0]),
        ..named.clone()
    };
    let stronger = stress(&server, stronger).await;
    assert_eq!(stronger["stress_name"], "press");
    assert_eq!(stronger["support_point_mm"], first["support_point_mm"]);
    let ratio = number(&stronger["max_stress_mpa"]) / number(&first["max_stress_mpa"]);
    assert!((ratio - 2.0).abs() < 0.01, "{ratio}");
    let other_part = AnalyzeStressRequest {
        part: Some("cover".into()),
        ..named.clone()
    };
    assert_eq!(stress(&server, other_part).await["part"], "cover");
    let moved = AnalyzeStressRequest {
        point_mm: Some([30.0, 5.0, 10.0]),
        layer_normal: Some([1.0, 0.0, 0.0]),
        ..Default::default()
    };
    let moved = stress(&server, moved).await;
    assert_eq!(moved["stress_name"], "press");
    assert_eq!(moved["load_point_mm"], json!([30.0, 5.0, 10.0]));
    assert_eq!(moved["layer_normal"], json!([1.0, 0.0, 0.0]));
    assert!(
        number(&moved["max_layer_peel_mpa"]) > number(&first["max_layer_peel_mpa"]) + 0.5,
        "layer_normal along beam axis should see bending tension across print layers: {moved}"
    );
    assert!(
        number(&moved["layer_safety_factor"]) < number(&first["layer_safety_factor"]),
        "layer_safety_factor should drop when bending pulls print layers apart: {moved}"
    );

    // A load of its own ignores the cases.
    let own = AnalyzeStressRequest {
        part: Some("beam".into()),
        force_n: Some([0.0, 5.0, 0.0]),
        ..Default::default()
    };
    assert!(stress(&server, own).await.get("stress_name").is_none());

    let failure = async |request| error(server.analyze_stress(Parameters(request)).await);
    let unknown = failure(AnalyzeStressRequest {
        stress_name: Some("pull".into()),
        ..Default::default()
    });
    let unknown = unknown.await;
    assert!(
        unknown.contains("pull") && unknown.contains("lifted"),
        "{unknown}"
    );
    let half = failure(AnalyzeStressRequest {
        part: Some("beam".into()),
        ..Default::default()
    });
    let half = half.await;
    assert!(
        half.contains("force_n") && half.contains("stress_name"),
        "{half}"
    );
    let flat = failure(AnalyzeStressRequest {
        layer_normal: Some([0.0; 3]),
        ..Default::default()
    });
    assert!(flat.await.contains("layer_normal"));

    set_script(&server, PLATE).await;
    let none = error(server.analyze_stress(defaults()).await);
    assert!(
        none.contains("force_n") && none.contains("stress_name"),
        "{none}"
    );
}

#[tokio::test]
async fn case_params_stage_the_design_without_changing_it() {
    let server = loaded(STAGED).await;
    let request = AnalyzeStressRequest {
        stress_name: Some("lifted".into()),
        width: Some(400),
        ..Default::default()
    };
    let (lifted, images) = unpack(server.analyze_stress(Parameters(request)).await);
    assert_eq!(lifted["params_applied"], json!({ "lift": 30.0 }));
    assert_eq!(lifted["bridge_synced"], false);
    assert!(lifted.get("heatmap_error").is_none(), "{lifted}");
    assert_eq!(images.len(), 1);
    let base = stress(&server, Default::default()).await;
    let height = |report: &Value| number(&report["support_point_mm"][2]);
    assert!((height(&lifted) - height(&base) - 30.0).abs() < 0.1);

    // The first test is staged as well, and its motion starts from the staged pose.
    let request = RunSimulationRequest {
        width: Some(400),
        ..Default::default()
    };
    let (sim, images) = unpack(server.run_simulation(Parameters(request.clone())).await);
    assert_eq!(sim["test_name"], "lifted_rest");
    assert_eq!(sim["params_applied"], json!({ "lift": 30.0 }));
    assert_eq!(sim["bridge_synced"], false);
    assert!(sim.get("keyframe_error").is_none(), "{sim}");
    let plain = RunSimulationRequest {
        test_name: Some("rest".into()),
        ..request
    };
    let (plain, plain_images) = unpack(server.run_simulation(Parameters(plain)).await);
    assert!(plain.get("params_applied").is_none());
    assert_ne!(images[0].pixels, plain_images[0].pixels);

    let state = json(server.get_state(defaults()).await);
    assert_eq!(state["params"], json!({}));
    assert_eq!(number(&param(&state["assembly"], "lift")["value"]), 0.0);
    assert_eq!(state["last_simulation"]["test_name"], "rest");

    let request = RunSimulationRequest {
        test_name: Some("vanishing".into()),
        ..Default::default()
    };
    let message = error(server.run_simulation(Parameters(request)).await);
    assert!(
        message.contains("no longer declares test 'vanishing'"),
        "{message}"
    );
    let request = AnalyzeStressRequest {
        stress_name: Some("vanishing".into()),
        ..Default::default()
    };
    let message = error(server.analyze_stress(Parameters(request)).await);
    assert!(
        message.contains("no longer declares stress case 'vanishing'"),
        "{message}"
    );
}

#[tokio::test]
async fn override_tests_apply_their_own_params() {
    let server = loaded(STAGED).await;
    let simulate = async |name: &str, value: f64| {
        let request = RunSimulationRequest {
            override_test: Some(SimTestDef {
                name: "own".into(),
                duration_s: 0.1,
                params: [(name.to_string(), value)].into(),
                ..Default::default()
            }),
            render_keyframes: Some(false),
            ..Default::default()
        };
        server.run_simulation(Parameters(request)).await
    };
    let sim = json(simulate("lift", 10.0).await);
    assert_eq!(sim["params_applied"], json!({ "lift": 10.0 }));
    assert!(error(simulate("lfit", 10.0).await).contains("lfit"));
}

#[tokio::test]
async fn limited_case_params_are_reported_as_applied() {
    let script = r#"
const len = param("len", 40, { min: 20, max: 60 });
assembly("limited")
  .part("beam", box(len, 10, 10))
  .stress("long", {
    part: "beam", force_n: [0, 0, -10], support: "min_x", resolution: "fast",
    params: { len: 500 },
  })
  .test("long", { duration_s: 0.1, params: { len: 500 } });
"#;
    let server = loaded(script).await;
    let limited = "'len' was set to 500 but is limited to 60";
    let check = async || {
        let report = stress(&server, Default::default()).await;
        let request = RunSimulationRequest {
            render_keyframes: Some(false),
            ..Default::default()
        };
        let sim = json(server.run_simulation(Parameters(request)).await);
        for result in [&report, &sim] {
            assert_eq!(result["params_applied"], json!({ "len": 60.0 }));
            let warnings = result["warnings"].as_array().unwrap();
            let count = warnings.iter().filter(|w| **w == json!(limited)).count();
            assert_eq!(count, 1, "{warnings:?}");
        }
        assert!(number(&report["load_point_mm"][0]) > 50.0, "{report}");
    };
    check().await;

    // The same holds when the current design already is at the limit.
    let request = UpdateParamsRequest {
        params: [("len".to_string(), 60.0)].into(),
        reset_others: None,
    };
    json(server.update_params(Parameters(request)).await);
    check().await;
}

#[tokio::test]
async fn printability_auto_orient_checks_the_best_print_pose() {
    let script = r#"
const tilted = box(40, 20, 4, { centered: true }).rotate(35, 0, 0).translate(0, 0, 25);
assembly("tilted_plate").part("plate", tilted);
"#;
    let server = loaded(script).await;
    let analyze = async |auto_orient| {
        let request = AnalyzePrintabilityRequest {
            auto_orient,
            ..Default::default()
        };
        unpack(server.analyze_printability(Parameters(request)).await)
    };
    let (designed, designed_images) = analyze(None).await;
    let (oriented, oriented_images) = analyze(Some(true)).await;
    assert_eq!(designed["auto_orient"], false);
    assert_eq!(oriented["auto_orient"], true);
    let part = |report: &Value, key: &str| number(&report["parts"][0][key]);
    assert!(part(&designed, "overhang_area_mm2") > 500.0, "{designed}");
    assert!(part(&oriented, "overhang_area_mm2") < 1.0, "{oriented}");
    assert!((number(&oriented["parts"][0]["size_mm"][2]) - 4.0).abs() < 0.1);
    // The image is colored for the analyzed pose, so nothing is marked once the plate lies flat.
    let hot = |images: &[Png]| images[0].count(|r, _, b| r > 150 && r > b + 100);
    let (before, after) = (hot(&designed_images), hot(&oriented_images));
    assert!(
        before > 2000 && after < 200,
        "{before} and {after} marked pixels"
    );
}

#[tokio::test]
async fn build_guide_shows_steps_in_progress() {
    let script = r##"
assembly("moving")
  .part("base", box(40, 40, 6, { centered: true }).translate(0, 0, 3), { color: "#808080" })
  .part("lid", box(40, 40, 6, { centered: true }).translate(0, 0, 9), { color: "#ff0000" })
  .step("Base", { parts: ["base"], instruction: "Place it.", part_motion: { base: {} } })
  .step("Lid", {
    parts: ["lid"],
    instruction: "Lower it.",
    part_motion: { lid: { from_offset_mm: [0, 0, 60], from_rot_deg: [0, 40, 0] } },
  });
"##;
    let server = loaded(script).await;
    let guide = async |step_progress, render_steps| {
        let request = GetBuildGuideRequest {
            step_progress,
            render_steps: Some(render_steps),
            width: Some(640),
            height: Some(320),
            view: Some("front".into()),
            ..Default::default()
        };
        server.get_build_guide(Parameters(request)).await
    };
    let (seated, seated_images) = unpack(guide(None, true).await);
    let (moving, moving_images) = unpack(guide(Some(0.5), true).await);
    assert_eq!(seated["steps_image"]["step_progress"], 1.0);
    assert_eq!(moving["steps_image"]["step_progress"], 0.5);
    assert_eq!(moving_images[0].size, [640, 320]);
    assert_ne!(seated_images[0].pixels, moving_images[0].pixels);
    let (_, explicit) = unpack(guide(Some(1.0), true).await);
    assert_eq!(explicit[0].pixels, seated_images[0].pixels);

    // Only the lid still travels halfway through, so only its cell has a guide.
    let guides = |png: &Png, x: u32| {
        let cell = png.crop([x, 30], [319, 290]);
        cell.iter().filter(|p| **p == [56, 189, 248]).count()
    };
    assert_eq!(
        guides(&seated_images[0], 0) + guides(&seated_images[0], 321),
        0
    );
    assert_eq!(guides(&moving_images[0], 0), 0);
    assert!(guides(&moving_images[0], 321) > 30);

    for bad in [-0.1, 1.5, f32::NAN] {
        for render_steps in [true, false] {
            let message = error(guide(Some(bad), render_steps).await);
            assert!(message.contains("step_progress"), "{message}");
        }
    }
}

#[tokio::test]
async fn build_guide_frames_moving_payloads() {
    let script = r##"
assembly("case")
  .part("case", box(30, 30, 10, { centered: true }).translate(0, 0, 5), { color: "#808080" })
  .payload("phone", box(20, 20, 20, { centered: true }).translate(0, 0, 20), { color: "#ff0000" })
  .step("Case", { parts: ["case"], instruction: "Place it.", part_motion: { case: {} } })
  .step("Phone", {
    parts: ["case", "phone"],
    instruction: "Drop it in.",
    part_motion: { case: {}, phone: { from_offset_mm: [400, 0, 0] } },
  });
"##;
    let server = loaded(script).await;
    let cell = async |step_progress| {
        let request = GetBuildGuideRequest {
            step_progress: Some(step_progress),
            width: Some(642),
            height: Some(320),
            view: Some("front".into()),
            orthographic: Some(true),
            ..Default::default()
        };
        let (guide, images) = unpack(server.get_build_guide(Parameters(request)).await);
        assert!(guide.get("steps_image_error").is_none(), "{guide}");
        images[0].crop([322, 0], [320, 320])
    };
    let is_guide = |pixel: [u8; 3]| pixel == [56, 189, 248];
    // Columns with much red, which the thin axes do not have.
    let phone_columns = |cell: &[[u8; 3]]| -> Vec<usize> {
        let is_red = |[r, g, b]: [u8; 3]| i32::from(r) > i32::from(g.max(b)) + 60;
        let reds = |x: &usize| cell.iter().skip(*x).step_by(320).filter(|p| is_red(**p));
        (0..320).filter(|x| reds(x).count() > 10).collect()
    };

    // The phone is shown whole, to the right of the case, with a guide back to its seat.
    let moving = cell(0.5).await;
    let columns = phone_columns(&moving);
    let (left, right) = (columns[0], columns[columns.len() - 1]);
    assert!(left > 160 && right < 318, "{left}..{right}");
    assert!(right - left > 15, "{left}..{right}");
    assert!(moving.iter().any(|&pixel| is_guide(pixel)));

    // Close to its seat, the phone still has 2 mm to go, but no guide is drawn.
    let seated = cell(0.995).await;
    assert!(!phone_columns(&seated).is_empty());
    assert!(!seated.iter().any(|&pixel| is_guide(pixel)));
}

#[tokio::test]
async fn build_guide_lines_from_behind_the_camera_stay_visible() {
    let script = r##"
assembly("close_up")
  .part("pin", box(4, 4, 4, { centered: true }), { color: "#808080" })
  .step("Pin", {
    parts: ["pin"],
    instruction: "Insert it.",
    view: { eye: [0, -60, 0], target: [0, 0, 0] },
    part_motion: { pin: { from_offset_mm: [40, -300, 0] } },
  });
"##;
    let server = loaded(script).await;
    let request = GetBuildGuideRequest {
        step_progress: Some(0.0),
        width: Some(320),
        height: Some(320),
        ..Default::default()
    };
    let (_, images) = unpack(server.get_build_guide(Parameters(request)).await);
    // From the seat in the center, the line leaves the image on the right.
    let guide = |x| {
        let column = images[0].crop([x, 150], [20, 20]);
        column.contains(&[56, 189, 248])
    };
    assert!(guide(180) && guide(300));
    assert!(!guide(100));
}

/// A slider whose scenes stage it, with a view that follows it in `close`.
const SCENES: &str = r##"
const lift = param("lift", 0, { min: 0, max: 40 });
const design = assembly("slider")
  .part("block", box(30, 20, 10).translate(0, 0, lift), { color: "#ff0000" })
  .part("post", box(5, 5, 50).translate(40, 0, 0), { color: "#808080" })
  .scene("front", { view: "front", ground_plane: false })
  .scene("angled", { view: { yaw_deg: 30, pitch_deg: 25 } })
  .scene("close", {
    params: { lift: 30 }, ground_plane: false,
    view: { eye: [15, -90, 5 + lift], target: [15, 10, 5 + lift] },
  })
  .scene("beyond", { params: { lift: 90 } });
if (lift < 35) design.scene("vanishing", { params: { lift: 38 } });
"##;

fn preview(scene: &str) -> RenderViewsRequest {
    RenderViewsRequest {
        scene_name: Some(scene.into()),
        width: Some(320),
        ..Default::default()
    }
}

async fn render(server: &AnvilMcpServer, request: RenderViewsRequest) -> (Value, Png) {
    let (json, mut images) = unpack(server.render_views(Parameters(request)).await);
    assert_eq!(images.len(), 1);
    (json, images.remove(0))
}

#[tokio::test]
async fn scene_previews_use_every_kind_of_view() {
    let server = loaded(SCENES).await;
    let plain = |request: RenderViewsRequest| RenderViewsRequest {
        width: Some(320),
        ..request
    };

    let (json, front) = render(&server, preview("front")).await;
    assert_eq!(json["scene_name"], "front");
    assert_eq!(json["images"][0]["views"], json!(["front"]));
    assert!(json.get("params_applied").is_none() && json.get("warnings").is_none());
    let expected = plain(RenderViewsRequest {
        views: Some(vec!["front".into()]),
        show_grid: Some(false),
        ..Default::default()
    });
    let (json, expected) = render(&server, expected).await;
    assert!(json.get("scene_name").is_none());
    assert!(front.pixels == expected.pixels);

    // The camera angles frame the parts that are shown.
    let red = |png: &Png| png.count(|r, _, b| r > b + 80);
    let (json, angled) = render(&server, preview("angled")).await;
    assert_eq!(json["images"][0]["views"], json!(["custom"]));
    let alone = RenderViewsRequest {
        hidden_parts: Some(vec!["post".into()]),
        ..preview("angled")
    };
    let (_, alone) = render(&server, alone).await;
    assert!(red(&angled) > 500 && red(&alone) > 2 * red(&angled));
    let orthographic = RenderViewsRequest {
        orthographic: Some(true),
        ..preview("angled")
    };
    assert!(render(&server, orthographic).await.1.pixels != angled.pixels);

    // The eye and target are those of the staged design.
    let (json, close) = render(&server, preview("close")).await;
    assert_eq!(json["images"][0]["views"], json!(["custom"]));
    let request = UpdateParamsRequest {
        params: [("lift".to_string(), 30.0)].into(),
        reset_others: None,
    };
    common::json(server.update_params(Parameters(request)).await);
    let expected = plain(RenderViewsRequest {
        custom_camera: Some(CustomCamera {
            eye: [15.0, -90.0, 35.0],
            target: [15.0, 10.0, 35.0],
        }),
        show_grid: Some(false),
        ..Default::default()
    });
    assert!(close.pixels == render(&server, expected).await.1.pixels);
}

#[tokio::test]
async fn scene_previews_stage_params_without_changing_the_design() {
    let server = loaded(SCENES).await;
    let (json, _) = render(&server, preview("close")).await;
    assert_eq!(json["params_applied"], json!({ "lift": 30.0 }));
    assert_eq!(json["bridge_synced"], false);
    assert!(json.get("warnings").is_none());

    // A scene without a view shows the usual contact sheet.
    let (json, _) = render(&server, preview("beyond")).await;
    assert_eq!(json["params_applied"], json!({ "lift": 40.0 }));
    assert_eq!(
        json["warnings"],
        json!(["'lift' was set to 90 but is limited to 40"])
    );
    let views = json!(["iso", "front", "right", "top"]);
    assert_eq!(json["images"][0]["views"], views);

    let state = common::json(server.get_state(defaults()).await);
    assert_eq!(state["params"], json!({}));
    assert_eq!(number(&param(&state["assembly"], "lift")["value"]), 0.0);
}

#[tokio::test]
async fn given_views_and_grid_replace_those_of_the_scene() {
    let server = loaded(SCENES).await;
    let views = RenderViewsRequest {
        views: Some(vec!["top".into()]),
        ..preview("front")
    };
    let (json, _) = render(&server, views).await;
    assert_eq!(json["images"][0]["views"], json!(["top"]));
    let (eye, target) = ([15.0, -120.0, 40.0], [15.0, 10.0, 5.0]);
    let camera = RenderViewsRequest {
        custom_camera: Some(CustomCamera { eye, target }),
        ..preview("front")
    };
    let (json, from_camera) = render(&server, camera.clone()).await;
    assert_eq!(json["images"][0]["views"], json!(["custom"]));

    // The grid follows the ground of the scene unless it is asked for.
    let with_grid = |scene: &str, show_grid| RenderViewsRequest {
        scene_name: Some(scene.into()),
        show_grid,
        ..camera.clone()
    };
    let (_, off) = render(&server, with_grid("front", Some(false))).await;
    let (_, on) = render(&server, with_grid("front", Some(true))).await;
    assert!(off.pixels != on.pixels);
    assert!(from_camera.pixels == off.pixels);
    let (_, grounded) = render(&server, with_grid("angled", None)).await;
    assert!(grounded.pixels == on.pixels);
    let (_, hidden) = render(&server, with_grid("angled", Some(false))).await;
    assert!(hidden.pixels == off.pixels);
}

#[tokio::test]
async fn scenes_that_cannot_be_previewed_are_explained() {
    let server = loaded(SCENES).await;
    let failure = async |scene| error(server.render_views(Parameters(preview(scene))).await);
    let unknown = failure("frnt").await;
    assert!(
        unknown.contains("no scene named 'frnt'") && unknown.contains("angled"),
        "{unknown}"
    );
    let vanishing = failure("vanishing").await;
    assert!(
        vanishing.contains("no longer declares scene 'vanishing'"),
        "{vanishing}"
    );
}

#[tokio::test]
async fn simulation_supports_completed_status_script_check_and_override_check() {
    let script = r#"
const maxTilt = param("max_tilt", 5.0, { min: 1, max: 30 });
const stand = box(60, 40, 6).translate(-30, -20, 0)
  .union(box(60, 6, 18).translate(-30, -20, 6))
  .union(box(60, 6, 18).translate(-30, 14, 6));
const brush = cylinder(5, 80, 24).translate(0, 0, -40).rotate(0, 90, 0);

assembly("brush_cradle")
  .part("stand", stand, { material: "PLA" })
  .payload("brush", brush, {
    mass_g: 15,
    at: [0, 0, 11.5],
    rot: [0, 0, 0],
    material: "PLA",
  })
  .test("exploratory", {
    duration_s: 0.6,
    gravity: true,
    ground_plane: true,
    check_interference: false,
    pushes: [{ target: "brush", point: [0, 0, 16.5], dir: [0, 1, 0], force_n: 0.4, start_s: 0.1, duration_s: 0.25 }],
  })
  .test("stand_stays_upright", {
    duration_s: 0.6,
    gravity: true,
    ground_plane: true,
    check_interference: false,
    pushes: [{ target: "brush", point: [0, 0, 16.5], dir: [0, 1, 0], force_n: 0.4, start_s: 0.1, duration_s: 0.25 }],
    check(res, params) {
      const s = res.parts.stand;
      const b = res.parts.brush;
      if (s.max_tilt_deg > params.max_tilt) {
        return `stand tilted ${s.max_tilt_deg.toFixed(1)} deg`;
      }
      if (b.total_rotation_deg < 20) {
        return `brush barely rolled (${b.total_rotation_deg.toFixed(1)} deg)`;
      }
      return true;
    },
  });
"#;
    let server = loaded(script).await;

    // Exploratory run without expect/check returns `completed` while reporting full roll telemetry.
    let exploratory = json(
        server
            .run_simulation(Parameters(RunSimulationRequest {
                test_name: Some("exploratory".into()),
                render_keyframes: Some(false),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(exploratory["status"], "completed", "{exploratory}");
    assert_eq!(exploratory["diverged"], false);
    assert!(exploratory["failures"].as_array().unwrap().is_empty());
    let brush = exploratory["part_summaries"]
        .as_array()
        .unwrap()
        .iter()
        .find(|p| p["name"] == "brush")
        .unwrap();
    assert!(
        brush["total_rotation_deg"].as_f64().unwrap() > 20.0,
        "expected brush to roll >20 deg, got {brush}"
    );

    // Script `check(res, params)` verifies both that the stand stayed upright and the brush rolled.
    let checked = json(
        server
            .run_simulation(Parameters(RunSimulationRequest {
                test_name: Some("stand_stays_upright".into()),
                render_keyframes: Some(false),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(checked["status"], "passed", "{checked}");
    assert!(checked["failures"].as_array().unwrap().is_empty());

    // `override_test.check` executes custom JS predicate and reports failures cleanly.
    let override_fail = json(
        server
            .run_simulation(Parameters(RunSimulationRequest {
                override_test: Some(SimTestDef {
                    name: "strict_override".into(),
                    duration_s: 0.3,
                    check_interference: false,
                    check: Some("(res, params) => res.parts.stand.max_tilt_deg < -1 ? true : `limit ${params.max_tilt}`".into()),
                    ..Default::default()
                }),
                render_keyframes: Some(false),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(override_fail["status"], "failed", "{override_fail}");
    assert_eq!(override_fail["failures"], json!(["limit 5"]));

    // Invalid `override_test.check` fails up front during validation before simulation runs.
    let bad_syntax = error(
        server
            .run_simulation(Parameters(RunSimulationRequest {
                override_test: Some(SimTestDef {
                    name: "bad_check".into(),
                    duration_s: 10.0,
                    check: Some("(res) => {".into()),
                    ..Default::default()
                }),
                render_keyframes: Some(false),
                ..Default::default()
            }))
            .await,
    );
    assert!(bad_syntax.contains("check"), "{bad_syntax}");
}

#[tokio::test]
async fn render_views_and_stress_validate_part_names_and_export_reports_packed_bounds() {
    let script = r#"
assembly("enclosed")
  .part("core", box(10, 10, 40).translate(-5, -5, 0), { print_up: [1, 0, 0] })
  .part("shell", box(160, 160, 160).translate(-80, -80, 0).subtract(box(140, 140, 140).translate(-70, -70, 10)))
  .part("bracket", box(12, 12, 12).translate(20, 0, 0))
  .payload("chip", box(8, 8, 4).translate(0, 20, 0));
"#;
    let server = loaded(script).await;

    // Misspelled part names in render_views fail fast with valid names listed.
    let err = error(
        server
            .render_views(Parameters(RenderViewsRequest {
                hidden_parts: Some(vec!["shel".into()]),
                ..Default::default()
            }))
            .await,
    );
    assert!(err.contains("hidden_parts") && err.contains("shel") && err.contains("shell"), "{err}");

    let err = error(
        server
            .render_views(Parameters(RenderViewsRequest {
                part_opacity: Some(std::collections::BTreeMap::from([("cor".into(), 0.2)])),
                ..Default::default()
            }))
            .await,
    );
    assert!(err.contains("part_opacity") && err.contains("cor") && err.contains("core"), "{err}");

    // Misspelled part names in analyze_stress fail before FEA.
    let err = error(
        server
            .analyze_stress(Parameters(AnalyzeStressRequest {
                part: Some("core".into()),
                force_n: Some([0.0, 5.0, 0.0]),
                hide_parts: Some(vec!["shel".into()]),
                render_heatmap: Some(false),
                ..Default::default()
            }))
            .await,
    );
    assert!(err.contains("hide_parts") && err.contains("shel"), "{err}");

    // Hiding the huge outer shell zooms the stress heatmap closely onto `core` (not framed by 160 mm shell).
    let (_, with_shell_hidden) = unpack(
        server
            .analyze_stress(Parameters(AnalyzeStressRequest {
                part: Some("core".into()),
                force_n: Some([0.0, 5.0, 0.0]),
                hide_parts: Some(vec!["shell".into()]),
                resolution: Some(StressResolution::Fast),
                width: Some(320),
                ..Default::default()
            }))
            .await,
    );
    let (_, with_shell_ghosted) = unpack(
        server
            .analyze_stress(Parameters(AnalyzeStressRequest {
                part: Some("core".into()),
                force_n: Some([0.0, 5.0, 0.0]),
                ghost_parts: Some(vec!["shell".into()]),
                resolution: Some(StressResolution::Fast),
                width: Some(320),
                ..Default::default()
            }))
            .await,
    );
    assert_ne!(
        with_shell_hidden[0].pixels, with_shell_ghosted[0].pixels,
        "hiding outer shell should frame closely on the stressed part"
    );

    // export_model honours print_up without double-rotation when include_payloads is true,
    // rejects invalid bed_size_mm/overhang_angle_deg, and reports exact packed_bounds_mm.
    let flat_script = r#"
assembly("flat_print_up")
  .part("bar", box(10, 10, 40).translate(-5, -5, 0), { print_up: [1, 0, 0] })
  .payload("chip", box(8, 8, 4).translate(0, 20, 0));
"#;
    let flat_server = loaded(flat_script).await;
    let path = output_path("flat_print_up.stl");
    let res = json(
        flat_server
            .export_model(Parameters(ExportModelRequest {
                path: path.to_str().unwrap().into(),
                format: Some(ExportFormat::Stl),
                include_payloads: Some(true),
                layout: Some(ExportLayout::Print),
                auto_orient: Some(true),
                bed_size_mm: Some([300.0, 300.0, 300.0]),
                overhang_angle_deg: Some(50.0),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(res["bed_size_mm"], json!([300.0, 300.0, 300.0]));
    let packed = &res["packed_bounds_mm"];
    let [[min_x, max_x], [min_y, max_y], [min_z, max_z]] =
        stl_extents(&std::fs::read(&path).unwrap());
    assert!(min_z.abs() < 1e-2, "expected min_z=0, got {min_z}");
    assert!(
        (max_z - 10.0).abs() < 0.2,
        "expected bar laid flat via print_up to height 10 mm (not 40 mm), got {max_z}"
    );
    assert!((packed["min"][0].as_f64().unwrap() - f64::from(min_x)).abs() < 0.05);
    assert!((packed["max"][0].as_f64().unwrap() - f64::from(max_x)).abs() < 0.05);
    assert!((packed["min"][1].as_f64().unwrap() - f64::from(min_y)).abs() < 0.05);
    assert!((packed["max"][1].as_f64().unwrap() - f64::from(max_y)).abs() < 0.05);
    assert!((packed["min"][2].as_f64().unwrap() - f64::from(min_z)).abs() < 0.05);
    assert!((packed["max"][2].as_f64().unwrap() - f64::from(max_z)).abs() < 0.05);

    let bad_bed = error(
        flat_server
            .export_model(Parameters(ExportModelRequest {
                path: output_path("bad_bed.stl").to_str().unwrap().into(),
                layout: Some(ExportLayout::Print),
                bed_size_mm: Some([0.0, 220.0, 220.0]),
                ..Default::default()
            }))
            .await,
    );
    assert!(bad_bed.contains("bed_size_mm"), "{bad_bed}");
}

#[tokio::test]
async fn topic_2_print_mode_and_simulation_transparency() {
    let script = r#"
assembly("pip_and_sim")
  .part("base", box(40, 40, 5), { fixed: true })
  .part("captive", box(10, 10, 10).translate(15, 15, 12))
  .joint({
    name: "slide",
    kind: "prismatic",
    parent: "base",
    child: "captive",
    anchor: [20, 20, 17],
    axis: [1, 0, 0],
    motor_velocity: 5,
    contacts: true,
  })
  .test("check_transparency", {
    duration_s: 0.4,
    gravity: false,
    clearance_samples: 10,
    check(res) {
      return (
        res.clearance_snapshots > 0 &&
        res.resolved.colliders.base === "convex_hull" &&
        Array.isArray(res.pair_clearances) &&
        res.resolved.ground_z_mm === 0
      );
    },
  });
"#;
    let server = loaded(script).await;

    // run_simulation returns resolved, pair_clearances, clearance_snapshots and check() reads them cleanly.
    let sim = json(
        server
            .run_simulation(Parameters(RunSimulationRequest {
                render_keyframes: Some(false),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(sim["status"], "passed", "{sim}");
    assert_eq!(sim["clearance_snapshots"].as_u64(), Some(10));
    assert_eq!(sim["resolved"]["colliders"]["base"], "convex_hull");
    assert_eq!(sim["resolved"]["default_motor_limits"], json!(["slide"]));
    assert!(sim["pair_clearances"].is_array());

    // measure also tags ClearancePair.relation consistently.
    let measured = json(
        server
            .measure(Parameters(MeasureRequest {
                part_a: Some("base".into()),
                part_b: Some("captive".into()),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(measured["clearance"]["relation"], "jointed", "{measured}");

    // analyze_printability supports print_mode: "in_place" and rejects in_place + auto_orient.
    let (pip, imgs) = unpack(
        server
            .analyze_printability(Parameters(AnalyzePrintabilityRequest {
                print_mode: Some(anvil_core::PrintMode::InPlace),
                render_heatmap: Some(true),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(imgs.len(), 1);
    assert_eq!(pip["print_mode"], "in_place");
    let captive = pip["parts"]
        .as_array()
        .unwrap()
        .iter()
        .find(|p| p["name"] == "captive")
        .unwrap();
    assert_eq!(captive["floating_parts"], true, "{captive}");
    assert_eq!(pip["clearances"][0]["relation"], "jointed");

    let conflict = error(
        server
            .analyze_printability(Parameters(AnalyzePrintabilityRequest {
                print_mode: Some(anvil_core::PrintMode::InPlace),
                auto_orient: Some(true),
                render_heatmap: Some(false),
                ..Default::default()
            }))
            .await,
    );
    assert!(conflict.contains("in_place") && conflict.contains("auto_orient"), "{conflict}");
}

#[tokio::test]
async fn topic4_console_steps_selector_and_transient_params_work() {
    let script = r#"
const len = param("len", 40, { min: 20, max: 120 });
console.log("len is", len);
assembly("t4_mcp")
  .part("base", box(len, 20, 6))
  .part("mid", box(20, 20, 6).translate(0, 0, 6))
  .part("top", box(10, 10, 6).translate(0, 0, 12))
  .scene("wide", { params: { len: 80 }, view: "iso" });
"#;
    let server = server(None);
    let loaded_summary = json(
        server
            .set_script(Parameters(SetScriptRequest {
                script: script.into(),
                params: None,
            }))
            .await,
    );
    assert_eq!(loaded_summary["console"], json!(["len is 40"]));

    // Transient params on measure leave the loaded design untouched and report clamp warnings.
    let measured = json(
        server
            .measure(Parameters(MeasureRequest {
                params: Some(ParamOverrides::from([("len".into(), 200.0)])),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(measured["params_applied"]["len"], json!(120.0));
    assert!((measured["bounds_mm"]["size"][0].as_f64().unwrap() - 120.0).abs() < 0.1);
    assert!(!measured["warnings"].as_array().unwrap().is_empty());

    // Loaded design still has len == 40.
    let base_measure = json(server.measure(defaults()).await);
    assert!((base_measure["bounds_mm"]["size"][0].as_f64().unwrap() - 40.0).abs() < 0.1);

    // Transient params on analyze_printability, render_views (standalone & layered on scene), export_model.
    let printed = json(
        server
            .analyze_printability(Parameters(AnalyzePrintabilityRequest {
                render_heatmap: Some(false),
                params: Some(ParamOverrides::from([("len".into(), 100.0)])),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(printed["params_applied"]["len"], json!(100.0));
    assert_eq!(printed["bridge_synced"], json!(false));

    let (standalone_rendered, standalone_imgs) = unpack(
        server
            .render_views(Parameters(RenderViewsRequest {
                views: Some(vec!["iso".into()]),
                params: Some(ParamOverrides::from([("len".into(), 60.0)])),
                width: Some(256),
                height: Some(192),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(standalone_imgs.len(), 1);
    assert_eq!(standalone_rendered["params_applied"]["len"], json!(60.0));
    assert_eq!(standalone_rendered["bridge_synced"], json!(false));

    let (scene_rendered, scene_imgs) = unpack(
        server
            .render_views(Parameters(RenderViewsRequest {
                scene_name: Some("wide".into()),
                params: Some(ParamOverrides::from([("len".into(), 90.0)])),
                width: Some(256),
                height: Some(192),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(scene_imgs.len(), 1);
    assert_eq!(scene_rendered["params_applied"]["len"], json!(90.0));
    assert_eq!(scene_rendered["bridge_synced"], json!(false));

    let stl_out = output_path("t4_staged.stl");
    let exported = json(
        server
            .export_model(Parameters(ExportModelRequest {
                path: stl_out.to_string_lossy().into_owned(),
                params: Some(ParamOverrides::from([("len".into(), 100.0)])),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(exported["params_applied"]["len"], json!(100.0));
    assert!(stl_out.is_file());

    // get_build_guide supports steps selector (in caller order) while keeping full steps/markdown,
    // and validates invalid steps even when render_steps=false or on a 0-step payload-only design.
    let (guide, guide_imgs) = unpack(
        server
            .get_build_guide(Parameters(GetBuildGuideRequest {
                steps: Some(vec![3, 1]),
                params: Some(ParamOverrides::from([("len".into(), 70.0)])),
                width: Some(320),
                height: Some(160),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(guide_imgs.len(), 1);
    assert_eq!(guide["steps_image"]["steps_shown"], json!([3, 1]));
    assert_eq!(guide["steps"].as_array().unwrap().len(), 3);
    assert!(guide["markdown"].as_str().unwrap().contains("mid"));
    assert_eq!(guide["params_applied"]["len"], json!(70.0));
    assert_eq!(guide["bridge_synced"], json!(false));

    for bad_steps in [vec![], vec![0], vec![1, 1], vec![4], vec![1, 2, 3, 4, 5, 6, 7, 8, 9]] {
        let err = error(
            server
                .get_build_guide(Parameters(GetBuildGuideRequest {
                    steps: Some(bad_steps),
                    render_steps: Some(false),
                    ..Default::default()
                }))
                .await,
        );
        assert!(err.contains("step"), "{err}");
    }

    let payload_only = loaded(r#"assembly("p").payload("phone", props.phone(), { mass_g: 200 });"#).await;
    let empty_err = error(
        payload_only
            .get_build_guide(Parameters(GetBuildGuideRequest {
                steps: Some(vec![1]),
                render_steps: Some(false),
                ..Default::default()
            }))
            .await,
    );
    assert!(empty_err.contains("out of range"), "{empty_err}");
}
