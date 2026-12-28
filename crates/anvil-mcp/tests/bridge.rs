//! Checks what the tools send to an open GUI, with a mock that keeps state like the real one.

mod common;

use anvil_core::ipc::BridgeStateSnapshot;
use anvil_core::{Annotation, BridgeCommand, BridgeResponse, ParamOverrides, StepCameraView};
use anvil_mcp::AnvilMcpServer;
use anvil_mcp::requests::*;
use common::*;
use rmcp::handler::server::wrapper::Parameters;
use serde_json::{Value, json};
use std::net::TcpListener;
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};
use tokio::sync::oneshot;

struct Gui {
    state: BridgeStateSnapshot,
    /// Answer to every change.
    refusal: Option<String>,
    /// Reported on `/health`, as by a window that was started with `--token`.
    token: Option<String>,
    /// Keeps the window open when it is asked to close.
    ignores_close: bool,
    /// Holds back the answer to the next `GetState`: tells when it is ready, then waits.
    held_state: Option<(oneshot::Sender<()>, mpsc::Receiver<()>)>,
    /// Set by `CloseWindow`, after which nothing is answered properly any more.
    closed: bool,
    received: Vec<BridgeCommand>,
}

/// GUI stand-in with an HTTP server on a free port.
struct MockGui {
    port: u16,
    gui: Arc<Mutex<Gui>>,
    http: Arc<tiny_http::Server>,
}

impl MockGui {
    fn start() -> Self {
        Self::start_on(0, None, None)
    }

    /// Window that reports who it is.
    fn start_named(window_id: &str, token: Option<&str>) -> Self {
        Self::start_on(0, Some(window_id), token)
    }

    fn start_on(port: u16, window_id: Option<&str>, token: Option<&str>) -> Self {
        let http = Arc::new(tiny_http::Server::http(("127.0.0.1", port)).unwrap());
        let gui = Arc::new(Mutex::new(Gui {
            state: BridgeStateSnapshot {
                script: String::new(),
                params: ParamOverrides::new(),
                annotations: Vec::new(),
                window_id: window_id.map(Into::into),
            },
            refusal: None,
            token: token.map(Into::into),
            ignores_close: false,
            held_state: None,
            closed: false,
            received: Vec::new(),
        }));
        let (server, shared) = (http.clone(), gui.clone());
        std::thread::spawn(move || {
            for mut request in server.incoming_requests() {
                if shared.lock().unwrap().closed {
                    let _ = request.respond(tiny_http::Response::empty(503));
                    continue;
                }
                if request.url() == "/health" {
                    let body = shared.lock().unwrap().health().to_string();
                    let _ = request.respond(tiny_http::Response::from_string(body));
                    continue;
                }
                assert_eq!(request.method(), &tiny_http::Method::Post);
                assert_eq!(request.url(), "/command");
                let mut headers = request.headers().iter();
                let content_type = headers.find(|h| h.field.equiv("content-type")).unwrap();
                assert!(content_type.value.as_str().starts_with("application/json"));
                let command = serde_json::from_reader(request.as_reader()).unwrap();
                let held = match command {
                    BridgeCommand::GetState => shared.lock().unwrap().held_state.take(),
                    _ => None,
                };
                let response = shared.lock().unwrap().handle(command);
                let body = serde_json::to_string(&response).unwrap();
                let status = match response {
                    BridgeResponse::Ok { .. } => 200,
                    BridgeResponse::Error { .. } => 400,
                };
                let response = tiny_http::Response::from_string(body).with_status_code(status);
                if let Some((ready, release)) = held {
                    std::thread::spawn(move || {
                        ready.send(()).unwrap();
                        let _ = release.recv_timeout(Duration::from_secs(1));
                        request.respond(response).unwrap();
                    });
                } else {
                    request.respond(response).unwrap();
                }
            }
        });
        Self {
            port: http.server_addr().to_ip().unwrap().port(),
            gui,
            http,
        }
    }

    fn server(&self) -> AnvilMcpServer {
        server(Some(self.port))
    }

    fn edit(&self, change: impl FnOnce(&mut Gui)) {
        change(&mut self.gui.lock().unwrap());
    }

    /// Commands received since the last call, without state queries.
    fn take_changes(&self) -> Vec<BridgeCommand> {
        let mut received = std::mem::take(&mut self.gui.lock().unwrap().received);
        received.retain(|command| !matches!(command, BridgeCommand::GetState));
        received
    }

    fn script(&self) -> String {
        self.gui.lock().unwrap().state.script.clone()
    }
}

impl Drop for MockGui {
    fn drop(&mut self) {
        self.http.unblock();
    }
}

impl Gui {
    /// Windows without an id answer like versions that report nothing about themselves.
    fn health(&self) -> Value {
        match &self.state.window_id {
            Some(id) => json!({ "status": "ok", "window_id": id, "token": self.token }),
            None if self.token.is_some() => json!({ "status": "ok", "token": self.token }),
            None => json!({ "status": "ok" }),
        }
    }

    fn handle(&mut self, command: BridgeCommand) -> BridgeResponse {
        self.received.push(command.clone());
        let mut state = None;
        match (command, &self.refusal) {
            (BridgeCommand::Ping, _) => {}
            (BridgeCommand::GetState, _) => state = Some(self.state.clone()),
            (_, Some(message)) => {
                return BridgeResponse::Error {
                    message: message.clone(),
                };
            }
            (BridgeCommand::SetScript { script, params }, _) => {
                self.state.script = script;
                self.state.params = params;
            }
            (BridgeCommand::UpdateParams { params, .. }, _) => self.state.params.extend(params),
            (BridgeCommand::SetSimResult { .. }, _)
            | (BridgeCommand::SetStressResult { .. }, _)
            | (BridgeCommand::SetView(_), _) => {}
            (BridgeCommand::ClearAnnotations, _) => self.state.annotations.clear(),
            (BridgeCommand::CloseWindow, _) => self.closed = !self.ignores_close,
        }
        BridgeResponse::Ok {
            message: None,
            state,
            annotations: self.state.annotations.clone(),
        }
    }
}

fn overrides(pairs: &[(&str, f64)]) -> ParamOverrides {
    pairs.iter().map(|(k, v)| (k.to_string(), *v)).collect()
}

async fn set_script(server: &AnvilMcpServer, script: &str, params: &[(&str, f64)]) -> Value {
    let request = SetScriptRequest {
        script: script.into(),
        params: Some(overrides(params)),
    };
    json(server.set_script(Parameters(request)).await)
}

async fn update_params(
    server: &AnvilMcpServer,
    params: &[(&str, f64)],
    reset_others: bool,
) -> Value {
    let request = UpdateParamsRequest {
        params: overrides(params),
        reset_others: Some(reset_others),
    };
    json(server.update_params(Parameters(request)).await)
}

async fn get_state(server: &AnvilMcpServer, pull_from_gui: bool) -> Value {
    let request = GetStateRequest {
        pull_from_gui: Some(pull_from_gui),
    };
    json(server.get_state(Parameters(request)).await)
}

fn pin() -> Annotation {
    Annotation {
        id: 7,
        part: Some("plate".into()),
        point_mm: [1.0, 2.0, 2.5],
        normal: [0.0, 0.0, 1.0],
        text: "add a hole here".into(),
    }
}

#[tokio::test]
async fn design_changes_reach_the_gui() {
    let gui = MockGui::start();
    let server = gui.server();

    let design = set_script(&server, PLATE, &[("height", 6.0)]).await;
    assert_eq!(design["bridge_synced"], true);
    let changes = gui.take_changes();
    let [BridgeCommand::SetScript { script, params }] = &changes[..] else {
        panic!("{changes:?}");
    };
    assert_eq!(script, PLATE);
    assert_eq!(*params, overrides(&[("height", 6.0)]));

    let design = update_params(&server, &[("width", 50.0)], false).await;
    assert_eq!(design["bridge_synced"], true);
    let changes = gui.take_changes();
    let [
        BridgeCommand::UpdateParams {
            params,
            expected_script_hash,
        },
    ] = &changes[..]
    else {
        panic!("{changes:?}");
    };
    assert_eq!(*params, overrides(&[("height", 6.0), ("width", 50.0)]));
    assert_eq!(
        *expected_script_hash,
        Some(anvil_core::script_fingerprint(PLATE))
    );

    // A reset has to remove overrides, which only SetScript does.
    update_params(&server, &[("width", 30.0)], true).await;
    let changes = gui.take_changes();
    let [BridgeCommand::SetScript { params, .. }] = &changes[..] else {
        panic!("{changes:?}");
    };
    assert_eq!(*params, overrides(&[("width", 30.0)]));

    let failing = SetScriptRequest {
        script: "oops(".into(),
        params: None,
    };
    error(server.set_script(Parameters(failing)).await);
    assert!(gui.take_changes().is_empty());
}

#[tokio::test]
async fn simulation_results_reach_the_gui() {
    let gui = MockGui::start();
    let server = gui.server();
    set_script(&server, PLATE, &[]).await;
    gui.take_changes();
    let request = RunSimulationRequest {
        render_keyframes: Some(false),
        ..Default::default()
    };
    let sim = json(server.run_simulation(Parameters(request)).await);
    assert_eq!(sim["bridge_synced"], true);
    let changes = gui.take_changes();
    let [BridgeCommand::SetSimResult { result, .. }] = &changes[..] else {
        panic!("{changes:?}");
    };
    assert_eq!(result.test_name, "rest");
    assert_eq!(json!(result.keyframes.len()), sim["keyframe_count"]);
    assert!(result.keyframes[0].poses.contains_key("plate"));
}

#[tokio::test]
async fn annotations_are_fetched_and_cleared() {
    let gui = MockGui::start();
    let server = gui.server();
    set_script(&server, PLATE, &[]).await;
    gui.edit(|gui| gui.state.annotations.push(pin()));

    let state = get_state(&server, false).await;
    assert_eq!(state["gui_connected"], true);
    assert_eq!(state["annotations"], json!([pin()]));
    assert!(state.get("gui_differs").is_none());

    gui.take_changes();
    let cleared = json(server.clear_annotations(defaults()).await);
    assert_eq!(cleared, json!({ "bridge_synced": true, "cleared": 1 }));
    let changes = gui.take_changes();
    assert!(matches!(changes[..], [BridgeCommand::ClearAnnotations]));
    let state = get_state(&server, false).await;
    assert_eq!(state["annotations"], json!([]));
}

#[tokio::test]
async fn gui_design_is_adopted_when_none_is_loaded() {
    let gui = MockGui::start();
    gui.edit(|gui| {
        gui.state.script = PLATE.into();
        gui.state.params = overrides(&[("width", 70.0)]);
    });
    let state = get_state(&gui.server(), false).await;
    assert_eq!(state["script"], PLATE);
    assert_eq!(state["params"], json!({ "width": 70.0 }));
    assert_eq!(state["assembly"]["parts"][0]["stats"]["size_mm"][0], 70.0);

    let design = update_params(&gui.server(), &[("height", 9.0)], false).await;
    assert_eq!(
        design["parts"][0]["stats"]["size_mm"],
        json!([70.0, 30.0, 9.0])
    );
    let changes = gui.take_changes();
    assert!(matches!(changes[..], [BridgeCommand::UpdateParams { .. }]));
}

#[tokio::test]
async fn gui_edits_are_reported_and_pulled_on_request() {
    let gui = MockGui::start();
    let server = gui.server();
    set_script(&server, PLATE, &[]).await;
    let edited = PLATE.replace("assembly(\"plate\")", "assembly(\"edited\")");
    gui.edit(|gui| gui.state.script = edited.clone());

    let state = get_state(&server, false).await;
    assert_eq!(state["gui_differs"], true);
    assert_eq!(state["assembly"]["name"], "plate");
    let state = get_state(&server, true).await;
    assert!(state.get("gui_differs").is_none());
    assert_eq!(state["assembly"]["name"], "edited");
    assert_eq!(state["script"], edited);

    gui.edit(|gui| gui.state.script = "assembly(".into());
    let state = get_state(&server, true).await;
    assert_eq!(state["gui_script"], "assembly(");
    assert!(state["pull_error"].as_str().unwrap().contains("Syntax"));
    assert_eq!(state["assembly"]["name"], "edited");
}

#[tokio::test]
async fn slider_changes_in_the_gui_survive_an_update() {
    let gui = MockGui::start();
    let server = gui.server();
    set_script(&server, PLATE, &[]).await;
    gui.edit(|gui| gui.state.params = overrides(&[("width", 64.0)]));
    let design = update_params(&server, &[("height", 7.0)], false).await;
    assert_eq!(
        design["parts"][0]["stats"]["size_mm"],
        json!([64.0, 30.0, 7.0])
    );
    assert!(design["warnings"][0].as_str().unwrap().contains("width"));
}

#[tokio::test]
async fn update_replaces_another_script_in_the_gui() {
    let gui = MockGui::start();
    let server = gui.server();
    set_script(&server, PLATE, &[("height", 6.0)]).await;
    gui.edit(|gui| gui.state.script = String::new());
    gui.take_changes();
    update_params(&server, &[("width", 50.0)], false).await;
    let changes = gui.take_changes();
    let [BridgeCommand::SetScript { script, params }] = &changes[..] else {
        panic!("{changes:?}");
    };
    assert_eq!(script, PLATE);
    assert_eq!(*params, overrides(&[("height", 6.0), ("width", 50.0)]));
}

#[tokio::test]
async fn refusal_by_the_gui_is_reported() {
    let gui = MockGui::start();
    gui.edit(|gui| gui.refusal = Some("busy".into()));
    let design = set_script(&gui.server(), PLATE, &[]).await;
    assert_eq!(design["name"], "plate");
    assert_eq!(design["bridge_synced"], false);
    assert_eq!(design["bridge_error"], "busy");
}

#[tokio::test]
async fn tools_work_without_a_gui() {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = listener.local_addr().unwrap().port();
    drop(listener);
    let server = server(Some(port));
    let start = Instant::now();
    let design = set_script(&server, PLATE, &[]).await;
    assert_eq!(design["bridge_synced"], false);
    assert!(design.get("bridge_error").is_none());
    let design = update_params(&server, &[("width", 50.0)], false).await;
    assert_eq!(design["bridge_synced"], false);
    assert_eq!(get_state(&server, true).await["gui_connected"], false);
    let cleared = json(server.clear_annotations(defaults()).await);
    assert_eq!(cleared["bridge_synced"], false);
    assert!(start.elapsed() < Duration::from_secs(5));
}

#[tokio::test]
async fn update_params_refuses_to_overwrite_edited_gui_script() {
    let gui = MockGui::start();
    let server = gui.server();
    set_script(&server, PLATE, &[("height", 6.0)]).await;
    let edited = PLATE.replace("assembly(\"plate\")", "assembly(\"user_edit\")");
    gui.edit(|gui| gui.state.script = edited.clone());
    gui.take_changes();

    let request = UpdateParamsRequest {
        params: overrides(&[("width", 50.0)]),
        reset_others: Some(false),
    };
    let message = error(server.update_params(Parameters(request)).await);
    assert!(
        message.contains("get_state")
            && message.contains("pull_from_gui")
            && message.contains("set_script"),
        "{message}"
    );
    assert!(gui.take_changes().is_empty());
    assert_eq!(gui.gui.lock().unwrap().state.script, edited);
}

#[tokio::test]
async fn rejected_clear_annotations_keeps_local_cache() {
    let gui = MockGui::start();
    let server = gui.server();
    set_script(&server, PLATE, &[]).await;
    gui.edit(|gui| gui.state.annotations.push(pin()));
    let state = get_state(&server, false).await;
    assert_eq!(state["annotations"], json!([pin()]));

    gui.edit(|gui| gui.refusal = Some("busy".into()));
    let cleared = json(server.clear_annotations(defaults()).await);
    assert_eq!(
        cleared,
        json!({ "bridge_synced": false, "bridge_error": "busy", "cleared": 0 })
    );

    // Once the GUI goes away, the local cache must still hold the un-cleared annotation.
    drop(gui);
    let state = get_state(&server, false).await;
    assert_eq!(state["gui_connected"], false);
    assert_eq!(state["annotations"], json!([pin()]));
}

#[tokio::test]
async fn read_only_tools_do_not_block_behind_slow_bridge_mutation() {
    let http = Arc::new(tiny_http::Server::http("127.0.0.1:0").unwrap());
    let port = http.server_addr().to_ip().unwrap().port();
    let (entered_tx, entered_rx) = tokio::sync::oneshot::channel::<()>();
    let (release_tx, release_rx) = std::sync::mpsc::channel::<()>();
    let server_http = http.clone();
    std::thread::spawn(move || {
        let mut entered_tx = Some(entered_tx);
        let mut count = 0usize;
        for mut request in server_http.incoming_requests() {
            let mut body = String::new();
            let _ = request.as_reader().read_to_string(&mut body);
            if body.contains("set_script") {
                count += 1;
            }
            if count == 2 {
                if let Some(tx) = entered_tx.take() {
                    let _ = tx.send(());
                }
                let _ = release_rx.recv_timeout(Duration::from_secs(5));
            }
            let response = tiny_http::Response::from_string(r#"{"status":"ok"}"#);
            let _ = request.respond(response);
        }
    });

    let mcp = server(Some(port));
    set_script(&mcp, PLATE, &[]).await;

    let slow_server = mcp.clone();
    let slow_task = tokio::spawn(async move {
        set_script(&slow_server, PLATE, &[("width", 60.0)]).await
    });
    tokio::time::timeout(Duration::from_secs(2), entered_rx)
        .await
        .expect("second set_script should reach bridge")
        .unwrap();

    // While set_script is waiting on the bridge HTTP call, measure must still complete promptly.
    let measured = tokio::time::timeout(Duration::from_secs(2), mcp.measure(defaults()))
        .await
        .expect("measure should not block behind bridge I/O");
    let measured = json(measured);
    assert_eq!(measured["parts"].as_array().unwrap().len(), 1);

    let _ = release_tx.send(());
    let updated = slow_task.await.unwrap();
    assert_eq!(updated["bridge_synced"], true);
    http.unblock();
}

#[tokio::test]
async fn render_views_syncs_hide_opacity_and_surfaces_gui_annotations() {
    let gui = MockGui::start();
    let mcp = server(Some(gui.port));
    set_script(&mcp, PLATE, &[]).await;
    gui.edit(|g| {
        g.state.annotations = vec![anvil_core::Annotation {
            id: 7,
            part: Some("plate".into()),
            point_mm: [10.0, 10.0, 4.0],
            normal: [0.0, 0.0, 1.0],
            text: "round this corner".into(),
        }];
    });

    let (rendered, images) = common::unpack(
        mcp.render_views(Parameters(RenderViewsRequest {
            views: Some(vec!["front".into()]),
            orthographic: Some(true),
            part_opacity: Some(std::collections::BTreeMap::from([("plate".into(), 0.35)])),
            ..Default::default()
        }))
        .await,
    );
    assert_eq!(images.len(), 1);
    assert_eq!(rendered["bridge_synced"], true);
    let notes = rendered["user_annotations"].as_array().unwrap();
    assert_eq!(notes.len(), 1);
    assert_eq!(notes[0]["text"], "round this corner");

    let commands = gui.take_changes();
    let last = commands.last().unwrap();
    match last {
        BridgeCommand::SetView(view) => {
            assert_eq!(view.orthographic, Some(true));
            assert_eq!(
                view.part_opacity.as_ref().unwrap().get("plate").copied(),
                Some(0.35)
            );
        }
        other => panic!("expected SetView, got {other:?}"),
    }
}

#[tokio::test]
async fn printability_tells_the_gui_which_print_poses_it_checked() {
    let gui = MockGui::start();
    let server = gui.server();
    set_script(&server, PLATE, &[]).await;
    gui.take_changes();
    for (requested, sent) in [(None, false), (Some(false), false), (Some(true), true)] {
        let request = AnalyzePrintabilityRequest {
            auto_orient: requested,
            render_heatmap: Some(false),
            ..Default::default()
        };
        let report = json(server.analyze_printability(Parameters(request)).await);
        assert_eq!(report["auto_orient"], sent);
        let changes = gui.take_changes();
        let [BridgeCommand::SetView(view)] = &changes[..] else {
            panic!("{changes:?}");
        };
        assert_eq!(view.mode.as_deref(), Some("print"));
        assert_eq!(view.auto_orient, Some(sent));
    }
}

#[tokio::test]
async fn stress_cases_moved_to_another_part_drop_their_point_and_layers() {
    let script = r#"
assembly("pair")
  .part("beam", box(60, 10, 10))
  .part("other", box(60, 10, 10).translate(0, 30, 0))
  .stress("press", {
    part: "beam", force_n: [0, 0, -10], support: "min_x", resolution: "fast",
    point_mm: [40, 5, 10], layer_normal: [1, 0, 0],
  });
"#;
    let gui = MockGui::start();
    let server = gui.server();
    set_script(&server, script, &[]).await;
    gui.take_changes();
    let on_part = |part: &str| AnalyzeStressRequest {
        stress_name: Some("press".into()),
        part: Some(part.into()),
        render_heatmap: Some(false),
        ..Default::default()
    };
    let explicit = AnalyzeStressRequest {
        point_mm: Some([50.0, 35.0, 10.0]),
        layer_normal: Some([0.0, 1.0, 0.0]),
        ..on_part("other")
    };
    for (request, point_mm, layer_normal) in [
        (on_part("other"), None, None),
        (explicit, Some([50.0, 35.0, 10.0]), Some([0.0, 1.0, 0.0])),
        (
            on_part("beam"),
            Some([40.0, 5.0, 10.0]),
            Some([1.0, 0.0, 0.0]),
        ),
    ] {
        let part = request.part.clone().unwrap();
        let report = json(server.analyze_stress(Parameters(request)).await);
        assert_eq!(report["part"], json!(part));
        assert_eq!(
            report["layer_normal"],
            json!(layer_normal.unwrap_or([0.0, 0.0, 1.0]))
        );
        let changes = gui.take_changes();
        let [BridgeCommand::SetStressResult { load, .. }] = &changes[..] else {
            panic!("{changes:?}");
        };
        assert_eq!(load.part, part);
        assert_eq!((load.point_mm, load.layer_normal), (point_mm, layer_normal));
        assert_eq!(load.support, anvil_core::SupportMode::MinX);
    }
}

#[tokio::test]
async fn declared_stress_cases_reach_the_gui_unless_their_params_differ() {
    let script = r#"
const lift = param("lift", 0);
assembly("beam")
  .part("beam", box(60, 10, 10).translate(0, 0, lift))
  .part("cover", box(5, 5, 5).translate(0, 30, 0))
  .stress("press", { part: "beam", force_n: [0, 0, -10], hide_parts: ["cover"] })
  .stress("lifted", { part: "beam", force_n: [0, 0, -10], params: { lift: 30 } })
  .test("lifted_rest", { duration_s: 0.1, params: { lift: 30 } });
"#;
    let gui = MockGui::start();
    let server = gui.server();
    set_script(&server, script, &[]).await;
    gui.take_changes();
    let request = AnalyzeStressRequest {
        render_heatmap: Some(false),
        ..Default::default()
    };
    let normal = AnalyzeStressRequest {
        layer_normal: Some([3.0, 0.0, 4.0]),
        ..request.clone()
    };
    for (request, expected_label, layer_normal) in [
        (request.clone(), "press", None),
        (normal, "press: beam", Some([0.6, 0.0, 0.8])),
    ] {
        let report = json(server.analyze_stress(Parameters(request)).await);
        assert_eq!(report["bridge_synced"], true);
        let changes = gui.take_changes();
        let [
            BridgeCommand::SetStressResult {
                label,
                load,
                hide_parts,
                ..
            },
        ] = &changes[..]
        else {
            panic!("{changes:?}");
        };
        assert!(
            label.as_ref().unwrap().starts_with(expected_label),
            "{label:?}"
        );
        assert_eq!(load.part, "beam");
        assert_eq!(load.layer_normal, layer_normal);
        assert_eq!(hide_parts, &["cover"]);
    }

    let lifted = AnalyzeStressRequest {
        stress_name: Some("lifted".into()),
        ..request
    };
    let simulation = RunSimulationRequest {
        render_keyframes: Some(false),
        ..Default::default()
    };
    let report = json(server.analyze_stress(Parameters(lifted.clone())).await);
    let sim = json(server.run_simulation(Parameters(simulation.clone())).await);
    for result in [report, sim] {
        assert_eq!(result["bridge_synced"], false);
        assert_eq!(result["params_applied"], json!({ "lift": 30.0 }));
    }
    assert!(gui.take_changes().is_empty());

    // With the same values set already, the GUI shows the design that was analyzed.
    update_params(&server, &[("lift", 30.0)], false).await;
    gui.take_changes();
    let report = json(server.analyze_stress(Parameters(lifted)).await);
    let sim = json(server.run_simulation(Parameters(simulation)).await);
    for result in [report, sim] {
        assert_eq!(result["bridge_synced"], true);
        assert_eq!(result["params_applied"], json!({ "lift": 30.0 }));
    }
    assert_eq!(gui.take_changes().len(), 2);
}

#[tokio::test]
async fn scene_previews_reach_the_gui_unless_their_params_differ() {
    let script = r#"
const lift = param("lift", 0);
assembly("beam")
  .part("beam", box(60, 10, 10).translate(0, 0, lift))
  .scene("free", { view: "front", ground_plane: false })
  .scene("lifted", { params: { lift: 30 }, view: { eye: [0, -90, lift], target: [0, 0, lift] } });
"#;
    let gui = MockGui::start();
    let server = gui.server();
    set_script(&server, script, &[]).await;
    gui.take_changes();
    let preview = async |scene: &str| {
        let request = RenderViewsRequest {
            scene_name: Some(scene.into()),
            width: Some(200),
            ..Default::default()
        };
        unpack(server.render_views(Parameters(request)).await).0
    };
    let synced_view = || {
        let changes = gui.take_changes();
        let [BridgeCommand::SetView(view)] = &changes[..] else {
            panic!("{changes:?}");
        };
        view.clone()
    };

    assert_eq!(preview("free").await["bridge_synced"], true);
    let view = synced_view();
    let front = StepCameraView::Preset {
        name: "front".into(),
    };
    assert_eq!((view.view, view.show_grid), (Some(front), Some(false)));

    let lifted = preview("lifted").await;
    assert_eq!(lifted["bridge_synced"], false);
    assert_eq!(lifted["params_applied"], json!({ "lift": 30.0 }));
    assert!(gui.take_changes().is_empty());

    // With the same values set already, the GUI shows the design that was rendered.
    update_params(&server, &[("lift", 30.0)], false).await;
    gui.take_changes();
    let lifted = preview("lifted").await;
    assert_eq!(lifted["bridge_synced"], true);
    assert_eq!(lifted["params_applied"], json!({ "lift": 30.0 }));
    let view = synced_view();
    let look_at = StepCameraView::LookAt {
        eye: [0.0, -90.0, 30.0],
        target: [0.0, 0.0, 30.0],
    };
    assert_eq!((view.view, view.show_grid), (Some(look_at), Some(true)));
}

/// Localhost port that nothing listens on.
fn unused_port() -> u16 {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    listener.local_addr().unwrap().port()
}

type Opened = Arc<Mutex<Vec<MockGui>>>;

/// Server whose `open_window` starts mock windows, which are collected in the returned list.
fn server_with_windows(bridge_port: u16, default_port: u16) -> (AnvilMcpServer, Opened) {
    let opened = Opened::default();
    let windows = opened.clone();
    let server = server(Some(bridge_port))
        .with_default_window_port(default_port)
        .with_window_launcher(move |port, token| {
            let id = format!("launched-{token}");
            let window = MockGui::start_on(port, Some(&id), Some(token));
            windows.lock().unwrap().push(window);
            Ok(None)
        });
    (server, opened)
}

#[tokio::test]
async fn open_window_starts_a_window_with_the_current_design() {
    let port = unused_port();
    let (server, opened) = server_with_windows(port, port);
    set_script(&server, PLATE, &[("width", 50.0)]).await;
    let simulation = RunSimulationRequest {
        render_keyframes: Some(false),
        ..Default::default()
    };
    json(server.run_simulation(Parameters(simulation)).await);
    let stress = AnalyzeStressRequest {
        part: Some("plate".into()),
        force_n: Some([0.0, 0.0, -5.0]),
        render_heatmap: Some(false),
        ..Default::default()
    };
    json(server.analyze_stress(Parameters(stress)).await);

    let result = json(server.open_window(defaults()).await);
    assert_eq!(
        result,
        json!({ "opened": true, "already_open": false, "port": port, "bridge_synced": true })
    );
    let changes = opened.lock().unwrap()[0].take_changes();
    let [
        BridgeCommand::SetScript { script, params },
        BridgeCommand::SetSimResult { .. },
        BridgeCommand::SetStressResult { .. },
    ] = &changes[..]
    else {
        panic!("{changes:?}");
    };
    assert_eq!(script, PLATE);
    assert_eq!(*params, overrides(&[("width", 50.0)]));

    // Results of an earlier design are not shown with the next one.
    set_script(&server, PLATE, &[]).await;
    opened.lock().unwrap()[0].edit(|gui| gui.closed = true);
    assert_eq!(
        set_script(&server, PLATE, &[]).await["bridge_synced"],
        false
    );
    let result = json(server.open_window(defaults()).await);
    assert_eq!(result["already_open"], false);
    assert_ne!(result["port"], port);
    let changes = opened.lock().unwrap()[1].take_changes();
    assert!(
        matches!(changes[..], [BridgeCommand::SetScript { .. }]),
        "{changes:?}"
    );
}

#[tokio::test]
async fn open_window_keeps_a_connected_window() {
    let gui = MockGui::start();
    let (server, opened) = server_with_windows(gui.port, unused_port());
    let result = json(server.open_window(defaults()).await);
    assert_eq!(
        result,
        json!({ "opened": true, "already_open": true, "port": gui.port, "bridge_synced": true })
    );
    set_script(&server, PLATE, &[]).await;
    gui.take_changes();

    // Parameters that the user changed stay as they are.
    gui.edit(|gui| gui.state.params = overrides(&[("width", 64.0)]));
    let result = json(server.open_window(defaults()).await);
    assert_eq!(result["bridge_synced"], false);
    assert_eq!(result["gui_differs"], true);
    let changes = gui.take_changes();
    assert!(matches!(changes[..], [BridgeCommand::Ping]), "{changes:?}");

    gui.edit(|gui| gui.state.script = String::new());
    let result = json(server.open_window(defaults()).await);
    assert_eq!(result["bridge_synced"], true);
    assert_eq!(gui.gui.lock().unwrap().state.script, PLATE);
    assert!(opened.lock().unwrap().is_empty());
}

#[tokio::test]
async fn open_window_adopts_an_idle_window_on_the_default_port() {
    let gui = MockGui::start();
    let (server, opened) = server_with_windows(unused_port(), gui.port);
    set_script(&server, PLATE, &[]).await;
    let result = json(server.open_window(defaults()).await);
    assert_eq!(
        result,
        json!({
            "opened": true,
            "already_open": true,
            "adopted_idle_window": true,
            "port": gui.port,
            "bridge_synced": true,
        })
    );
    assert_eq!(gui.gui.lock().unwrap().state.script, PLATE);
    assert!(opened.lock().unwrap().is_empty());
}

#[tokio::test]
async fn open_window_leaves_a_window_with_another_script_alone() {
    let gui = MockGui::start();
    gui.edit(|gui| gui.state.script = OTHER.into());
    // Sessions start out on the default port unless configured otherwise.
    for bridge_port in [unused_port(), gui.port] {
        let (server, opened) = server_with_windows(bridge_port, gui.port);
        let result = json(server.open_window(defaults()).await);
        assert_eq!(result["already_open"], false);
        assert_ne!(result["port"], gui.port);
        let design = set_script(&server, PLATE, &[]).await;
        assert_eq!(design["bridge_synced"], true);
        let opened = opened.lock().unwrap();
        assert_eq!(result["port"], opened[0].port);
        assert_eq!(opened[0].gui.lock().unwrap().state.script, PLATE);
        assert!(gui.take_changes().is_empty());
    }
    assert_eq!(gui.gui.lock().unwrap().state.script, OTHER);
}

#[tokio::test]
async fn failed_launch_keeps_the_bridge_port() {
    let port = unused_port();
    let server = server(Some(port))
        .with_default_window_port(port)
        .with_window_launcher(|_, _| Err(std::io::Error::other("no display").into()));
    let message = error(server.open_window(defaults()).await);
    assert!(message.contains("no display"), "{message}");
    assert_eq!(get_state(&server, false).await["gui_connected"], false);
}

#[tokio::test]
async fn close_window_reports_whether_a_window_was_there() {
    let port = unused_port();
    let (server, opened) = server_with_windows(port, port);
    let unconnected = json!({ "closed": false, "was_connected": false });
    assert_eq!(json(server.close_window(defaults()).await), unconnected);
    let headless = common::server(None);
    assert_eq!(json(headless.close_window(defaults()).await), unconnected);

    set_script(&server, PLATE, &[]).await;
    json(server.open_window(defaults()).await);
    opened.lock().unwrap()[0].take_changes();
    let closed = json(server.close_window(defaults()).await);
    assert_eq!(closed, json!({ "closed": true, "was_connected": true }));
    let changes = opened.lock().unwrap()[0].take_changes();
    assert!(
        matches!(changes[..], [BridgeCommand::CloseWindow]),
        "{changes:?}"
    );
    assert_eq!(json(server.close_window(defaults()).await), unconnected);

    let reopened = json(server.open_window(defaults()).await);
    assert_eq!(reopened["already_open"], false);
    let opened = opened.lock().unwrap();
    assert_eq!(opened[1].gui.lock().unwrap().state.script, PLATE);
}

#[tokio::test]
async fn refused_close_is_reported() {
    let gui = MockGui::start();
    let server = gui.server();
    json(server.open_window(defaults()).await);
    gui.edit(|gui| gui.refusal = Some("busy".into()));
    assert_eq!(
        json(server.close_window(defaults()).await),
        json!({ "closed": false, "was_connected": true, "bridge_error": "busy" })
    );
}

#[tokio::test]
async fn get_state_does_not_wait_for_a_design_change() {
    let port = unused_port();
    let (entered_tx, entered_rx) = tokio::sync::oneshot::channel::<()>();
    let (release_tx, release_rx) = std::sync::mpsc::channel::<()>();
    let sync = Mutex::new((Some(entered_tx), release_rx));
    // A launch in progress holds the lock on design changes.
    let server = server(Some(port))
        .with_default_window_port(port)
        .with_window_launcher(move |_, _| {
            let mut sync = sync.lock().unwrap();
            sync.0.take().unwrap().send(()).unwrap();
            let _ = sync.1.recv_timeout(Duration::from_secs(10));
            Err(std::io::Error::other("released").into())
        });
    set_script(&server, PLATE, &[]).await;
    let slow_server = server.clone();
    let slow = std::thread::spawn(move || {
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        runtime.block_on(async { error(slow_server.open_window(defaults()).await) })
    });
    entered_rx.await.unwrap();

    let state = tokio::time::timeout(Duration::from_secs(3), get_state(&server, false))
        .await
        .expect("a read-only get_state does not wait");
    assert_eq!(state["script"], PLATE);
    let pull = get_state(&server, true);
    assert!(
        tokio::time::timeout(Duration::from_millis(300), pull)
            .await
            .is_err(),
        "adopting the GUI design waits for the change in progress"
    );
    release_tx.send(()).unwrap();
    assert!(slow.join().unwrap().contains("released"));
}

const OTHER: &str = "assembly(\"other\").part(\"cube\", box(1, 1, 1));";

fn not_owned() -> Value {
    json!({
        "closed": false,
        "was_connected": true,
        "reason": "window is not owned by this session",
    })
}

#[tokio::test]
async fn window_that_lost_its_port_to_another_session_is_not_shared() {
    let port = unused_port();
    let windows = Opened::default();
    let opened = windows.clone();
    let first = server(Some(port))
        .with_default_window_port(port)
        .with_window_launcher(move |port, token| {
            let mut windows = windows.lock().unwrap();
            // The window of another session starts to listen on the first port.
            let token = if windows.is_empty() { "theirs" } else { token };
            let id = format!("w{}", windows.len());
            windows.push(MockGui::start_on(port, Some(&id), Some(token)));
            Ok(None)
        });
    set_script(&first, PLATE, &[]).await;
    let result = json(first.open_window(defaults()).await);
    assert_eq!(result["already_open"], false);
    assert_eq!(result["bridge_synced"], true);
    {
        let opened = opened.lock().unwrap();
        assert_eq!(opened.len(), 2);
        assert_eq!(opened[0].port, port);
        assert_eq!(result["port"], opened[1].port);
        assert!(opened[0].gui.lock().unwrap().received.is_empty());
        assert_eq!(opened[1].script(), PLATE);
    }

    // A session that starts out on the port of the stolen window gets one of its own as well.
    let (second, own) = server_with_windows(port, port);
    let result = json(second.open_window(defaults()).await);
    assert_eq!(set_script(&second, OTHER, &[]).await["bridge_synced"], true);
    let own = own.lock().unwrap();
    assert_eq!(result["port"], own[0].port);
    assert_eq!(own[0].script(), OTHER);
    let opened = opened.lock().unwrap();
    assert!(opened[0].take_changes().is_empty());
    assert_eq!(opened[1].script(), PLATE);
}

#[tokio::test]
async fn close_window_leaves_windows_of_others_open() {
    for (token, script) in [(None, OTHER), (None, ""), (Some("theirs"), "")] {
        let gui = MockGui::start_named("w1", token);
        gui.edit(|gui| gui.state.script = script.into());
        let (server, _) = server_with_windows(gui.port, gui.port);
        assert_eq!(json(server.close_window(defaults()).await), not_owned());
        assert!(gui.take_changes().is_empty());
        assert!(!gui.gui.lock().unwrap().closed);
    }

    // The same goes for a window that took the place of the one that this session used.
    let gui = MockGui::start_named("w1", None);
    let (server, _) = server_with_windows(gui.port, gui.port);
    json(server.open_window(defaults()).await);
    gui.take_changes();
    gui.edit(|gui| gui.state.window_id = Some("w2".into()));
    assert_eq!(json(server.close_window(defaults()).await), not_owned());
    assert!(gui.take_changes().is_empty());
}

#[tokio::test]
async fn window_that_replaced_a_closed_one_is_left_alone() {
    let gui = MockGui::start_named("w1", None);
    let (server, opened) = server_with_windows(gui.port, gui.port);
    set_script(&server, PLATE, &[]).await;
    assert_eq!(gui.script(), PLATE);

    // The user closes the window and opens another one, which gets the same port.
    gui.edit(|gui| {
        gui.state.window_id = Some("w2".into());
        gui.state.script = OTHER.into();
    });
    gui.take_changes();
    let result = json(server.open_window(defaults()).await);
    assert_eq!(result["already_open"], false);
    assert_eq!(result["bridge_synced"], true);
    let opened = opened.lock().unwrap();
    assert_eq!(result["port"], opened[0].port);
    assert_eq!(opened[0].script(), PLATE);
    assert!(gui.take_changes().is_empty());
    assert_eq!(gui.script(), OTHER);
}

#[tokio::test]
async fn design_changes_leave_windows_of_others_alone() {
    for (token, script) in [(None, OTHER), (Some("theirs"), OTHER), (Some("theirs"), "")] {
        let gui = MockGui::start_named("w1", token);
        gui.edit(|gui| {
            gui.state.script = script.into();
            gui.state.annotations.push(pin());
        });
        let (server, opened) = server_with_windows(gui.port, gui.port);
        let path = output_path("foreign_window.js");
        std::fs::write(&path, PLATE).unwrap();
        let load = LoadScriptFileRequest {
            path: path.to_str().unwrap().into(),
            params: None,
        };
        for result in [
            set_script(&server, PLATE, &[]).await,
            json(server.load_script_file(Parameters(load)).await),
            update_params(&server, &[("width", 50.0)], false).await,
            json(server.clear_annotations(defaults()).await),
        ] {
            assert_eq!(result["bridge_synced"], false);
            let reason = result["bridge_error"].as_str().unwrap();
            assert!(reason.contains("open_window"), "{reason}");
        }
        assert!(gui.take_changes().is_empty());

        // Neither is an empty window adopted that another session has just opened.
        let result = json(server.open_window(defaults()).await);
        assert_eq!(result["already_open"], false);
        assert_eq!(result["port"], opened.lock().unwrap()[0].port);
        assert!(gui.take_changes().is_empty());
        assert_eq!(gui.script(), script);
    }
}

#[tokio::test]
async fn pulled_design_may_be_changed_in_the_window_of_the_user() {
    let gui = MockGui::start_named("w1", None);
    let server = gui.server();
    set_script(&server, PLATE, &[]).await;
    gui.edit(|gui| {
        gui.state.window_id = Some("w2".into());
        gui.state.script = OTHER.into();
    });
    assert_eq!(
        set_script(&server, PLATE, &[]).await["bridge_synced"],
        false
    );
    assert_eq!(get_state(&server, true).await["script"], OTHER);
    assert_eq!(set_script(&server, PLATE, &[]).await["bridge_synced"], true);
    assert_eq!(gui.script(), PLATE);

    // Reading the design of another session does not give access to its window.
    let theirs = MockGui::start_named("w3", Some("theirs"));
    theirs.edit(|gui| gui.state.script = OTHER.into());
    let server = theirs.server();
    assert_eq!(get_state(&server, true).await["script"], OTHER);
    assert_eq!(
        set_script(&server, PLATE, &[]).await["bridge_synced"],
        false
    );
    assert_eq!(theirs.script(), OTHER);
}

#[tokio::test]
async fn close_window_reports_a_window_that_stays_open() {
    let gui = MockGui::start_named("w1", None);
    let server = gui.server();
    json(server.open_window(defaults()).await);
    gui.edit(|gui| gui.ignores_close = true);
    let start = Instant::now();
    let requested = json!({ "closed": false, "was_connected": true, "close_requested": true });
    assert_eq!(json(server.close_window(defaults()).await), requested);
    assert!(start.elapsed() >= Duration::from_secs(1));

    // The window still belongs to the session, so closing it can be tried again.
    gui.edit(|gui| gui.ignores_close = false);
    let closed = json!({ "closed": true, "was_connected": true });
    assert_eq!(json(server.close_window(defaults()).await), closed);
}

#[tokio::test]
async fn cleared_annotations_do_not_return_with_a_late_state() {
    let gui = MockGui::start();
    let server = gui.server();
    set_script(&server, PLATE, &[]).await;
    let (ready_tx, ready_rx) = oneshot::channel();
    let (release_tx, release_rx) = mpsc::channel();
    gui.edit(|gui| {
        gui.state.annotations.push(pin());
        gui.held_state = Some((ready_tx, release_rx));
    });
    let reader = server.clone();
    let late = tokio::spawn(async move { get_state(&reader, false).await });
    ready_rx.await.unwrap();
    let cleared = json(server.clear_annotations(defaults()).await);
    assert_eq!(cleared["bridge_synced"], true);
    release_tx.send(()).unwrap();
    let state = late.await.unwrap();
    assert_eq!(state["gui_connected"], true);
    assert_eq!(state["annotations"], json!([]));

    // What the session remembers without a window is free of them, too.
    drop(gui);
    assert_eq!(get_state(&server, false).await["annotations"], json!([]));
}

#[tokio::test]
async fn render_views_mirrors_inspection_state_and_respects_window_ownership() {
    let gui = MockGui::start();
    let server = gui.server();
    set_script(&server, PLATE, &[]).await;
    gui.take_changes();

    // First call explodes the view; a subsequent section cut without explode_factor must reset
    // explode_factor back to 0.0 so the GUI matches the rendered image, while leaving cosmetic
    // toggles (`show_grid`, `overhang_angle_deg`) untouched when omitted.
    let (exploded, _) = unpack(
        server
            .render_views(Parameters(RenderViewsRequest {
                explode_factor: Some(0.6),
                highlight_part: Some("plate".into()),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(exploded["bridge_synced"], true);
    let changes = gui.take_changes();
    let [BridgeCommand::SetView(view)] = &changes[..] else {
        panic!("{changes:?}");
    };
    assert_eq!(view.explode_factor, Some(0.6));
    assert_eq!(view.highlight_part, Some(Some("plate".into())));
    assert_eq!(view.section_enabled, Some(false));
    assert_eq!(view.show_grid, None);
    assert_eq!(view.overhang_angle_deg, None);

    let (sectioned, _) = unpack(
        server
            .render_views(Parameters(RenderViewsRequest {
                section_plane: Some(anvil_render::SectionPlane {
                    axis: [0.0, 1.0, 0.0],
                    offset_mm: 0.0,
                }),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(sectioned["bridge_synced"], true);
    let changes = gui.take_changes();
    let [BridgeCommand::SetView(view)] = &changes[..] else {
        panic!("{changes:?}");
    };
    assert_eq!(view.mode.as_deref(), Some("cad"));
    assert!(view.view.is_some());
    assert_eq!(view.orthographic, Some(false));
    assert_eq!(view.section_enabled, Some(true));
    assert_eq!(view.explode_factor, Some(0.0));
    assert_eq!(view.show_grid, None);
    assert_eq!(view.show_payloads, Some(true));
    assert_eq!(view.overhang_heatmap, Some(false));
    assert_eq!(view.overhang_angle_deg, None);
    assert_eq!(view.hidden_parts, Some(Vec::new()));
    assert_eq!(view.part_opacity, Some(std::collections::BTreeMap::new()));
    assert_eq!(view.highlight_part, Some(None));

    // An unowned user window showing another design is not touched by view/analysis tools.
    let foreign = MockGui::start_named("foreign-win", None);
    foreign.edit(|g| g.state.script = OTHER.into());
    let isolated = foreign.server();
    set_script(&isolated, PLATE, &[]).await;
    foreign.take_changes();
    let (res, _) = unpack(isolated.render_views(defaults()).await);
    assert_eq!(res["bridge_synced"], false);
    assert!(res["bridge_error"].as_str().is_some(), "{res}");
    assert!(foreign.take_changes().is_empty());

    // An empty unowned user window is likewise left untouched by view/analysis tools.
    let empty_win = MockGui::start_named("empty-win", None);
    let on_empty = empty_win.server();
    // Seed design without claiming `empty_win` (disable bridge during set_script, then point to port).
    empty_win.edit(|g| g.state.script = OTHER.into());
    set_script(&on_empty, PLATE, &[]).await;
    empty_win.edit(|g| g.state.script.clear());
    empty_win.take_changes();
    let print_res = json(
        on_empty
            .analyze_printability(Parameters(AnalyzePrintabilityRequest {
                render_heatmap: Some(false),
                ..Default::default()
            }))
            .await,
    );
    assert_eq!(print_res["bridge_synced"], false);
    assert!(empty_win.take_changes().is_empty());

    // An unowned user window already displaying the same script receives view sync without claiming.
    empty_win.edit(|g| g.state.script = PLATE.into());
    let (synced_view, _) = unpack(on_empty.render_views(defaults()).await);
    assert_eq!(synced_view["bridge_synced"], true);
    assert_eq!(empty_win.take_changes().len(), 1);
}
