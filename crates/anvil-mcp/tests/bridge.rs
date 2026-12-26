//! Checks what the tools send to an open GUI, with a mock that keeps state like the real one.

mod common;

use anvil_core::ipc::BridgeStateSnapshot;
use anvil_core::{Annotation, BridgeCommand, BridgeResponse, ParamOverrides};
use anvil_mcp::AnvilMcpServer;
use anvil_mcp::requests::*;
use common::*;
use rmcp::handler::server::wrapper::Parameters;
use serde_json::{Value, json};
use std::net::TcpListener;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

struct Gui {
    state: BridgeStateSnapshot,
    /// Answer to every change.
    refusal: Option<String>,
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
        let http = Arc::new(tiny_http::Server::http("127.0.0.1:0").unwrap());
        let gui = Arc::new(Mutex::new(Gui {
            state: BridgeStateSnapshot {
                script: String::new(),
                params: ParamOverrides::new(),
                annotations: Vec::new(),
            },
            refusal: None,
            received: Vec::new(),
        }));
        let (server, shared) = (http.clone(), gui.clone());
        std::thread::spawn(move || {
            for mut request in server.incoming_requests() {
                assert_eq!(request.method(), &tiny_http::Method::Post);
                assert_eq!(request.url(), "/command");
                let mut headers = request.headers().iter();
                let content_type = headers.find(|h| h.field.equiv("content-type")).unwrap();
                assert!(content_type.value.as_str().starts_with("application/json"));
                let command = serde_json::from_reader(request.as_reader()).unwrap();
                let response = shared.lock().unwrap().handle(command);
                let body = serde_json::to_string(&response).unwrap();
                let status = match response {
                    BridgeResponse::Ok { .. } => 200,
                    BridgeResponse::Error { .. } => 400,
                };
                let response = tiny_http::Response::from_string(body).with_status_code(status);
                request.respond(response).unwrap();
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
}

impl Drop for MockGui {
    fn drop(&mut self) {
        self.http.unblock();
    }
}

impl Gui {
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
            (BridgeCommand::SetSimResult { .. }, _) => {}
            (BridgeCommand::ClearAnnotations, _) => self.state.annotations.clear(),
        }
        BridgeResponse::Ok {
            message: None,
            state,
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
    let [BridgeCommand::UpdateParams { params, .. }] = &changes[..] else {
        panic!("{changes:?}");
    };
    assert_eq!(*params, overrides(&[("height", 6.0), ("width", 50.0)]));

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
    let cleared = json(server.clear_annotations().await);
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
    let cleared = json(server.clear_annotations().await);
    assert_eq!(cleared["bridge_synced"], false);
    assert!(start.elapsed() < Duration::from_secs(5));
}
