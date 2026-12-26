//! Localhost HTTP/JSON bridge server shared with `anvil mcp`.

use anvil_core::ipc::BridgeStateSnapshot;
use anvil_core::{Annotation, Assembly, BridgeCommand, BridgeResponse, ParamOverrides, SimResult};
use anyhow::{Result, anyhow};
use eframe::egui;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::Instant;
use tiny_http::{Header, Method, Request, Response, Server, StatusCode};

/// State shared between the GUI and the background localhost HTTP bridge thread.
pub struct BridgeSharedState {
    pub script: String,
    pub params: ParamOverrides,
    pub assembly: Arc<Assembly>,
    pub annotations: Vec<Annotation>,
    pub sim_result: Option<SimResult>,
    /// Incremented whenever script, params, or assembly change.
    pub assembly_rev: u64,
    /// Incremented whenever annotations change.
    pub annotations_rev: u64,
    /// Incremented whenever `sim_result` changes (set or cleared).
    pub sim_rev: u64,
    /// Last command applied via MCP, shown as a subtle badge in the toolbar.
    pub last_mcp_event: Option<String>,
    pub last_mcp_update: Option<Instant>,
    egui_ctx: Option<egui::Context>,
}

impl BridgeSharedState {
    pub fn new(script: String, params: ParamOverrides, assembly: Arc<Assembly>) -> Self {
        Self {
            script,
            params,
            assembly,
            annotations: Vec::new(),
            sim_result: None,
            assembly_rev: 0,
            annotations_rev: 0,
            sim_rev: 0,
            last_mcp_event: None,
            last_mcp_update: None,
            egui_ctx: None,
        }
    }

    pub fn set_egui_ctx(&mut self, ctx: egui::Context) {
        self.egui_ctx = Some(ctx);
    }

    pub fn request_repaint(&self) {
        if let Some(ctx) = &self.egui_ctx {
            ctx.request_repaint();
        }
    }
}

/// Background localhost HTTP server accepting commands from `anvil mcp`.
pub struct BridgeServer {
    port: u16,
    shutdown: Arc<AtomicBool>,
    server: Arc<Server>,
    worker: Option<JoinHandle<()>>,
}

impl BridgeServer {
    /// Starts listening on `127.0.0.1:<port>`. Passing port `0` binds an ephemeral port.
    pub fn start(port: u16, shared: Arc<Mutex<BridgeSharedState>>) -> Result<Self> {
        let server = Server::http(("127.0.0.1", port))
            .map_err(|err| anyhow!("failed to bind bridge on 127.0.0.1:{port}: {err}"))?;
        let actual_port = server
            .server_addr()
            .to_ip()
            .map_or(port, |addr| addr.port());
        let server = Arc::new(server);
        let shutdown = Arc::new(AtomicBool::new(false));

        let worker_server = Arc::clone(&server);
        let worker_shutdown = Arc::clone(&shutdown);
        let worker = thread::Builder::new()
            .name(format!("anvil-bridge-{actual_port}"))
            .spawn(move || serve_loop(&worker_server, &worker_shutdown, &shared))
            .map_err(|err| anyhow!("failed to spawn bridge thread: {err}"))?;

        tracing::info!(port = actual_port, "bridge server listening");
        Ok(Self {
            port: actual_port,
            shutdown,
            server,
            worker: Some(worker),
        })
    }

    pub fn port(&self) -> u16 {
        self.port
    }
}

impl Drop for BridgeServer {
    fn drop(&mut self) {
        self.shutdown.store(true, Ordering::Release);
        self.server.unblock();
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

fn serve_loop(server: &Server, shutdown: &AtomicBool, shared: &Arc<Mutex<BridgeSharedState>>) {
    loop {
        if shutdown.load(Ordering::Acquire) {
            break;
        }
        let request = match server.recv() {
            Ok(req) => req,
            Err(_) => break,
        };
        if shutdown.load(Ordering::Acquire) {
            let _ = respond_json(
                request,
                503,
                &BridgeResponse::Error {
                    message: "bridge shutting down".into(),
                },
            );
            break;
        }
        handle_request(request, shared);
    }
}

fn handle_request(mut request: Request, shared: &Arc<Mutex<BridgeSharedState>>) {
    let url = request.url().split('?').next().unwrap_or("");
    match (request.method(), url) {
        (&Method::Get, "/health") => {
            let _ = respond_raw_json(request, 200, r#"{"status":"ok"}"#.to_owned());
        }
        (&Method::Post, "/command") => {
            let mut body = String::new();
            if let Err(err) = request.as_reader().read_to_string(&mut body) {
                let _ = respond_json(
                    request,
                    400,
                    &BridgeResponse::Error {
                        message: format!("failed to read request body: {err}"),
                    },
                );
                return;
            }
            let cmd: BridgeCommand = match serde_json::from_str(&body) {
                Ok(cmd) => cmd,
                Err(err) => {
                    let _ = respond_json(
                        request,
                        400,
                        &BridgeResponse::Error {
                            message: format!("invalid bridge command JSON: {err}"),
                        },
                    );
                    return;
                }
            };
            let response = handle_command(shared, cmd);
            let _ = respond_json(request, 200, &response);
        }
        _ => {
            let message = format!("unknown route {} {}", request.method(), request.url());
            let _ = respond_json(request, 404, &BridgeResponse::Error { message });
        }
    }
}

/// Processes a single [`BridgeCommand`] against the shared GUI state.
pub fn handle_command(
    shared: &Arc<Mutex<BridgeSharedState>>,
    cmd: BridgeCommand,
) -> BridgeResponse {
    match cmd {
        BridgeCommand::Ping => BridgeResponse::Ok {
            message: Some("pong".into()),
            state: None,
        },
        BridgeCommand::SetScript { script, params } => {
            let assembly = match anvil_cad::evaluate_script(&script, &params) {
                Ok(assembly) => Arc::new(assembly),
                Err(err) => {
                    return BridgeResponse::Error {
                        message: format!("{err:#}"),
                    };
                }
            };
            let mut state = lock_state(shared);
            state.script = script;
            state.params = params;
            state.assembly = assembly;
            state.sim_result = None;
            state.assembly_rev = state.assembly_rev.wrapping_add(1);
            state.sim_rev = state.sim_rev.wrapping_add(1);
            state.last_mcp_event = Some("SetScript".into());
            state.last_mcp_update = Some(Instant::now());
            state.request_repaint();
            BridgeResponse::Ok {
                message: Some("script evaluated and applied".into()),
                state: None,
            }
        }
        BridgeCommand::UpdateParams { params, .. } => {
            let (script, mut merged_params) = {
                let state = lock_state(shared);
                (state.script.clone(), state.params.clone())
            };
            for (k, v) in params {
                merged_params.insert(k, v);
            }
            let assembly = match anvil_cad::evaluate_script(&script, &merged_params) {
                Ok(assembly) => Arc::new(assembly),
                Err(err) => {
                    return BridgeResponse::Error {
                        message: format!("{err:#}"),
                    };
                }
            };
            let mut state = lock_state(shared);
            state.params = merged_params;
            state.assembly = assembly;
            state.sim_result = None;
            state.assembly_rev = state.assembly_rev.wrapping_add(1);
            state.sim_rev = state.sim_rev.wrapping_add(1);
            state.last_mcp_event = Some("UpdateParams".into());
            state.last_mcp_update = Some(Instant::now());
            state.request_repaint();
            BridgeResponse::Ok {
                message: Some("parameters updated".into()),
                state: None,
            }
        }
        BridgeCommand::GetState => {
            let state = lock_state(shared);
            let snapshot = BridgeStateSnapshot {
                script: state.script.clone(),
                params: state.params.clone(),
                annotations: state.annotations.clone(),
            };
            BridgeResponse::Ok {
                message: None,
                state: Some(snapshot),
            }
        }
        BridgeCommand::SetSimResult { result, .. } => {
            let mut state = lock_state(shared);
            state.sim_result = Some(result);
            state.sim_rev = state.sim_rev.wrapping_add(1);
            state.last_mcp_event = Some("SetSimResult".into());
            state.last_mcp_update = Some(Instant::now());
            state.request_repaint();
            BridgeResponse::Ok {
                message: Some("simulation result loaded".into()),
                state: None,
            }
        }
        BridgeCommand::ClearAnnotations => {
            let mut state = lock_state(shared);
            state.annotations.clear();
            state.annotations_rev = state.annotations_rev.wrapping_add(1);
            state.last_mcp_event = Some("ClearAnnotations".into());
            state.last_mcp_update = Some(Instant::now());
            state.request_repaint();
            BridgeResponse::Ok {
                message: Some("annotations cleared".into()),
                state: None,
            }
        }
    }
}

pub fn lock_state(shared: &Arc<Mutex<BridgeSharedState>>) -> std::sync::MutexGuard<'_, BridgeSharedState> {
    shared.lock().unwrap_or_else(PoisonError::into_inner)
}

fn respond_json(request: Request, status: u16, payload: &BridgeResponse) -> std::io::Result<()> {
    let body = serde_json::to_string(payload)
        .unwrap_or_else(|_| r#"{"status":"error","message":"serialization failed"}"#.to_owned());
    respond_raw_json(request, status, body)
}

fn respond_raw_json(request: Request, status: u16, body: String) -> std::io::Result<()> {
    let mut response = Response::from_string(body).with_status_code(StatusCode(status));
    if let Ok(header) = Header::from_bytes("Content-Type", "application/json") {
        response = response.with_header(header);
    }
    request.respond(response)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::examples::PHONE_STAND_JS;
    use anvil_core::{ContactMode, SimKeyframe};
    use std::collections::BTreeMap;
    use std::io::{Read, Write};
    use std::net::TcpStream;

    fn http_request(port: u16, method: &str, path: &str, body: Option<&str>) -> (u16, String) {
        let mut stream = TcpStream::connect(("127.0.0.1", port)).expect("connect bridge");
        let payload = body.unwrap_or("");
        let req = format!(
            "{method} {path} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{payload}",
            payload.len()
        );
        stream.write_all(req.as_bytes()).expect("write request");
        stream.flush().expect("flush");

        let mut raw = String::new();
        stream.read_to_string(&mut raw).expect("read response");
        let (head, resp_body) = raw.split_once("\r\n\r\n").expect("HTTP separator");
        let status = head
            .lines()
            .next()
            .and_then(|line| line.split_whitespace().nth(1))
            .and_then(|code| code.parse::<u16>().ok())
            .expect("HTTP status code");
        (status, resp_body.to_owned())
    }

    fn post_command(port: u16, cmd: &BridgeCommand) -> (u16, BridgeResponse) {
        let body = serde_json::to_string(cmd).expect("serialize command");
        let (status, resp_body) = http_request(port, "POST", "/command", Some(&body));
        let parsed: BridgeResponse =
            serde_json::from_str(&resp_body).expect("parse BridgeResponse");
        (status, parsed)
    }

    #[test]
    fn bridge_http_round_trip_all_commands() {
        let initial_asm =
            Arc::new(anvil_cad::evaluate_script(PHONE_STAND_JS, &ParamOverrides::new()).unwrap());
        let shared = Arc::new(Mutex::new(BridgeSharedState::new(
            PHONE_STAND_JS.to_owned(),
            ParamOverrides::new(),
            initial_asm,
        )));
        let server = BridgeServer::start(0, Arc::clone(&shared)).expect("start ephemeral bridge");
        let port = server.port();
        assert_ne!(port, 0);

        // GET /health
        let (status, body) = http_request(port, "GET", "/health", None);
        assert_eq!(status, 200);
        assert_eq!(
            serde_json::from_str::<serde_json::Value>(&body).unwrap(),
            serde_json::json!({"status": "ok"})
        );

        // Ping
        let (status, resp) = post_command(port, &BridgeCommand::Ping);
        assert_eq!(status, 200);
        match resp {
            BridgeResponse::Ok { message, state } => {
                assert_eq!(message.as_deref(), Some("pong"));
                assert!(state.is_none());
            }
            other => panic!("unexpected Ping response: {other:?}"),
        }

        // Invalid JS script returns BridgeResponse::Error and preserves prior valid state
        let rev_before = lock_state(&shared).assembly_rev;
        let (status, resp) = post_command(
            port,
            &BridgeCommand::SetScript {
                script: "this is not valid javascript {{{".into(),
                params: ParamOverrides::new(),
            },
        );
        assert_eq!(status, 200);
        match resp {
            BridgeResponse::Error { message } => assert!(!message.is_empty()),
            other => panic!("expected Error for invalid JS, got {other:?}"),
        }
        assert_eq!(lock_state(&shared).assembly_rev, rev_before);

        // Valid SetScript updates assembly and params
        let simple_script = r#"
            const w = param("w", 20, { min: 10, max: 50 });
            assembly("block").part("body", box(w, 20, 10));
        "#;
        let mut overrides = ParamOverrides::new();
        overrides.insert("w".into(), 30.0);
        let (status, resp) = post_command(
            port,
            &BridgeCommand::SetScript {
                script: simple_script.into(),
                params: overrides,
            },
        );
        assert_eq!(status, 200);
        assert!(matches!(resp, BridgeResponse::Ok { .. }));
        {
            let st = lock_state(&shared);
            assert_eq!(st.assembly.name, "block");
            assert!((st.assembly.parts[0].stats.size_mm[0] - 30.0).abs() < 0.05);
            assert_eq!(st.last_mcp_event.as_deref(), Some("SetScript"));
        }

        // UpdateParams merges overrides and re-evaluates
        let mut delta = ParamOverrides::new();
        delta.insert("w".into(), 42.0);
        let (status, resp) = post_command(
            port,
            &BridgeCommand::UpdateParams {
                params: delta,
                expected_script_hash: None,
            },
        );
        assert_eq!(status, 200);
        assert!(matches!(resp, BridgeResponse::Ok { .. }));
        {
            let st = lock_state(&shared);
            assert!((st.assembly.parts[0].stats.size_mm[0] - 42.0).abs() < 0.05);
            assert_eq!(st.params.get("w").copied(), Some(42.0));
        }

        // Seed an annotation, verify GetState returns it, then ClearAnnotations clears it
        {
            let mut st = lock_state(&shared);
            st.annotations.push(Annotation {
                id: 1,
                part: Some("body".into()),
                point_mm: [10.0, 5.0, 10.0],
                normal: [0.0, 0.0, 1.0],
                text: "check fillet".into(),
            });
        }
        let (status, resp) = post_command(port, &BridgeCommand::GetState);
        assert_eq!(status, 200);
        match resp {
            BridgeResponse::Ok {
                state: Some(snap), ..
            } => {
                assert_eq!(snap.script, simple_script);
                assert_eq!(snap.params.get("w").copied(), Some(42.0));
                assert_eq!(snap.annotations.len(), 1);
                assert_eq!(snap.annotations[0].text, "check fillet");
            }
            other => panic!("unexpected GetState response: {other:?}"),
        }

        let (status, resp) = post_command(port, &BridgeCommand::ClearAnnotations);
        assert_eq!(status, 200);
        assert!(matches!(resp, BridgeResponse::Ok { .. }));
        assert!(lock_state(&shared).annotations.is_empty());

        // SetSimResult stores result and bumps sim_rev
        let sim_rev_before = lock_state(&shared).sim_rev;
        let sim_res = SimResult {
            test_name: "smoke".into(),
            duration_s: 1.0,
            contact_mode: ContactMode::Hybrid,
            passed: true,
            summary: "ok".into(),
            part_summaries: Vec::new(),
            tip_sweep: Vec::new(),
            interference_events: Vec::new(),
            min_observed_clearance_mm: Some(0.5),
            keyframes: vec![SimKeyframe {
                time_s: 0.0,
                poses: BTreeMap::new(),
            }],
        };
        let (status, resp) = post_command(
            port,
            &BridgeCommand::SetSimResult {
                result: sim_res,
                expected_design_hash: None,
            },
        );
        assert_eq!(status, 200);
        assert!(matches!(resp, BridgeResponse::Ok { .. }));
        {
            let st = lock_state(&shared);
            assert!(st.sim_rev > sim_rev_before);
            assert_eq!(
                st.sim_result.as_ref().map(|r| r.test_name.as_str()),
                Some("smoke")
            );
        }

        // Invalid JSON body returns 400
        let (status, _) = http_request(port, "POST", "/command", Some("{bad json"));
        assert_eq!(status, 400);

        // Unknown route returns 404
        let (status, _) = http_request(port, "GET", "/nope", None);
        assert_eq!(status, 404);

        drop(server);
    }
}
