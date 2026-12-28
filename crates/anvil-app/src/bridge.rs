//! Localhost HTTP/JSON bridge server shared with `anvil mcp`.

use crate::http::{HttpServer, Limits, Request, Response};
use anvil_core::ipc::{BridgeStateSnapshot, BridgeViewSync};
use anvil_core::{
    Annotation, Assembly, BridgeCommand, BridgeResponse, LoadCase, ParamOverrides, SimResult,
    StressAnalysis, design_fingerprint, script_fingerprint,
};
use anyhow::{Result, anyhow};
use eframe::egui;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError, mpsc};
use std::thread;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

/// Evaluations of an `UpdateParams` command before it gives up on a design that keeps changing.
const UPDATE_ATTEMPTS: usize = 3;

/// A curated stress result pushed by an MCP agent (with optional ghosted/hidden context parts).
#[derive(Debug, Clone)]
pub struct AgentStressEntry {
    pub label: String,
    pub load: LoadCase,
    pub analysis: StressAnalysis,
    pub ghost_parts: Vec<String>,
    pub hide_parts: Vec<String>,
}

/// State shared between the GUI and the background localhost HTTP bridge threads.
pub struct BridgeSharedState {
    /// Identifies this window among all windows, also those that used the same port before.
    pub window_id: String,
    /// Token that the launching process passed to recognize the window it started.
    pub launch_token: Option<String>,
    pub script: String,
    pub params: ParamOverrides,
    pub assembly: Arc<Assembly>,
    pub annotations: Vec<Annotation>,
    pub sim_result: Option<SimResult>,
    /// Curated stress analyses pushed by MCP agents for the current design.
    pub stress_results: Vec<AgentStressEntry>,
    /// Label of the most recently pushed/updated agent stress entry.
    pub latest_stress_label: Option<String>,
    /// Most recent viewport/inspection sync requested by an MCP tool.
    pub pending_view: Option<BridgeViewSync>,
    /// Incremented whenever script, params, or assembly change.
    pub assembly_rev: u64,
    /// Incremented whenever annotations change.
    pub annotations_rev: u64,
    /// Incremented whenever `sim_result` changes (set or cleared).
    pub sim_rev: u64,
    /// Incremented whenever `stress_results` changes (pushed or cleared).
    pub stress_rev: u64,
    /// Incremented whenever `pending_view` changes.
    pub view_rev: u64,
    /// Last command applied via MCP, shown as a subtle badge in the toolbar.
    pub last_mcp_event: Option<String>,
    pub last_mcp_update: Option<Instant>,
    /// Set when an MCP client asks for the window to close, until the GUI acts on it.
    pub close_requested: bool,
    egui_ctx: Option<egui::Context>,
}

impl BridgeSharedState {
    pub fn new(script: String, params: ParamOverrides, assembly: Arc<Assembly>) -> Self {
        Self {
            window_id: new_window_id(),
            launch_token: None,
            script,
            params,
            assembly,
            annotations: Vec::new(),
            sim_result: None,
            stress_results: Vec::new(),
            latest_stress_label: None,
            pending_view: None,
            assembly_rev: 0,
            annotations_rev: 0,
            sim_rev: 0,
            stress_rev: 0,
            view_rev: 0,
            last_mcp_event: None,
            last_mcp_update: None,
            close_requested: false,
            egui_ctx: None,
        }
    }

    pub fn set_egui_ctx(&mut self, ctx: egui::Context) {
        self.egui_ctx = Some(ctx);
    }

    /// Installs an evaluated design and drops the simulation result of the previous one.
    pub fn replace_design(
        &mut self,
        script: String,
        params: ParamOverrides,
        assembly: Arc<Assembly>,
    ) {
        self.script = script;
        self.params = params;
        self.assembly = assembly;
        self.assembly_rev = self.assembly_rev.wrapping_add(1);
        self.set_sim_result(None);
        self.clear_stress_results();
    }

    pub fn set_sim_result(&mut self, result: Option<SimResult>) {
        self.sim_result = result;
        self.sim_rev = self.sim_rev.wrapping_add(1);
    }

    pub fn push_stress_result(&mut self, entry: AgentStressEntry) {
        let label = entry.label.clone();
        if let Some(existing) = self
            .stress_results
            .iter_mut()
            .find(|e| e.label == entry.label)
        {
            *existing = entry;
        } else {
            self.stress_results.push(entry);
        }
        self.latest_stress_label = Some(label);
        self.stress_rev = self.stress_rev.wrapping_add(1);
    }

    pub fn clear_stress_results(&mut self) {
        if !self.stress_results.is_empty() || self.latest_stress_label.is_some() {
            self.stress_results.clear();
            self.latest_stress_label = None;
            self.stress_rev = self.stress_rev.wrapping_add(1);
        }
    }

    pub fn edit_annotations(&mut self, edit: impl FnOnce(&mut Vec<Annotation>)) {
        edit(&mut self.annotations);
        self.annotations_rev = self.annotations_rev.wrapping_add(1);
    }

    /// Notes a command that MCP applied and wakes the GUI to show it.
    fn record_mcp_event(&mut self, event: &str) {
        self.last_mcp_event = Some(event.into());
        self.last_mcp_update = Some(Instant::now());
        if let Some(ctx) = &self.egui_ctx {
            ctx.request_repaint();
        }
    }
}

/// An ID that no other window has: the process and counter tell apart the windows that exist now,
/// and the time those of an earlier process with the same ID.
fn new_window_id() -> String {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let count = NEXT.fetch_add(1, Ordering::Relaxed);
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |elapsed| elapsed.as_nanos());
    format!("{:x}-{count:x}-{nanos:x}", std::process::id())
}

/// Whether `new` is another design rather than an edited version of `old`: it has another name, or
/// no part in common.
pub fn is_different_design(old: &Assembly, new: &Assembly) -> bool {
    old.name != new.name || !new.parts.iter().any(|p| old.part_by_name(&p.name).is_some())
}

/// Background localhost HTTP server accepting commands from `anvil mcp`.
pub struct BridgeServer {
    http: HttpServer,
}

/// A command and where to send its outcome.
type Job = (BridgeCommand, mpsc::Sender<BridgeResponse>);

impl BridgeServer {
    /// Starts listening on `127.0.0.1:<port>`. Passing port `0` binds an ephemeral port.
    pub fn start(port: u16, shared: Arc<Mutex<BridgeSharedState>>) -> Result<Self> {
        Self::start_with_limits(port, shared, Limits::default())
    }

    fn start_with_limits(
        port: u16,
        shared: Arc<Mutex<BridgeSharedState>>,
        limits: Limits,
    ) -> Result<Self> {
        // Queued commands run one by one, in the order in which their requests were completed. The
        // thread ends with the last sender, which the connection handler owns.
        let (jobs, queue) = mpsc::channel::<Job>();
        let state = Arc::clone(&shared);
        let http = HttpServer::start(port, limits, move |request| route(request, &state, &jobs))
            .map_err(|err| anyhow!("failed to start bridge on 127.0.0.1:{port}: {err}"))?;
        thread::Builder::new()
            .name(format!("anvil-bridge-{}", http.port()))
            .spawn(move || {
                for (cmd, reply) in queue {
                    let _ = reply.send(handle_command(&shared, cmd));
                }
            })
            .map_err(|err| anyhow!("failed to spawn bridge thread: {err}"))?;

        tracing::info!(port = http.port(), "bridge server listening");
        Ok(Self { http })
    }

    pub fn port(&self) -> u16 {
        self.http.port()
    }
}

fn route(
    request: &mut Request<'_>,
    shared: &Arc<Mutex<BridgeSharedState>>,
    jobs: &mpsc::Sender<Job>,
) -> Response {
    match (request.method(), request.path()) {
        ("GET", "/health") => health(shared),
        ("POST", "/command") => {
            receive_command(request, shared, jobs).unwrap_or_else(|refusal| refusal)
        }
        (method, path) => Response::error(404, format!("unknown route {method} {path}")),
    }
}

/// Tells which window serves this port.
fn health(shared: &Mutex<BridgeSharedState>) -> Response {
    let state = lock_state(shared);
    let body = serde_json::json!({
        "status": "ok",
        "window_id": state.window_id,
        "token": state.launch_token,
    });
    Response::json(200, body.to_string())
}

/// Whether a command only holds the state lock briefly and evaluates nothing, so that it can be
/// answered while the queue is busy.
fn is_immediate(cmd: &BridgeCommand) -> bool {
    match cmd {
        BridgeCommand::Ping | BridgeCommand::GetState | BridgeCommand::CloseWindow => true,
        BridgeCommand::SetScript { .. }
        | BridgeCommand::UpdateParams { .. }
        | BridgeCommand::SetSimResult { .. }
        | BridgeCommand::SetStressResult { .. }
        | BridgeCommand::SetView(_)
        | BridgeCommand::ClearAnnotations => false,
    }
}

/// Runs a command and returns its outcome. Immediate commands run on this connection's thread, and
/// all others in turn on the bridge thread.
fn receive_command(
    request: &mut Request<'_>,
    shared: &Arc<Mutex<BridgeSharedState>>,
    jobs: &mpsc::Sender<Job>,
) -> Result<Response, Response> {
    refuse_web_pages(request)?;
    let body = request.read_body()?;
    let cmd: BridgeCommand = serde_json::from_slice(&body)
        .map_err(|err| Response::error(400, format!("invalid bridge command JSON: {err}")))?;

    let outcome = if is_immediate(&cmd) {
        handle_command(shared, cmd)
    } else {
        let unavailable = || Response::error(500, "the bridge could not run the command");
        let (reply, outcome) = mpsc::channel();
        jobs.send((cmd, reply)).map_err(|_| unavailable())?;
        outcome.recv().map_err(|_| unavailable())?
    };
    let body = serde_json::to_string(&outcome)
        .map_err(|err| Response::error(500, format!("failed to serialize the response: {err}")))?;
    Ok(Response::json(200, body))
}

/// Refuses requests that a web page in the user's browser could have sent.
///
/// Browsers add `Origin` to cross-origin POSTs, ask for permission before sending JSON, and name
/// the page's own domain in `Host` when that domain is rebound to a loopback address.
fn refuse_web_pages(request: &Request<'_>) -> Result<(), Response> {
    if request.headers("Origin").next().is_some() {
        return Err(Response::error(403, "requests from web pages are refused"));
    }
    if !request.headers("Host").all(is_loopback_host) {
        return Err(Response::error(403, "the Host header must name this machine"));
    }
    let mut content_types = request.headers("Content-Type").peekable();
    if content_types.peek().is_none() || !content_types.all(is_json) {
        return Err(Response::error(415, "the Content-Type must be application/json"));
    }
    Ok(())
}

fn is_json(content_type: &str) -> bool {
    let media_type = content_type.split(';').next().unwrap_or_default().trim();
    media_type.eq_ignore_ascii_case("application/json")
}

/// Whether a `Host` header names a loopback host, with or without a port.
fn is_loopback_host(host: &str) -> bool {
    ["localhost", "127.0.0.1", "[::1]"].iter().any(|name| {
        let (Some(start), Some(rest)) = (host.get(..name.len()), host.get(name.len()..)) else {
            return false;
        };
        let port_ok = rest.is_empty()
            || rest
                .strip_prefix(':')
                .is_some_and(|port| port.parse::<u16>().is_ok());
        start.eq_ignore_ascii_case(name) && port_ok
    })
}

/// Processes a single [`BridgeCommand`] against the shared GUI state.
pub fn handle_command(
    shared: &Arc<Mutex<BridgeSharedState>>,
    cmd: BridgeCommand,
) -> BridgeResponse {
    let outcome = match cmd {
        BridgeCommand::Ping => Ok("pong"),
        BridgeCommand::SetScript { script, params } => set_script(shared, script, params),
        BridgeCommand::UpdateParams {
            params,
            expected_script_hash,
        } => update_params(
            shared,
            &params,
            expected_script_hash.as_deref(),
            anvil_cad::evaluate_script,
        ),
        BridgeCommand::GetState => {
            let state = lock_state(shared);
            let annotations = state.annotations.clone();
            return BridgeResponse::Ok {
                message: None,
                state: Some(BridgeStateSnapshot {
                    script: state.script.clone(),
                    params: state.params.clone(),
                    annotations: annotations.clone(),
                    window_id: Some(state.window_id.clone()),
                }),
                annotations,
            };
        }
        BridgeCommand::SetSimResult {
            result,
            expected_design_hash,
        } => set_sim_result(shared, result, expected_design_hash.as_deref()),
        BridgeCommand::SetStressResult {
            label,
            load,
            ghost_parts,
            hide_parts,
            expected_design_hash,
        } => set_stress_result(
            shared,
            label,
            load,
            ghost_parts,
            hide_parts,
            expected_design_hash.as_deref(),
        ),
        BridgeCommand::SetView(view) => set_view(shared, view),
        BridgeCommand::ClearAnnotations => {
            let mut state = lock_state(shared);
            state.edit_annotations(Vec::clear);
            state.record_mcp_event("ClearAnnotations");
            Ok("annotations cleared")
        }
        BridgeCommand::CloseWindow => {
            let mut state = lock_state(shared);
            state.close_requested = true;
            state.record_mcp_event("CloseWindow");
            Ok("closing window")
        }
    };
    match outcome {
        Ok(message) => {
            let annotations = lock_state(shared).annotations.clone();
            BridgeResponse::Ok {
                message: Some(message.into()),
                state: None,
                annotations,
            }
        }
        Err(err) => BridgeResponse::Error {
            message: format!("{err:#}"),
        },
    }
}

fn set_script(
    shared: &Mutex<BridgeSharedState>,
    script: String,
    params: ParamOverrides,
) -> Result<&'static str> {
    let assembly = Arc::new(anvil_cad::evaluate_script(&script, &params)?);
    let mut state = lock_state(shared);
    if is_different_design(&state.assembly, &assembly) {
        state.edit_annotations(Vec::clear);
    }
    state.replace_design(script, params, assembly);
    state.record_mcp_event("SetScript");
    Ok("script evaluated and applied")
}

/// Merges `params` into the current overrides.
///
/// The script is evaluated without holding the lock, so the outcome is only applied while the
/// design is still the one that was evaluated. A design whose parameters changed in the meantime is
/// evaluated again with both changes.
fn update_params(
    shared: &Mutex<BridgeSharedState>,
    params: &ParamOverrides,
    expected_script_hash: Option<&str>,
    evaluate: impl Fn(&str, &ParamOverrides) -> Result<Assembly>,
) -> Result<&'static str> {
    for _ in 0..UPDATE_ATTEMPTS {
        let (script, mut merged, snapshot_rev) = {
            let state = lock_state(shared);
            (
                state.script.clone(),
                state.params.clone(),
                state.assembly_rev,
            )
        };
        if expected_script_hash.is_some_and(|hash| hash != script_fingerprint(&script)) {
            return Err(anyhow!(
                "the GUI shows another script than the one these parameters belong to"
            ));
        }
        merged.extend(params.iter().map(|(name, &value)| (name.clone(), value)));
        let assembly = Arc::new(evaluate(&script, &merged)?);

        let mut state = lock_state(shared);
        if state.assembly_rev == snapshot_rev {
            state.replace_design(script, merged, assembly);
            state.record_mcp_event("UpdateParams");
            return Ok("parameters updated");
        }
        if state.script != script {
            return Err(anyhow!(
                "the script was replaced in the GUI while the parameters were being applied"
            ));
        }
    }
    Err(anyhow!(
        "the design kept changing in the GUI while the parameters were being applied"
    ))
}

fn set_sim_result(
    shared: &Mutex<BridgeSharedState>,
    result: SimResult,
    expected_design_hash: Option<&str>,
) -> Result<&'static str> {
    let mut state = lock_state(shared);
    if expected_design_hash
        .is_some_and(|hash| hash != design_fingerprint(&state.script, &state.params))
    {
        return Err(anyhow!(
            "the GUI shows another design than the one that was simulated"
        ));
    }
    let parts = &result.part_summaries;
    if !parts.is_empty()
        && !parts
            .iter()
            .any(|p| state.assembly.part_by_name(&p.name).is_some())
    {
        return Err(anyhow!(
            "the simulation result has no part in common with the design in the GUI"
        ));
    }
    state.set_sim_result(Some(result));
    state.record_mcp_event("SetSimResult");
    Ok("simulation result loaded")
}

fn set_stress_result(
    shared: &Mutex<BridgeSharedState>,
    label: Option<String>,
    load: LoadCase,
    ghost_parts: Vec<String>,
    hide_parts: Vec<String>,
    expected_design_hash: Option<&str>,
) -> Result<&'static str> {
    if !load.force_n.iter().all(|v| v.is_finite()) {
        return Err(anyhow!("stress force vector must be finite"));
    }
    if let Some(pt) = load.point_mm
        && !pt.iter().all(|v| v.is_finite())
    {
        return Err(anyhow!("stress load point must be finite"));
    }

    let (assembly, snapshot_rev) = {
        let state = lock_state(shared);
        if expected_design_hash
            .is_some_and(|hash| hash != design_fingerprint(&state.script, &state.params))
        {
            return Err(anyhow!(
                "the GUI shows another design than the one that was stress-analyzed"
            ));
        }
        if state.assembly.part_by_name(&load.part).is_none() {
            return Err(anyhow!(
                "the stress load refers to unknown part '{}'",
                load.part
            ));
        }
        for name in ghost_parts.iter().chain(&hide_parts) {
            if state.assembly.part_by_name(name).is_none() {
                return Err(anyhow!(
                    "stress visibility override refers to unknown part '{name}'"
                ));
            }
        }
        (Arc::clone(&state.assembly), state.assembly_rev)
    };

    // Compute the full subdivided FEA field locally on the bridge worker thread so HTTP payloads
    // stay tiny (< 1 KB) and never exceed the bridge body cap.
    let analysis = anvil_sim::analyze_stress(&assembly, &load)?;

    let mut state = lock_state(shared);
    if state.assembly_rev != snapshot_rev {
        return Err(anyhow!(
            "the design changed in the GUI while the stress case was being analyzed"
        ));
    }
    let name = label.unwrap_or_else(|| format!("{} stress", analysis.report.part));
    state.push_stress_result(AgentStressEntry {
        label: name,
        load,
        analysis,
        ghost_parts,
        hide_parts,
    });
    state.record_mcp_event("SetStressResult");
    Ok("stress result loaded")
}

fn set_view(shared: &Mutex<BridgeSharedState>, view: BridgeViewSync) -> Result<&'static str> {
    let mut state = lock_state(shared);
    if view
        .expected_design_hash
        .as_deref()
        .is_some_and(|hash| hash != design_fingerprint(&state.script, &state.params))
    {
        return Err(anyhow!(
            "the GUI shows another design than the one this view belongs to"
        ));
    }
    if let Some(opacities) = &view.part_opacity {
        for (name, &alpha) in opacities {
            if !alpha.is_finite() || !(0.0..=1.0).contains(&alpha) {
                return Err(anyhow!(
                    "part_opacity for '{name}' must be a finite number from 0 to 1"
                ));
            }
        }
    }
    state.pending_view = Some(view);
    state.view_rev = state.view_rev.wrapping_add(1);
    state.record_mcp_event("SetView");
    Ok("view synced")
}

pub fn lock_state(
    shared: &Mutex<BridgeSharedState>,
) -> std::sync::MutexGuard<'_, BridgeSharedState> {
    shared.lock().unwrap_or_else(PoisonError::into_inner)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::examples::PHONE_STAND_JS;
    use anvil_core::{ContactMode, SimKeyframe};
    use std::collections::BTreeMap;
    use std::io::{Read, Write};
    use std::net::TcpStream;
    use std::time::Duration;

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
        let health: serde_json::Value = serde_json::from_str(&body).unwrap();
        assert_eq!(health["status"], "ok");

        // Ping
        let (status, resp) = post_command(port, &BridgeCommand::Ping);
        assert_eq!(status, 200);
        match resp {
            BridgeResponse::Ok { message, state, .. } => {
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
            status: anvil_core::SimStatus::Passed,
            diverged: false,
            summary: "ok".into(),
            part_summaries: Vec::new(),
            force_sweep: Vec::new(),
            interference_events: Vec::new(),
            min_observed_clearance_mm: Some(0.5),
            pair_clearances: Vec::new(),
            clearance_snapshots: 0,
            resolved: anvil_core::SimResolvedInfo::default(),
            warnings: Vec::new(),
            failures: Vec::new(),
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

    const PLATE_JS: &str = r#"
        const w = param("w", 20, { min: 10, max: 50 });
        const h = param("h", 5, { min: 1, max: 9 });
        assembly("plate").part("body", box(w, 20, h));
    "#;
    const POST_JS: &str = r#"
        const w = param("w", 7, { min: 1, max: 50 });
        assembly("post").part("pillar", box(w, w, 90));
    "#;

    fn shared_design(script: &str) -> Arc<Mutex<BridgeSharedState>> {
        let params = ParamOverrides::new();
        let assembly = Arc::new(anvil_cad::evaluate_script(script, &params).unwrap());
        let state = BridgeSharedState::new(script.to_owned(), params, assembly);
        Arc::new(Mutex::new(state))
    }

    fn overrides(values: &[(&str, f64)]) -> ParamOverrides {
        values.iter().map(|&(k, v)| (k.to_owned(), v)).collect()
    }

    fn sim_result(parts: &[&str]) -> SimResult {
        SimResult {
            test_name: "t".into(),
            duration_s: 1.0,
            contact_mode: ContactMode::Hybrid,
            status: anvil_core::SimStatus::Passed,
            diverged: false,
            summary: "ok".into(),
            part_summaries: parts
                .iter()
                .map(|name| anvil_core::PartMotionSummary {
                    name: (*name).into(),
                    start_pose: anvil_core::Pose::default(),
                    final_pose: anvil_core::Pose::default(),
                    start_com_mm: [0.0; 3],
                    final_com_mm: [0.0; 3],
                    delta_position_world_mm: [0.0; 3],
                    delta_position_local_mm: [0.0; 3],
                    max_displacement_mm: 0.0,
                    delta_rotation_world_deg: [0.0; 3],
                    delta_rotation_local_deg: [0.0; 3],
                    net_rotation_axis_world: [0.0; 3],
                    net_rotation_axis_local: [0.0; 3],
                    net_rotation_deg: 0.0,
                    total_rotation_deg: 0.0,
                    max_tilt_deg: 0.0,
                    min_com_z_mm: 0.0,
                    max_com_z_mm: 0.0,
                    final_linvel_mm_s: [0.0; 3],
                    final_angvel_deg_s: [0.0; 3],
                })
                .collect(),
            force_sweep: Vec::new(),
            interference_events: Vec::new(),
            min_observed_clearance_mm: None,
            pair_clearances: Vec::new(),
            clearance_snapshots: 0,
            resolved: anvil_core::SimResolvedInfo::default(),
            warnings: Vec::new(),
            failures: Vec::new(),
            keyframes: Vec::new(),
        }
    }

    fn is_ok(response: &BridgeResponse) -> bool {
        matches!(response, BridgeResponse::Ok { .. })
    }

    /// The displayed assembly must be what the displayed script and parameters produce.
    fn assert_consistent(state: &BridgeSharedState) {
        let expected = anvil_cad::evaluate_script(&state.script, &state.params).unwrap();
        assert_eq!(state.assembly.name, expected.name);
        assert_eq!(
            state.assembly.parts[0].stats.size_mm,
            expected.parts[0].stats.size_mm
        );
    }

    /// Sends `request` as it is and returns the status of the response.
    fn raw_status(port: u16, request: &str) -> u16 {
        let mut stream = TcpStream::connect(("127.0.0.1", port)).unwrap();
        stream.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
        stream.write_all(request.as_bytes()).unwrap();
        let mut response = String::new();
        stream.read_to_string(&mut response).unwrap();
        response.split(' ').nth(1).unwrap().parse().unwrap()
    }

    /// Status of a Ping with the given headers instead of the usual ones.
    fn ping_status(port: u16, headers: &[&str]) -> u16 {
        let body = r#"{"cmd":"ping"}"#;
        let headers: String = headers.iter().map(|h| format!("{h}\r\n")).collect();
        let length = body.len();
        raw_status(
            port,
            &format!("POST /command HTTP/1.1\r\n{headers}Content-Length: {length}\r\n\r\n{body}"),
        )
    }

    fn health_of(port: u16) -> serde_json::Value {
        let (status, body) = http_request(port, "GET", "/health", None);
        assert_eq!(status, 200);
        serde_json::from_str(&body).unwrap()
    }

    #[test]
    fn health_and_state_identify_the_window() {
        let shared = shared_design(PLATE_JS);
        let server = BridgeServer::start(0, Arc::clone(&shared)).unwrap();
        let window_id = lock_state(&shared).window_id.clone();
        assert!(!window_id.is_empty());
        assert_eq!(
            health_of(server.port()),
            serde_json::json!({"status": "ok", "window_id": window_id, "token": null})
        );

        lock_state(&shared).launch_token = Some("a \"quoted\" token".into());
        assert_eq!(
            health_of(server.port()),
            serde_json::json!({
                "status": "ok",
                "window_id": window_id,
                "token": "a \"quoted\" token",
            })
        );

        match post_command(server.port(), &BridgeCommand::GetState).1 {
            BridgeResponse::Ok {
                state: Some(snapshot),
                ..
            } => assert_eq!(snapshot.window_id, Some(window_id.clone())),
            other => panic!("unexpected GetState response: {other:?}"),
        }

        let other = BridgeServer::start(0, shared_design(PLATE_JS)).unwrap();
        assert_ne!(health_of(other.port())["window_id"], window_id);
    }

    #[test]
    fn immediate_commands_are_answered_while_a_script_evaluates() {
        const LIMIT: Duration = Duration::from_millis(200);
        let shared = shared_design(PLATE_JS);
        let server = BridgeServer::start(0, Arc::clone(&shared)).unwrap();
        let port = server.port();
        let slow = thread::spawn(move || {
            let busy = "const end = Date.now() + 2000; while (Date.now() < end) {}";
            let script = format!("{busy}{POST_JS}");
            let params = ParamOverrides::new();
            post_command(port, &BridgeCommand::SetScript { script, params }).1
        });
        // Long enough for the bridge thread to be in the middle of the evaluation.
        thread::sleep(Duration::from_millis(300));

        let started = Instant::now();
        assert_eq!(health_of(port)["status"], "ok");
        assert!(started.elapsed() < LIMIT, "/health: {:?}", started.elapsed());
        for cmd in [
            BridgeCommand::Ping,
            BridgeCommand::GetState,
            BridgeCommand::CloseWindow,
        ] {
            let started = Instant::now();
            assert!(is_ok(&post_command(port, &cmd).1));
            assert!(started.elapsed() < LIMIT, "{cmd:?}: {:?}", started.elapsed());
        }
        assert!(lock_state(&shared).close_requested);
        assert!(!slow.is_finished());
        assert_eq!(lock_state(&shared).assembly_rev, 0);

        assert!(is_ok(&slow.join().unwrap()));
        assert_eq!(lock_state(&shared).assembly.name, "post");
    }

    #[test]
    fn web_pages_cannot_send_commands() {
        let server = BridgeServer::start(0, shared_design(PLATE_JS)).unwrap();
        let port = server.port();
        let json = "Content-Type: application/json";

        for host in ["localhost", "127.0.0.1", "[::1]"] {
            assert_eq!(ping_status(port, &[json, &format!("Host: {host}")]), 200);
            let with_port = format!("Host: {host}:{port}");
            assert_eq!(ping_status(port, &[json, &with_port]), 200);
        }
        assert_eq!(ping_status(port, &[json]), 200, "Host is optional");
        let charset = "content-type: Application/JSON; charset=utf-8";
        assert_eq!(ping_status(port, &[charset]), 200);

        for origin in ["https://evil.example", "http://localhost:3000", "null"] {
            let origin = format!("Origin: {origin}");
            assert_eq!(ping_status(port, &[json, &origin]), 403, "{origin}");
        }
        for host in [
            "evil.example",
            "evil.example:27842",
            "localhost.evil.example",
            "127.0.0.1.evil.example",
            "127.0.0.1:27842.evil.example",
            "localhost:evil",
            "192.168.1.5",
            "é",
            "",
        ] {
            let host = format!("Host: {host}");
            assert_eq!(ping_status(port, &[json, &host]), 403, "{host}");
        }
        for content_type in [
            "text/plain",
            "application/x-www-form-urlencoded",
            "multipart/form-data",
            "application/jsonp",
            "text/plain; application/json",
        ] {
            let content_type = format!("Content-Type: {content_type}");
            assert_eq!(ping_status(port, &[&content_type]), 415, "{content_type}");
        }
        assert_eq!(ping_status(port, &[]), 415, "missing Content-Type");
    }

    #[test]
    fn refused_requests_do_not_run_the_command() {
        let shared = shared_design(PLATE_JS);
        let server = BridgeServer::start(0, Arc::clone(&shared)).unwrap();
        let body = serde_json::to_string(&BridgeCommand::UpdateParams {
            params: overrides(&[("w", 40.0)]),
            expected_script_hash: None,
        })
        .unwrap();
        let request = format!(
            "POST /command HTTP/1.1\r\nOrigin: https://evil.example\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
            body.len()
        );
        assert_eq!(raw_status(server.port(), &request), 403);
        assert_eq!(lock_state(&shared).assembly_rev, 0);
    }

    #[test]
    fn body_length_is_required_and_limited() {
        let server = BridgeServer::start(0, shared_design(PLATE_JS)).unwrap();
        let status = |headers: &str| {
            let request = format!(
                "POST /command HTTP/1.1\r\nContent-Type: application/json\r\n{headers}\r\n"
            );
            raw_status(server.port(), &request)
        };
        let started = Instant::now();
        assert_eq!(status(""), 413);
        assert_eq!(status("Transfer-Encoding: chunked\r\n"), 413);
        for length in ["2097153", "9999999999999", "99999999999999999999999999"] {
            assert_eq!(status(&format!("Content-Length: {length}\r\n")), 413);
        }
        assert_eq!(status("Content-Length: -1\r\n"), 400);
        assert_eq!(status("Content-Length: 5\r\nContent-Length: 6\r\n"), 400);
        // None of the announced bytes were sent, and the server did not wait for them.
        assert!(started.elapsed() < Duration::from_secs(5));

        // A body of the maximum size is read in full.
        let ping = r#"{"cmd":"ping"}"#;
        let body = format!("{ping}{}", " ".repeat(2 * 1024 * 1024 - ping.len()));
        assert_eq!(http_request(server.port(), "POST", "/command", Some(&body)).0, 200);
    }

    #[test]
    fn stalled_client_blocks_neither_others_nor_shutdown() {
        let server = BridgeServer::start(0, shared_design(PLATE_JS)).unwrap();
        let port = server.port();
        let mut stalled = TcpStream::connect(("127.0.0.1", port)).unwrap();
        stalled
            .write_all(
                b"POST /command HTTP/1.1\r\nContent-Type: application/json\r\nContent-Length: 5000\r\n\r\n{",
            )
            .unwrap();
        let _silent = TcpStream::connect(("127.0.0.1", port)).unwrap();

        let started = Instant::now();
        let (status, response) = post_command(port, &BridgeCommand::Ping);
        assert!(status == 200 && is_ok(&response));
        assert!(started.elapsed() < Duration::from_secs(2));

        let started = Instant::now();
        drop(server);
        assert!(started.elapsed() < Duration::from_secs(2));
        assert!(TcpStream::connect(("127.0.0.1", port)).is_err());
    }

    #[test]
    fn stalled_clients_are_limited_in_number_and_time() {
        let limits = Limits {
            request_timeout: Duration::from_millis(600),
            max_connections: 2,
        };
        let server =
            BridgeServer::start_with_limits(0, shared_design(PLATE_JS), limits).unwrap();
        let port = server.port();
        let mut stalled: Vec<TcpStream> = (0..2)
            .map(|_| TcpStream::connect(("127.0.0.1", port)).unwrap())
            .collect();
        stalled[0].write_all(b"POST /command HTT").unwrap();
        assert_eq!(raw_status(port, ""), 503);

        let mut response = String::new();
        stalled[0].read_to_string(&mut response).unwrap();
        assert!(response.starts_with("HTTP/1.1 408 "), "{response}");
        drop(stalled);
        let deadline = Instant::now() + Duration::from_secs(5);
        // A refusal can reach the client as a reset connection instead of a response.
        let healthy = || {
            let mut stream = TcpStream::connect(("127.0.0.1", port)).unwrap();
            let _ = stream.write_all(b"GET /health HTTP/1.1\r\n\r\n");
            let mut response = String::new();
            let _ = stream.read_to_string(&mut response);
            response.starts_with("HTTP/1.1 200 ")
        };
        while !healthy() {
            assert!(Instant::now() < deadline, "the server never recovered");
            thread::sleep(Duration::from_millis(50));
        }
    }

    #[test]
    fn update_params_checks_the_expected_script() {
        let shared = shared_design(PLATE_JS);
        let update = |hash: String| {
            handle_command(
                &shared,
                BridgeCommand::UpdateParams {
                    params: overrides(&[("w", 40.0)]),
                    expected_script_hash: Some(hash),
                },
            )
        };
        assert!(!is_ok(&update(script_fingerprint(POST_JS))));
        assert_eq!(lock_state(&shared).assembly_rev, 0);
        assert!(lock_state(&shared).params.is_empty());

        assert!(is_ok(&update(script_fingerprint(PLATE_JS))));
        assert_eq!(lock_state(&shared).params, overrides(&[("w", 40.0)]));
    }

    /// Replaces the design as the GUI does, while an MCP command is evaluating.
    fn gui_commits(shared: &Mutex<BridgeSharedState>, script: &str, params: ParamOverrides) {
        let assembly = Arc::new(anvil_cad::evaluate_script(script, &params).unwrap());
        lock_state(shared).replace_design(script.to_owned(), params, assembly);
    }

    #[test]
    fn update_params_never_pairs_a_new_script_with_an_old_assembly() {
        let shared = shared_design(PLATE_JS);
        let outcome = update_params(&shared, &overrides(&[("w", 40.0)]), None, |script, params| {
            gui_commits(&shared, POST_JS, ParamOverrides::new());
            anvil_cad::evaluate_script(script, params)
        });
        assert!(outcome.is_err());
        let state = lock_state(&shared);
        assert_eq!(state.script, POST_JS);
        assert!(state.params.is_empty());
        assert_consistent(&state);
    }

    #[test]
    fn update_params_merges_with_concurrent_gui_edits() {
        let shared = shared_design(PLATE_JS);
        let raced = std::cell::Cell::new(false);
        let outcome = update_params(&shared, &overrides(&[("w", 40.0)]), None, |script, params| {
            if !raced.replace(true) {
                gui_commits(&shared, PLATE_JS, overrides(&[("h", 8.0)]));
            }
            anvil_cad::evaluate_script(script, params)
        });
        assert!(outcome.is_ok());
        let state = lock_state(&shared);
        assert_eq!(state.params, overrides(&[("h", 8.0), ("w", 40.0)]));
        assert_consistent(&state);
        drop(state);

        // A design that never holds still is reported instead of overwritten.
        let outcome = update_params(&shared, &overrides(&[("w", 30.0)]), None, |script, params| {
            gui_commits(&shared, PLATE_JS, overrides(&[("h", 3.0)]));
            anvil_cad::evaluate_script(script, params)
        });
        assert!(outcome.is_err());
        assert_eq!(lock_state(&shared).params, overrides(&[("h", 3.0)]));
    }

    #[test]
    fn sim_results_of_other_designs_are_rejected() {
        let shared = shared_design(PLATE_JS);
        let load = |parts: &[&str], hash: Option<String>| {
            is_ok(&handle_command(
                &shared,
                BridgeCommand::SetSimResult {
                    result: sim_result(parts),
                    expected_design_hash: hash,
                },
            ))
        };
        let design = |values| Some(design_fingerprint(PLATE_JS, &overrides(values)));
        assert!(!load(&["body"], design(&[("w", 40.0)])));
        assert!(!load(&["pillar", "lid"], None));
        assert!(!load(&["pillar"], design(&[])));
        assert!(lock_state(&shared).sim_result.is_none());
        assert_eq!(lock_state(&shared).sim_rev, 0);

        assert!(load(&["body"], design(&[])));
        assert!(load(&["body", "lid"], None));
        assert!(load(&[], None), "a result without parts cannot be compared");
    }

    #[test]
    fn annotations_survive_edits_but_not_another_design() {
        let shared = shared_design(PLATE_JS);
        let pin = Annotation {
            id: 1,
            part: Some("body".into()),
            point_mm: [0.0; 3],
            normal: [0.0, 0.0, 1.0],
            text: "here".into(),
        };
        lock_state(&shared).edit_annotations(|a| a.push(pin));
        let set_script = |script: String| {
            let params = ParamOverrides::new();
            assert!(is_ok(&handle_command(
                &shared,
                BridgeCommand::SetScript { script, params },
            )));
            lock_state(&shared).annotations.len()
        };
        assert_eq!(set_script(PLATE_JS.replace("20, h", "25, h")), 1);
        let rev = lock_state(&shared).annotations_rev;
        assert_eq!(set_script(POST_JS.into()), 0);
        assert_ne!(lock_state(&shared).annotations_rev, rev);
    }

    #[test]
    fn stress_result_round_trips_over_real_http_under_body_limit() {
        let initial_asm =
            Arc::new(anvil_cad::evaluate_script(PHONE_STAND_JS, &ParamOverrides::new()).unwrap());
        let shared = Arc::new(Mutex::new(BridgeSharedState::new(
            PHONE_STAND_JS.to_owned(),
            ParamOverrides::new(),
            initial_asm,
        )));
        let server = BridgeServer::start(0, Arc::clone(&shared)).expect("start bridge");
        let port = server.port();

        let cmd = BridgeCommand::SetStressResult {
            label: Some("Stand Backrest (10 N)".into()),
            load: LoadCase {
                part: "stand".into(),
                force_n: [0.0, 10.0, 0.0],
                point_mm: None,
                support: anvil_core::SupportMode::BedContact,
                layer_normal: None,
                resolution: Default::default(),
                min_safety_factor: Some(2.5),
            },
            ghost_parts: vec!["phone".into()],
            hide_parts: vec![],
            expected_design_hash: Some(design_fingerprint(PHONE_STAND_JS, &ParamOverrides::new())),
        };
        let serialized = serde_json::to_string(&cmd).unwrap();
        assert!(
            serialized.len() < 4096,
            "SetStressResult payload must stay tiny (<4 KB), got {} bytes",
            serialized.len()
        );
        let (status, resp) = post_command(port, &cmd);
        assert_eq!(status, 200);
        assert!(is_ok(&resp), "expected Ok over HTTP, got {resp:?}");
        {
            let st = lock_state(&shared);
            assert_eq!(st.stress_results.len(), 1);
            assert_eq!(
                st.latest_stress_label.as_deref(),
                Some("Stand Backrest (10 N)")
            );
            assert!(st.stress_results[0].analysis.stress_field.is_some());
            assert_eq!(
                st.stress_results[0].load.support,
                anvil_core::SupportMode::BedContact
            );
            assert_eq!(st.stress_results[0].load.min_safety_factor, Some(2.5));
        }

        // Unknown ghost_parts / hide_parts are rejected cleanly.
        let bad = BridgeCommand::SetStressResult {
            label: Some("Bad".into()),
            load: LoadCase {
                part: "stand".into(),
                force_n: [0.0, 10.0, 0.0],
                point_mm: None,
                support: anvil_core::SupportMode::Auto,
                layer_normal: None,
                resolution: Default::default(),
                min_safety_factor: None,
            },
            ghost_parts: vec!["nonexistent".into()],
            hide_parts: vec![],
            expected_design_hash: None,
        };
        let (status, resp) = post_command(port, &bad);
        assert_eq!(status, 200);
        assert!(!is_ok(&resp));
    }
}
