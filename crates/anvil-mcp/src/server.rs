//! The MCP server: shared design state and the tools that work on it.

use crate::McpConfig;
use crate::bridge::{BridgeClient, BridgeError, BridgeReply, HealthInfo};
use crate::images::{
    self, BuildStepsPlan, BuildStepsSheet, KeyframePlan, KeyframeSheet, RenderedImage,
    StressHeatmapPlan, ViewPlan,
};
use crate::requests::*;
use crate::skills;
use crate::summary;
use crate::window::{self, WindowLauncher};
use anvil_core::ipc::{BridgeStateSnapshot, BridgeViewSync};
use anvil_core::{
    Annotation, Assembly, BridgeCommand, DEFAULT_BRIDGE_PORT, DEFAULT_PRINT_SPACING_MM,
    ExportFormat, ExportLayout, LoadCase, ParamOverrides, PhysicsSceneDef, SimTestDef,
    StressCaseDef, SupportMode,
};
use anvil_render::OffscreenRenderer;
use anyhow::{Context, Result, anyhow, bail, ensure};
use base64::Engine;
use base64::prelude::BASE64_STANDARD;
use glam::Vec3;
use rmcp::handler::server::router::tool::ToolRouter;
use rmcp::handler::server::wrapper::Parameters;
use rmcp::model::{
    CallToolResult, ContentBlock, GetSkillRequestParams, GetSkillResult, Icon, Implementation,
    IntoContents, ListResourcesResult, ListSkillsResult, PaginatedRequestParams,
    ReadResourceDirectoryRequestParams, ReadResourceDirectoryResult, ReadResourceRequestParams,
    ReadResourceResponse, ServerCapabilities, ServerConfig,
};
use rmcp::service::RequestContext;
use rmcp::{ErrorData as McpError, RoleServer, ServerHandler, tool, tool_handler, tool_router};
use serde_json::{Map, Value, json};
use std::path::{Path, PathBuf};
use std::process::Child;
use std::sync::{Arc, MutexGuard, PoisonError};
use std::time::{Duration, Instant};
use tokio::io::AsyncReadExt;
use tokio::sync::{Mutex, RwLock};

const MAX_SCRIPT_BYTES: u64 = 2 * 1024 * 1024;
/// Shortfall that single-precision geometry may cause in a gap designed to meet `min_clearance_mm`.
const CLEARANCE_TOLERANCE_MM: f32 = 1.0e-3;
const DEFAULT_SIM_TIMEOUT_S: f32 = 30.0;
/// Upper bound that keeps deadlines within the range of [`Instant`].
const MAX_SIM_TIMEOUT_S: f32 = 86_400.0;
/// How long `close_window` waits for the window to be gone.
const CLOSE_TIMEOUT: Duration = Duration::from_secs(1);

const WORKFLOW: &str = include_str!("workflow.md");
const ICON_SVG: &[u8] = include_bytes!("../../../assets/anvil.svg");
const ICON_PNG: &[u8] = include_bytes!("../../../assets/anvil.png");

const INSTRUCTIONS: &str = "\
Anvil is a parametric 3D CAD, physics, stress-analysis and 3D-printing studio driven by JavaScript \
scripts (millimeters, +Z up).

Call get_api_reference (or read skill://anvil-cad/SKILL.md) before writing your first script, \
since the scripting API is specific to Anvil.

Available tools cover script evaluation (set_script, load_script_file, update_params), visual \
inspection (render_views), geometry/print/stress/physics analysis (measure, analyze_printability, \
analyze_stress, run_simulation), assembly documentation (get_build_guide), and export \
(export_model). Scripts can optionally declare param() values, print_up directions, .stress() \
cases, .test() checks, interactive .scene() Physics playgrounds, and .bom()/.step() build guides.

If the Anvil desktop window is open, changes mirror there live (bridge_synced: true), and \
user_annotations pinned on the model appear in tool responses and get_state. open_window opens a \
live preview window and close_window closes it. When a design session starts with no window \
connected and the user has not stated a preference, it is helpful to ask whether they want a live \
preview window or to work headless.";

const NO_DESIGN: &str = "no design is loaded: call set_script or load_script_file first, or \
                         get_state to adopt the one open in the GUI";

/// Failure of a tool call, sent to the agent as an error result with the full cause.
#[derive(Debug)]
pub struct ToolError(anyhow::Error);

impl<E: Into<anyhow::Error>> From<E> for ToolError {
    fn from(error: E) -> Self {
        Self(error.into())
    }
}

impl std::fmt::Display for ToolError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{:#}", self.0)
    }
}

impl IntoContents for ToolError {
    fn into_contents(self) -> Vec<ContentBlock> {
        vec![ContentBlock::text(self.to_string())]
    }
}

pub type ToolResult = Result<CallToolResult, ToolError>;

/// A script with the assembly it evaluates to.
#[derive(Clone)]
struct Design {
    script: String,
    params: ParamOverrides,
    assembly: Arc<Assembly>,
}

/// The design as a declared test, stress case or scene sees it.
struct CaseDesign {
    assembly: Arc<Assembly>,
    /// Whether `assembly` differs from the current one.
    params_changed: bool,
    /// Values in effect for the params that the case sets.
    params_applied: ParamOverrides,
    /// Overrides that the script did not take over as given.
    warnings: Vec<String>,
}

impl CaseDesign {
    /// Records which parameter values of the case are in effect, and where they were limited.
    fn insert_fields(self, fields: &mut Map<String, Value>) {
        if !self.params_applied.is_empty() {
            fields.insert("params_applied".into(), json!(self.params_applied));
        }
        push_warnings(fields, self.warnings);
    }
}

impl Design {
    async fn evaluate(
        script: String,
        requested_params: ParamOverrides,
    ) -> Result<(Self, Vec<String>)> {
        blocking(move || {
            let assembly = Arc::new(anvil_cad::evaluate_script(&script, &requested_params)?);
            let warnings = summary::override_warnings(&assembly, &requested_params);
            let params = summary::normalize_overrides(&assembly, &requested_params);
            Ok((
                Self {
                    script,
                    params,
                    assembly,
                },
                warnings,
            ))
        })
        .await
    }

    /// The design with the `params` of a declared test, stress case or scene applied on top of the
    /// current values. The script only runs again if that changes any of them.
    async fn evaluate_for_case_params(&self, case_params: &ParamOverrides) -> Result<CaseDesign> {
        if self.assembly.params_match(case_params) {
            return Ok(CaseDesign {
                assembly: self.assembly.clone(),
                params_changed: false,
                params_applied: summary::normalize_overrides(&self.assembly, case_params),
                warnings: summary::override_warnings(&self.assembly, case_params),
            });
        }
        ensure_known_params(&self.assembly, case_params)?;
        let mut params = self.params.clone();
        params.extend(case_params.clone());
        let (staged, warnings) = Self::evaluate(self.script.clone(), params)
            .await
            .with_context(|| format!("the design fails with the params {}", json!(case_params)))?;
        Ok(CaseDesign {
            params_applied: summary::normalize_overrides(&staged.assembly, case_params),
            assembly: staged.assembly,
            params_changed: true,
            warnings,
        })
    }

    /// Identifies the script and parameters towards the GUI.
    fn fingerprint(&self) -> String {
        anvil_core::design_fingerprint(&self.script, &self.params)
    }

    fn set_script_command(&self) -> BridgeCommand {
        BridgeCommand::SetScript {
            script: self.script.clone(),
            params: self.params.clone(),
        }
    }
}

#[derive(Default)]
struct State {
    design: Option<Design>,
    /// Pins last seen in the GUI.
    annotations: Vec<Annotation>,
    /// Counts the changes after which pins that were requested earlier are out of date.
    annotations_rev: u64,
    /// Summary of the latest simulation of the current design.
    last_sim: Option<Map<String, Value>>,
    /// Commands that show the latest simulation and stress analysis of the current design in a
    /// window that has the design open.
    sim_command: Option<BridgeCommand>,
    stress_command: Option<BridgeCommand>,
}

impl State {
    fn replace_design(&mut self, design: Design) -> &Design {
        self.annotations_rev += 1;
        self.last_sim = None;
        self.sim_command = None;
        self.stress_command = None;
        self.design.insert(design)
    }

    fn is_current(&self, design: &Design) -> bool {
        let current = self.design.as_ref();
        current.is_some_and(|d| Arc::ptr_eq(&d.assembly, &design.assembly))
    }
}

/// Window that may show the design of this session.
struct WindowTarget {
    port: u16,
    window_id: Option<String>,
}

/// MCP server over one shared design. Clones share their state.
///
/// Tools that mutate the design or synchronize with the GUI serialize on `mutation_lock`, while
/// `state` is held only briefly so read-only tools never block behind evaluation or bridge I/O.
#[derive(Clone)]
pub struct AnvilMcpServer {
    mutation_lock: Arc<Mutex<()>>,
    state: Arc<RwLock<State>>,
    bridge: BridgeClient,
    /// Identifies the window on the bridge port that this session opened or has shown its design
    /// in, with an empty id for a window that does not report one. Any other window may belong to
    /// the user or to another session. Accessed with `mutation_lock` held.
    owned_window_id: Arc<std::sync::Mutex<Option<String>>>,
    /// Port on which windows listen unless told otherwise.
    default_window_port: u16,
    window_launcher: WindowLauncher,
    /// Opens the GPU on the first render.
    renderer: Arc<OffscreenRenderer>,
    tool_router: ToolRouter<Self>,
}

impl AnvilMcpServer {
    /// Server without a design. [`McpConfig::initial_script_path`] is loaded by
    /// [`crate::serve_stdio`], or with [`Self::load_initial_script`].
    pub fn new(config: &McpConfig) -> Self {
        Self {
            mutation_lock: Arc::default(),
            state: Arc::default(),
            bridge: BridgeClient::new(config.bridge_port),
            owned_window_id: Arc::default(),
            default_window_port: DEFAULT_BRIDGE_PORT,
            window_launcher: Arc::new(window::launch_this_executable),
            renderer: Arc::new(OffscreenRenderer::new()),
            tool_router: Self::tool_router(),
        }
    }

    /// Replaces how [`Self::open_window`] starts a window that listens on the given port and
    /// reports the given token on `/health`. A returned process is watched for an early exit.
    pub fn with_window_launcher(
        mut self,
        launcher: impl Fn(u16, &str) -> Result<Option<Child>> + Send + Sync + 'static,
    ) -> Self {
        self.window_launcher = Arc::new(launcher);
        self
    }

    /// Replaces [`DEFAULT_BRIDGE_PORT`] as the port that [`Self::open_window`] looks for an idle
    /// window on and prefers for new ones.
    pub fn with_default_window_port(mut self, port: u16) -> Self {
        self.default_window_port = port;
        self
    }

    /// Loads a script without showing it in the GUI, where the user may be working on something
    /// else.
    pub async fn load_initial_script(&self, path: &Path) -> Result<()> {
        let _guard = self.mutation_lock.lock().await;
        let script = read_script(path).await?;
        let (design, _) = Design::evaluate(script, ParamOverrides::new()).await?;
        self.state.write().await.replace_design(design);
        Ok(())
    }

    async fn design(&self) -> Result<Design> {
        let state = self.state.read().await;
        state.design.clone().context(NO_DESIGN)
    }

    async fn sync_fields(
        &self,
        fields: &mut Map<String, Value>,
        synced: Result<BridgeReply, BridgeError>,
    ) {
        let annotations = match &synced {
            Ok(reply) => {
                let mut state = self.state.write().await;
                state.annotations = reply.annotations.clone();
                reply.annotations.clone()
            }
            Err(_) => Vec::new(),
        };
        insert_sync(fields, synced);
        if !annotations.is_empty() {
            fields.insert("user_annotations".into(), json!(annotations));
            fields.insert(
                "user_annotations_note".into(),
                json!(format!(
                    "The user pinned {} annotation(s) on the 3D model in the Anvil GUI. Review them and call clear_annotations once addressed.",
                    annotations.len()
                )),
            );
        }
    }

    /// Shows the current design in the window on the bridge port, with its latest simulation and
    /// stress analysis. `shown` is what the window has open. Parameter values that the user changed
    /// there stay as they are.
    async fn sync_window(
        &self,
        fields: &mut Map<String, Value>,
        shown: Option<&BridgeStateSnapshot>,
    ) {
        let (design, results) = {
            let state = self.state.read().await;
            let results = [state.sim_command.clone(), state.stress_command.clone()];
            (state.design.clone(), results)
        };
        let Some(design) = design else {
            let synced = self.bridge.send_full(BridgeCommand::Ping).await;
            self.sync_fields(fields, synced).await;
            return;
        };
        if let Some(gui) = shown
            && gui.script == design.script
        {
            let same = summary::overrides_match(&design.assembly, &gui.params);
            let synced = self.bridge.send_full(BridgeCommand::Ping).await;
            self.sync_fields(fields, synced).await;
            if !same {
                fields.insert("bridge_synced".into(), false.into());
                fields.insert("gui_differs".into(), true.into());
            }
            return;
        }
        let mut synced = self.bridge.send_full(design.set_script_command()).await;
        if synced.is_ok() {
            for command in results.into_iter().flatten() {
                synced = self.bridge.send_full(command).await;
                if synced.is_err() {
                    break;
                }
            }
        }
        self.sync_fields(fields, synced).await;
    }

    fn owned_window(&self) -> MutexGuard<'_, Option<String>> {
        let owned = self.owned_window_id.lock();
        owned.unwrap_or_else(PoisonError::into_inner)
    }

    /// Makes the window on the bridge port the one of this session.
    fn claim_window(&self, window_id: Option<String>) {
        *self.owned_window() = Some(window_id.unwrap_or_default());
    }

    /// Whether the window on the bridge port, which reports `health`, is the one of this session.
    /// If another window answers there, the owned one is gone and the claim ends.
    fn owns_window(&self, health: &HealthInfo) -> bool {
        let mut owned = self.owned_window();
        if owned.as_deref() == Some(health.window_id.as_deref().unwrap_or_default()) {
            return true;
        }
        *owned = None;
        false
    }

    /// The window on the bridge port, if this session may change what it shows: its own window, or
    /// one that the user opened and that is idle or shows a script that `is_ours` accepts.
    async fn window_for_changes(
        &self,
        is_ours: impl Fn(&str) -> bool,
    ) -> Result<WindowTarget, BridgeError> {
        let port = self.bridge.port().ok_or(BridgeError::Disabled)?;
        let health = self.bridge.check_health_info(port).await;
        let health = health
            .ok_or_else(|| BridgeError::Unreachable(format!("nothing answers on port {port}")))?;
        if !self.owns_window(&health) {
            if health.token.is_some() {
                return Err(BridgeError::NotOwned);
            }
            let reply = self.bridge.send_to_port(port, BridgeCommand::GetState);
            if let Some(gui) = reply.await?.state
                && !gui.script.trim().is_empty()
                && !is_ours(&gui.script)
            {
                return Err(BridgeError::NotOwned);
            }
        }
        Ok(WindowTarget {
            port,
            window_id: health.window_id,
        })
    }

    /// Sends a view/analysis sync command to the live GUI window if this session owns it, or if an
    /// unowned user window is already displaying the same script (without claiming ownership).
    async fn send_view_sync(
        &self,
        design: &Design,
        command: BridgeCommand,
    ) -> Result<BridgeReply, BridgeError> {
        let port = self.bridge.port().ok_or(BridgeError::Disabled)?;
        let health = self.bridge.check_health_info(port).await;
        let health = health
            .ok_or_else(|| BridgeError::Unreachable(format!("nothing answers on port {port}")))?;
        if !self.owns_window(&health) {
            if health.token.is_some() {
                return Err(BridgeError::NotOwned);
            }
            let reply = self.bridge.send_to_port(port, BridgeCommand::GetState);
            let Some(gui) = reply.await?.state else {
                return Err(BridgeError::NotOwned);
            };
            if gui.script.trim().is_empty() || gui.script != design.script {
                return Err(BridgeError::NotOwned);
            }
        }
        self.bridge.send_to_port(port, command).await
    }

    /// Shows a design of this session in `window`, which makes that the window of this session.
    async fn show_design(
        &self,
        window: Result<WindowTarget, BridgeError>,
        command: BridgeCommand,
    ) -> Result<BridgeReply, BridgeError> {
        let window = window?;
        let reply = self.bridge.send_to_port(window.port, command).await?;
        self.claim_window(window.window_id);
        Ok(reply)
    }

    /// What the window on `port` shows, if it is idle and was opened by the user rather than by
    /// another session.
    async fn idle_window(&self, port: u16) -> Option<(HealthInfo, BridgeStateSnapshot)> {
        let health = self.bridge.check_health_info(port).await?;
        if health.token.is_some() {
            return None;
        }
        let reply = self.bridge.send_to_port(port, BridgeCommand::GetState);
        let gui = reply.await.ok()?.state?;
        gui.script.trim().is_empty().then_some((health, gui))
    }

    /// Waits up to [`CLOSE_TIMEOUT`] for the window of this session to be gone from `port`.
    async fn wait_until_closed(&self, port: u16) -> bool {
        let deadline = Instant::now() + CLOSE_TIMEOUT;
        loop {
            match self.bridge.check_health_info(port).await {
                Some(health) if self.owns_window(&health) => {}
                _ => return true,
            }
            if Instant::now() >= deadline {
                return false;
            }
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
    }

    /// Makes `script` the current design here and in the GUI.
    async fn install_script(&self, script: String, params: ParamOverrides) -> ToolResult {
        let _guard = self.mutation_lock.lock().await;
        let (design, warnings) = Design::evaluate(script, params).await?;
        let assembly = design.assembly.clone();
        let command = design.set_script_command();
        let previous = self.state.read().await.design.clone();
        let window = self
            .window_for_changes(|shown| {
                shown == design.script || previous.as_ref().is_some_and(|d| d.script == shown)
            })
            .await;
        self.state.write().await.replace_design(design);
        let synced = self.show_design(window, command).await;
        let mut fields = summary::assembly(&assembly);
        self.sync_fields(&mut fields, synced).await;
        if !warnings.is_empty() {
            fields.insert("warnings".into(), json!(warnings));
        }
        Ok(success(fields, []))
    }
}

#[tool_router]
impl AnvilMcpServer {
    /// Returns the scripting API reference and a workflow guide.
    #[tool(
        description = "Read this before writing a script. Returns the complete reference of the \
                       JavaScript CAD API (parameters, 2D profiles, solids, gears, assemblies, \
                       joints, physics tests) with an example, and a guide to the other tools.",
        annotations(
            title = "Get API reference",
            read_only_hint = true,
            open_world_hint = false
        )
    )]
    pub async fn get_api_reference(&self, _: Parameters<EmptyRequest>) -> ToolResult {
        let reference = anvil_cad::scripting_api_reference();
        let text = format!("{WORKFLOW}\n{reference}");
        Ok(CallToolResult::success(vec![ContentBlock::text(text)]))
    }

    /// Evaluates a script and makes it the current design.
    #[tool(
        description = "Evaluate a complete CAD script and make it the current design. Returns its \
                       parameters, parts with size, mass and watertightness, joints, tests, \
                       `stress_cases` (for run_simulation and analyze_stress), and any \
                       `console.log()` lines emitted by the script as `console` (capped at 20 \
                       lines / 2048 bytes per line). If the script fails, the error names the \
                       script line and the previous design stays loaded. The design also appears \
                       in the Anvil window when one is open (`bridge_synced`).",
        annotations(
            title = "Set script",
            destructive_hint = true,
            idempotent_hint = true,
            open_world_hint = false
        )
    )]
    pub async fn set_script(
        &self,
        Parameters(request): Parameters<SetScriptRequest>,
    ) -> ToolResult {
        self.install_script(request.script, request.params.unwrap_or_default())
            .await
    }

    /// Reads a script from disk and makes it the current design.
    #[tool(
        description = "Read a CAD script from a file and make it the current design. Otherwise the \
                       same as set_script.",
        annotations(
            title = "Load script file",
            destructive_hint = true,
            idempotent_hint = true,
            open_world_hint = false
        )
    )]
    pub async fn load_script_file(
        &self,
        Parameters(request): Parameters<LoadScriptFileRequest>,
    ) -> ToolResult {
        let script = read_script(&images::absolute_path(&request.path)?).await?;
        self.install_script(script, request.params.unwrap_or_default())
            .await
    }

    /// Changes parameter values of the current design.
    #[tool(
        description = "Change values of the current script's param() parameters and rebuild the \
                       design. Parameters that are not listed keep their values, including changes \
                       the user made in the Anvil window, unless `reset_others` is true. Values \
                       outside a parameter's range are limited to it. Returns the same summary as \
                       set_script.",
        annotations(
            title = "Update parameters",
            destructive_hint = false,
            idempotent_hint = true,
            open_world_hint = false
        )
    )]
    pub async fn update_params(
        &self,
        Parameters(request): Parameters<UpdateParamsRequest>,
    ) -> ToolResult {
        let reset_others = request.reset_others.unwrap_or(false);
        let _guard = self.mutation_lock.lock().await;
        let existing = {
            let state = self.state.read().await;
            state
                .design
                .as_ref()
                .map(|d| (d.script.clone(), d.params.clone(), d.assembly.clone()))
        };

        // Without a design here, the one that the user has open is updated.
        let mut window = self
            .window_for_changes(|shown| {
                existing
                    .as_ref()
                    .is_none_or(|(script, _, _)| script == shown)
            })
            .await;
        let mut gui_state = None;
        if let Ok(WindowTarget { port, .. }) = window {
            match self
                .bridge
                .send_to_port(port, BridgeCommand::GetState)
                .await
            {
                Ok(reply) => gui_state = reply.state,
                Err(error) if error.rejection().is_none() => window = Err(error),
                Err(_) => {}
            }
        }
        let gui_state = gui_state.as_ref();

        if let (Some((mcp_script, _, _)), Some(gui)) = (&existing, gui_state)
            && !gui.script.trim().is_empty()
            && gui.script != *mcp_script
        {
            return Err(anyhow!(
                "the GUI has a different script open than this server; refusing to overwrite GUI \
                 edits. Call get_state with pull_from_gui=true to adopt the GUI script, or call \
                 set_script to replace it explicitly"
            )
            .into());
        }

        let script = match (&existing, gui_state) {
            (Some((script, _, _)), _) => script.clone(),
            (None, Some(gui)) if !gui.script.trim().is_empty() => gui.script.clone(),
            _ => return Err(anyhow!(NO_DESIGN).into()),
        };
        let open_in_gui = gui_state.filter(|gui| gui.script == script);
        let current = match (open_in_gui, &existing) {
            (Some(gui), _) => gui.params.clone(),
            (None, Some((_, params, _))) => params.clone(),
            (None, None) => ParamOverrides::new(),
        };
        let mut warnings = Vec::new();
        if let (false, Some((_, _, assembly))) = (reset_others, &existing)
            && !summary::overrides_match(assembly, &current)
        {
            warnings.push(format!(
                "the user changed parameters in the GUI, so this update builds on {}",
                summary::tidy(json!(current))
            ));
        }

        let mut params = if reset_others {
            ParamOverrides::new()
        } else {
            current
        };
        params.extend(request.params.clone());
        let (design, eval_warnings) = Design::evaluate(script, params).await?;
        ensure_known_params(&design.assembly, &request.params)?;
        warnings.extend(eval_warnings);

        // UpdateParams needs the same script on both sides and cannot remove overrides.
        let command = if open_in_gui.is_some() && !reset_others {
            BridgeCommand::UpdateParams {
                params: design.params.clone(),
                expected_script_hash: Some(anvil_core::script_fingerprint(&design.script)),
            }
        } else {
            design.set_script_command()
        };
        let assembly = design.assembly.clone();
        self.state.write().await.replace_design(design);
        let synced = self.show_design(window, command).await;
        let mut fields = summary::assembly(&assembly);
        self.sync_fields(&mut fields, synced).await;
        if !warnings.is_empty() {
            fields.insert("warnings".into(), json!(warnings));
        }
        Ok(success(fields, []))
    }

    /// Returns the design, the user's annotations and the latest simulation.
    #[tool(
        description = "Get the current script, parameters, assembly summary and latest simulation \
                       result, plus the annotations that the user pinned to the model in the Anvil \
                       window. `gui_differs` tells that the window shows another script or other \
                       parameter values than the design loaded here: set `pull_from_gui` to adopt \
                       them.",
        annotations(
            title = "Get state",
            destructive_hint = false,
            idempotent_hint = true,
            open_world_hint = false
        )
    )]
    pub async fn get_state(&self, Parameters(request): Parameters<GetStateRequest>) -> ToolResult {
        // Only adopting the design of the GUI has to wait for other changes to the design.
        let pull_requested = request.pull_from_gui.unwrap_or(false);
        let may_pull = pull_requested || self.state.read().await.design.is_none();
        let _guard = if may_pull {
            Some(self.mutation_lock.lock().await)
        } else {
            None
        };
        let annotations_rev = self.state.read().await.annotations_rev;
        let gui = self.bridge.send(BridgeCommand::GetState).await;
        let connected = is_connected(&gui);
        let shows_script = matches!(&gui, Ok(Some(gui)) if !gui.script.trim().is_empty());
        let mut fields = Map::new();
        let to_pull = if let Ok(Some(gui)) = gui {
            let mut state = self.state.write().await;
            // Pins that were cleared while this request was under way stay cleared.
            if state.annotations_rev == annotations_rev {
                state.annotations = gui.annotations;
            }
            let same = state.design.as_ref().is_some_and(|d| {
                d.script == gui.script && summary::overrides_match(&d.assembly, &gui.params)
            });
            let wanted = pull_requested || state.design.is_none();
            if !same && !gui.script.trim().is_empty() {
                if wanted {
                    Some((gui.script, gui.params))
                } else {
                    fields.insert("gui_differs".into(), true.into());
                    None
                }
            } else {
                None
            }
        } else {
            None
        };

        if let Some((script, params)) = to_pull {
            match Design::evaluate(script.clone(), params).await {
                Ok((design, _)) => {
                    self.state.write().await.replace_design(design);
                }
                Err(error) => {
                    fields.insert("pull_error".into(), format!("{error:#}").into());
                    fields.insert("gui_script".into(), script.into());
                }
            }
        }

        // A window of another session stays with that session.
        if pull_requested
            && shows_script
            && !fields.contains_key("pull_error")
            && let Some(port) = self.bridge.port()
            && let Some(health) = self.bridge.check_health_info(port).await
            && !self.owns_window(&health)
            && health.token.is_none()
        {
            self.claim_window(health.window_id);
        }

        let state = self.state.read().await;
        let design = state.design.as_ref();
        let assembly = design.map(|d| summary::assembly(&d.assembly));
        fields.extend([
            ("gui_connected".into(), connected.into()),
            ("script".into(), json!(design.map(|d| &d.script))),
            ("params".into(), json!(design.map(|d| &d.params))),
            ("assembly".into(), json!(assembly)),
            ("annotations".into(), json!(state.annotations)),
            ("last_simulation".into(), json!(state.last_sim)),
        ]);
        Ok(success(fields, []))
    }

    /// Opens a GUI window that shows the design.
    #[tool(
        description = "Open an Anvil window with a live preview of the design. The current design \
                       appears in it at once, and later changes follow (`bridge_synced`). A \
                       window that this session already uses, or an idle one that the user \
                       opened, is used if there is one (`already_open`); its script is replaced by \
                       the design loaded here. Windows with other designs are left alone. The \
                       window stays open after this session ends.",
        annotations(
            title = "Open window",
            read_only_hint = false,
            destructive_hint = false,
            idempotent_hint = true,
            open_world_hint = false
        )
    )]
    pub async fn open_window(&self, _: Parameters<EmptyRequest>) -> ToolResult {
        if self.bridge.is_disabled() {
            return Err(anyhow!(
                "the GUI bridge is disabled because the server was started with --no-bridge; \
                 restart it without that option to use a window"
            )
            .into());
        }
        let _guard = self.mutation_lock.lock().await;
        let mut fields = Map::from_iter([("opened".to_string(), json!(true))]);

        let connected_port = self.bridge.port();
        if let Some(port) = connected_port
            && let Some(health) = self.bridge.check_health_info(port).await
            && self.owns_window(&health)
            && let Ok(reply) = self
                .bridge
                .send_to_port(port, BridgeCommand::GetState)
                .await
        {
            fields.insert("already_open".into(), true.into());
            fields.insert("port".into(), port.into());
            self.sync_window(&mut fields, reply.state.as_ref()).await;
            return Ok(success(fields, []));
        }

        let default_port = self.default_window_port;
        let other_port = (connected_port != Some(default_port)).then_some(default_port);
        for port in connected_port.into_iter().chain(other_port) {
            let Some((health, gui)) = self.idle_window(port).await else {
                continue;
            };
            self.bridge.set_port(Some(port));
            self.claim_window(health.window_id.or(gui.window_id.clone()));
            fields.insert("already_open".into(), true.into());
            if connected_port != Some(port) {
                fields.insert("adopted_idle_window".into(), true.into());
            }
            fields.insert("port".into(), port.into());
            self.sync_window(&mut fields, Some(&gui)).await;
            return Ok(success(fields, []));
        }

        let launched =
            window::launch_window(&self.window_launcher, &self.bridge, default_port).await?;
        self.bridge.set_port(Some(launched.port));
        self.claim_window(launched.window_id);
        fields.insert("already_open".into(), false.into());
        fields.insert("port".into(), launched.port.into());
        self.sync_window(&mut fields, None).await;
        Ok(success(fields, []))
    }

    /// Closes the connected GUI window.
    #[tool(
        description = "Close the Anvil window of this session. The design stays loaded here, and \
                       open_window shows it again. `was_connected` is false when no window was \
                       reachable. A window that this session neither opened nor used stays open \
                       (`reason`). `close_requested` with `closed` false means that the window \
                       has not closed yet.",
        annotations(
            title = "Close window",
            read_only_hint = false,
            destructive_hint = true,
            idempotent_hint = true,
            open_world_hint = false
        )
    )]
    pub async fn close_window(&self, _: Parameters<EmptyRequest>) -> ToolResult {
        let _guard = self.mutation_lock.lock().await;
        let mut fields = Map::from_iter([
            ("closed".to_string(), json!(false)),
            ("was_connected".to_string(), json!(false)),
        ]);
        let Some(port) = self.bridge.port() else {
            return Ok(success(fields, []));
        };
        let Some(health) = self.bridge.check_health_info(port).await else {
            return Ok(success(fields, []));
        };
        fields.insert("was_connected".into(), true.into());
        if !self.owns_window(&health) {
            let reason = "window is not owned by this session";
            fields.insert("reason".into(), reason.into());
            return Ok(success(fields, []));
        }
        let answer = self
            .bridge
            .send_to_port(port, BridgeCommand::CloseWindow)
            .await;
        if let Some(message) = answer.as_ref().err().and_then(BridgeError::rejection) {
            fields.insert("bridge_error".into(), message.into());
        } else if self.wait_until_closed(port).await {
            *self.owned_window() = None;
            fields.insert("closed".into(), true.into());
        } else {
            fields.insert("close_requested".into(), true.into());
        }
        Ok(success(fields, []))
    }

    /// Removes the user's annotations.
    #[tool(
        description = "Remove all annotations that the user pinned to the model, here and in the \
                       Anvil window. Do this once they have been dealt with.",
        annotations(
            title = "Clear annotations",
            destructive_hint = true,
            idempotent_hint = true,
            open_world_hint = false
        )
    )]
    pub async fn clear_annotations(&self, _: Parameters<EmptyRequest>) -> ToolResult {
        let _guard = self.mutation_lock.lock().await;
        let design = self.state.read().await.design.clone();
        let window = self
            .window_for_changes(|shown| design.as_ref().is_some_and(|d| d.script == shown))
            .await;
        let synced = match window {
            Ok(WindowTarget { port, .. }) => {
                self.bridge
                    .send_to_port(port, BridgeCommand::ClearAnnotations)
                    .await
            }
            Err(error) => Err(error),
        };
        let cleared = if synced
            .as_ref()
            .err()
            .and_then(BridgeError::rejection)
            .is_some()
        {
            0
        } else {
            let mut state = self.state.write().await;
            state.annotations_rev += 1;
            std::mem::take(&mut state.annotations).len()
        };
        let mut fields = Map::from_iter([("cleared".to_string(), json!(cleared))]);
        insert_sync(&mut fields, synced);
        Ok(success(fields, []))
    }

    /// Renders the design to PNG images.
    #[tool(
        description = "Render the current design. Without arguments, returns one image with \
                       labeled iso, front, right and top views. Supports orthographic projection, \
                       explicit cameras, section cuts, exploded views, part hiding (`hidden_parts`), \
                       per-part transparency (`part_opacity`), part highlighting and an overhang \
                       heatmap. `scene_name` previews a `.scene()` of the script with its own \
                       `params` (`params_applied`), `view` and ground, and optional `params` \
                       overrides parameters on a throwaway copy (layering on top of `scene_name` \
                       when both are given) without changing the loaded design. When the Anvil GUI \
                       has Follow enabled and parameters were not overridden, the viewport tracks \
                       this view.",
        annotations(
            title = "Render views",
            read_only_hint = false,
            destructive_hint = false,
            idempotent_hint = true,
            open_world_hint = false
        )
    )]
    pub async fn render_views(
        &self,
        Parameters(request): Parameters<RenderViewsRequest>,
    ) -> ToolResult {
        let design = self.design().await?;
        let scene_name = request.scene_name.clone();
        let req_params = request.params.clone();
        let (plan, staged) = match &scene_name {
            Some(name) => {
                let mut merged = find_scene(&design.assembly, name)?.params.clone();
                if let Some(extra) = &req_params {
                    merged.extend(extra.clone());
                }
                let staged = design.evaluate_for_case_params(&merged).await?;
                let scene = find_scene(&staged.assembly, name).with_context(|| {
                    if req_params.as_ref().is_some_and(|p| !p.is_empty()) {
                        format!(
                            "the script no longer declares scene '{name}' once the requested params apply"
                        )
                    } else {
                        under_own_params("scene", name)
                    }
                })?;
                let plan = ViewPlan::for_scene(request, &staged.assembly, scene)?;
                (plan, Some(staged))
            }
            None => {
                let plan = ViewPlan::new(request)?;
                let staged = match &req_params {
                    Some(params) => Some(design.evaluate_for_case_params(params).await?),
                    None => None,
                };
                (plan, staged)
            }
        };
        let params_changed = staged.as_ref().is_some_and(|staged| staged.params_changed);
        let view_sync = plan.bridge_view_sync(Some(design.fingerprint()));
        let assembly = staged
            .as_ref()
            .map_or_else(|| design.assembly.clone(), |staged| staged.assembly.clone());
        plan.validate_parts(&assembly)?;
        let renderer = self.renderer.clone();
        let images = blocking(move || plan.render(&renderer, &assembly)).await?;
        let described: Vec<Value> = images.iter().map(describe_image).collect();
        let mut fields = Map::from_iter([("images".to_string(), json!(described))]);
        if let Some(name) = scene_name {
            fields.insert("scene_name".into(), name.into());
        }
        if let Some(staged) = staged {
            staged.insert_fields(&mut fields);
        }
        if params_changed {
            fields.insert("bridge_synced".into(), false.into());
        } else {
            let synced = self
                .send_view_sync(&design, BridgeCommand::SetView(view_sync))
                .await;
            self.sync_fields(&mut fields, synced).await;
        }
        Ok(success(fields, images.into_iter().map(|image| image.png)))
    }

    /// Measures distances, sizes and masses.
    #[tool(
        description = "Measure the current design. With `part_a` and `part_b`, returns the exact \
                       distance, closest surface points, and topological `relation` (`fixed`, \
                       `coupled`, `jointed`, or `unrelated`) between them. Without, returns the \
                       same for every pair of parts plus the overall size and printed mass. \
                       Distances are in mm; negative ones are overlaps. Optional `params` evaluates \
                       on a throwaway copy (`params_applied`) without changing the loaded design. \
                       Always includes bounds, size, volume, mass and center of mass of the parts \
                       involved.",
        annotations(title = "Measure", read_only_hint = true, open_world_hint = false)
    )]
    pub async fn measure(&self, Parameters(request): Parameters<MeasureRequest>) -> ToolResult {
        let min_clearance = min_clearance(request.min_clearance_mm)?;
        let pair = match (request.part_a, request.part_b) {
            (Some(a), Some(b)) => Some((a, b)),
            (None, None) => None,
            _ => {
                let error = anyhow!(
                    "give both part_a and part_b to measure between two parts, or neither to \
                     check all of them"
                );
                return Err(error.into());
            }
        };
        let design = self.design().await?;
        let staged = match &request.params {
            Some(params) => Some(design.evaluate_for_case_params(params).await?),
            None => None,
        };
        let assembly = staged
            .as_ref()
            .map_or_else(|| design.assembly.clone(), |s| s.assembly.clone());
        let mut fields = blocking(move || match pair {
            Some((a, b)) => measure_pair(&assembly, &a, &b, min_clearance),
            None => Ok(measure_all(&assembly, min_clearance)),
        })
        .await?;
        if let Some(staged) = staged {
            staged.insert_fields(&mut fields);
        }
        Ok(success(fields, []))
    }

    /// Checks the design for 3D printing.
    #[tool(
        description = "Check every printed part of the current design for FDM printing: overhangs, \
                       bridges, vertical wall vs. horizontal floor thickness, bed contact, \
                       floating pieces, bed fit, filament mass and clearances (with pair \
                       relations), with concrete warnings. Parts are checked as designed in \
                       `print_mode: \"separate\"` (default, each on its own bed plane) or \
                       `\"in_place\"` (shared global bed plane), or turned onto their best print \
                       face with `auto_orient: true`. Optional `params` evaluates on a throwaway \
                       copy (`params_applied`, skipping GUI sync when changed). Attaches a view \
                       from below in which faces that need support are colored yellow to red.",
        annotations(
            title = "Analyze printability",
            read_only_hint = false,
            destructive_hint = false,
            idempotent_hint = true,
            open_world_hint = false
        )
    )]
    pub async fn analyze_printability(
        &self,
        Parameters(request): Parameters<AnalyzePrintabilityRequest>,
    ) -> ToolResult {
        let nozzle = positive("nozzle_mm", request.nozzle_mm.unwrap_or(0.4))?;
        let overhang_angle = images::overhang_angle(request.overhang_angle_deg)?;
        let bed_size = request.bed_size_mm.unwrap_or([220.0; 3]);
        for side in bed_size {
            positive("bed_size_mm", side)?;
        }
        let min_clearance = min_clearance(request.min_clearance_mm)?;
        let with_heatmap = request.render_heatmap.unwrap_or(true);
        let auto_orient = request.auto_orient.unwrap_or(false);
        let print_mode = request.print_mode.unwrap_or_default();
        if print_mode == anvil_core::PrintMode::InPlace && auto_orient {
            return Err(anyhow!(
                "print_mode \"in_place\" cannot be combined with auto_orient: true \
                 (auto_orient separates and re-packs parts onto the bed)"
            )
            .into());
        }

        let design = self.design().await?;
        let staged = match &request.params {
            Some(params) => Some(design.evaluate_for_case_params(params).await?),
            None => None,
        };
        let params_changed = staged.as_ref().is_some_and(|s| s.params_changed);
        let design_hash = design.fingerprint();
        let assembly = staged
            .as_ref()
            .map_or_else(|| design.assembly.clone(), |s| s.assembly.clone());
        let renderer = self.renderer.clone();
        let (report, heatmap) = blocking(move || {
            let print_poses = auto_orient.then(|| {
                anvil_sim::compute_optimal_print_layout_for_bed(
                    &assembly,
                    overhang_angle,
                    DEFAULT_PRINT_SPACING_MM,
                    Some([bed_size[0], bed_size[1]]),
                )
            });
            let report = anvil_sim::analyze_printability_with_mode(
                &assembly,
                print_poses.as_ref(),
                print_mode,
                nozzle,
                overhang_angle,
                bed_size,
                min_clearance,
            );
            let heatmap = with_heatmap.then(|| {
                images::overhang_heatmap(
                    &renderer,
                    &assembly,
                    overhang_angle,
                    print_poses.as_ref(),
                    print_mode,
                    [bed_size[0], bed_size[1]],
                )
            });
            Ok((report, heatmap))
        })
        .await?;

        let Value::Object(mut fields) = serde_json::to_value(report)? else {
            return Err(anyhow!("the report is not a JSON object").into());
        };
        fields.insert("auto_orient".into(), auto_orient.into());
        if let Some(staged) = staged {
            staged.insert_fields(&mut fields);
        }
        if params_changed {
            fields.insert("bridge_synced".into(), false.into());
        } else {
            let synced = self
                .send_view_sync(
                    &design,
                    BridgeCommand::SetView(BridgeViewSync {
                        mode: Some("print".into()),
                        overhang_heatmap: Some(true),
                        overhang_angle_deg: Some(overhang_angle),
                        auto_orient: Some(auto_orient),
                        expected_design_hash: Some(design_hash),
                        ..BridgeViewSync::default()
                    }),
                )
                .await;
            self.sync_fields(&mut fields, synced).await;
        }
        let mut image = None;
        match heatmap {
            Some(Ok(png)) => {
                let views = json!(["underside", "bottom"]);
                fields.insert("heatmap_views".into(), views);
                image = Some(png);
            }
            Some(Err(error)) => {
                fields.insert("heatmap_error".into(), format!("{error:#}").into());
            }
            None => {}
        }
        Ok(success(fields, image))
    }

    /// Runs a physics test.
    #[tool(
        description = "Run a rigid-body physics test on the current design: gravity, pushes, \
                       motors, gears and joints. Reports `status` (`passed`, `failed`, or \
                       `completed` when no explicit `expect`/`check` assertions are declared), \
                       world and local per-part motion telemetry, `force_sweep` entries, \
                       `interference_by_pair`, `pair_clearances`, `clearance_snapshots`, \
                       `resolved` (actual built colliders, ignored contacts, default motor \
                       limits, sweep push, ground Z and `gravity_mps2`), `failures`, `warnings`, \
                       and interference events between moving parts. `override_test` also \
                       supports `allow_overlap`, `clearance_samples`, `gravity_mps2`, and a JS \
                       `check` function string such as `\"(res, params) => ...\"` or \
                       `\"check(res, params) { ... }\"`. Attaches an image of evenly spaced \
                       moments. `timeout_s` limits computing time (default 30 s). A test with \
                       `params` runs on a rebuilt copy (`params_applied`), leaving the current \
                       design unchanged. Other results also play in the Anvil window when one is \
                       open.",
        annotations(
            title = "Run simulation",
            read_only_hint = false,
            destructive_hint = false,
            idempotent_hint = true,
            open_world_hint = false
        )
    )]
    pub async fn run_simulation(
        &self,
        Parameters(request): Parameters<RunSimulationRequest>,
    ) -> ToolResult {
        if request.test_name.is_some() && request.override_test.is_some() {
            return Err(anyhow!("give either test_name or override_test, not both").into());
        }
        if let Some(count) = request.keyframe_count {
            images::validate_keyframe_count(count)?;
        }
        let timeout_s = positive(
            "timeout_s",
            request.timeout_s.unwrap_or(DEFAULT_SIM_TIMEOUT_S),
        )?;
        let timeout = Duration::from_secs_f32(timeout_s.min(MAX_SIM_TIMEOUT_S));
        let keyframes = request
            .render_keyframes
            .unwrap_or(true)
            .then(|| KeyframePlan::new(&request))
            .transpose()?;
        let mut override_test = request.override_test;
        if let Some(test) = override_test.as_mut()
            && let Some(src) = test.check.clone()
        {
            let validated = blocking(move || anvil_cad::validate_sim_check(&src)).await?;
            test.check = Some(validated);
        }
        let design = self.design().await?;
        let declared = match (&override_test, &request.test_name) {
            (Some(_), _) => None,
            (None, Some(name)) => Some(find_test(&design.assembly, name)?),
            (None, None) => design.assembly.tests.first(),
        };
        let case_params = override_test
            .as_ref()
            .or(declared)
            .map(|test| test.params.clone())
            .unwrap_or_default();
        let test_name = declared.map(|test| test.name.clone());
        let staged = design.evaluate_for_case_params(&case_params).await?;
        let (assembly, params_changed) = (staged.assembly.clone(), staged.params_changed);
        if let (true, Some(name)) = (params_changed, &test_name) {
            find_test(&assembly, name).with_context(|| under_own_params("test", name))?;
        }
        let result = {
            let assembly = assembly.clone();
            blocking(move || {
                anvil_sim::run_simulation_with_options(
                    &assembly,
                    test_name.as_deref(),
                    override_test,
                    anvil_sim::SimRunOptions {
                        timeout: Some(timeout),
                        check_hook: Some(&anvil_cad::evaluate_sim_check),
                    },
                )
            })
            .await?
        };
        let mut fields = summary::simulation(&result);
        staged.insert_fields(&mut fields);

        let command = (!params_changed).then(|| BridgeCommand::SetSimResult {
            result: result.clone(),
            expected_design_hash: Some(design.fingerprint()),
        });
        // The design may have been replaced while the simulation ran.
        let is_current = {
            let mut state = self.state.write().await;
            let is_current = state.is_current(&design);
            if is_current {
                state.last_sim = Some(fields.clone());
                state.sim_command = command.clone();
            }
            is_current
        };
        if let (true, Some(command)) = (is_current, command) {
            self.sync_fields(&mut fields, self.send_view_sync(&design, command).await)
                .await;
        } else {
            fields.insert("bridge_synced".into(), false.into());
        }
        if !is_current {
            let warning = "the design was replaced during this simulation";
            push_warnings(&mut fields, vec![warning.into()]);
        }

        let mut image = None;
        if let Some(plan) = keyframes
            && !result.keyframes.is_empty()
        {
            let renderer = self.renderer.clone();
            let sheet =
                blocking(move || plan.render(&renderer, &assembly, &result.keyframes)).await;
            match sheet {
                Ok(KeyframeSheet { png, times_s }) => {
                    fields.insert("keyframe_times_shown_s".into(), json!(times_s));
                    image = Some(png);
                }
                Err(error) => {
                    fields.insert("keyframe_error".into(), format!("{error:#}").into());
                }
            }
        }
        Ok(success(fields, image))
    }

    /// Writes the design to a mesh file.
    #[tool(
        description = "Export the current design for slicing, as .3mf (keeps parts, names and \
                       colors) or .stl (one merged mesh). Use `layout: \"print\"` to orient \
                       printable parts onto Z = 0 (honouring `print_up`, auto-orienting by \
                       default for `overhang_angle_deg` and `bed_size_mm`) and pack them \
                       side-by-side, returning `packed_bounds_mm`. Optional `params` exports a \
                       throwaway copy (`params_applied`) without changing the loaded design. An \
                       existing file is overwritten.",
        annotations(
            title = "Export model",
            destructive_hint = true,
            idempotent_hint = true,
            open_world_hint = false
        )
    )]
    pub async fn export_model(
        &self,
        Parameters(request): Parameters<ExportModelRequest>,
    ) -> ToolResult {
        let (path, format) = export_path(&request.path, request.format)?;
        let include_payloads = request.include_payloads.unwrap_or(false);
        let layout = request.layout.unwrap_or_default();
        let auto_orient = request.auto_orient.unwrap_or(layout == ExportLayout::Print);
        let spacing_mm = part_spacing(request.part_spacing_mm)?;
        let bed_size = request.bed_size_mm.unwrap_or([220.0; 3]);
        for side in bed_size {
            positive("bed_size_mm", side)?;
        }
        let overhang_angle = images::overhang_angle(request.overhang_angle_deg)?;
        let design = self.design().await?;
        let staged = match &request.params {
            Some(params) => Some(design.evaluate_for_case_params(params).await?),
            None => None,
        };
        let assembly = staged
            .as_ref()
            .map_or_else(|| design.assembly.clone(), |s| s.assembly.clone());
        let mut fields = blocking(move || {
            export(
                &assembly,
                path,
                format,
                include_payloads,
                layout,
                auto_orient,
                spacing_mm,
                bed_size,
                overhang_angle,
            )
        })
        .await?;
        if let Some(staged) = staged {
            staged.insert_fields(&mut fields);
        }
        Ok(success(fields, []))
    }

    /// Estimates structural bending/shear and FDM layer-line stress under a static load.
    #[tool(
        description = "Estimate static structural bending/shear stress, FDM layer peel and \
                       interlayer shear, tip deflection, and Euler buckling on one part under a \
                       force vector (in Newtons). Pass the `stress_name` of a script `.stress()` \
                       case, or `part` and `force_n` for a load of your own; without any of these \
                       the first case is used. Fields given next to `stress_name` replace those \
                       of the case; another `part` also drops the case's `point_mm` and \
                       `layer_normal`. Reports `method`, `confidence` (`approximate` or `low` \
                       when beam-theory caveats apply), `assumptions`, `support_source`, \
                       `load_source`, peak MPa, `max_layer_shear_mpa`, `max_deflection_mm`, \
                       optional `buckling_load_n` / `buckling_safety_factor`, XY and layer-line \
                       safety factors (checked against `min_safety_factor`, default 1.5), \
                       critical 3D point and warnings, and attaches a 2-view FEA stress heatmap \
                       PNG that marks the load, the support and the critical point.",
        annotations(
            title = "Analyze stress",
            read_only_hint = false,
            destructive_hint = false,
            idempotent_hint = true,
            open_world_hint = false
        )
    )]
    pub async fn analyze_stress(
        &self,
        Parameters(request): Parameters<AnalyzeStressRequest>,
    ) -> ToolResult {
        let render_plan = request
            .render_heatmap
            .unwrap_or(true)
            .then(|| StressHeatmapPlan::new(&request))
            .transpose()?;
        let design = self.design().await?;
        let declared = stress_case(&design.assembly, &request)?;
        let stress_name = declared.map(|case| case.name.clone());
        let case_params = declared.map(|case| case.params.clone()).unwrap_or_default();
        let staged = design.evaluate_for_case_params(&case_params).await?;
        let (assembly, params_changed) = (staged.assembly.clone(), staged.params_changed);
        let declared = match &stress_name {
            Some(name) if params_changed => Some(
                find_stress_case(&assembly, name)
                    .with_context(|| under_own_params("stress case", name))?,
            ),
            _ => declared,
        };
        let StressSetup {
            label,
            load,
            ghost_parts,
            hide_parts,
        } = StressSetup::new(declared, request, &assembly)?;

        let command = BridgeCommand::SetStressResult {
            label: Some(label),
            load: load.clone(),
            ghost_parts: ghost_parts.clone(),
            hide_parts: hide_parts.clone(),
            expected_design_hash: Some(design.fingerprint()),
        };
        let renderer = self.renderer.clone();
        let (report, heatmap) = blocking(move || {
            let analysis = anvil_sim::analyze_stress(&assembly, &load)?;
            let heatmap = render_plan.map(|plan| {
                plan.render(&renderer, &assembly, &analysis, &ghost_parts, &hide_parts)
            });
            Ok((analysis.report, heatmap))
        })
        .await?;

        let Value::Object(mut fields) = serde_json::to_value(&report)? else {
            return Err(anyhow!("the stress report is not a JSON object").into());
        };
        if let Some(name) = stress_name {
            fields.insert("stress_name".into(), name.into());
        }
        staged.insert_fields(&mut fields);
        if params_changed {
            fields.insert("bridge_synced".into(), false.into());
        } else {
            {
                let mut state = self.state.write().await;
                if state.is_current(&design) {
                    state.stress_command = Some(command.clone());
                }
            }
            self.sync_fields(&mut fields, self.send_view_sync(&design, command).await)
                .await;
        }
        let mut image = None;
        match heatmap {
            Some(Ok(rendered)) => {
                fields.insert("heatmap".into(), describe_image(&rendered));
                image = Some(rendered.png);
            }
            Some(Err(error)) => {
                fields.insert("heatmap_error".into(), format!("{error:#}").into());
            }
            None => {}
        }
        Ok(success(fields, image))
    }

    /// Returns the printed parts BOM, hardware BOM, assembly steps and Markdown build guide.
    #[tool(
        description = "Generate a Build It guide for the current design: printed parts table \
                       (material, infill, size, mass), hardware BOM, ordered assembly steps \
                       (using explicit asm.step() entries or auto-generated from topology), \
                       printable Markdown, and an optional step-by-step visual assembly sheet PNG. \
                       `steps` selects specific 1-based step numbers (up to 8) for the PNG sheet. \
                       `step_progress` below 1 shows the parts on their way in, with dashed lines \
                       to where they go. Optional `params` evaluates on a throwaway copy \
                       (`params_applied`, skipping GUI sync when changed).",
        annotations(
            title = "Get build guide",
            read_only_hint = false,
            destructive_hint = false,
            idempotent_hint = true,
            open_world_hint = false
        )
    )]
    pub async fn get_build_guide(
        &self,
        Parameters(request): Parameters<GetBuildGuideRequest>,
    ) -> ToolResult {
        images::step_progress(request.step_progress)?;
        let selected_steps = request
            .steps
            .as_deref()
            .map(images::validate_step_selection)
            .transpose()?;
        let render_plan = request
            .render_steps
            .unwrap_or(true)
            .then(|| BuildStepsPlan::new(&request, selected_steps.clone()))
            .transpose()?;
        let save_md = request
            .save_markdown_to
            .as_deref()
            .map(images::markdown_path)
            .transpose()?;
        let design = self.design().await?;
        let staged = match &request.params {
            Some(params) => Some(design.evaluate_for_case_params(params).await?),
            None => None,
        };
        let params_changed = staged.as_ref().is_some_and(|s| s.params_changed);
        let design_hash = design.fingerprint();
        let assembly = staged
            .as_ref()
            .map_or_else(|| design.assembly.clone(), |s| s.assembly.clone());
        let renderer = self.renderer.clone();
        let (mut fields, image) = blocking(move || {
            let steps = assembly.effective_build_steps();
            if let Some(indices) = &selected_steps {
                for &idx in indices {
                    if idx >= steps.len() {
                        bail!(
                            "requested step {} is out of range (assembly has {} step(s))",
                            idx + 1,
                            steps.len()
                        );
                    }
                }
            }
            let markdown = assembly.build_guide_markdown();
            if let Some(path) = &save_md {
                if let Some(parent) = path.parent() {
                    std::fs::create_dir_all(parent)
                        .with_context(|| format!("could not create {}", parent.display()))?;
                }
                std::fs::write(path, &markdown)
                    .with_context(|| format!("could not write {}", path.display()))?;
            }
            let printed_parts: Vec<Value> = assembly
                .printable_parts()
                .map(|p| {
                    json!({
                        "name": p.name,
                        "material": p.material.name,
                        "infill": p.infill,
                        "size_mm": p.stats.size_mm,
                        "mass_g": p.stats.mass_g,
                        "watertight": p.stats.watertight,
                    })
                })
                .collect();
            let total_filament_g: f32 = assembly.printable_parts().map(|p| p.stats.mass_g).sum();
            let mut fields = Map::from_iter([
                ("name".into(), json!(assembly.name)),
                ("printed_parts".into(), json!(printed_parts)),
                ("total_filament_g".into(), json!(total_filament_g)),
                ("hardware_bom".into(), json!(assembly.bom)),
                ("steps".into(), json!(steps)),
                ("markdown".into(), json!(markdown)),
            ]);
            if let Some(path) = &save_md {
                fields.insert(
                    "saved_markdown_to".into(),
                    path.display().to_string().into(),
                );
            }

            let mut image = None;
            if let Some(plan) = render_plan
                && !steps.is_empty()
            {
                match plan.render(&renderer, &assembly, &steps) {
                    Ok(BuildStepsSheet {
                        png,
                        size,
                        steps_shown,
                        saved_to,
                    }) => {
                        let mut sheet_info = json!({
                            "steps_shown": steps_shown,
                            "width": size[0],
                            "height": size[1],
                            "step_progress": plan.step_progress,
                        });
                        if let Some(path) = saved_to {
                            sheet_info["saved_to"] = path.display().to_string().into();
                        }
                        fields.insert("steps_image".into(), sheet_info);
                        image = Some(png);
                    }
                    Err(error) => {
                        fields.insert("steps_image_error".into(), format!("{error:#}").into());
                    }
                }
            }
            Ok((fields, image))
        })
        .await?;
        if fields.get("name").and_then(Value::as_str) == Some("") {
            fields.insert("name".into(), json!("Anvil Assembly"));
        }
        if let Some(staged) = staged {
            staged.insert_fields(&mut fields);
        }
        if params_changed {
            fields.insert("bridge_synced".into(), false.into());
        } else {
            let synced = self
                .send_view_sync(
                    &design,
                    BridgeCommand::SetView(BridgeViewSync {
                        mode: Some("assembly".into()),
                        build_step: Some(0),
                        expected_design_hash: Some(design_hash),
                        ..BridgeViewSync::default()
                    }),
                )
                .await;
            self.sync_fields(&mut fields, synced).await;
        }
        Ok(success(fields, image))
    }
}

#[tool_handler(router = self.tool_router)]
impl ServerHandler for AnvilMcpServer {
    fn get_info(&self) -> ServerConfig {
        let icons = vec![
            Icon::new(format!(
                "data:image/svg+xml;base64,{}",
                BASE64_STANDARD.encode(ICON_SVG)
            ))
            .with_mime_type("image/svg+xml")
            .with_sizes(vec!["any".into()]),
            Icon::new(format!(
                "data:image/png;base64,{}",
                BASE64_STANDARD.encode(ICON_PNG)
            ))
            .with_mime_type("image/png")
            .with_sizes(vec!["128x128".into()]),
        ];
        ServerConfig::new(
            ServerCapabilities::builder()
                .enable_tools()
                .enable_resources()
                .enable_skills_with_directory_read()
                .build(),
        )
        .with_server_info(
            Implementation::new("anvil", env!("CARGO_PKG_VERSION"))
                .with_title("Anvil CAD")
                .with_description(
                    "Parametric 3D CAD, rigid-body physics, stress analysis, and 3D-printing studio",
                )
                .with_icons(icons),
        )
        .with_instructions(INSTRUCTIONS)
    }

    async fn list_skills(
        &self,
        _request: Option<PaginatedRequestParams>,
        _context: RequestContext<RoleServer>,
    ) -> Result<ListSkillsResult, McpError> {
        Ok(skills::list_skills())
    }

    async fn get_skill(
        &self,
        request: GetSkillRequestParams,
        _context: RequestContext<RoleServer>,
    ) -> Result<GetSkillResult, McpError> {
        skills::get_skill(&request.uri)
    }

    async fn list_resources(
        &self,
        _request: Option<PaginatedRequestParams>,
        _context: RequestContext<RoleServer>,
    ) -> Result<ListResourcesResult, McpError> {
        Ok(skills::list_resources())
    }

    async fn read_resource(
        &self,
        request: ReadResourceRequestParams,
        _context: RequestContext<RoleServer>,
    ) -> Result<ReadResourceResponse, McpError> {
        skills::read_resource(&request.uri)
    }

    async fn read_resource_directory(
        &self,
        request: ReadResourceDirectoryRequestParams,
        _context: RequestContext<RoleServer>,
    ) -> Result<ReadResourceDirectoryResult, McpError> {
        skills::read_resource_directory(&request.uri)
    }
}

/// Runs CPU or GPU work off the async threads. A panic in it becomes an error.
async fn blocking<T: Send + 'static>(
    work: impl FnOnce() -> Result<T> + Send + 'static,
) -> Result<T> {
    tokio::task::spawn_blocking(work)
        .await
        .context("internal error")?
}

async fn read_script(path: &Path) -> Result<String> {
    ensure!(
        path.extension()
            .is_some_and(|ext| ext.eq_ignore_ascii_case("js")),
        "script files must have a .js extension, got {}",
        path.display()
    );
    let metadata = tokio::fs::metadata(path)
        .await
        .with_context(|| format!("could not read the script {}", path.display()))?;
    ensure!(
        metadata.is_file(),
        "script path must be a regular file, got {}",
        path.display()
    );
    ensure!(
        metadata.len() <= MAX_SCRIPT_BYTES,
        "script file {} exceeds the {} byte size limit",
        path.display(),
        MAX_SCRIPT_BYTES
    );
    let file = tokio::fs::File::open(path)
        .await
        .with_context(|| format!("could not read the script {}", path.display()))?;
    let fd_meta = file
        .metadata()
        .await
        .with_context(|| format!("could not read the script {}", path.display()))?;
    ensure!(
        fd_meta.is_file(),
        "script path must be a regular file, got {}",
        path.display()
    );
    let mut buf = Vec::with_capacity(fd_meta.len().min(MAX_SCRIPT_BYTES) as usize);
    file.take(MAX_SCRIPT_BYTES + 1)
        .read_to_end(&mut buf)
        .await
        .with_context(|| format!("could not read the script {}", path.display()))?;
    ensure!(
        buf.len() as u64 <= MAX_SCRIPT_BYTES,
        "script file {} exceeds the {} byte size limit",
        path.display(),
        MAX_SCRIPT_BYTES
    );
    String::from_utf8(buf).with_context(|| format!("script {} is not valid UTF-8", path.display()))
}

/// Result with `fields` as JSON text, followed by PNG images.
fn success(
    fields: Map<String, Value>,
    images: impl IntoIterator<Item = Vec<u8>>,
) -> CallToolResult {
    let text = summary::tidy(Value::Object(fields)).to_string();
    let images = images
        .into_iter()
        .map(|png| ContentBlock::image(BASE64_STANDARD.encode(png), "image/png"));
    CallToolResult::success(
        [ContentBlock::text(text)]
            .into_iter()
            .chain(images)
            .collect(),
    )
}

fn is_connected<T>(answer: &Result<T, BridgeError>) -> bool {
    answer
        .as_ref()
        .map_or_else(|error| error.rejection().is_some(), |_| true)
}

/// Records whether the GUI took over a change, and why it did not if it said so.
fn insert_sync<T>(fields: &mut Map<String, Value>, synced: Result<T, BridgeError>) {
    fields.insert("bridge_synced".into(), synced.is_ok().into());
    let reason = match synced {
        Err(BridgeError::Rejected(message)) => message,
        Err(error @ BridgeError::NotOwned) => error.to_string(),
        Ok(_) | Err(BridgeError::Disabled | BridgeError::Unreachable(_)) => return,
    };
    fields.insert("bridge_error".into(), reason.into());
}

fn ensure_known_params(assembly: &Assembly, requested: &ParamOverrides) -> Result<()> {
    let known: Vec<&str> = assembly.params.iter().map(|p| p.name.as_str()).collect();
    let unknown: Vec<&str> = requested
        .keys()
        .map(String::as_str)
        .filter(|name| !known.contains(name))
        .collect();
    ensure!(
        unknown.is_empty(),
        "the script has no parameter {unknown:?}, it has {known:?}; nothing was changed"
    );
    Ok(())
}

fn describe_image(image: &RenderedImage) -> Value {
    let mut description = json!({
        "views": image.views,
        "width": image.size[0],
        "height": image.size[1],
    });
    if let Some(path) = &image.saved_to {
        description["saved_to"] = path.display().to_string().into();
    }
    description
}

fn measure_pair(
    assembly: &Assembly,
    a: &str,
    b: &str,
    min_clearance: f32,
) -> Result<Map<String, Value>> {
    let mut pair = anvil_sim::measure_between_parts(assembly, a, b)?;
    // The measurement rates gaps against a clearance of its own.
    if pair.status != "intersecting" {
        let tight = pair.signed_distance_mm < min_clearance - CLEARANCE_TOLERANCE_MM;
        pair.status = if tight { "tight" } else { "ok" }.into();
    }
    let parts: Vec<Value> = [a, b]
        .iter()
        .filter_map(|name| assembly.part_by_name(name))
        .map(summary::part_stats)
        .collect();
    Ok(Map::from_iter([
        ("min_clearance_mm".to_string(), json!(min_clearance)),
        ("clearance".to_string(), json!(pair)),
        ("parts".to_string(), json!(parts)),
    ]))
}

fn measure_all(assembly: &Assembly, min_clearance: f32) -> Map<String, Value> {
    let clearances = anvil_sim::check_clearances(assembly, min_clearance);
    let mass: f32 = assembly.printable_parts().map(|p| p.stats.mass_g).sum();
    let parts: Vec<Value> = assembly.parts.iter().map(summary::part_stats).collect();
    let bounds = summary::bounds(&assembly.bounds());
    let printable_bounds = summary::bounds(&assembly.printable_bounds());
    Map::from_iter([
        ("min_clearance_mm".to_string(), json!(min_clearance)),
        ("clearances".to_string(), json!(clearances)),
        ("bounds_mm".to_string(), bounds),
        ("printable_bounds_mm".to_string(), printable_bounds),
        ("total_printable_mass_g".to_string(), json!(mass)),
        ("parts".to_string(), json!(parts)),
    ])
}

fn find_test<'a>(assembly: &'a Assembly, name: &str) -> Result<&'a SimTestDef> {
    assembly.test_by_name(name).with_context(|| {
        let known: Vec<&str> = assembly.tests.iter().map(|t| t.name.as_str()).collect();
        format!("no test named '{name}' (available: {known:?})")
    })
}

fn find_stress_case<'a>(assembly: &'a Assembly, name: &str) -> Result<&'a StressCaseDef> {
    assembly.stress_case_by_name(name).with_context(|| {
        let cases = &assembly.stress_cases;
        let known: Vec<&str> = cases.iter().map(|c| c.name.as_str()).collect();
        format!("no stress case named '{name}' (available: {known:?})")
    })
}

fn find_scene<'a>(assembly: &'a Assembly, name: &str) -> Result<&'a PhysicsSceneDef> {
    assembly.scene_by_name(name).with_context(|| {
        let scenes = &assembly.physics_scenes;
        let known: Vec<&str> = scenes.iter().map(|s| s.name.as_str()).collect();
        format!("no scene named '{name}' (available: {known:?})")
    })
}

/// Why a test, stress case or scene that exists cannot be used.
fn under_own_params(kind: &str, name: &str) -> String {
    format!("the script no longer declares {kind} '{name}' once the params of that {kind} apply")
}

/// The declared case a request builds on: the one it names, or the first if it describes no load.
fn stress_case<'a>(
    assembly: &'a Assembly,
    request: &AnalyzeStressRequest,
) -> Result<Option<&'a StressCaseDef>> {
    match &request.stress_name {
        Some(name) => find_stress_case(assembly, name).map(Some),
        None if request.part.is_none() && request.force_n.is_none() => {
            Ok(assembly.stress_cases.first())
        }
        None => Ok(None),
    }
}

/// What [`AnvilMcpServer::analyze_stress`] analyzes and shows.
struct StressSetup {
    label: String,
    load: LoadCase,
    ghost_parts: Vec<String>,
    hide_parts: Vec<String>,
}

impl StressSetup {
    /// The setup of `case` with the fields given in `request` in place of its own. The load point
    /// and layer direction of the case describe its part, so they do not carry over to another one.
    fn new(
        case: Option<&StressCaseDef>,
        request: AnalyzeStressRequest,
        assembly: &Assembly,
    ) -> Result<Self> {
        let layer_normal = request.layer_normal.map(layer_normal).transpose()?;
        let min_safety_factor = request
            .min_safety_factor
            .map(|sf| positive("min_safety_factor", sf))
            .transpose()?;
        let changes_load = request.part.is_some()
            || request.force_n.is_some()
            || request.point_mm.is_some()
            || request.support.is_some()
            || layer_normal.is_some();
        let base = case.map(|case| case.load.clone());
        let (Some(part), Some(force_n)) = (
            request.part.or(base.as_ref().map(|load| load.part.clone())),
            request.force_n.or(base.as_ref().map(|load| load.force_n)),
        ) else {
            bail!(
                "give both part and force_n, or the stress_name of a .stress() case of the script"
            );
        };
        let mut base = base.unwrap_or_default();
        if part != base.part {
            base.point_mm = None;
            base.layer_normal = None;
        }
        let load = LoadCase {
            part,
            force_n,
            point_mm: request.point_mm.or(base.point_mm),
            support: request.support.unwrap_or(base.support),
            layer_normal: layer_normal.or(base.layer_normal),
            resolution: request.resolution.unwrap_or(base.resolution),
            min_safety_factor: min_safety_factor.or(base.min_safety_factor),
        };
        // A case that runs as declared is labeled with its name alone. The label of any other load
        // describes that load.
        let label = match case {
            Some(case) if !changes_load => case.name.clone(),
            Some(case) => format!("{}: {}", case.name, format_stress_label(&load)),
            None => format_stress_label(&load),
        };
        let parts = |given: Option<Vec<String>>, declared: fn(&StressCaseDef) -> &Vec<String>| {
            given
                .or(case.map(|case| declared(case).clone()))
                .unwrap_or_default()
        };
        let ghost_parts = parts(request.ghost_parts, |case| &case.ghost_parts);
        let hide_parts = parts(request.hide_parts, |case| &case.hide_parts);
        for (field, list) in [("ghost_parts", &ghost_parts), ("hide_parts", &hide_parts)] {
            for name in list {
                if assembly.part_by_name(name).is_none() {
                    let known: Vec<&str> = assembly.parts.iter().map(|p| p.name.as_str()).collect();
                    bail!("{field} names unknown part '{name}' (parts: {known:?})");
                }
            }
        }
        Ok(Self {
            label,
            load,
            ghost_parts,
            hide_parts,
        })
    }
}

/// Adds to the `warnings` of a result.
fn push_warnings(fields: &mut Map<String, Value>, warnings: Vec<String>) {
    if warnings.is_empty() {
        return;
    }
    let listed = fields.entry("warnings").or_insert_with(|| json!([]));
    if let Value::Array(listed) = listed {
        listed.extend(warnings.into_iter().map(Value::from));
    }
}

#[allow(clippy::too_many_arguments)]
fn export(
    assembly: &Assembly,
    path: PathBuf,
    format: ExportFormat,
    include_payloads: bool,
    layout: ExportLayout,
    auto_orient: bool,
    spacing_mm: f32,
    bed_size_mm: [f32; 3],
    overhang_angle_deg: f32,
) -> Result<Map<String, Value>> {
    let parts: Vec<_> = assembly
        .parts
        .iter()
        .filter(|p| include_payloads || !p.is_payload)
        .collect();
    ensure!(
        !parts.is_empty(),
        "there is nothing to export: all parts are payloads, which include_payloads would add"
    );
    let (bytes, packed_bounds) = if layout == ExportLayout::Print {
        let poses = anvil_sim::compute_print_export_poses(
            assembly,
            auto_orient,
            include_payloads,
            overhang_angle_deg,
            spacing_mm,
            Some([bed_size_mm[0], bed_size_mm[1]]),
        );
        let bytes = anvil_core::export_assembly_with_poses(
            assembly,
            &poses,
            &path,
            format,
            include_payloads,
        )?;
        let bounds = anvil_core::posed_bounds(assembly, &poses, include_payloads);
        (bytes, Some(bounds))
    } else {
        let bytes = anvil_core::export_assembly_with_layout(
            assembly,
            &path,
            format,
            include_payloads,
            layout,
            spacing_mm,
        )?;
        (bytes, None)
    };
    let mut fields = Map::from_iter([
        ("path".to_string(), path.display().to_string().into()),
        ("format".to_string(), json!(format)),
        ("layout".to_string(), json!(layout)),
        ("bytes_written".to_string(), json!(bytes)),
        ("part_count".to_string(), json!(parts.len())),
        (
            "all_watertight".to_string(),
            parts.iter().all(|p| p.stats.watertight).into(),
        ),
    ]);
    if layout == ExportLayout::Print {
        fields.insert("auto_orient".to_string(), json!(auto_orient));
        fields.insert("bed_size_mm".to_string(), json!(bed_size_mm));
        if let Some(bounds) = packed_bounds {
            fields.insert("packed_bounds_mm".to_string(), summary::bounds(&bounds));
        }
    }
    Ok(fields)
}

fn export_path(raw: &str, format: Option<ExportFormat>) -> Result<(PathBuf, ExportFormat)> {
    let path = images::output_file_path(raw)?;
    let (path, format) = match format {
        None => {
            let format = format_of(&path)?;
            (path, format)
        }
        Some(format) => {
            let expected = match format {
                ExportFormat::Stl => "stl",
                ExportFormat::ThreeMf => "3mf",
            };
            let path = match path.extension() {
                None if !images::is_dotfile_without_extension(&path) => {
                    path.with_extension(expected)
                }
                Some(ext) if ext.eq_ignore_ascii_case(expected) => path,
                _ => bail!(
                    "export format {expected} requires a .{expected} extension, got {}",
                    path.display()
                ),
            };
            ensure!(
                !path.is_dir(),
                "output path is an existing directory: {}",
                path.display()
            );
            (path, format)
        }
    };
    Ok((path, format))
}

fn format_of(path: &Path) -> Result<ExportFormat> {
    let extension = path.extension().unwrap_or_default().to_string_lossy();
    match extension.to_ascii_lowercase().as_str() {
        "stl" => Ok(ExportFormat::Stl),
        "3mf" => Ok(ExportFormat::ThreeMf),
        _ => bail!(
            "cannot tell the format of {}: use a .stl or .3mf extension, or set format",
            path.display()
        ),
    }
}

fn min_clearance(value: Option<f32>) -> Result<f32> {
    let value = value.unwrap_or(0.2);
    ensure!(
        value.is_finite() && value >= 0.0,
        "min_clearance_mm must be at least 0, got {value}"
    );
    Ok(value)
}

fn part_spacing(value: Option<f32>) -> Result<f32> {
    let value = value.unwrap_or(DEFAULT_PRINT_SPACING_MM);
    ensure!(
        value.is_finite() && value >= 0.0,
        "part_spacing_mm must be a finite number at least 0, got {value}"
    );
    Ok(value)
}

fn layer_normal(value: [f32; 3]) -> Result<[f32; 3]> {
    let unit = Vec3::from(value).try_normalize().with_context(|| {
        format!("layer_normal must be a finite direction other than zero, got {value:?}")
    })?;
    Ok(unit.to_array())
}

fn positive(name: &str, value: f32) -> Result<f32> {
    ensure!(
        value.is_finite() && value > 0.0,
        "{name} must be greater than 0, got {value}"
    );
    Ok(value)
}

fn format_stress_label(load: &LoadCase) -> String {
    let [fx, fy, fz] = load.force_n;
    let mag = (fx * fx + fy * fy + fz * fz).sqrt();
    let dir = match (fx.abs() > 1e-3, fy.abs() > 1e-3, fz.abs() > 1e-3) {
        (true, false, false) => {
            if fx > 0.0 {
                "+X".into()
            } else {
                "-X".into()
            }
        }
        (false, true, false) => {
            if fy > 0.0 {
                "+Y".into()
            } else {
                "-Y".into()
            }
        }
        (false, false, true) => {
            if fz > 0.0 {
                "+Z".into()
            } else {
                "-Z".into()
            }
        }
        _ => format!("[{fx:.1},{fy:.1},{fz:.1}]"),
    };
    let mut extras = Vec::new();
    if load.support != SupportMode::Auto {
        let support = match load.support {
            SupportMode::Auto => "",
            SupportMode::BedContact => "bed",
            SupportMode::MinX => "min_x",
            SupportMode::MaxX => "max_x",
            SupportMode::MinY => "min_y",
            SupportMode::MaxY => "max_y",
            SupportMode::MinZ => "min_z",
            SupportMode::MaxZ => "max_z",
        };
        extras.push(support.to_string());
    }
    if let Some([x, y, z]) = load.point_mm {
        extras.push(format!("@({x:.0},{y:.0},{z:.0})"));
    }
    if extras.is_empty() {
        format!("{} ({mag:.1} N {dir})", load.part)
    } else {
        format!("{} ({mag:.1} N {dir}, {})", load.part, extras.join(", "))
    }
}
