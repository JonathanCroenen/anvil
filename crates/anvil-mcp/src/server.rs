//! The MCP server: shared design state and the tools that work on it.

use crate::McpConfig;
use crate::bridge::{BridgeClient, BridgeError, BridgeReply};
use crate::images::{
    self, BuildStepsPlan, BuildStepsSheet, KeyframePlan, KeyframeSheet, RenderedImage,
    StressHeatmapPlan, ViewPlan,
};
use crate::requests::*;
use crate::summary;
use anvil_core::ipc::BridgeViewSync;
use anvil_core::{
    Annotation, Assembly, BridgeCommand, DEFAULT_PRINT_SPACING_MM, ExportFormat, ExportLayout,
    LoadCase, ParamOverrides, SimResult, SimTestDef, SupportMode,
};
use anvil_render::OffscreenRenderer;
use anyhow::{Context, Result, anyhow, bail, ensure};
use base64::Engine;
use base64::prelude::BASE64_STANDARD;
use rmcp::handler::server::router::tool::ToolRouter;
use rmcp::handler::server::wrapper::Parameters;
use rmcp::model::{
    CallToolResult, ContentBlock, Implementation, IntoContents, ServerCapabilities, ServerConfig,
};
use rmcp::{ServerHandler, tool, tool_handler, tool_router};
use serde_json::{Map, Value, json};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use tokio::io::AsyncReadExt;
use tokio::sync::{Mutex, RwLock};

const MAX_SCRIPT_BYTES: u64 = 2 * 1024 * 1024;
/// Shortfall that single-precision geometry may cause in a gap designed to meet `min_clearance_mm`.
const CLEARANCE_TOLERANCE_MM: f32 = 1.0e-3;

const WORKFLOW: &str = include_str!("workflow.md");

const INSTRUCTIONS: &str = "\
Anvil is a parametric 3D CAD, physics and 3D-printing studio. You write a JavaScript script that \
builds solids with a CSG kernel, and Anvil renders, measures, print-checks, simulates and exports \
the result. All lengths are millimeters and Z is up.

Call get_api_reference before you write your first script. The scripting API is specific to Anvil, \
and guessing it fails.

Then iterate: set_script -> render_views -> measure / analyze_printability / analyze_stress -> \
run_simulation -> get_build_guide / export_model. Look at a render after every change of shape. \
Use update_params to tune dimensions declared with param().

If the user has the Anvil window open, your changes show up there live. get_state returns the notes \
they pinned to the model.";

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
struct Design {
    script: String,
    params: ParamOverrides,
    assembly: Arc<Assembly>,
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
    /// Latest simulation of the current design.
    last_sim: Option<Arc<SimResult>>,
}

impl State {
    fn replace_design(&mut self, design: Design) -> &Design {
        self.last_sim = None;
        self.design.insert(design)
    }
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
            renderer: Arc::new(OffscreenRenderer::new()),
            tool_router: Self::tool_router(),
        }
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

    async fn assembly(&self) -> Result<Arc<Assembly>> {
        let state = self.state.read().await;
        let design = state.design.as_ref().context(NO_DESIGN)?;
        Ok(design.assembly.clone())
    }

    async fn assembly_and_hash(&self) -> Result<(Arc<Assembly>, String)> {
        let state = self.state.read().await;
        let design = state.design.as_ref().context(NO_DESIGN)?;
        Ok((
            design.assembly.clone(),
            anvil_core::design_fingerprint(&design.script, &design.params),
        ))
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

    /// Makes `script` the current design here and in the GUI.
    async fn install_script(&self, script: String, params: ParamOverrides) -> ToolResult {
        let _guard = self.mutation_lock.lock().await;
        let (design, warnings) = Design::evaluate(script, params).await?;
        let assembly = design.assembly.clone();
        let command = design.set_script_command();
        self.state.write().await.replace_design(design);
        let synced = self.bridge.send_full(command).await;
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
                       parameters, parts with size, mass and watertightness, joints and tests. If \
                       the script fails, the error names the script line and the previous design \
                       stays loaded. The design also appears in the Anvil window when one is open \
                       (`bridge_synced`).",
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
        let gui = self.bridge.send(BridgeCommand::GetState).await;
        let gui_state = gui.as_ref().ok().and_then(Option::as_ref);

        let existing = {
            let state = self.state.read().await;
            state
                .design
                .as_ref()
                .map(|d| (d.script.clone(), d.params.clone(), d.assembly.clone()))
        };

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
        let synced = match gui {
            Err(error) if error.rejection().is_none() => Err(error),
            _ => self.bridge.send_full(command).await,
        };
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
        let _guard = self.mutation_lock.lock().await;
        let gui = self.bridge.send(BridgeCommand::GetState).await;
        let connected = is_connected(&gui);
        let mut fields = Map::new();
        let to_pull = if let Ok(Some(gui)) = gui {
            let mut state = self.state.write().await;
            state.annotations = gui.annotations;
            let same = state.design.as_ref().is_some_and(|d| {
                d.script == gui.script && summary::overrides_match(&d.assembly, &gui.params)
            });
            let wanted = request.pull_from_gui.unwrap_or(false) || state.design.is_none();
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

        let state = self.state.read().await;
        let design = state.design.as_ref();
        let assembly = design.map(|d| summary::assembly(&d.assembly));
        let last_sim = state.last_sim.as_deref().map(summary::simulation);
        fields.extend([
            ("gui_connected".into(), connected.into()),
            ("script".into(), json!(design.map(|d| &d.script))),
            ("params".into(), json!(design.map(|d| &d.params))),
            ("assembly".into(), json!(assembly)),
            ("annotations".into(), json!(state.annotations)),
            ("last_simulation".into(), json!(last_sim)),
        ]);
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
        let synced = self.bridge.send(BridgeCommand::ClearAnnotations).await;
        let cleared = if synced
            .as_ref()
            .err()
            .and_then(BridgeError::rejection)
            .is_some()
        {
            0
        } else {
            std::mem::take(&mut self.state.write().await.annotations).len()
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
                       heatmap. When the Anvil GUI has Follow enabled, the viewport tracks this view.",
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
        let plan = ViewPlan::new(request)?;
        let (assembly, design_hash) = self.assembly_and_hash().await?;
        let view_sync = plan.bridge_view_sync(Some(design_hash));
        let renderer = self.renderer.clone();
        let images = blocking(move || plan.render(&renderer, &assembly)).await?;
        let described: Vec<Value> = images.iter().map(describe_image).collect();
        let mut fields = Map::from_iter([("images".to_string(), json!(described))]);
        let synced = self.bridge.send_full(BridgeCommand::SetView(view_sync)).await;
        self.sync_fields(&mut fields, synced).await;
        Ok(success(fields, images.into_iter().map(|image| image.png)))
    }

    /// Measures distances, sizes and masses.
    #[tool(
        description = "Measure the current design. With `part_a` and `part_b`, returns the exact \
                       distance between them. Without, returns the distance between every pair of \
                       parts, the overall size and the printed mass. Distances are in mm; negative \
                       ones are overlaps. Always includes bounds, size, volume, mass and center of \
                       mass of the parts involved.",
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
        let assembly = self.assembly().await?;
        let fields = blocking(move || match pair {
            Some((a, b)) => measure_pair(&assembly, &a, &b, min_clearance),
            None => Ok(measure_all(&assembly, min_clearance)),
        })
        .await?;
        Ok(success(fields, []))
    }

    /// Checks the design for 3D printing.
    #[tool(
        description = "Check every printed part of the current design for FDM printing: overhangs, \
                       wall thickness, bed contact, floating pieces, bed fit, filament mass and \
                       clearances between parts, with concrete warnings. Attaches a view from \
                       below in which faces that need support are colored yellow to red.",
        annotations(
            title = "Analyze printability",
            read_only_hint = true,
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

        let (assembly, design_hash) = self.assembly_and_hash().await?;
        let renderer = self.renderer.clone();
        let (report, heatmap) = blocking(move || {
            let report = anvil_sim::analyze_printability(
                &assembly,
                nozzle,
                overhang_angle,
                bed_size,
                min_clearance,
            );
            let heatmap = with_heatmap
                .then(|| images::overhang_heatmap(&renderer, &assembly, overhang_angle));
            Ok((report, heatmap))
        })
        .await?;

        let Value::Object(mut fields) = serde_json::to_value(report)? else {
            return Err(anyhow!("the report is not a JSON object").into());
        };
        let synced = self
            .bridge
            .send_full(BridgeCommand::SetView(BridgeViewSync {
                mode: Some("print".into()),
                overhang_heatmap: Some(true),
                overhang_angle_deg: Some(overhang_angle),
                expected_design_hash: Some(design_hash),
                ..BridgeViewSync::default()
            }))
            .await;
        self.sync_fields(&mut fields, synced).await;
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
                       motors, gears and joints. Reports whether it passed, how far each part \
                       moved, tilted and turned, the force at which it tips over, and collisions \
                       or too small gaps between moving parts. Attaches an image of evenly spaced \
                       moments. The result also plays in the Anvil window when one is open.",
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
        let keyframes = request
            .render_keyframes
            .unwrap_or(true)
            .then(|| KeyframePlan::new(&request))
            .transpose()?;
        let assembly = self.assembly().await?;
        let (test_name, override_test) = (request.test_name, request.override_test);
        let result = {
            let assembly = assembly.clone();
            blocking(move || simulate(&assembly, test_name.as_deref(), override_test)).await?
        };
        let result = Arc::new(result);
        let mut fields = summary::simulation(&result);

        // The design may have been replaced while the simulation ran.
        let expected_design_hash = {
            let mut state = self.state.write().await;
            let hash = state
                .design
                .as_ref()
                .filter(|d| Arc::ptr_eq(&d.assembly, &assembly))
                .map(|d| anvil_core::design_fingerprint(&d.script, &d.params));
            if hash.is_some() {
                state.last_sim = Some(result.clone());
            }
            hash
        };
        if expected_design_hash.is_some() {
            let command = BridgeCommand::SetSimResult {
                result: SimResult::clone(&result),
                expected_design_hash,
            };
            self.sync_fields(&mut fields, self.bridge.send_full(command).await)
                .await;
        } else {
            fields.insert("bridge_synced".into(), false.into());
            let warning = "the design was replaced during this simulation";
            match fields.get_mut("warnings").and_then(Value::as_array_mut) {
                Some(warnings) => warnings.push(warning.into()),
                None => {
                    fields.insert("warnings".into(), json!([warning]));
                }
            }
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
                       colors) or .stl (one merged mesh). Use `layout: \"print\"` to drop all \
                       parts flat onto Z = 0 and pack them side-by-side. An existing file is \
                       overwritten.",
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
        let assembly = self.assembly().await?;
        let fields = blocking(move || {
            export(
                &assembly,
                path,
                format,
                include_payloads,
                layout,
                auto_orient,
                spacing_mm,
            )
        })
        .await?;
        Ok(success(fields, []))
    }

    /// Estimates structural bending/shear and FDM layer-line stress under a static load.
    #[tool(
        description = "Estimate structural von Mises stress and FDM Z-layer delamination risk on \
                       one part under a static force vector (in Newtons). Reports peak MPa, XY \
                       and layer-line safety factors, critical 3D point and warnings, and attaches \
                       a 2-view FEA stress heatmap PNG.",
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
        let load = LoadCase {
            part: request.part,
            force_n: request.force_n,
            point_mm: request.point_mm,
            support: request.support.unwrap_or(SupportMode::Auto),
            layer_normal: None,
            resolution: request.resolution.unwrap_or_default(),
        };
        let bridge_load = load.clone();
        let ghost_parts = request.ghost_parts.unwrap_or_default();
        let hide_parts = request.hide_parts.unwrap_or_default();
        let render_ghost = ghost_parts.clone();
        let render_hide = hide_parts.clone();
        let (assembly, design_hash) = {
            let state = self.state.read().await;
            let design = state
                .design
                .as_ref()
                .ok_or_else(|| anyhow!("no design loaded yet; call set_script first"))?;
            (
                Arc::clone(&design.assembly),
                anvil_core::design_fingerprint(&design.script, &design.params),
            )
        };
        let renderer = self.renderer.clone();
        let (analysis, heatmap) = blocking(move || {
            let analysis = anvil_sim::analyze_stress(&assembly, &load)?;
            let heatmap = render_plan.map(|plan| {
                plan.render(
                    &renderer,
                    &assembly,
                    &analysis.report.part,
                    analysis.severity_per_triangle.clone(),
                    analysis.stress_field.clone(),
                    &render_ghost,
                    &render_hide,
                )
            });
            Ok((analysis, heatmap))
        })
        .await?;

        let Value::Object(mut fields) = serde_json::to_value(&analysis.report)? else {
            return Err(anyhow!("the stress report is not a JSON object").into());
        };
        let label = format_stress_label(&bridge_load);
        let command = BridgeCommand::SetStressResult {
            label: Some(label),
            load: bridge_load,
            ghost_parts,
            hide_parts,
            expected_design_hash: Some(design_hash),
        };
        self.sync_fields(&mut fields, self.bridge.send_full(command).await)
            .await;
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
                       printable Markdown, and an optional step-by-step visual assembly sheet PNG.",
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
        let render_plan = request
            .render_steps
            .unwrap_or(true)
            .then(|| BuildStepsPlan::new(&request))
            .transpose()?;
        let save_md = request
            .save_markdown_to
            .as_deref()
            .map(images::markdown_path)
            .transpose()?;
        let (assembly, design_hash) = self.assembly_and_hash().await?;
        let renderer = self.renderer.clone();
        let (mut fields, image) = blocking(move || {
            let steps = assembly.effective_build_steps();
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
                fields.insert("saved_markdown_to".into(), path.display().to_string().into());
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
        let synced = self
            .bridge
            .send_full(BridgeCommand::SetView(BridgeViewSync {
                mode: Some("assembly".into()),
                build_step: Some(0),
                expected_design_hash: Some(design_hash),
                ..BridgeViewSync::default()
            }))
            .await;
        self.sync_fields(&mut fields, synced).await;
        Ok(success(fields, image))
    }
}

#[tool_handler(router = self.tool_router)]
impl ServerHandler for AnvilMcpServer {
    fn get_info(&self) -> ServerConfig {
        ServerConfig::new(ServerCapabilities::builder().enable_tools().build())
            .with_server_info(
                Implementation::new("anvil", env!("CARGO_PKG_VERSION")).with_title("Anvil CAD"),
            )
            .with_instructions(INSTRUCTIONS)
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
    String::from_utf8(buf)
        .with_context(|| format!("script {} is not valid UTF-8", path.display()))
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
    if let Some(message) = synced.as_ref().err().and_then(BridgeError::rejection) {
        fields.insert("bridge_error".into(), message.into());
    }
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

fn simulate(
    assembly: &Assembly,
    test_name: Option<&str>,
    override_test: Option<SimTestDef>,
) -> Result<SimResult> {
    anvil_sim::run_simulation(assembly, test_name, override_test)
}

fn export(
    assembly: &Assembly,
    path: PathBuf,
    format: ExportFormat,
    include_payloads: bool,
    layout: ExportLayout,
    auto_orient: bool,
    spacing_mm: f32,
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
    let oriented = if layout == ExportLayout::Print && auto_orient {
        let poses = anvil_sim::compute_optimal_print_layout_for_bed(
            assembly,
            45.0,
            spacing_mm,
            Some([220.0, 220.0]),
        );
        let mut copy = assembly.clone();
        if include_payloads {
            for part in &mut copy.parts {
                if !part.is_payload
                    && let Some(&pose) = poses.get(&part.name)
                {
                    part.initial_pose.rotation = pose.rotation;
                }
            }
            Some((copy, ExportLayout::Print))
        } else {
            for part in &mut copy.parts {
                if let Some(&pose) = poses.get(&part.name) {
                    part.initial_pose = pose;
                }
            }
            Some((copy, ExportLayout::Assembled))
        }
    } else {
        None
    };
    let (target_assembly, export_layout) = match &oriented {
        Some((copy, layout)) => (copy, *layout),
        None => (assembly, layout),
    };
    let bytes = anvil_core::export_assembly_with_layout(
        target_assembly,
        &path,
        format,
        include_payloads,
        export_layout,
        spacing_mm,
    )?;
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
        (true, false, false) => if fx > 0.0 { "+X".into() } else { "-X".into() },
        (false, true, false) => if fy > 0.0 { "+Y".into() } else { "-Y".into() },
        (false, false, true) => if fz > 0.0 { "+Z".into() } else { "-Z".into() },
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
