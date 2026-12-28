# Topic 1: Cross-Surface Consistency & Quick High-Leverage Fixes

**Status:** Approved for build (cross-provider spec review incorporated)
**Branch:** `topic/1-consistency-and-quick-fixes`
**Scope:** `anvil-core`, `anvil-cad`, `anvil-sim`, `anvil-mcp`, `anvil-app`

## 1. Goal

Eliminate the highest-leverage cross-surface inconsistencies, silent input drops, and leftover domain assumptions surfaced by the engine-wide audit, without breaking existing schemas:

1. **Print layout & `print_up` consistency (`anvil-core`, `anvil-sim`, `anvil-mcp`, `anvil-app`):** Honour local-frame `part.print_up` consistently across core print layout, auto-orient, CLI `export --layout print`, MCP `export_model`, and GUI export via one shared pose-resolution path, and expose printer `bed_size_mm` / `overhang_angle_deg` / `packed_bounds_mm` on export.
2. **Stop inventing a fake stress load & preserve user stress setup (`anvil-app`):** Remove the GUI's automatic `10 N along -Y` fallback load when a script has no `.stress()`, surface and preserve `layer_normal` with an `[Auto]` clear button, preserve a curated case's declared `resolution`, and preserve user custom loads across parameter edits.
3. **Fix interactive Physics poke scaling & mass-scaled grab (`anvil-app`):** Replace the flat `0..=50 N` poke speed ceiling with a smooth monotonic force curve so every force change produces a distinct push without launching light parts off-screen, and scale spring-drag grab stiffness with part mass.
4. **Non-destructive Follow mode & window ownership (`anvil-mcp`, `anvil-app`):** Send only explicitly requested fields in `render_views` `BridgeViewSync`, route view/analysis bridge syncs through ownership verification, and fix `analyze_stress.height` doc + `analyze_printability` `read_only_hint`.
5. **Validate part names & fix `analyze_stress` `hide_parts` framing/ghosting (`anvil-mcp`, `anvil-app`):** Reject misspelled part names in `render_views` and `analyze_stress` against the staged assembly, put `hide_parts` (excluding the analyzed part) into `RenderOptions.hidden_parts` in both MCP and CLI so hidden housings don't inflate camera framing, and decouple `auto_ghost` from `hide_parts`.
6. **Strict object keys in `check()` return values (`anvil-cad`):** Reject unknown properties (e.g. `{ passed: false, reason: "..." }`) on objects returned by `check(res, params)` after checking `passed`.
7. **Distinct `ContactMode::KinematicCoupled` vs `Hybrid` & surface ignored joint limits (`anvil-sim`):** Disable inter-part contact impulses among jointed and fixed-vs-jointed parts in `KinematicCoupled` (keeping free-body contacts and preserving `ClearanceMonitor`'s 0.5 mm compliance threshold for mode-ignored pairs), and collect unsupported joint limits (`>= ±π` undriven revolute limits, spherical limits/motors) once in `Plan` into `SimResult.warnings`.

---

## 2. Detailed Design

### 2.1 Unified `print_up` & Printer-Aware Print Export (`anvil-core`, `anvil-sim`, `anvil-mcp`, `anvil-app`)

- **`crates/anvil-core/src/export.rs`:**
  - Add `pub fn rotation_aligning_up(local_up: [f32; 3]) -> glam::Quat` (computing in `f64`/`DVec3`/`DQuat` and casting to `Quat`, rotating unit `local_up` onto `+Z`, handling antiparallel `[0, 0, -1]` via 180° around `+X`, returning `Quat::IDENTITY` if non-finite or near-zero).
  - Add `pub fn compute_flat_pack_poses(assembly: &Assembly, include_payloads: bool, spacing_mm: f32) -> BTreeMap<String, Pose>` that drops parts onto `Z = 0` and shelf-packs them preserving `part.initial_pose.rotation` (used by `images::overhang_heatmap` when `auto_orient == false` so multi-part as-designed heatmaps match as-designed overhang reports).
  - Update `compute_print_layout_poses(assembly, include_payloads, spacing_mm)` so printable parts with `part.print_up: Some(local_up)` use `rot = rotation_aligning_up(local_up)` (applied directly to `part.mesh`, matching `part.print_up`'s local-frame definition and `best_print_rotation`), computing bounds from `Mat4::from_quat(rot)` and emitting `Pose { position: [cursor_x - min[0] - center_x, cursor_y - min[1] - center_y, -min[2]], rotation: rot.to_array() }`. Payloads and parts without `print_up` keep `part.initial_pose.rotation`.
  - Add `pub fn export_assembly_with_poses(assembly: &Assembly, poses: &BTreeMap<String, Pose>, path: &Path, format: ExportFormat, include_payloads: bool) -> Result<usize>` (and `export_stl_bytes_with_poses` / `export_threemf_bytes_with_poses` internally) so callers can pass pre-computed print poses directly without cloning/re-packing or double-applying `print_up`.
  - Add `pub fn posed_bounds(assembly: &Assembly, poses: &BTreeMap<String, Pose>, include_payloads: bool) -> Aabb3` computing exact world AABB from `part.mesh.transformed(pose.to_mat4()).bounds()`.
- **`crates/anvil-sim/src/printability.rs`:**
  - Reuse `anvil_core::rotation_aligning_up` in `best_print_rotation` so `print_up` alignment has one single implementation.
  - Add `pub fn compute_print_export_poses(assembly: &Assembly, auto_orient: bool, include_payloads: bool, overhang_angle_deg: f32, spacing_mm: f32, bed_xy: Option<[f32; 2]>) -> BTreeMap<String, Pose>`:
    - If `!auto_orient`: delegates to `anvil_core::compute_print_layout_poses(assembly, include_payloads, spacing_mm)`.
    - If `auto_orient`: computes printable rotations/positions via `compute_optimal_print_layout_for_bed(assembly, overhang_angle_deg, spacing_mm, bed_xy)`. When `include_payloads` is `true`, bakes printable rotations onto a copy with `print_up = None` and packs printable + payload parts together via `compute_flat_pack_poses` (zero double-rotation!).
    - Reused identically by **MCP `export_model`**, **CLI `run_export`**, and **GUI export** (`crates/anvil-app/src/app.rs`).
- **`crates/anvil-mcp/src/requests.rs` & `server.rs` (`export_model`):**
  - Add optional fields to `ExportModelRequest`:
    - `bed_size_mm: Option<[f32; 3]>` (defaults to `[220.0, 220.0, 220.0]`, validated positive).
    - `overhang_angle_deg: Option<f32>` (defaults to `45.0`, validated via `images::overhang_angle`).
  - When `layout == ExportLayout::Print`: compute `poses = anvil_sim::compute_print_export_poses(...)`, export via `anvil_core::export_assembly_with_poses`, and return `auto_orient`, `bed_size_mm`, and `packed_bounds_mm` (`summary::bounds(&posed_bounds(...))`).
- **`crates/anvil-app/src/cli.rs` (`ExportArgs`, `run_export`):**
  - Add `--no-auto-orient` (matching `--no-grid`/`--no-payloads`; auto-orient defaults to `true` when `--layout print`, matching MCP and GUI), `--bed <X,Y,Z>` (default `220,220,220`, reusing `parse_bed_size`), and `--overhang <DEG>` (default `45.0`, reusing `parse_overhang_angle`). Use `compute_print_export_poses` + `export_assembly_with_poses` when `layout == ExportLayout::Print`.

### 2.2 Stress Mode: No Invented Load, Visible `layer_normal`, Preserved Custom Loads & `resolution` (`anvil-app`)

- **`crates/anvil-app/src/app/stress.rs` & `app.rs`:**
  - Remove the synthetic `"{part} (10 N)"` (`force_n: [0, -10, 0]`) fallback item from `curated_stress_items()`.
  - Keep `case.load.clone()` intact in `script_stress_item()` (do NOT overwrite `case.load.resolution` with `self.stress_resolution`).
  - Add two state fields on `AnvilApp`:
    - `stress_layer_normal: Option<[f32; 3]>` — populated from `item.load.layer_normal` when selecting a curated case; cleared to `None` when the user clicks `[Auto]` next to `Layer up` or switches the target part in the Custom Load form; passed into `custom_load()` so clicking "Analyze Stress" on a case preserves its `layer_normal`.
    - `stress_is_custom: bool` — set `true` in `run_stress_analysis()`, set `false` when selecting a curated case, inside the `if self.follow_mcp` branch of incoming `SetStressResult` (so Follow-off preserves the user's custom run!), and in `reset_stress(true)` (design switch, which also clears `stress_layer_normal`).
  - Split `select_curated_stress(idx)` into `activate_curated_stress(idx, override_resolution: Option<StressResolution>)`:
    - When `override_resolution` is `None` (user clicked a curated case or entered Stress mode): adopt `let res = item.load.resolution; self.stress_resolution = res;`.
    - When `override_resolution` is `Some(res)` (called from `set_stress_resolution`): apply `res` over the item's load.
    - Check `item.precomputed.filter(|_| item.load.resolution == target_res)` so precomputed agent results match cleanly.
  - In `ensure_curated_stress_ready()`:
    - If `self.stress_run` matches `self.design_gen` and `self.stress_resolution` and `self.stage_for_case_params(&params).is_ok()`, keep it and sync heatmap.
    - Else if `self.stress_is_custom` and `self.custom_load().is_some()`, re-run `self.run_stress_analysis()` on the updated assembly.
    - Else if `curated_stress_items()` is non-empty, call `self.select_curated_stress(self.selected_stress_idx.min(count - 1))`.
    - Else leave `self.stress_run = None` and clear heatmap cleanly.
- **`crates/anvil-app/src/panels/stress.rs`:**
  - When `curated.is_empty()` and `self.stress_run.is_none()`, show a concise neutral note: `"No prepared .stress() cases — configure a custom load below and click Analyze Stress."`.
  - In `draw_load_case`: when `self.stress_layer_normal` is `Some([lx, ly, lz])`, display `"Layer up: ({lx:.2}, {ly:.2}, {lz:.2})"` with an `"Auto"` clear button (mirroring `Load point`), and clear `stress_layer_normal` when the user selects a different part.

### 2.3 Interactive Physics Poke & Mass-Scaled Grab (`anvil-app`)

- **`crates/anvil-app/src/app.rs` (`poke`):**
  - Replace the flat `<= 50 N` `POKE_SPEED_M_S = 1.0` ceiling with a smooth monotonic force-scaled speed ceiling across the entire force range: `let speed_cap = (0.25 * self.poke_force_n.sqrt()).clamp(0.15, 25.0);`.
  - This subsumes both the old `<= 50 N` flat cap and the `> 50 N` sqrt branch: every force change (`0.5 N` → `2 N` → `10 N` → `25 N` → `100 N` → `500 N`) produces a distinctly stronger push on light and heavy parts alike (`2 N` ≈ `0.35 m/s` / ~10 mm slide; `25 N` ≈ `1.25 m/s` / ~133 mm slide, keeping `a_poke_nudges_parts_of_any_weight` within `0.3..200 mm` without launching tiny parts off-screen).
- **`crates/anvil-app/src/app/grab.rs`:**
  - Store grabbed part `mass_kg: f32` on `ActiveGrab` (from `part.stats.mass_g * 1e-3`, floored at `0.001`).
  - Compute grab stiffness as `(self.mass_kg * 800.0).clamp(140.0, 20_000.0)` with `DAMPING_RATIO = 1.0` (limiting gravitational sag on heavy parts to ~12 mm while preserving `140 N/m` for light parts).

### 2.4 Non-Destructive Follow Mode & Window Ownership (`anvil-mcp`, `anvil-app`)

- **`crates/anvil-mcp/src/images.rs` (`ViewPlan`):**
  - Store explicit presence flags (`ViewSyncMask`) from `RenderViewsRequest` on `ViewPlan` so `bridge_view_sync()` populates `BridgeViewSync` with exact field semantics:
    - Always set: `mode` (`"print"` if `request.overhang_heatmap == Some(true)`, else `"cad"`), `view` (primary view), `expected_design_hash`.
    - Set `Some(...)` **only when explicitly passed in `RenderViewsRequest`** (`is_some()`): `orthographic`, `section_enabled`/`section_axis`/`section_offset`/`section_flip` (only when `request.section_plane.is_some()`), `explode_factor`, `show_grid` (also set when `scene_name` sets it from `scene.ground_plane`), `show_payloads`, `overhang_heatmap`, `overhang_angle_deg`, `hidden_parts`, `part_opacity` (distinguishing `Some({})` → `Some(empty)` to clear GUI opacities vs `None` → leave unchanged), `highlight_part`.
- **`crates/anvil-mcp/src/server.rs` & `requests.rs`:**
  - Keep `analyze_printability` sending `auto_orient: Some(auto_orient)` so the GUI Print plate always matches the poses checked by the report (preserving `printability_tells_the_gui_which_print_poses_it_checked`), and fix `analyze_printability` `read_only_hint = false`.
  - Fix `AnalyzeStressRequest.height` doc comment from `"default 512"` to `"default 384"`.
  - Add `send_view_sync(&self, design: &Design, command: BridgeCommand) -> BridgeOutcome` on `AnvilMcpServer`:
    - Checks `/health` + `GetState`: if `self.owns_window(&health)` ⇒ sends via `send_full`; else if `!gui.script.trim().is_empty() && gui.script == design.script` ⇒ sends without claiming ownership; else returns `BridgeOutcome::NotOwned` (leaving empty or foreign-design user windows untouched).
    - Route `render_views`, `analyze_printability`, `run_simulation`, `analyze_stress`, and `get_build_guide` through `send_view_sync` (mapping errors via `sync_fields` so no-GUI mode still reports `bridge_synced: false` with no `bridge_error`).

### 2.5 Part-Name Validation & `analyze_stress` `hide_parts` Framing (`anvil-mcp`, `anvil-app`)

- **`crates/anvil-mcp/src/images.rs` & `server.rs`:**
  - Add `ViewPlan::validate_parts(&self, assembly: &Assembly) -> Result<()>` validating `hidden_parts`, `part_opacity` keys, and `highlight_part` against `assembly.part_by_name(...)` (called against the staged assembly before `visible_bounds` / GPU rendering).
  - Validate `ghost_parts` and `hide_parts` in `StressSetup::new` against the staged assembly before FEA, naming valid parts on error.
  - In BOTH MCP `StressHeatmapPlan::render` (`crates/anvil-mcp/src/images.rs`) AND CLI `stress_visibility` (`crates/anvil-app/src/cli.rs`):
    - Put `hide_parts` (excluding `part_name` if listed, matching GUI `app/stress.rs:395`) into `RenderOptions.hidden_parts` so hidden housings are excluded from `visible_bounds()` and camera framing zooms cleanly onto the analyzed part.
    - Compute `auto_ghost = ghost_parts.is_empty()` (decoupled from `hide_parts`), so hiding one housing doesn't turn remaining surrounding parts opaque.

### 2.6 Strict Object Keys in `check()` Return Values (`anvil-cad`)

- **`crates/anvil-cad/src/check.rs`:**
  - In `Sandbox::outcome`, AFTER reading `field("passed")?` (preserving strict-Proxy error on `return res`), inspect own enumerable keys via QuickJS `Object.keys(returned)` and reject any key outside `["passed", "message", "messages"]` with a clear error listing the unknown key and supported keys.

### 2.7 `ContactMode::KinematicCoupled` vs `Hybrid` & Unsupported Joint Warnings (`anvil-sim`, `anvil-core`)

- **`crates/anvil-sim/src/physics.rs` & `interference.rs`:**
  - Split contact exclusion into:
    - `joint_disabled_contacts`: pairs disabled by an actual joint, coupling, weld, or start-overlapping adjacent pair (used by `ClearanceMonitor` for its strict `0.05 mm` penetration threshold).
    - `ignored_contacts`: `joint_disabled_contacts` PLUS, when `mode == ContactMode::KinematicCoupled`, all `(jointed, jointed)` and `(fixed, jointed)` pairs (including `fixed_parts` overrides) so Rapier's `ContactFilter` disables mechanism-to-mechanism/housing impulses in `KinematicCoupled` while keeping free-body contacts and keeping `ClearanceMonitor`'s `0.5 mm` compliance threshold for non-jointed pairs!
  - Update `ContactMode::KinematicCoupled` doc comment in `crates/anvil-core/src/types.rs` and `crates/anvil-cad/src/api_reference.md`.
  - Collect joint-setup warnings once in `Plan::new_with_deadline` onto `plan.warnings: Vec<String>`:
    - Undriven revolute joint with `limits` where `high.max(-low) >= std::f64::consts::PI`.
    - Spherical joint with `limits` or `motor_velocity` set (ignored).
  - Seed `Run::finished` (`crates/anvil-sim/src/physics/verdict.rs`) with `sim.plan.warnings.clone()` (preserved even on divergence, and exposed in `SimResult.warnings` and `res.warnings` inside `check(res, params)`).

---

## 3. Test Plan

1. **`anvil-core`:** `rotation_aligning_up` (+Z, +X, -X, +Y, -Z antiparallel, diagonal, zero/NaN) and `compute_print_layout_poses` honouring local `print_up` on both identity and rotated `initial_pose` parts; `compute_flat_pack_poses` preserving modeled orientation; `export_assembly_with_poses` & `posed_bounds`.
2. **`anvil-cad`:** `check()` returning `{ passed: false, reason: "tilted" }` or `{ passed: true, extra: 1 }` errors naming the unknown key and supported keys, while `(res) => res` still reports `res has no property "passed"`.
3. **`anvil-sim`:**
   - `ContactMode::KinematicCoupled` passes a jointed arm through a fixed stop (with `check_interference: false`) whereas `ContactMode::Hybrid` blocks against it; existing `contact_compliance_is_not_a_jam_unless_the_joint_disables_contact` keeps passing across all three modes.
   - Undriven revolute limits `[-3.5, 3.5]` and spherical limits/motor emit warnings once in `SimResult.warnings` (and `res.warnings` inside `check()`).
4. **`anvil-mcp`:**
   - `export_model` honours `bed_size_mm` & `overhang_angle_deg`, returns accurate `packed_bounds_mm` (including with `include_payloads: true` + `print_up` without double-rotation), and updates `ExportModelRequest` test literals.
   - `render_views` & `analyze_stress` reject misspelled part names against the staged assembly.
   - `analyze_stress` with `hide_parts` sets `hidden_parts` (zooming camera in) and keeps remaining parts ghosted.
   - `render_views({})` sends `None` for omitted `BridgeViewSync` fields; `part_opacity: Some({})` sends `Some({})`; view/analysis tools leave empty or foreign unowned windows untouched (`bridge_synced: false`).
5. **`anvil-app`:**
   - Stress mode with no `.stress()` leaves `stress_run == None` (no synthetic 10 N load).
   - Custom stress load survives parameter edits; `layer_normal` is shown with `[Auto]` clear button and preserved until cleared or part switched (update `app/tests/stress.rs`); curated case preserves its declared `resolution` until user toggles resolution.
   - Impulse poke scales monotonically across `1 N` / `5 N` / `25 N` while `a_poke_nudges_parts_of_any_weight` passes; grab stiffness scales with mass.
   - CLI `export --layout print` honours `print_up`, defaults to auto-orient, and supports `--no-auto-orient`, `--bed`, `--overhang`; CLI `stress --out` matches MCP `hide_parts`/`auto_ghost` (update `cli.rs` test).
