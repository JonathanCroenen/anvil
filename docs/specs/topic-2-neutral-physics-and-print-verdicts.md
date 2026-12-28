# Topic 2: Neutral Physics & Printability Verdicts + Engine Transparency

**Status:** Ready for implementation (spec-reviewed)
**Branch:** `topic/2-neutral-physics-and-print-verdicts`
**Scope:** `anvil-core`, `anvil-cad`, `anvil-sim`, `anvil-mcp`, `anvil-app`

## 1. Goal

Complete the shift from hidden engine heuristics and un-overridable verdicts to neutral measurements, transparent engine resolutions, and explicit user/agent intent across Physics and Printability:

1. **Per-joint physical contacts (`contacts: true`)** so hinged lids, kickstands, latches, and mechanical stops collide with their parent/child geometry when intended.
2. **Per-pair overlap allowances & configurable clearance sampling** (`allow_overlap`, `clearance_samples`, `pair_clearances`, `clearance_snapshots`, honest `"no tooth overlap observed in N samples"` wording) so press-fits, snap-fits, and stops don't hard-fail as jams without turning off clearance checking for the whole assembly.
3. **Transparent `resolved` block on `SimResult` & `SimCheckInput`** exposing the actual Rapier collider built per part (with warnings on fallback/unbuildable colliders), ignored contact pairs, default motor force limits, resolved `force_sweep` push, and resolved ground Z.
4. **Honest, general Printability & `anvil check`:**
   - Arbitrary-angle bridge detection (8 horizontal directions, cardinal axes first).
   - Separate vertical/sloped wall thickness (`min_wall_estimate_mm`) from horizontal floor/roof thickness (`min_floor_estimate_mm`).
   - `print_mode: "separate" | "in_place"` so print-in-place assemblies share one global bed plane.
   - Pair `relation` (`"fixed"`, `"jointed"`, `"coupled"`, `"unrelated"`) on `ClearancePair` (populated consistently in both `measure` and `analyze_printability`).
   - `anvil check` exits non-zero by default only on intrinsic print defects (empty, non-watertight, floating shells, individual part exceeding bed), with `--auto-orient`, `--print-mode`, and `--fail-on clearance,layout` opt-ins.

---

## 2. Detailed Design

### 2.1 Per-Joint Physical Contacts (`anvil-core`, `anvil-cad`, `anvil-sim`)

- **`crates/anvil-core/src/types.rs` (`JointDef`):**
  - Add `#[serde(default)] pub contacts: bool` (defaults to `false`, preserving shaft-in-bore clearance behavior).
- **`crates/anvil-cad/src/assembly.rs` (`add_joint`) & `api_reference.md`:**
  - Accept optional boolean `contacts` on `.joint({ ..., contacts?: bool })`.
  - Reject `contacts: true` on `JointKind::Fixed`, `JointKind::Gear`, and `JointKind::RackAndPinion`: `Fixed` welds parts into one rigid body, and tooth-to-tooth contact on couplings is controlled by `contact_mode: "full_contact"`.
- **`crates/anvil-sim/src/physics.rs`:**
  - Validate the same `contacts: true` kind restriction in `Plan::new_with_deadline` so Rust/MCP callers get identical validation.
  - Collect `explicit_contact_pairs: HashSet<(usize, usize)>` for ordered `(parent, child)` pairs linked by a mechanical joint (`Revolute`, `Prismatic`, `Spherical`) with `contacts == true`.
  - In `joint_disabled_contacts`:
    - For mechanical links (`!link.is_coupling()`), exclude `(parent, child)` only when `!joints[link.joint].contacts`.
    - In the start-overlapping adjacent-group check (`topology.adjacent(ga, gb) && start_overlapping(...)`), do NOT suppress contact if `explicit_contact_pairs.contains(&(a, b))`.
  - In `ignored_contacts` (`ContactMode::KinematicCoupled`): exempt pairs in `explicit_contact_pairs` so an author's explicit `contacts: true` opt-in stays active.
  - In `rapier_joint`: pass `.contacts_enabled(def.contacts)` on `GenericJointBuilder`. Note: when `parent == "ground"` and `contacts: true`, Rapier also enables contact between the child and the ground body (halfspace plane).
  - Removing a `contacts: true` pair from `joint_disabled_contacts` makes `pushes_apart == true` in `ClearanceMonitor`, giving it `Relation::Blocking` (even in `ContactMode::Hybrid`, so resting on a physical backstop does not emit false touching events) and the standard `CONTACT_PENETRATION_MM` (0.5 mm) solver compliance tolerance unless overridden by `allow_overlap`.

### 2.2 Per-Pair Overlap Allowances, Configurable Sampling & Pair Clearance Telemetry (`anvil-core`, `anvil-cad`, `anvil-sim`, `anvil-mcp`)

- **`crates/anvil-core/src/types.rs`:**
  - Add:
    ```rust
    #[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
    #[serde(deny_unknown_fields)]
    pub struct OverlapAllowance {
        pub a: String,
        pub b: String,
        /// Maximum overlap depth (mm) tolerated between `a` and `b` before flagging a jam.
        pub max_mm: f32,
    }

    #[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
    pub struct PairClearanceSummary {
        pub part_a: String,
        pub part_b: String,
        /// Signed distance at t = 0 (mm; negative means overlap), computed lazily from the
        /// initial poses whenever a pair comes within the near-field cull threshold.
        pub start_distance_mm: f32,
        /// Smallest signed distance observed across samples (mm).
        pub min_distance_mm: f32,
        /// Additional overlap depth beyond any starting overlap (mm; `>= 0.0`).
        pub max_overlap_growth_mm: f32,
        /// Simulation time (s) at which `min_distance_mm` was observed.
        pub min_time_s: f32,
        /// Whether Rapier contact impulses were enabled between `part_a` and `part_b`.
        pub contact_enabled: bool,
    }
    ```
  - On `SimTestDef`:
    - Add `#[serde(default, skip_serializing_if = "Vec::is_empty")] pub allow_overlap: Vec<OverlapAllowance>`.
    - Add `#[serde(default, skip_serializing_if = "Option::is_none")] pub clearance_samples: Option<usize>` (requested total snapshot count `2..=2000`; defaults to `42` = 40 internal golden-ratio samples plus endpoints `0` and `steps`).
  - On `SimResult` and `SimCheckInput`:
    - Add `#[serde(default)] pub pair_clearances: Vec<PairClearanceSummary>` (do **not** use `skip_serializing_if` on `SimCheckInput` or `SimResolvedInfo`, because `STRICT_INPUTS` throws `TypeError` on missing properties in `check(res)`).
    - Add `#[serde(default)] pub clearance_snapshots: usize` (actual number of clearance snapshots taken, `0` when `check_interference` is `false`).
- **`crates/anvil-cad/src/assembly.rs` (`add_test` & `finish`) & `api_reference.md`:**
  - Parse `allow_overlap: [{ a, b, max_mm }, ...]` (non-empty strings `a != b`, finite `max_mm >= 0.0`, no duplicate unordered pairs; validate part names exist in `assembly::finish()`).
  - Parse `clearance_samples` (integer in `2..=2000`).
  - Document `contacts` under `.joint()`, `allow_overlap` and `clearance_samples` under `.test()`, and `resolved`, `clearance_snapshots`, `pair_clearances` under `### Test results and \`check\`` (before `.scene(` so `reference_example_runs_and_every_input_field_is_documented` passes).
- **`crates/anvil-sim/src/physics.rs` & `interference.rs` & `report.rs`:**
  - Validate `allow_overlap` (known part names, `a != b`, finite `max_mm >= 0.0`, no duplicate unordered pairs) and `clearance_samples` (`2..=2000`) in `Plan::new_with_deadline` as well.
  - `clearance_steps(steps, requested)`: uses `inner_count = requested.map(|n| n.saturating_sub(2)).unwrap_or(CLEARANCE_SAMPLES)` with golden-ratio offsets across `0..inner_count` chained with `[0, steps]`.
  - In `ClearanceMonitor`:
    - For each watched pair `(a, b)`, if an `allow_overlap` entry matches `(a, b)` (order-independent), set `penetration_limit = entry.max_mm` and `allow_overlap_mm = Some(entry.max_mm)`. When `allow_overlap_mm.is_some()`, suppress `InterferenceEvent` emission unless the pair actually exceeds `penetration_limit` (jams).
    - Track `sample_count: usize` (incremented on every `sample()` call), `initial_poses: Vec<RPose>` (from `plan.parts[i].start` in mm), and per-pair `start_distance_mm: Option<f32>`, `min_distance_mm: Option<f32>`, `min_time_s: f32`, `contact_enabled: bool` (`!plan.ignored_contacts.contains(&(a, b))`).
    - Cull each pair per-pair against `5.0_f32.max(self.min_clearance_mm)` on the first snapshot and `pair.min_distance_mm.unwrap_or(5.0).min(5.0).max(self.min_clearance_mm)` on subsequent snapshots (also keeping non-`Resting` pairs whose `bounds_gap <= self.min_clearance_mm.max(least)`). The first time a pair passes culling, lazily compute `pair.start_distance_mm` from `initial_poses` (reusing `distance` directly when `is_first`).
    - Keep `pair_clearances` strictly isolated from `closest`, `min_observed_clearance_mm`, `events`, and `jams` so `Relation::Resting` near-miss recording preserves `assert_consistent` and `jammed_payload_counts_towards_the_smallest_clearance`.
    - `pair_clearances()` emits every watched pair observed at least once (`min_distance_mm.is_some()`), sorted ascending by `min_distance_mm`, with `max_overlap_growth_mm = ((-min_distance_mm).max(0.0) - (-start_distance_mm).max(0.0)).max(0.0)`.
  - In `report.rs` (`describe_clearances`): replace `"meshing teeth never overlapped"` with `format!("no tooth overlap observed in {} samples", monitor.sample_count)`.

### 2.3 Transparent `SimResolvedInfo` (`resolved` block) (`anvil-core`, `anvil-sim`, `anvil-mcp`)

- **`crates/anvil-core/src/types.rs`:**
  ```rust
  #[derive(Debug, Clone, Default, Serialize, Deserialize, JsonSchema)]
  pub struct SimResolvedInfo {
      /// Actual collider shape built for each part (`"trimesh"`, `"convex_hull"`,
      /// `"compound_convex"`, `"box"`, `"cylinder"`, `"vhacd"`, or `"none"`).
      #[serde(default)]
      pub colliders: BTreeMap<String, String>,
      /// Sorted part pairs whose contact impulses were disabled in the solver.
      #[serde(default)]
      pub ignored_contact_pairs: Vec<[String; 2]>,
      /// Joint names that received default motor force/torque limits because `motor_max_force` was omitted.
      #[serde(default)]
      pub default_motor_limits: Vec<String>,
      /// Resolved push definition used by `force_sweep` (when `sweep_forces_n` is non-empty).
      #[serde(default)]
      pub sweep_push: Option<PushDef>,
      /// Resolved world Z height (mm) of the ground plane when `ground_plane` is enabled.
      #[serde(default)]
      pub ground_z_mm: Option<f32>,
  }
  ```
  - Add `#[serde(default)] pub resolved: SimResolvedInfo` on `SimResult` and `SimCheckInput`.
- **`crates/anvil-sim/src/colliders.rs`:**
  - Add `pub(crate) struct BuiltCollider { pub shape: Option<PartShape>, pub actual_kind: &'static str, pub warning: Option<String> }` and `PartShape::build(part: &Part) -> BuiltCollider`:
    - Records the exact shape kind produced at build time (`"compound_convex"`, `"box"`, `"cylinder"`, `"trimesh"`, `"vhacd"`, `"convex_hull"`, `"none"`) rather than inspecting the wrapped `SharedShape`.
    - Emits a warning if:
      - `part.collider_hint` is `ColliderHint::TriMesh` on a dynamic (`!part.fixed`) part (explaining it fell back to `"convex_hull"` or `"vhacd"` because Rapier dynamic bodies require volumetric shapes).
      - `shape` is `None` (including when `scale_dyn` fails): no usable collision geometry, so the part will pass through others.
- **`crates/anvil-sim/src/physics.rs`:**
  - Compute `ground_z_mm: Option<f32>` directly in mm before multiplying by `SCALE` to avoid round-trip float noise.
  - Populate `Plan.resolved: SimResolvedInfo` once in `Plan::new_with_deadline`:
    - `colliders` from `BuiltCollider.actual_kind` (and append any `BuiltCollider.warning` into `plan.warnings`).
    - `ignored_contact_pairs`: sorted `[part_a, part_b]` pairs from `ignored_contacts`.
    - `default_motor_limits`: joint names where `Motor::of(joint).is_some()` and `joint.motor_max_force.is_none()`.
    - `sweep_push`: populated via `Plan::sweep_push()` when `test.sweep_forces_n.as_deref().is_some_and(|f| !f.is_empty())`.
    - `ground_z_mm`: the exact resolved ground Z in mm when `test.ground_plane` is enabled.
  - Attach `plan.resolved.clone()` to `SimResult` and `SimCheckInput` (and include `resolved`, `pair_clearances`, and `clearance_snapshots` in `anvil-mcp/src/summary.rs::simulation`).

### 2.4 General Printability & Neutral `anvil check` (`anvil-core`, `anvil-sim`, `anvil-mcp`, `anvil-app`)

- **`crates/anvil-core/src/types.rs`:**
  - Add `PrintMode`:
    ```rust
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize, JsonSchema)]
    #[serde(rename_all = "snake_case")]
    pub enum PrintMode {
        /// Each printable part is evaluated as resting on its own lowest Z plane.
        #[default]
        Separate,
        /// All printable parts share one global build plate (lowest Z across the assembly).
        InPlace,
    }
    ```
  - On `PartPrintReport`:
    - Add `#[serde(default, skip_serializing_if = "Option::is_none")] pub min_floor_estimate_mm: Option<f32>` (thinnest horizontal floor/roof thickness where `|normal.z| > 0.7`, distinct from `min_wall_estimate_mm` which measures perimeter/sloped walls where `|normal.z| <= 0.7`).
  - On `ClearancePair`:
    - Add `#[serde(default, skip_serializing_if = "Option::is_none")] pub relation: Option<String>` (`"fixed"`, `"jointed"`, `"coupled"`, `"unrelated"`).
  - On `PrintabilityReport`:
    - Add `#[serde(default)] pub print_mode: PrintMode`.
    - Add `#[serde(default = "default_true")] pub layout_fits_bed: bool` (whether the evaluated multi-part layout — assembled or packed — fits `bed_size_mm`, independent of whether each individual part fits).
- **`crates/anvil-sim/src/measure.rs` & `printability.rs` & `lib.rs`:**
  - Export `pub fn part_fits_bed(size_mm: [f32; 3], bed_size_mm: [f32; 3]) -> bool`.
  - Add shared `pair_relations(assembly)` helper (building transitive `Fixed` weld sets + direct joint/coupling map) used by both `measure.rs` (`check_clearances`, `measure_between_parts`) and `printability.rs` (`analyze_printability_with_mode`) to populate `ClearancePair.relation`:
    - `"fixed"` if transitively welded by `Fixed` joints
    - `"coupled"` if linked by `Gear` or `RackAndPinion`
    - `"jointed"` if linked by `Revolute`, `Prismatic`, or `Spherical`
    - `"unrelated"` otherwise.
  - **Rotated bridges (`is_bridged`):** Test 8 horizontal directions spaced every 22.5°, ordering cardinal X (`0°`) and Y (`90°`) first for fast early-exit on axis-aligned models, then `45°`, `135°`, `22.5°`, `67.5°`, `112.5°`, `157.5°`.
  - **Wall vs horizontal floor separation (`min_wall_and_floor_thickness`):**
    - Classify each ray by `normal.z.abs() <= 0.7` (wall) vs `normal.z.abs() > 0.7` (horizontal floor/ceiling).
    - Keep the 2-perimeter nozzle warning (`< 2 * nozzle_mm`) strictly on `min_wall_estimate_mm`, not on flat horizontal sheets (`min_floor_estimate_mm`).
    - Update `large_thin_plate_is_found_next_to_a_detailed_shape` to assert `min_floor_estimate_mm ≈ 0.3` (and add a vertical thin-fin test next to a detailed sphere).
  - **`PrintMode` support (`analyze_printability_with_mode`):**
    - Keep `analyze_printability` and `analyze_printability_with_poses` as thin wrappers passing `PrintMode::Separate`.
    - Add `pub fn analyze_printability_with_mode(assembly, poses, print_mode, nozzle_mm, overhang_angle_deg, bed_size_mm, min_clearance_mm) -> PrintabilityReport`.
    - In `PrintMode::InPlace` (when `poses.is_none()`), compute `global_min_z` across all printable parts in their assembled poses and pass `Some(global_min_z)` as `bed_z` to `analyze_part_at`, so a captive part suspended above the bed reports `bed_contact_area_mm2 == 0.0` and `floating_parts == true`.
- **`crates/anvil-mcp/src/requests.rs`, `images.rs`, `server.rs`, `workflow.md`:**
  - Add `print_mode: Option<PrintMode>` to `AnalyzePrintabilityRequest`.
  - Reject `print_mode == PrintMode::InPlace` combined with `auto_orient == true` with a clear error.
  - Pass `print_mode` into `analyze_printability_with_mode` and `images::overhang_heatmap`: in `PrintMode::InPlace`, `overhang_heatmap` keeps assembled poses shifted by `-global_min_z` and renders with `SceneStage::PrintBed` so suspended captive parts show overhangs accurately instead of being flat-packed onto `Z = 0`.
  - Update `crates/anvil-mcp/src/workflow.md` to briefly note `print_mode`, `min_floor_estimate_mm`, `relation`, `allow_overlap`, `pair_clearances`, and `resolved`.
- **`crates/anvil-app/src/cli.rs`, `main.rs`, `panels.rs`, `tests/cli_binary.rs`:**
  - Show `Min floor` alongside `Min wall` in the GUI Print Details drawer (`panels.rs`) and CLI `format_printability_report`.
  - Add `CliPrintMode` (`Separate`, `InPlace`) and `CheckFailRule` (`Clearance`, `Layout`) to `cli.rs`.
  - Add `--auto-orient`, `--print-mode <separate|in-place>` (default `separate`), and `--fail-on <clearance,layout>` (optional comma-separated list, default empty) to `CheckArgs`.
  - Reject `--print-mode in-place` combined with `--auto-orient` in `run_check`.
  - Add `pub fn check_failures(report: &PrintabilityReport, fail_on: &[CheckFailRule]) -> Vec<String>` and `pub fn check_passes(report: &PrintabilityReport, fail_on: &[CheckFailRule]) -> bool`:
    - Intrinsic print defects ALWAYS fail: `report.parts.is_empty()`, any `!part.watertight`, any `part.floating_parts`, or any `!anvil_sim::part_fits_bed(part.size_mm, report.bed_size_mm)`.
    - Assembly clearances fail ONLY when `fail_on` contains `CheckFailRule::Clearance` (and at least one clearance pair has `status != "ok"` and `relation.as_deref() != Some("fixed")`).
    - Multi-part layout exceeding bed fails ONLY when `fail_on` contains `CheckFailRule::Layout` and `!report.layout_fits_bed`.
  - Print the failing condition(s) in human-readable CLI output only (keeping `--json` stdout pure valid JSON).
  - Update existing CLI tests (`binary_check_fails_for_designs_that_cannot_be_printed_as_is` and `check_fails_on_anything_that_cannot_be_printed_as_is`) to match the new neutral semantics and verify `--fail-on clearance`, `--fail-on layout`, `--auto-orient`, and `--print-mode in-place`.

---

## 3. Test Plan

1. **`anvil-core`:** serde round-trip for `JointDef.contacts`, `OverlapAllowance`, `PairClearanceSummary`, `SimResolvedInfo`, `PrintMode`, `PartPrintReport.min_floor_estimate_mm`, `ClearancePair.relation`, `PrintabilityReport.layout_fits_bed`.
2. **`anvil-cad`:** `.joint({ contacts: true })` (accepts mechanical joints, rejects `fixed`/`gear`/`rack_and_pinion`), `.test({ allow_overlap: [...], clearance_samples: 80 })` parsing and validation (rejects self-pair, negative `max_mm`, duplicate pair, unknown part, `clearance_samples < 2` or `> 2000`), and `reference_example_runs_and_every_input_field_is_documented` passes with `resolved`, `clearance_snapshots`, `pair_clearances`.
3. **`anvil-sim`:**
   - Hinged lid with a physical backstop on its parent passes through with `contacts: false` and stops cleanly on the backstop with `contacts: true` (including under `ContactMode::KinematicCoupled`).
   - Designed 0.08 mm press-fit overlap fails by default (`PENETRATION_MM = 0.05`) and passes with `allow_overlap: [{ a, b, max_mm: 0.15 }]` without emitting false overlap events while still catching unrelated jams.
   - `pair_clearances` reports accurate `start_distance_mm`, `min_distance_mm`, `max_overlap_growth_mm`, and `contact_enabled`; `clearance_samples` controls `clearance_snapshots` and summary says `"no tooth overlap observed in N samples"`.
   - `resolved` reports actual built collider (`convex_hull` / `vhacd` / `compound_convex` / `box` / `cylinder` / `trimesh`), warns when dynamic `collider: "trimesh"` falls back, lists `ignored_contact_pairs`, `default_motor_limits`, `sweep_push`, and `ground_z_mm`.
   - Printability: 45°-rotated 12 mm bridge slot is detected as bridged (`bridge_area_mm2 > 0`, no false overhang); 0.6 mm flat horizontal sheet reports `min_floor_estimate_mm ≈ 0.6` with NO "two perimeters" wall warning; `PrintMode::InPlace` flags a captive part suspended 5 mm above the bed as `floating_parts: true` with `bed_contact_area_mm2 == 0`; `ClearancePair.relation` tags fixed/jointed/coupled/unrelated pairs in both `measure` and `analyze_printability`.
4. **`anvil-mcp` & `anvil-app`:**
   - `run_simulation` JSON includes `resolved`, `pair_clearances`, and `clearance_snapshots`.
   - `analyze_printability` accepts `print_mode: "in_place"` and rejects `print_mode: "in_place"` + `auto_orient: true`.
   - `anvil check` exits `0` on seated/overlapping multi-part assemblies by default, exits `1` with `--fail-on clearance` or `--fail-on layout`, exits `1` on non-watertight / individually oversized / floating parts, keeps `--json` pure, and supports `--auto-orient` & `--print-mode in-place`.
