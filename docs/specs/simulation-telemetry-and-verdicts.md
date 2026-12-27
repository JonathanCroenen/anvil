# Simulation Telemetry & Agent-Owned Verdicts

**Status:** Approved for build (spec review incorporated)
**Scope:** `anvil-core`, `anvil-sim`, `anvil-cad`, `anvil-mcp`, `anvil-app`, `examples/`, `README.md`

## 1. Problem & Goal

Today `anvil-sim` hardcodes a phone-stand tipping rule (`max_tilt_deg > 20°` or center-of-mass drop `> 30%` after a push ⇒ `tipped = true` ⇒ `passed = false`) and a single `passed: bool` outcome. This causes two problems:

1. **False failures on general mechanisms:** any free-standing part that legitimately rolls, spins, hinges, or drops (e.g., a brush rolling 22° in a notch, a marble, a lid, a latch) fails the simulation even when the mechanism worked as intended.
2. **False passes on unverified runs:** an exploratory simulation with no assertions still reports `passed: true`, giving the impression that the design passed verification when nothing was checked.

### Behaviour Goals

1. **Remove hardcoded tipping pass/fail from the engine.** The physics engine owns only objective physical validity (`diverged` when solver state goes non-finite/quarantined, and interference jams when `check_interference: true`).
2. **Report minimal, neutral world + local kinematics per part** so the agent (or a test predicate) can judge any motion directly — distinguishing e.g. a cylinder rolling around its own axis from a stand pitching over, and measuring vertical drop against the starting center of mass.
3. **Three-state test outcome (`SimStatus`):**
   - `failed`: solver diverged, OR interference jammed (`check_interference: true`), OR any declared `expect` bound failed, OR `check(res, params)` failed/errored.
   - `passed`: no failure occurred AND at least one explicit assertion was declared (`expect` non-empty or `check` present).
   - `completed`: no failure occurred and no explicit assertions were declared (neutral exploratory run — no invented pass/fail verdict). Note: `check_interference: true` is the default physical sanity guard, not an explicit assertion, so a clean run with `expect: []` and `check: None` resolves to `completed`.
4. **Support both declarative `expect: [...]` and a sandboxed JS `check(res, params)` predicate** on `.test()` (and as a JS function string in MCP `override_test`).
5. **Generalize `tip_sweep` into `force_sweep`:** evaluate each swept force against the test's own `expect` / `check` and interference monitor (or return `completed` + neutral motion metrics when no assertions exist). `SimResult.status` reflects the **main run only**; sweep entries never change top-level `SimResult.status`.

### Explicitly Out of Scope

- Time-series keyframe payloads inside `check(res)` or MCP JSON (stay minimal; per-part summary telemetry only).
- Changes to interactive Physics `.scene()` playgrounds or drag/contact solver physics.
- Backwards-compatibility shims for removed `tipped` / `tip_sweep` / `passed: bool` fields (clean refactor across all workspace crates).

---

## 2. Data Model (`crates/anvil-core/src/types.rs`)

### 2.1 `SimStatus`

```rust
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SimStatus {
    Passed,
    Failed,
    Completed,
}

impl SimStatus {
    pub fn is_failed(self) -> bool {
        matches!(self, Self::Failed)
    }

    pub fn is_passed(self) -> bool {
        matches!(self, Self::Passed)
    }

    /// Consistent uppercase display label used across text summaries, CLI, and GUI.
    pub fn label(self) -> &'static str {
        match self {
            Self::Passed => "PASS",
            Self::Failed => "FAIL",
            Self::Completed => "DONE",
        }
    }
}
```

Standard display label for `Completed` across `report.rs`, CLI (`[DONE]`), GUI Verification Tests card, and GUI Physics dock is **`DONE`** (4 chars, aligning cleanly with `PASS` and `FAIL`).

### 2.2 `PartMotionSummary`

Replaces the old 6-field struct (dropping `tipped: bool`). Note the frame distinction: `start_pose` and `final_pose` are the **part-origin** world poses (mm + unit quaternion `[x, y, z, w]`), whereas `start_com_mm`, `final_com_mm`, `delta_position_*_mm`, `max_displacement_mm`, and `min_com_z_mm`/`max_com_z_mm` track the **center of mass (COM)**. For parts modeled in place, the part origin is `[0, 0, 0]` while the COM sits at the body centroid.

```rust
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct PartMotionSummary {
    pub name: String,
    /// Starting part-origin world pose (mm + unit quaternion `[x, y, z, w]`).
    pub start_pose: Pose,
    /// Final part-origin world pose at the end of the simulation (mm + unit quaternion).
    pub final_pose: Pose,
    /// Starting world center of mass (mm).
    pub start_com_mm: [f32; 3],
    /// Final world center of mass (mm).
    pub final_com_mm: [f32; 3],
    /// Net center-of-mass displacement in world space: `final_com - start_com` (mm).
    pub delta_position_world_mm: [f32; 3],
    /// Net center-of-mass displacement in the part's starting local frame (mm):
    /// `start_rot.inverse() * (final_com - start_com)`.
    pub delta_position_local_mm: [f32; 3],
    /// Peak Euclidean center-of-mass displacement from `start_com` over the run (mm).
    pub max_displacement_mm: f32,
    /// Net orientation change in world axes as extrinsic XYZ Euler angles (deg, Rz*Ry*Rx),
    /// matching `Pose::from_pos_euler_deg` and `anvil-cad`'s `.rotate()`.
    /// Derived from `q_world = final_rot * start_rot.inverse()`.
    pub delta_rotation_world_deg: [f32; 3],
    /// Net orientation change in the part's starting local axes as extrinsic XYZ Euler angles
    /// (deg), derived from `q_local = start_rot.inverse() * final_rot`.
    pub delta_rotation_local_deg: [f32; 3],
    /// Unit axis of the shortest-arc net rotation in world space (`[0, 0, 0]` when `net_rotation_deg < 1e-4`),
    /// oriented so rotation about this axis is positive (`+net_rotation_deg`).
    pub net_rotation_axis_world: [f32; 3],
    /// Unit axis of the shortest-arc net rotation in the part's starting local frame (`[0, 0, 0]` when `net_rotation_deg < 1e-4`),
    /// oriented so rotation about this axis is positive (`+net_rotation_deg`).
    pub net_rotation_axis_local: [f32; 3],
    /// Net shortest-arc angle between starting and final orientation (deg, in `0..=180`).
    pub net_rotation_deg: f32,
    /// Cumulative path rotation over the run (deg; can exceed 360° for spinning parts).
    pub total_rotation_deg: f32,
    /// Peak angle (deg) the part's initial world-+Z vector tilted away from world +Z.
    /// Neutral measurement only; never automatically fails a test.
    pub max_tilt_deg: f32,
    /// Lowest and highest world Z reached by the part's center of mass over the run (mm).
    /// Peak drop is `start_com_mm[2] - min_com_z_mm`.
    pub min_com_z_mm: f32,
    pub max_com_z_mm: f32,
    /// Final center-of-mass linear velocity in world space (mm/s, last finite step on divergence).
    pub final_linvel_mm_s: [f32; 3],
    /// Final angular velocity in world space (deg/s, last finite step on divergence).
    pub final_angvel_deg_s: [f32; 3],
}
```

**Rotation conventions & limits:**
- Both `delta_rotation_world_deg` and `delta_rotation_local_deg` use `glam::Quat::to_euler(EulerRot::XYZEx)` converted to degrees (extrinsic XYZ: `Rz * Ry * Rx`, matching `Pose::from_pos_euler_deg`, `anvil-core::build_steps`, and `anvil-cad::geom::rotation_xyz_deg`), canonicalizing `-0.0` to `0.0`.
- Because Euler angles wrap at `±180°` and clamp the middle Y angle to `[-90°, 90°]`, large or multi-axis rotations should use `net_rotation_deg` + `net_rotation_axis_world` / `net_rotation_axis_local` (or exact quaternions `start_pose.rotation` / `final_pose.rotation`) and `total_rotation_deg` for multi-revolution spinning parts.
- Local-frame deltas are relative to the part's `rot:` placement (`start_pose.rotation`). Parts rotated inside solid geometry via `.rotate(...)` without `rot:` have `start_pose.rotation == identity`, so local equals world.

### 2.3 `ForceSweepEntry` (replaces `TipSweepEntry`)

```rust
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub struct ForceSweepEntry {
    pub force_n: f32,
    pub status: SimStatus,
    pub diverged: bool,
    pub max_tilt_deg: f32,
    pub max_displacement_mm: f32,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub failures: Vec<String>,
}
```

### 2.4 `MotionExpectation`, `SimTestDef`, & `SimResult`

- **`MotionExpectation`:**
  - Unchanged fields and semantics (`0.01` tolerance on all bounds):
    - `min_travel_mm` / `max_travel_mm` → compared against `PartMotionSummary.max_displacement_mm` (peak straight-line COM distance from `start_com_mm`).
    - `min_rotation_deg` / `max_rotation_deg` → compared against `PartMotionSummary.total_rotation_deg` (cumulative path rotation).
    - `max_tilt_deg` → compared against `PartMotionSummary.max_tilt_deg` (peak tilt; update doc comment on `types.rs` from "net tilt" to "peak tilt").
- **`SimTestDef`:**
  - Add `#[serde(default, skip_serializing_if = "Option::is_none")] pub check: Option<String>` — JS function source for custom pass/fail evaluation. Stores raw trimmed source (validated before running).
  - Keep `expect: Vec<MotionExpectation>` and `sweep_forces_n: Option<Vec<f32>>` (update doc comment on `sweep_forces_n` to "Optional force sweep: applies increasing forces and evaluates each against the test's assertions").
- **`SimResult`:**
  - Replace `passed: bool` with `pub status: SimStatus` and `pub diverged: bool`.
  - Rename `tip_sweep: Vec<TipSweepEntry>` → `pub force_sweep: Vec<ForceSweepEntry>`.
  - Rename `expectation_failures: Vec<String>` → `pub failures: Vec<String>` (unified failure list: divergence reason, interference jam reason(s), `expect` failures, and `check()` failure/error messages).
  - Invariant: **`status == SimStatus::Failed ⇔ !failures.is_empty()`** holds on both `SimResult` and every `ForceSweepEntry`.
  - Add convenience methods `pub fn is_failed(&self) -> bool` and `pub fn is_passed(&self) -> bool`.

### 2.5 `SimCheckInput` & `SimCheckOutcome` (shared in `anvil-core`)

Defined in `anvil-core` so `anvil-sim` remains independent of `anvil-cad` (QuickJS):

```rust
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimCheckInput {
    pub test_name: String,
    pub duration_s: f32,
    pub contact_mode: ContactMode,
    /// `Some(force_n)` when evaluating a `force_sweep` entry; `None` on the main run.
    pub sweep_force_n: Option<f32>,
    /// Per-part motion summaries keyed by part name for direct lookup (`res.parts.stand`).
    pub parts: BTreeMap<String, PartMotionSummary>,
    pub interference_events: Vec<InterferenceEvent>,
    /// Minimum pairwise clearance observed (mm), or `None` (`null` in JS) if `check_interference`
    /// is false or no non-adjacent pair was sampled.
    pub min_observed_clearance_mm: Option<f32>,
    pub warnings: Vec<String>,
    /// Evaluated `param()` values of the assembly (passed to JS as the 2nd arg `params`, not on `res`).
    #[serde(skip_serializing)]
    pub params: ParamOverrides,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SimCheckOutcome {
    pub passed: bool,
    pub messages: Vec<String>,
}
```

Note that `diverged` is omitted from `SimCheckInput` because `check()` is skipped when a run diverges, and `params` is passed strictly as the second argument `check(res, params)` (not duplicated on `res`).

---

## 3. Physics Engine Changes (`crates/anvil-sim`)

### 3.1 `MotionTracker` & `LiveSim` (`src/physics/motion.rs`, `src/physics.rs`)

- Drop `FALL_FRACTION`, `TIP_TILT_DEG`, `height_when_pushed`, `fell`, `LiveSim.poked`, and the unused `floor`/`pushed` parameters of `MotionTracker::update`.
- Rename `Topology::can_tip` (`topology.rs`) and `PartPlan::can_tip` (`physics.rs`) to `is_free_standing`, retaining it solely for `sweep_push()` fallback target selection and `report::describe_mechanism`.
- Track in `MotionTracker`:
  - `start_pose: RPose`, `local_com: Vector`, `start_com: Vector`
  - `max_displacement_m`, `max_tilt_deg`, `turned_rad`, `min_com_z_m` (initialized to `start_com.z`), `max_com_z_m` (initialized to `start_com.z`).
- Cache last-finite `linvels: Vec<Vector>` and `angvels: Vec<Vector>` alongside `self.poses` inside `LiveSim::track()` (initialized to `Vector::ZERO` in `start_tracking()` before the initial `self.track()`). Because `substep()` returns before `track()` on divergence, cached poses and velocities are guaranteed finite even when `diverged == true` (so `SimResult` always survives JSON round-trips).
- `MotionTracker::summarize(&self, name, final_pose, linvel_m_s, angvel_rad_s) -> PartMotionSummary`:
  - `final_com = final_pose.transform_point(self.local_com)`
  - `delta_world_m = final_com - self.start_com`
  - `delta_local_m = self.start_pose.rotation.inverse() * delta_world_m`
  - `q_world = (final_pose.rotation * self.start_pose.rotation.inverse()).normalize()`
  - `q_local = (self.start_pose.rotation.inverse() * final_pose.rotation).normalize()`
  - Extract extrinsic Euler angles via `to_euler(glam::EulerRot::XYZEx)` in degrees (canonicalizing `-0.0` to `0.0`).
  - Extract shortest-arc axis/angle for `q_world` and `q_local`: flip quaternion sign if `q.w < 0.0` so `angle = 2.0 * q.xyz().length().atan2(q.w)` is in `[0, π]`; if `angle.to_degrees() < 1e-4`, axis is `[0.0, 0.0, 0.0]`, else `q.xyz().normalize()`.
  - Scale lengths/velocities by `1.0 / SCALE` (m → mm, m/s → mm/s) and `angvel_rad_s` to deg/s.

### 3.2 Validation, `SimRunOptions`, Status Resolution, & `run_force_sweep`

- **`Plan::new` validation:**
  - Keep unknown-part validation first (preserving existing error text).
  - Validate every `MotionExpectation` in `test.expect`: at least one bound must be `Some`; every bound must be finite and `>= 0.0`; `min_travel_mm <= max_travel_mm` and `min_rotation_deg <= max_rotation_deg` when both are set. This closes the `override_test` loophole where `{ part: "x" }` with no bounds would falsely report `Passed`.
  - Do **not** reject `test.check.is_some()` in `Plan::new`, because `LiveSim::new` uses `Plan::new` for interactive GUI playback of tests that define a `check`.
- **Options & hook:**
  ```rust
  pub type SimCheckHook<'a> =
      &'a dyn Fn(&str, &SimCheckInput, Duration) -> anyhow::Result<SimCheckOutcome>;

  #[derive(Default)]
  pub struct SimRunOptions<'a> {
      pub timeout: Option<Duration>,
      pub check_hook: Option<SimCheckHook<'a>>,
  }
  ```
  - Re-export `SimCheckHook`, `SimRunOptions`, and `run_simulation_with_options` from `anvil-sim/src/lib.rs`.
  - Keep `run_simulation` and `run_simulation_with_timeout` as thin wrappers passing `SimRunOptions::default()` / `SimRunOptions { timeout, check_hook: None }`.
  - In `run_simulation_with_options`, **before stepping physics**: if `test.check.is_some() && options.check_hook.is_none()`, return `Err(...)` explaining that a JS `check()` hook is required.
- **Shared status evaluator `evaluate_run_status` (used by both the main run and every `force_sweep` entry):**
  1. If `diverged`:
     - Skip `expect` and skip `check()` (avoiding noisy assertions on truncated telemetry).
     - Return `(SimStatus::Failed, vec!["simulation diverged (non-finite rigid-body state)".into()])`.
  2. Otherwise (`!diverged`):
     - `failures = Vec::new()`.
     - For each jam in `&monitor.jams`: push a clear reason (e.g. `format!("interference jam between '{}' and '{}' ({:.2} mm overlap at {:.2} s)", ...)`).
     - Append `expectation_failures(&test.expect, &part_summaries)` to `failures`.
     - If `let Some(check_src) = &test.check`:
       - Compute `check_timeout`: `remaining_deadline.min(Duration::from_secs(1))` if a simulation deadline is active (returning a timeout error immediately if deadline already expired), else `Duration::from_secs(1)`.
       - Build `SimCheckInput` with `sweep_force_n`, `parts` (`BTreeMap`), `interference_events: monitor.events`, `min_observed_clearance_mm`, `warnings` (computed *before* calling `check_hook`!), and `params` (converted once from `assembly.params`).
       - Call `hook(check_src, &input, check_timeout)`.
       - If `Err(e)` ⇒ push `format!("check() error: {e:#}")` into `failures`.
       - Else if `!outcome.passed` ⇒ extend `failures` with `outcome.messages` (or `"check() returned false"` if empty).
     - `has_assertions = !test.expect.is_empty() || test.check.is_some()`.
     - Status: if `!failures.is_empty()` ⇒ `SimStatus::Failed`; else if `has_assertions` ⇒ `SimStatus::Passed`; else ⇒ `SimStatus::Completed`.
- **Force sweep (`run_force_sweep`):**
  - Takes `assembly: &Assembly`, `plan: &Arc<Plan>`, `params: &ParamOverrides`, `check_hook`, `deadline`.
  - If `sweep_forces_n` is non-empty and `sweep_push()` returns `None` (no `pushes` and no free-standing part), push a warning into `SimResult.warnings` (so the missing sweep never vanishes silently) and return `vec![]`.
  - Note: the fallback push from `sweep_push()` applies only during the sweep, not the main run.
  - For each force in `sweep_forces_n`:
    - Check `deadline`, step physics, run a fresh `ClearanceMonitor` (when `test.check_interference` is true) with deadline checks on every clearance sample, compute per-entry `motor_warnings`, and evaluate via `evaluate_run_status` with `sweep_force_n: Some(force_n)`.
    - Compute `max_tilt_deg` and `max_displacement_mm` as the maximum across all movable (`!part.fixed`) parts.
    - Emit `ForceSweepEntry { force_n, status, diverged, max_tilt_deg, max_displacement_mm, failures }`.
  - **`SimResult.status` is NEVER modified by `force_sweep` entries.**
- **Summary text (`src/physics/report.rs`):**
  - Prefix uses `result.status.label()` (`PASS` / `FAIL` / `DONE`).
  - Drop hardcoded `"tipped or fell"` / `"free-standing parts stayed up"` text; report neutral motion highlights (largest tilt & displacement on movable parts, plus mechanism motion).
  - Do not repeat divergence or jam lines separately when they are already printed under `result.failures`.
  - For `force_sweep`: list passed and failed forces neutrally (e.g., `force sweep: passed at 0.5, 1, 2 N; failed at 5 N`) rather than assuming a monotonic tipping threshold, or report the tilt/displacement range when all entries are `DONE`.

---

## 4. JS `check(res, params)` Authoring & Execution (`crates/anvil-cad`)

Create a focused module `crates/anvil-cad/src/check.rs` and re-export `validate_sim_check` and `evaluate_sim_check` from `crates/anvil-cad/src/lib.rs`.

### 4.1 Parsing & Validation (`validate_sim_check`)

- In `assembly.rs` (`add_test`), accept `opts.check` as either a JS `Function` or a JS `String`:
  - If `Function`: extract source via `Function.prototype.toString.call(fn)` (avoiding shadowed `.toString`), then validate with `validate_sim_check(&src)`.
  - If `String`: validate directly with `validate_sim_check(&src)`.
  - Store the trimmed source string on `SimTestDef.check`.
- **`validate_sim_check(src: &str) -> anyhow::Result<String>`** (also called in `anvil-mcp` on `override_test.check` before stepping physics, and inside `evaluate_sim_check`):
  - Runs in a fresh sandboxed QuickJS `Runtime` with `MEMORY_LIMIT_BYTES = 16 * 1024 * 1024`, `STACK_LIMIT_BYTES` (reusing `runtime::STACK_LIMIT_BYTES = 512 KiB`), no CAD globals, and an `Instant::now() >= deadline` interrupt handler (no watchdog thread needed since there are no native C++ geometry ops).
  - Let QuickJS parse and classify the function (no fragile string heuristics):
    1. Reject empty/whitespace-only source.
    2. Try evaluating `(\n{src}\n)` (retrying with trailing semicolons stripped if that throws a `SyntaxError`).
    3. If that still throws a `SyntaxError`, try evaluating `(() => { const __o = {\n{src}\n}; const __k = Object.keys(__o); if (__k.length !== 1) throw new SyntaxError("check must be a single function"); return __o[__k[0]]; })()`. This handles all ES6 method shorthands (`check(res) {}`, `check(res, f = x => x) {}`, `'check'(res) {}`, `['check'](res) {}`, `default(res) {}`) and trailing line comments.
    4. Require `typeof fn === "function"`.
    5. Require `fn.constructor && fn.constructor.name === "Function"` and reject ES6 `class` constructors cleanly.
    6. Require `!Function.prototype.toString.call(fn).includes("[native code]")`.
  - Reuse `runtime.rs`'s exception extraction/formatting helper rather than duplicating `CaughtError` logic.
  - Returns the trimmed source string on success.

### 4.2 Sandboxed Evaluation (`evaluate_sim_check`)

`pub fn evaluate_sim_check(check_src: &str, input: &SimCheckInput, timeout: Duration) -> anyhow::Result<SimCheckOutcome>`

- Fresh sandboxed QuickJS `Runtime`: `16 MiB` memory, `runtime::STACK_LIMIT_BYTES` (512 KiB) stack, `Instant::now() + timeout` interrupt handler, no CAD/host globals, plus a no-op `console` (`{ log(){}, warn(){}, error(){}, info(){}, debug(){} }`) so debugging calls don't raise spurious `ReferenceError`s.
- Compiles `check_src` using the same parser helper as `validate_sim_check`.
- Serializes `input` (without `params`, which is `#[serde(skip_serializing)]`) and `input.params` via `serde_json`, parses both inside QuickJS, and recursively wraps `res`, `params`, and all nested objects and arrays inside them in a **strict-property `Proxy`**:
  - On `get(target, prop, receiver)`: if `typeof prop === "string"` and `!(prop in target)` and `prop !== "toJSON"`, throw a `TypeError` naming the unknown property and listing valid keys (or valid index range for arrays). This catches typos like `p.max_tilt`, `p.final_com_mm.z`, `p.final_com_mm[3]`, removed fields like `p.tipped`, wrong container names like `res.part_summaries`, and misspelled part names immediately instead of silently evaluating `undefined > 20` as `false`. Returning a proxied array directly (e.g. `return res.warnings`) is still treated as a valid return array.
- Invokes `fn(resProxy, paramsProxy)`.
- **Return value contract:**
  - `true` ⇒ `Ok(SimCheckOutcome { passed: true, messages: vec![] })`
  - `false` ⇒ `Ok(SimCheckOutcome { passed: false, messages: vec!["check() returned false".into()] })`
  - `string`: non-empty trimmed ⇒ `Ok(SimCheckOutcome { passed: false, messages: vec![s] })`; empty/whitespace ⇒ `Err("check() returned an empty string; return true to pass or a non-empty reason to fail")`.
  - `Array`: empty `[]` ⇒ `Ok(SimCheckOutcome { passed: true, messages: vec![] })`; non-empty array where every element is a non-empty trimmed string ⇒ `Ok(SimCheckOutcome { passed: false, messages })`; any empty or non-string element ⇒ `Err(...)`.
  - Plain object `{ passed: boolean, message?: string, messages?: string[] }`:
    - `passed` must be a boolean (`Err` otherwise).
    - If `message` is present, it must be a non-empty string; if `messages` is present, it must be an array of non-empty strings.
    - If `passed == true` ⇒ `Ok(SimCheckOutcome { passed: true, messages: vec![] })`.
    - If `passed == false` ⇒ combine `[message, ...messages]`, defaulting to `["check() returned { passed: false }"]` if neither was provided.
  - `undefined` / `null` / any other type ⇒ `Err("check() returned <type>; return true to pass, false or a reason string to fail")`.
- **Error mapping:**
  - If `Instant::now() >= deadline` when an exception occurs (QuickJS reports `"interrupted"`), return `Err(anyhow!("timed out after {:.2} s", timeout.as_secs_f32()))`.
  - If the thrown JS error is a `ReferenceError`, append `"(check() runs in an isolated sandbox — read script parameters from the second argument `check(res, params)` instead of outer variables)"`.
  - All `Err` returns from `evaluate_sim_check` are recorded uniformly by `anvil-sim` as `format!("check() error: {e:#}")` in `failures` with `SimStatus::Failed`.

---

## 5. MCP, CLI, GUI, Examples & Docs

### 5.1 `anvil-mcp` (`crates/anvil-mcp`)
- In `run_simulation` (`src/server.rs`):
  - If `override_test` has `check: Some(ref src)`, validate with `anvil_cad::validate_sim_check(src)` up front before spawning physics.
  - Pass `SimRunOptions { timeout, check_hook: Some(&anvil_cad::evaluate_sim_check) }` to `anvil_sim::run_simulation_with_options`.
  - Update the `run_simulation` `#[tool(description = "...")]` to describe `status` (`passed`/`failed`/`completed`), world/local kinematics, `check(res, params)`, and `force_sweep`.
- In `src/summary.rs`:
  - Serialize `status`, `diverged`, `summary`, `part_summaries`, `force_sweep`, `interference_events`, `interference_event_count`, `min_observed_clearance_mm`, `warnings`, `failures`, `keyframe_count` (dropping `passed` and `tip_sweep`).
- Update `crates/anvil-cad/src/api_reference.md`, `crates/anvil-mcp/src/workflow.md`, `crates/anvil-mcp/src/skill/SKILL.md`, and `README.md`:
  - Document `status` (`passed`/`failed`/`completed`), `PartMotionSummary` world + local fields, Euler wrap caveats vs `net_rotation_axis_*`, `res.parts` (map in `check()`) vs `part_summaries` (array in MCP JSON), `res.min_observed_clearance_mm` being `null` when unchecked, `res.sweep_force_n`, and `check(res, params)`.

### 5.2 `anvil-app` CLI & GUI (`crates/anvil-app`)
- Both `cli::run_sim` and GUI `start_background_sim_test` pass `SimRunOptions { timeout: None, check_hook: Some(&anvil_cad::evaluate_sim_check) }`.
- **CLI (`src/cli.rs`, `src/main.rs`):**
  - Badge: `[PASS]`, `[FAIL]`, or `[DONE]` (via `result.status.label()`).
  - Exit code (`src/main.rs`): `if result.is_failed() { ExitCode::FAILURE } else { ExitCode::SUCCESS }` (`Passed` and `Completed` exit `0`).
  - Failures header: `Failures (n):` (matching GUI).
  - Part table: neutral motion metrics (`tilt`, `disp`, `net`/`total` rot, final speed if moving) — no `[TIPPED]`.
  - `Force sweep:` table shows `PASS` / `FAIL` / `DONE`, tilt, disp, and inline first failure reason when `entry.failures` is non-empty.
- **GUI Physics mode (`src/panels.rs`, `src/panels/dock.rs`):**
  - Share a single helper `sim_status_badge(SimStatus) -> (&'static str, Color32, Color32)` used by BOTH `panels.rs` (Verification Tests card) and `panels/dock.rs` (Physics playback dock pill): green `PASS`, red `FAIL`, muted slate `DONE` (`theme::TEXT_SECONDARY` on `theme::BG_PILL`).
  - Live Motion card: neutral per-part telemetry (`disp`, `tilt`, `rot` — drop red `TIPPED` label).
  - Verification Tests card:
    - `Failures` list (red) showing unified `result.failures`.
    - `Force sweep` grid (`egui::Grid::new("force_sweep_grid")`: `Force | Status | Tilt | Disp`) with green `PASS`, red `FAIL`, muted `DONE`, plus `.on_hover_text(entry.failures.join("\n"))` on failing rows.
  - Update hover text from "tipping sweep" to "force sweep".

### 5.3 Examples (`examples/`)
- `examples/phone_stand.js`: add explicit `expect: [{ part: "stand", max_tilt_deg: 20 }, { part: "phone", max_tilt_deg: 20 }]` on `tip_stability` (noting it checks tipping stability; force sweep cleanly shows pass at 1–3 N and fail at 5 N).
- `examples/meshing_gears.js`: add `expect: [{ part: "gear_driven", min_rotation_deg: 180 }]` on `gear_drive_test` so it verifies gear drive and reports `PASS`.
- `examples/pixel8_pro_magsafe_case.js`: add `expect: [{ part: "case_body", max_tilt_deg: 20 }, { part: "pixel8_pro", max_tilt_deg: 20 }]` on `desk_balance_sweep` so the bundled example's force sweep produces clear pass/fail rows.

---

## 6. Test Plan

1. **`anvil-core`:**
   - Serde round-trip for `SimStatus`, `PartMotionSummary`, `ForceSweepEntry`, `SimTestDef.check`, `SimResult`.
   - `Pose::from_pos_euler_deg(_, e)` matches `Quat::to_euler(EulerRot::XYZEx)` round-trip for multi-axis Euler angles (e.g. `[20, 30, 40]`).
2. **`anvil-sim`:**
   - World vs. local transform accuracy: a cylinder starting at a tilted `rot: [35, 0, 0]` that rolls 30° around its own local axis reports `delta_rotation_local_deg` cleanly around one axis while world Euler couples axes, `net_rotation_axis_local` points along that local axis, `start_com_mm` / `final_com_mm` match expected drop, and status is `Completed` (not `Failed`) with no assertions.
   - `SimStatus` matrix: exploratory run (`Completed`, even with `check_interference: true`), passing `expect` (`Passed`), failing `expect` (`Failed`), passing/failing `check_hook` (`Passed`/`Failed`), `check_hook` returning `Err` (`Failed` with message in `failures`), divergence (`Failed`, skips `expect` and `check()`, JSON round-trip succeeds with finite velocities), interference jam (`Failed`, jam in `failures`, cannot be overridden by `check() => true`), missing `check_hook` when `test.check.is_some()` (`Err` before sim; `LiveSim::new` still succeeds!), empty `MotionExpectation` rejected by `Plan::new`.
   - `force_sweep`: failing/diverged/jammed sweep entries do NOT change `SimResult.status`; `check_hook` receives `sweep_force_n: Some(f)`; sweep warns if no push target exists; sweep honors `deadline`.
   - Update existing `anvil-sim` tests (`physics/tests.rs`, `tests/report.rs`, `tests/overrides.rs`, `tests/drag.rs`) to assert exact neutral telemetry / explicit `expect`.
3. **`anvil-cad`:**
   - `validate_sim_check` & `.test()` parsing: arrow, anonymous `function`, named `function`, ES6 method shorthand (`check(res) {}`, `check(res, f = x => x) {}`, `'check'(res) {}`, `default(res) {}`, trailing `// comment`), string form; rejects `async`, generator, `[native code]`, non-function expressions (`"1 + 1"`), syntax errors.
   - `evaluate_sim_check` return contracts: `true`, `false`, non-empty string, empty string (`Err`), `[]`, `string[]`, array with non-string/empty (`Err`), `{ passed, message, messages }` variants, `undefined`/`null` (`Err`), `console.log` works silently, `ReferenceError` includes sandbox hint, strict `Proxy` catches `p.max_tilt` / `p.tipped` / `res.part_summaries` typos, timeout maps cleanly to `"timed out"`, `params` passed as 2nd arg (not on `res`).
4. **`anvil-mcp` & `anvil-app`:**
   - `run_simulation` with script `check(res, params)` and `override_test.check` (including up-front validation error on bad syntax), verifying `status`, `diverged`, `failures`, `force_sweep`, and `part_summaries`.
   - CLI & GUI tests for `Passed`, `Failed`, `Completed` (`DONE` badge, exit code 0 on `Completed`, non-zero on `Failed`, `force_sweep_grid`, `panels/dock.rs` pill, bridge round-trip).
   - Verify rolling-brush scenario (a cylinder rolling >20° in a cradle while the cradle stays upright): `check()` inspecting `stand.max_tilt_deg` passes instead of failing on the rolling brush.
