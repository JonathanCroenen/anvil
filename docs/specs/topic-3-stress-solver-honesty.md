# Topic 3: Stress Solver Honesty & Completeness

**Status:** Ready for implementation (spec-reviewed)
**Branch:** `topic/3-stress-solver-honesty`
**Scope:** `anvil-core`, `anvil-cad`, `anvil-sim`, `anvil-mcp`, `anvil-app`

## 1. Goal

Make Anvil's structural stress solver (`anvil_sim::analyze_stress`) honest about where Euler-Bernoulli beam theory applies, complete on FDM interlayer shear / buckling / deflection, accurate on `SupportMode::Auto`, and configurable on safety-factor thresholds:

1. **Honest topology & reliability metadata (`method`, `confidence`, `assumptions`, `support_source`, `load_source`):**
   - Detect multi-member / closed-loop / frame cross-sections (e.g. U-frames, rings, two-legged brackets, handles) where lumping separate solid loops into one centroid overestimates bending stiffness, and flag `confidence: "low"` with an explicit warning.
   - Flag disconnected load paths (`problem.fused`), non-watertight meshes, load-at-support fallbacks, and detached loads as `confidence: "low"` with explicit warnings.
   - Never display green `[SAFE]` badges or green SF pills in CLI or GUI when `confidence == "low"` (display amber `[UNRELIABLE]` instead).
2. **FDM interlayer shear combined with peel (`max_layer_shear_mpa`):**
   - On cutting planes parallel to the print layers (`|cut_normal · layer_normal| >= SAME_DIRECTION_COS`), include interlayer shear (`stress.shear`) alongside tensile peel (`stress.normal.max(0.0)`), reporting `max_layer_shear_mpa` and computing `layer_safety_factor` and heatmap severity from the same-point combined equivalent interlayer stress `sqrt(peel² + 3·shear²)`.
3. **Cantilever deflection & Euler buckling using `Material.youngs_modulus_mpa`:**
   - Compute `max_deflection_mm` via Clapeyron's theorem integrating bending, axial, shear, and torsional strain energy along the main-axis sections within the mesh's cut bounds, with a large-deflection advisory warning when `max_deflection_mm > 0.05 * span_mm`.
   - When axial compression along the main axis exceeds `1e-3 * |force|`, compute Euler buckling load `buckling_load_n` (`π² E_eff I_min / (2L)²`, conservative fixed-free cantilever) and `buckling_safety_factor`, warning when below `target_sf.max(1.0)`.
4. **Accurate `SupportMode::Auto` for joint parents & `fixed: true` parts:**
   - Check joints where `joint.child == part` first, and also check joints where `joint.parent == part` and the child is `fixed: true` (preferring `Fixed` joints, and skipping `Gear`/`RackAndPinion` couplings).
   - Never mistake a `fixed: true` part's moving child joint for the part's own support; `fixed: true` parts without a holding `Fixed` joint fall back to `bed_contact`.
   - Report exact `support_source` (`"fixed_joint:<name>"`, `"joint:<name>"`, `"bed_contact"`, `"face:<side>"`) and `load_source` (`"explicit_point"`, `"opposite_face"`, `"longest_lever_face"`).
5. **Configurable `min_safety_factor`:**
   - Allow optional `min_safety_factor` (`> 0.0`, finite) on `LoadCase`, `.stress()`, MCP `analyze_stress`, CLI `anvil stress --min-sf`, and GUI `StressInputs` / Stress drawer, defaulting to `1.5` when omitted.

---

## 2. Detailed Design

### 2.1 Shared Types (`crates/anvil-core/src/types.rs`)

- Define `pub const STRESS_METHOD: &str = "euler_bernoulli_section_sweep";` and `StressConfidence`:
  ```rust
  /// Reliability classification of the beam-theory stress estimate for this geometry and load.
  #[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize, JsonSchema)]
  #[serde(rename_all = "snake_case")]
  pub enum StressConfidence {
      /// Monolithic beam-like load path with valid support/load placement (standard Euler-Bernoulli approximation).
      #[default]
      Approximate,
      /// Reliability caveats apply (non-watertight mesh, disconnected shells, multi-member/frame
      /// cross-sections, detached load, or load at support); treat safety factors with caution.
      Low,
  }
  ```
- On `LoadCase`:
  - Add `#[serde(default, skip_serializing_if = "Option::is_none")] pub min_safety_factor: Option<f32>`.
- On `StressReport`:
  - Add:
    - `#[serde(default = "default_stress_method")] pub method: String`
    - `#[serde(default)] pub confidence: StressConfidence`
    - `#[serde(default, skip_serializing_if = "Vec::is_empty")] pub assumptions: Vec<String>`
    - `#[serde(default)] pub support_source: String`
    - `#[serde(default)] pub load_source: String`
    - `#[serde(default)] pub max_layer_shear_mpa: f32`
    - `#[serde(default, skip_serializing_if = "Option::is_none")] pub max_deflection_mm: Option<f32>`
    - `#[serde(default, skip_serializing_if = "Option::is_none")] pub buckling_load_n: Option<f32>`
    - `#[serde(default, skip_serializing_if = "Option::is_none")] pub buckling_safety_factor: Option<f32>`
    - `#[serde(default, skip_serializing_if = "Option::is_none")] pub min_safety_factor: Option<f32>`
  - All `Option` fields use `skip_serializing_if = "Option::is_none"` so JSON never emits `null` for inapplicable fields (preserving `check_sound`'s `!json.contains("null")` invariant).

### 2.2 Multi-Member / Frame Detection & Disconnected Shells (`stress/section.rs`, `cuts.rs`, `stress.rs`)

- **`section.rs` (`Outline::positive_loop_count`):**
  - Quantize segment endpoints on a `1e-4 mm` grid (`(x * 1e4).round() as i64`) and union endpoints of each segment using `DisjointSets` to partition `segments` into connected loops.
  - Sum signed area `0.5 * a.perp_dot(b)` per connected component.
  - Count components with positive area `>= 0.01 * total_positive_area && area > MIN_AREA_MM2` (distinguishing positive solid members from negative-area internal cavities/holes).
  - Store `pub positive_loops: usize`, `pub i_min: f64`, `pub polar_moment: f64` (`xx + yy`), `pub bend_energy_factor: f64` (`gx² * xx + gy² * yy + 2.0 * gx * gy * xy`), `pub axial_force: f64`, `pub shear_force: f64`, `pub torque: f64`, `pub max_shear: f64`, and `pub max_tensile_von_mises: f64` on `Section`.
- **`cuts.rs` (`Cuts`):**
  - Store `pub lower_bound: f64`, `pub upper_bound: f64` (`lower_bound = support_h.max(lower)`, `upper_bound = upper`, initialized to `0.0` in `Cuts::direct`), and `pub multi_member_span_fraction: f64` (`0.0` in `Cuts::direct`).
  - Compute `multi_member_span_fraction` over `n >= 2` sorted sections using exact midpoint-Voronoi intervals:
    - `left = if i == 0 { h[0] } else { 0.5 * (h[i - 1] + h[i]) }`
    - `right = if i + 1 == n { h[n - 1] } else { 0.5 * (h[i] + h[i + 1]) }`
    - Sum `right - left` where `section.positive_loops >= 2`, divide by `total_span = h[n - 1] - h[0]` (returning `0.0` if `total_span <= 1e-6`).
- **`stress.rs`:**
  - Resolve `main_cuts = (!direct_fallback).then(|| cuts.iter().find(|c| same_direction(c.frame.normal, axis))).flatten();` and use `main_cuts` consistently for multi-member detection, deflection, and buckling.
  - If `main_cuts.is_some_and(|c| c.multi_member_span_fraction >= 0.20)` (catches frames, rings, U-handles, and two-legged brackets while preserving monolithic parts with local bolt/cable cutouts like `phone_stand.js`):
    - Push reliability warning and set `confidence = StressConfidence::Low`.
  - If `problem.fused` (`!surface.connects(&loaded, &support.region)`):
    - Push reliability warning (`"load and support on '{}' lie on disconnected mesh shells; stress estimate assumes they are fused and is unreliable"`) and set `confidence = StressConfidence::Low`.
  - Also set `confidence = StressConfidence::Low` when `!part.stats.watertight`, `detached_load` (`distance > DETACHED_LOAD_MM`), or `direct_fallback`.
  - Populate `method = STRESS_METHOD.to_string()` and concise `assumptions`.

### 2.3 FDM Interlayer Shear + Peel (`stress/section.rs`, `stress.rs`)

- In `Section::new`'s existing outline loop, track:
  - `max_shear = max(stress.shear)`
  - `max_tensile_von_mises = max(stress.normal.max(0.0).hypot(3.0_f64.sqrt() * stress.shear))` (same-point combined interlayer stress, avoiding over-estimation when torsion peaks on the compressive side).
- On `Layers`:
  - `peel_share(&self, cuts: &Cuts) -> f64`: unchanged.
  - `layer_shear_share(&self, cuts: &Cuts) -> f64`: `1.0` when `cuts.frame.normal.dot(self.normal).abs() >= SAME_DIRECTION_COS`, else `0.0`.
- Per-triangle & per-vertex severity:
  - `let peel = stress.normal.max(0.0) * layers.peel_share(cuts);`
  - `let layer_shear = stress.shear * layers.layer_shear_share(cuts);`
  - `let layer_equiv = peel.hypot(3.0_f64.sqrt() * layer_shear);`
  - Compare `layer_equiv / strength.across_layers` against `stress.von_mises() / strength.in_plane`.
- In `Peak::of`:
  - Track `layer_peel` (`section.highest_tension() * peel_share`), `layer_shear` (`section.max_shear * shear_share`), and `layer_equiv` (`section.max_tensile_von_mises` when `shear_share == 1.0`, else `section.highest_tension() * peel_share`).
  - Report `max_layer_peel_mpa = single(peak.layer_peel)`, `max_layer_shear_mpa = single(peak.layer_shear)`, and `layer_safety_factor = safety_factor(strength.across_layers, peak.layer_equiv)`.
  - Update `check_sound` in `stress/tests.rs` to compute `layer_worst` from `peel.hypot(sqrt(3) * shear) / effective_layer_yield_mpa`.
  - Update `summarize` to include `layer shear {:.2} MPa` when `max_layer_shear_mpa > 0.01`, and update the delamination warning to mention shear when `max_layer_shear_mpa > 0.01` dominates.

### 2.4 Deflection & Euler Buckling (`stress.rs`)

- Effective Young's modulus: `e_eff = f64::from(part.material.youngs_modulus_mpa) * f64::from(strength.fill_factor)` (requires `e_eff.is_finite() && e_eff > 0.0`), shear modulus `g_eff = e_eff / (2.0 * (1.0 + 0.35))`.
- **Tip deflection (`max_deflection_mm`):**
  - On `main_cuts` (`sections.len() >= 2`), define per-section energy integrand:
    `u2(s) = s.bend_energy_factor / e_eff + (s.axial_force * s.axial_force) / (e_eff * s.area) + 1.2 * (s.shear_force * s.shear_force) / (g_eff * s.area) + (s.torque * s.torque) / (g_eff * s.polar_moment)`
  - Integrate via trapezoidal rule across `sections[i]..sections[i+1]`, plus end segments clamped strictly within `[main_cuts.lower_bound, main_cuts.upper_bound]` (never integrating across empty air for detached loads!):
    - lower end `(sections[0].height - main_cuts.lower_bound).max(0.0) * u2(&sections[0])`
    - upper end `(main_cuts.upper_bound - sections[last].height).max(0.0) * u2(&sections[last])`
  - `delta = total_u2 / force.length()`; store `max_deflection_mm = delta.is_finite().then(|| single(delta))`.
  - Emit large-deflection advisory warning when `delta > 0.05 * span_mm && delta > 0.5` (where `span_mm = (main_cuts.upper_bound - main_cuts.lower_bound).max(0.0)`).
- **Euler buckling (`buckling_load_n`, `buckling_safety_factor`):**
  - When `main_cuts` has `sections.len() >= 2`, `span_mm > 1.0`, and axial compression `f_comp = -force.dot(axis) > 1e-3 * force.length()` (relative tolerance avoids float-noise false triggers on rotated transverse loads):
    - `i_min = main_cuts.sections.iter().map(|s| s.i_min).fold(f64::INFINITY, f64::min)`
    - `l_eff = 2.0 * span_mm` (fixed-free cantilever)
    - `p_cr = π² * e_eff * i_min / (l_eff * l_eff)`
    - If `p_cr.is_finite() && p_cr > 0.0`, set `buckling_load_n = Some(single(p_cr))` and `buckling_safety_factor = Some(safety_factor(single(p_cr), f_comp))`.
    - Warn if `buckling_sf < warn_sf` (`warn_sf = target_sf.max(1.0)`).

### 2.5 `SupportMode::Auto` Fix (`stress.rs`)

- Return `Support { region, face, source: String }` from `find_support`:
  - In `SupportMode::Auto`, `holding_joint(assembly, part)` skips couplings (`Gear`, `RackAndPinion`) and non-finite anchors, and checks:
    - Priority 0: `Fixed` joint with `joint.child == part.name`, OR `Fixed` joint with `joint.parent == part.name && !part.fixed` where the child part has `fixed == true`.
    - Priority 1 (only when `!part.fixed`): mechanical joint (`Revolute`/`Prismatic`/`Spherical`) with `joint.child == part.name`.
    - Priority 2 (only when `!part.fixed`): mechanical joint with `joint.parent == part.name` where the child part has `fixed == true`.
  - `source`: `"fixed_joint:<name>"` / `"joint:<name>"` / `"bed_contact"` / `"face:min_x"`..`"face:max_z"`.
  - `load_source`: `"explicit_point"` / `"opposite_face"` / `"longest_lever_face"`.

### 2.6 Configurable `min_safety_factor` & Honest Badges (`anvil-cad`, `anvil-sim`, `anvil-mcp`, `anvil-app`)

- **`anvil-sim`:** Validate `load.min_safety_factor` (`sf.is_finite() && sf > 0.0`) at the start of `analyze_stress`. Use `target_sf = load.min_safety_factor.unwrap_or(MIN_SAFETY_FACTOR)` and `warn_sf = target_sf.max(1.0)` so `SF < 1.0` always warns.
- **`anvil-cad`:** Add `min_safety_factor` (`> 0.0`, finite as `f32`) to `.stress()` `keys`, `ASSEMBLY_METHODS`, and `api_reference.md`.
- **`anvil-mcp`:** Add `min_safety_factor: Option<f32>` to `AnalyzeStressRequest` (validated positive finite), keep `base.min_safety_factor` when `part` changes, treat `request.min_safety_factor` like `resolution` (does not alter `changes_load`), and update tool description + `workflow.md`.
- **`anvil-app`:**
  - `strength.rs`: add `Safety::Unreliable`, `Safety::of_with(factor, target, confidence)`, `Safety::of_factor(factor, report)`, and `Safety::of_report(report)` (explicitly returning `Safety::Failing` if any SF is `!is_finite()`, checking `>= target` / `>= 1.0`, downgrading `Safe` → `Unreliable` when `report.confidence == StressConfidence::Low`).
  - `cli.rs`: add `--min-sf <FLOAT>` (`parse_positive`) to `StressArgs`; apply in both `--case` and ad-hoc load paths; format `[SAFE]` / `[MARGINAL]` / `[UNRELIABLE]` / `[FAILS]` via `Safety::of_report(report)` and print new fields (`Peak layer shear`, `Estimated deflection`, `Euler buckling`, `Support / Load source`, `Confidence`) **above** the `Warnings (N):` block.
  - `app.rs` / `app/stress.rs` / `panels/stress.rs` / `panels/dock.rs`: mirror `stress_min_safety_factor: Option<f32>` in `AnvilApp` & `StressInputs` (with a `Default` clear button in `draw_load_case`), use `Safety::of_factor` for individual SF colors, add an overall verdict pill (`SAFE` / `MARGINAL` / `UNRELIABLE` / `FAILS`) to the floating Stress card in `panels/dock.rs`, and display deflection / buckling / layer shear / support source in `draw_stress_report`.

---

## 3. Test Plan

1. **`anvil-core`:** serde round-trip for `StressConfidence`, `LoadCase.min_safety_factor`, and all new `StressReport` fields (verifying no `"null"` when optional metrics are `None`).
2. **`anvil-cad`:** `.stress()` parses and validates `min_safety_factor` (accepts `2.5`, rejects `0`, `-1`, `1e-100`, `NaN`).
3. **`anvil-sim` (`stress/tests.rs`):**
   - Multi-member U-frame/two-legged portal sets `confidence == Low` with multi-member warning; hollow tube & solid beam stay `Approximate`.
   - Disconnected shells set `confidence == Low` with disconnected-shell warning.
   - Short vertical peg under horizontal shear reports nonzero `max_layer_shear_mpa`, realistic `layer_safety_factor` (not 999), and warns on delamination.
   - Cantilever deflection matches `F L³ / (3 E I)` within 5%; slender heavily loaded beam emits large-deflection warning.
   - Slender column under axial compression matches `π² E I / (2L)²` within 5% and warns when overloaded; rotated transverse beam leaves `buckling_load_n == None`.
   - `SupportMode::Auto`: non-fixed parent of a `Fixed` joint to a `fixed: true` child anchors at that joint (`support_source == "fixed_joint:..."`); `fixed: true` parent of a moving hinge supports on `bed_contact`.
   - Custom `min_safety_factor`: `3.0` warns on `SF = 2.5`; `1.1` stays warning-free on `SF = 1.25`; `<= 0` or `NaN` is rejected.
4. **`anvil-mcp` & `anvil-app`:**
   - `analyze_stress` accepts `min_safety_factor`, rejects `<= 0`, and returns `method`, `confidence`, `assumptions`, `support_source`, `load_source`, `max_layer_shear_mpa`, `max_deflection_mm`, `buckling_*`.
   - `Safety::of_report` & `Safety::of_factor` handle `NaN`, `Low` confidence (`Unreliable`, never `Safe`), `min_safety_factor`, and `buckling_safety_factor`.
   - CLI `anvil stress --min-sf` parses, prints `[UNRELIABLE]` on low-confidence parts, and keeps `--json` pure.
