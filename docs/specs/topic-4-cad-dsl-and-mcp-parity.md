# Topic 4: CAD DSL Completeness & MCP Tool Parity

**Status:** Ready for implementation (spec-reviewed by Qwen + Gemini)
**Branch:** `topic/4-cad-dsl-and-mcp-parity`
**Scope:** `anvil-core`, `anvil-cad`, `anvil-sim`, `anvil-mcp`, `anvil-app`

## 1. Goal

Close the remaining modeling, simulation-authoring, and MCP workflow gaps discovered in the engine audit:

1. **Custom materials on `.part()` / `.payload()`:** Accept a custom material object (inheriting optional preset defaults via `base`) with custom `density_g_cm3`, `friction`, `restitution`, `youngs_modulus_mpa`, `yield_strength_mpa`, and `layer_yield_ratio`.
2. **Joint springs, damping, passive friction & arbitrary gravity vectors:** Support `stiffness`, `damping`, `rest_pos`, and `friction` on `revolute` and `prismatic` joints using Rapier 0.36.1 implicit `ForceBased` motors, and allow `gravity: [gx, gy, gz]` (`m/s²`) on `.test()` and `.scene()`.
3. **Exact collider preservation & prop colliders:** Unify compound hull caps (`MAX_COLLIDER_HULLS = 4096`), preserve exact colliders across rack base-bar subtractions/attachments (`ToothKeepout::Linear(RackZone)`) and convex-×-convex intersections (dropping stale `GearMeta` on `intersect`), and give `props.aaBattery()` and `props.m3Bolt()` exact 2-hull `CompoundConvex` colliders.
4. **MCP parity & ergonomic inspection:**
   - Fair per-pair interference representation + `interference_by_pair` summary instead of global 20-event crowding.
   - `steps` selector (1-based step indices, up to 8 entries) on `get_build_guide` so assemblies with > 8 steps can inspect any subset.
   - Transient `params` overrides on `measure`, `analyze_printability`, `render_views`, `export_model`, and `get_build_guide` (matching the `params_applied` / `bridge_synced: false` convention of `run_simulation` and `analyze_stress`).
   - Surface `console.log` output on script success (up to the 20-line / 2048-byte capture cap).
   - `importStl(path, opts?)` / `import3mf(path, opts?)` options (`scale`, `weld_tol_mm`) and multi-part `import3mfParts(path, opts?)`.

---

## 2. Detailed Design

### 2.1 Custom Materials (`anvil-core`, `anvil-cad`)

- **`crates/anvil-core/src/types.rs` (`Material`):**
  - Add two optional override fields (explicitly initialized to `None` in all 8 `Self { ... }` preset literals in `try_preset`/`preset`):
    - `#[serde(default, skip_serializing_if = "Option::is_none")] pub yield_strength_mpa: Option<f32>`
    - `#[serde(default, skip_serializing_if = "Option::is_none")] pub layer_yield_ratio: Option<f32>`
  - Extract `preset_yield_mpa(name: &str) -> f32` (50 / 45 / 40 / 26 / 10 / 270 / 250, fallback `40.0`) and `preset_layer_yield_ratio(name: &str) -> f32` (1.0 metals/elastomers, 0.70 TPU, 0.55 PETG, 0.45 fallback).
  - `Material::yield_strength_mpa(&self) -> f32`: `self.yield_strength_mpa.unwrap_or_else(|| preset_yield_mpa(&self.name))`. (Note: field and method share the name in distinct Rust namespaces.)
  - `Material::layer_yield_strength_mpa(&self) -> f32`: `self.yield_strength_mpa() * self.layer_yield_ratio.unwrap_or_else(|| preset_layer_yield_ratio(&self.name))`.
- **`crates/anvil-cad/src/assembly.rs` (`parse_material` in `add_part`):**
  - Inspect the raw `o.get("material")?` JS `Value` (not `o.string()`, which throws on objects):
    - `None` => `Material::default()` (PLA).
    - String => `Material::try_preset(&s)` (reject unknown preset names).
    - Plain JS object (reject arrays/non-objects/wrong types with a clear error) parsed via `Opts::from_value` with keys `["base", "name", "density_g_cm3", "friction", "restitution", "youngs_modulus_mpa", "yield_strength_mpa", "layer_yield_ratio"]`:
      - Start from `base` (`Material::try_preset(base)` — unknown `base` rejected), else `Material::default()` (PLA).
      - Capture `base_yield = mat.yield_strength_mpa()` and `base_ratio = preset_layer_yield_ratio(&mat.name)` before renaming, so both `{ base: "Aluminum", name: "6061-T6" }` and `{ name: "CustomPLA" }` keep their base's yield/ratio unless overridden.
      - `name`: if given, reject empty/whitespace-only strings and set `mat.name`; if omitted and `base` was omitted, set `mat.name = "Custom"`.
      - Validate overrides:
        - `density_g_cm3`: `f32_positive` (`> 0.0`, finite)
        - `friction`: `f32_non_neg` (`>= 0.0`, finite)
        - `restitution`: `number_in(0.0..=1.0)`
        - `youngs_modulus_mpa`: `f32_positive` (`> 0.0`, finite)
        - `yield_strength_mpa`: `f32_positive` (`> 0.0`, finite) -> `Some(v)` (else `Some(base_yield)` when `mat.name` differs from base preset)
        - `layer_yield_ratio`: `f32_positive` and `<= 1.0` -> `Some(v)` (else `Some(base_ratio)` when `mat.name` differs from base preset)

### 2.2 Joint Springs, Damping, Passive Friction & Custom Gravity Vector (`anvil-core`, `anvil-cad`, `anvil-sim`, `anvil-app`)

- **`crates/anvil-core/src/types.rs` (`JointDef`):**
  - Add optional passive mechanical fields (all `#[serde(default, skip_serializing_if = "Option::is_none")]`, with `///` doc comments for JSON schema):
    - `pub stiffness: Option<f32>` — spring constant (`N·m/rad` for `revolute`, `N/mm` for `prismatic`, `>= 0.0`).
    - `pub damping: Option<f32>` — viscous damping (`N·m·s/rad` for `revolute`, `N·s/mm` for `prismatic`, `>= 0.0`).
    - `pub rest_pos: Option<f32>` — spring rest coordinate relative to initial pose (`rad` for `revolute`, `mm` for `prismatic`, default `0.0` when `stiffness > 0`).
    - `pub friction: Option<f32>` — passive Coulomb friction torque (`N·m` for `revolute`) or force (`N` for `prismatic`, `>= 0.0`).
- **Validation (`anvil-cad/src/assembly.rs` & `anvil-sim/src/physics.rs`):**
  - Reject `stiffness`, `damping`, `rest_pos`, or `friction` on any joint kind other than `Revolute` or `Prismatic`.
  - Reject negative or non-finite `stiffness`, `damping`, `friction`; reject non-finite `rest_pos`.
  - Reject `rest_pos` unless `stiffness.is_some_and(|k| k > 0.0)`.
  - Reject combining `motor_velocity` with ANY of `stiffness`, `damping`, `rest_pos`, or `friction` on the same joint (eliminating ambiguous drive vs. passive spring and detent+friction double-braking).
- **Simulation (`crates/anvil-sim/src/physics.rs`, Rapier 0.36.1):**
  - Unit conversion to SI:
    - `Revolute`: `k_si = stiffness`, `c_si = damping`, `rest_si = rest_pos`, `f_si = friction`.
    - `Prismatic`: `k_si = stiffness * 1000.0` (`N/m`), `c_si = damping * 1000.0` (`N·s/m`), `rest_si = rest_pos * SCALE` (`m`), `f_si = friction` (`N`).
  - Existing `motor_velocity` branch keeps Rapier's default `AccelerationBased` motor model unchanged.
  - For `!driven_by_train` joints with passive mechanics, use Rapier 0.36.1's `MotorModel::ForceBased` implicitly inside the PGS solver:
    1. If `k_si > 0.0 || c_si > 0.0`: configure the primary joint with `.motor_model(axis, MotorModel::ForceBased).set_motor(axis, rest_si, 0.0, k_si, c_si)`.
    2. If `f_si > 0.0`:
       - When `k_si == 0.0 && c_si == 0.0`: configure the primary joint with `.motor_model(axis, MotorModel::ForceBased).motor_velocity(axis, 0.0, MOTOR_DAMPING).motor_max_force(axis, f_si)`.
       - When `k_si > 0.0 || c_si > 0.0`: attach an **auxiliary** Rapier `ImpulseJoint` on the exact same `(parent, child)` body pair with `GenericJointBuilder::new(JointAxesMask::empty()).local_frame1(f1).local_frame2(f2).contacts_enabled(def.contacts).motor_model(axis, MotorModel::ForceBased).motor_velocity(axis, 0.0, MOTOR_DAMPING).motor_max_force(axis, f_si)`. Locking zero axes avoids over-constraint while letting Rapier's implicit solver enforce spring + damping + static/kinetic Coulomb friction simultaneously (including true stiction at rest and arbitrary 3D tumbling parent-child frames).
  - In `update_body_reach`: treat any link whose joint has `stiffness.is_some_and(|k| k > 0.0)` as driven (`f32::INFINITY` speculative reach), matching motorized links so spring-accelerated parts do not tunnel.
  - Passive `stiffness`, `damping`, `rest_pos`, and `friction` are preserved when `test.motors == Some(false)` (which clears only nonzero `motor_velocity`).
  - In `joint_setup_warnings`: if `driven_by_train` is true and a joint has `stiffness`, `damping`, `rest_pos`, or `friction` (e.g. coupled to a motorized/gear chain), emit a clear warning explaining that the drivetrain coupling/motorized chain overrides passive spring/damping/friction on that joint.
- **Custom Gravity Vector (`SimTestDef`, `PhysicsSceneDef`, `SimResolvedInfo`, `anvil-app`):**
  - Add `#[serde(default, skip_serializing_if = "Option::is_none")] pub gravity_mps2: Option<[f32; 3]>` (with `///` doc comment) on `SimTestDef` and `PhysicsSceneDef`, forwarded in `PhysicsSceneDef::to_sim_test()`.
  - Add `SimTestDef::has_gravity(&self) -> bool` returning `self.gravity && self.gravity_mps2 != Some([0.0; 3])`.
  - Add `#[serde(default = "default_gravity_mps2")] pub gravity_mps2: [f32; 3]` (`[0.0, 0.0, -9.81]`) on `SimResolvedInfo` (no `skip_serializing_if`, always serialized, documented in `api_reference.md` under `### Test results and \`check\`` before `.scene(`).
  - In `anvil-cad/src/assembly.rs` (`add_test` & `add_scene`): inspect raw `o.get("gravity")?`:
    - `None` => `gravity: true, gravity_mps2: None`
    - `bool` => `gravity: b, gravity_mps2: None`
    - 3-number finite array `[gx, gy, gz]` => if `[gx, gy, gz] == [0.0; 3]`, normalize to `gravity: false, gravity_mps2: None`; else `gravity: true, gravity_mps2: Some([gx, gy, gz])`.
    - Any other type => error explaining `gravity` must be a boolean or `[gx, gy, gz]` vector in `m/s²`.
  - In `anvil-sim/src/physics.rs` (`Plan::new` & `build_world`):
    - Validate `test.gravity_mps2` components are finite.
    - Compute `gravity_vec = if !test.gravity { Vector::ZERO } else { test.gravity_mps2.map(vector).unwrap_or(GRAVITY) }` in `Plan::new`, store `gravity: Vector` on `Plan`, populate `resolved.gravity_mps2 = gravity_vec.to_array()`, and pass `gravity: plan.gravity` into `PhysicsWorld`.
  - In `anvil-app` (`app.rs`, `panels.rs`, `panels/dock.rs`):
    - Use `test.has_gravity()` for the Zero-G pill, Gravity toggle, and `preferred_interactive_test_idx`.
    - In `current_sim_test()`: when `sim_gravity_override == Some(true)` and `test.gravity_mps2 == Some([0.0; 3])`, clear `test.gravity_mps2 = None` so enabling gravity always turns on Earth gravity instead of staying zero.
    - Update the Gravity toggle hover text in `panels.rs` to reflect custom gravity vectors cleanly.

### 2.3 Collider Preservation & Exact Prop Colliders (`anvil-cad`)

- **Unify compound hull limit (`geom.rs`, `gears.rs`, `assembly.rs`):**
  - Export `pub const MAX_COLLIDER_HULLS: usize = 4096;` in `geom.rs`, replacing `MAX_COMPOUND_UNION_HULLS = 512` and `gears.rs`'s duplicate private constant across `union_compound_collider`, `append_collider_solid`, and `gears.rs`.
- **Rack & gear tooth keepout (`geom.rs`, `gears.rs`):**
  - Generalize `GearZone` into `pub(crate) enum ToothKeepout { Radial(GearZone), Linear(RackZone) }` stored as `keepout: Option<ToothKeepout>` on `Solid` (transformed rigidly by similarity maps).
  - `RackZone` stores `{ origin: DVec3, y_axis: DVec3, z_axis: DVec3, root_y: f64, half_thickness: f64 }` attached during `gears::rack(&spec)` construction (`origin = DVec3::ZERO`, `y_axis = DVec3::Y`, `z_axis = DVec3::Z`, `root_y = -1.25 * module - clearance`, `half_thickness = 0.5 * thickness`).
  - `RackZone::is_safe_cutter(solid)` / `is_safe_attachment(solid)`: returns `true` when `solid.is_empty()`, OR all vertices lie strictly below the tooth roots (`(p - origin).dot(y_axis) < root_y - GEAR_ZONE_EPS`), OR all vertices lie on the **same** side outside axial thickness (`all((p - origin).dot(z_axis) >= limit) || all((p - origin).dot(z_axis) <= -limit)` where `limit = half_thickness - GEAR_ZONE_EPS`, matching `GearZone::is_outside_thickness`).
  - In `Solid::union_all`: track `keepout` independently of `gear` (if exactly one operand has `keepout.is_some()` — or `gear.is_some()` — and all other operands satisfy `keepout.is_safe_attachment(other)`, preserve `keepout` and `gear`; otherwise drop both).
- **`subtract_all` & `intersect` (`geom.rs`):**
  - In `subtract_all`:
    - If all cutters are empty or have AABBs disjoint from `self`'s bounds, preserve `(self.collider_hint, self.gear, self.keepout)` unconditionally.
    - Else if `keepout` exists and all non-disjoint cutters satisfy `is_safe_cutter`, preserve `(self.collider_hint, self.gear, keepout)`.
    - Else if the resulting `manifold` is convex (`result.is_convex()`), set `collider_hint = Some(ColliderHint::ConvexHull)`, `gear = None`, `keepout = None`.
    - Else drop to `(None, None, None)`.
  - In `intersect(&self, other)`:
    - Always drop `gear: None, keepout: None` (note: intersecting a gear can clip teeth/thickness, so an intersected gear requires an explicit `gear_ratio` if coupled in a gear joint).
    - If `!manifold.is_empty()` and both `self.is_convex()` and `other.is_convex()`, set `collider_hint = Some(ColliderHint::ConvexHull)`; otherwise `None`.
  - Update `geom.rs::tests::booleans_have_the_expected_volume_and_collider_behavior` to reflect convex preservation on convex results and `MAX_COLLIDER_HULLS`.
- **Exact colliders on `props.aaBattery()` and `props.m3Bolt()` (`bindings.rs`):**
  - `prop_aa_battery()`: `Solid::union_all(&[body, terminal])` with `body = cylinder(7.25, 49.0)` and `terminal = cylinder(2.75, 2.0).translate(0, 0, 48.5)` -> exact `Ø14.5 × 50.5 mm` geometry and 2-hull `ColliderHint::CompoundConvex`.
  - `prop_m3_bolt(length_mm)`: `Solid::union_all(&[shank, head])` with `shank = cylinder(1.5, length_mm + 0.5)` and `head = cylinder(2.75, 3.0).translate(0, 0, length_mm)` -> exact geometry and 2-hull `ColliderHint::CompoundConvex` unconditionally for any `length_mm > 0`.

### 2.4 MCP Parity & Multi-Part Imports (`anvil-core`, `anvil-cad`, `anvil-mcp`)

- **Fair per-pair interference summary (`crates/anvil-mcp/src/summary.rs`):**
  - In `summary::simulation(result)`:
    - Canonicalize each event's pair as `(min(part_a, part_b), max(part_a, part_b))`.
    - Build `interference_by_pair` (always included; `[]` when empty), sorted by `(min_signed_distance_mm asc, part_a asc, part_b asc)`: `{ part_a, part_b, count, min_signed_distance_mm, first_time_s, worst_time_s, last_time_s }` (breaking ties on `worst_time_s` by earliest `time_s`).
    - For `interference_events` (capped at `MAX_EVENTS = 20`): first pick the single worst event (smallest `signed_distance_mm`, tie-break earliest `time_s`) per distinct canonical pair (in `interference_by_pair` order, up to 20), then fill remaining slots up to 20 with the next deepest unselected events globally (tie-break earliest `time_s`), then sort chronologically by `time_s`.
- **`steps` selector on `get_build_guide` (`crates/anvil-mcp/src/{requests.rs,images.rs,server.rs}`):**
  - Add `/// ...` documented `pub steps: Option<Vec<usize>>` to `GetBuildGuideRequest`: 1-based step indices in `1..=total_steps`, at most 8 unique entries, rendered in caller order (`steps_shown` echoes caller order; full `steps` JSON list and `markdown` are unchanged).
  - Validate static constraints (non-empty, `<= 8`, `>= 1`, no duplicates) up front in `get_build_guide` BEFORE `render_plan` and `save_markdown_to`, and validate `idx <= total_steps` right after `assembly.effective_build_steps()` (returning an MCP tool error directly even if `render_steps: false` or `total_steps == 0`).
- **Transient `params` on inspection & export tools (`crates/anvil-mcp/src/{requests.rs,server.rs}`):**
  - Add `/// ...` documented `pub params: Option<ParamOverrides>` to `MeasureRequest`, `AnalyzePrintabilityRequest`, `RenderViewsRequest`, `ExportModelRequest`, and `GetBuildGuideRequest`.
  - Reuse `design.evaluate_for_case_params(&params)`:
    - `measure` & `export_model`: evaluate on staged copy when `params` is `Some`, emit `params_applied` + clamp warnings via `staged.insert_fields(&mut fields)`.
    - `analyze_printability` & `get_build_guide`: evaluate on staged copy when `params` is `Some`, emit `params_applied` + warnings, and skip GUI bridge sync (`"bridge_synced": false`) when `staged.params_changed` is `true`.
    - `render_views`: handle both `scene_name: Some(name)` (merge `request.params` on top of `scene.params`, adjust missing-scene error wording when `request.params` was merged) and `scene_name: None` (stage `request.params` when `Some`), emit `params_applied` + warnings, and skip GUI bridge sync when `params_changed` is `true`.
- **`console` log capture on script success (`anvil-core`, `anvil-cad`, `anvil-mcp`):**
  - Add `#[serde(default, skip_serializing_if = "Vec::is_empty")] pub console: Vec<String>` on `Assembly`.
  - In `anvil-cad/src/runtime.rs::run`: move `host.console.take()` into `assembly.console` before returning (inheriting the 20-line / 2048-byte capture limits).
  - In `anvil-mcp/src/summary.rs::assembly`: when `!assembly.console.is_empty()`, include `"console": assembly.console` (automatically surfaced by `set_script`, `load_script_file`, `update_params`, and `get_state`).
- **`importStl(path, opts?)`, `import3mf(path, opts?)`, and `import3mfParts(path, opts?)` (`anvil-cad`):**
  - Add `ImportOptions { pub scale: f64, pub weld_tol_mm: f64 }` with `Default { scale: 1.0, weld_tol_mm: 1e-5 }`, validated in JS opts `&["scale", "weld_tol_mm"]`:
    - `scale`: finite `> 0.0`.
    - `weld_tol_mm`: finite `1e-7..=1.0`.
  - In `MeshBuilder`: accept `coord_scale: f64` and `weld_tol_mm: f64`; compute `weld_scale = 1.0 / weld_tol_mm` and dynamic `max_coord = MAX_COORD_ABS.min(4.5e18 * weld_tol_mm)`, validating finite scaled coordinates against `max_coord` BEFORE casting to `i64` (preventing silent `i64` saturation).
  - For STL: pass `coord_scale = opts.scale` into `MeshBuilder`.
  - For 3MF: pass `total_scale = unit_scale * opts.scale` into `parse_3mf_model_xml` so BOTH `<vertex>` coordinates and `<component>`/`<item>` `transform` translations scale consistently, keeping `MeshBuilder`'s `coord_scale = 1.0`.
  - Parse `<object name="...">` into `Object3mf.name: Option<String>` in `import.rs`.
  - Add `pub fn import_3mf_parts(path: &str, opts: &ImportOptions, exec: &ExecutionContext) -> Result<Vec<(String, Solid)>>`:
    - Group sub-solids per build item (skipping empty items, erroring if 0 non-empty parts produced), unioning an item's own sub-components into one `Solid`, enforcing cumulative `geom::MAX_TRIANGLES`.
    - Assign unique names using a `HashSet<String>`: base name is trimmed `<object name="...">` if non-empty else `format!("object_{id}")`, appending `_2`, `_3`, … until unused.
    - `import_3mf` delegates to `import_3mf_parts` and unions the parts.
  - Expose in `bindings.rs` (respecting `allow_file_imports` and `Host::track_triangles`):
    - `importStl(path, opts?)`
    - `import3mf(path, opts?)`
    - `import3mfParts(path, opts?)` -> JS array of `{ name, solid }` objects.
- **Docs & schema tests:**
  - `crates/anvil-cad/src/api_reference.md`: document custom `material` objects, joint `stiffness`/`damping`/`rest_pos`/`friction`, `gravity: [gx, gy, gz]`, `resolved.gravity_mps2` (inside `### Test results and \`check\`` before `.scene(`), `importStl`/`import3mf` opts, and `import3mfParts`.
  - `crates/anvil-cad/tests/evaluate.rs`: add `"import3mfParts"` to the `builtins` list in `reference_documents_every_function_and_its_example_runs`.
  - `crates/anvil-cad/src/assembly.rs`: update `.joint(...)` usage signature.
  - `crates/anvil-mcp/src/workflow.md` and tool descriptions: document transient `params`, `steps` selector, `interference_by_pair`, and `console` output (noting the 20-line/2048-byte cap).

---

## 3. Test Plan

1. **`anvil-core`:**
   - Custom `Material` serde round-trip (`yield_strength_mpa`, `layer_yield_ratio`), `JointDef` spring/damping/rest_pos/friction round-trip, `SimTestDef` & `PhysicsSceneDef` `gravity_mps2` round-trip (`to_sim_test` forwarding + `has_gravity`), `SimResolvedInfo.gravity_mps2`, `Assembly.console` skip-when-empty.
2. **`anvil-cad`:**
   - Custom material object parsing (with `base`, standalone custom, renamed `base` retaining yield/ratio, empty name / invalid bounds / wrong types rejected).
   - Joint `stiffness`/`damping`/`rest_pos`/`friction` parsing & rejection on non-revolute/prismatic, negative values, `rest_pos` without `stiffness`, and `motor_velocity` + passive mechanics conflict.
   - `gravity: [0, -9.81, 0]`, `gravity: [0, 0, 0]` (normalized to `false`/`None`), `gravity: false`, and wrong-type rejection on `.test()` and `.scene()`.
   - Rack base-bar hole subtraction & union preserve `CompoundConvex` (while tooth-spanning cutter drops it), gear+boss union past 512 hulls up to 4096 works, `intersect` drops `gear` and preserves `ConvexHull` for convex×convex, `props.aaBattery()` and `props.m3Bolt()` report `collider_kind == "compound_convex"`.
   - `console.log(...)` captured on `Assembly.console` on success.
   - `importStl` with `{ scale: 25.4, weld_tol_mm: 1e-3 }`, quantization overflow guard at `weld_tol_mm: 1e-7`, and `import3mfParts` returning uniquely named scaled/transformed solids from a multi-part 3MF archive.
3. **`anvil-sim`:**
   - Revolute spring (`stiffness`, `damping`, `rest_pos`) pulls displaced arm toward `rest_pos` and settles.
   - Prismatic spring + passive `friction` joint holds static load below friction threshold (true stiction, no creep!) and slides above threshold, remaining active when `motors: Some(false)`.
   - Custom `gravity_mps2: [0, 9.81, 0]` accelerates a free body along `+Y` and reports `resolved.gravity_mps2`.
   - Custom `Material` (`yield_strength_mpa`, `layer_yield_ratio`, `youngs_modulus_mpa`, `friction`) affects stress safety factors, deflection, and sliding physics.
4. **`anvil-mcp`:**
   - `summary::simulation` guarantees every interfering pair appears in `interference_events` and populates `interference_by_pair` with canonical ordering and tie-breaks.
   - `get_build_guide` with `steps: [2, 3]` renders only those steps (`steps_shown: [2, 3]`) and rejects invalid/duplicate/empty/out-of-range `steps` even when `render_steps: false`.
   - Transient `params` works on `measure`, `analyze_printability`, `render_views` (both standalone and layered on `scene_name`), `export_model`, and `get_build_guide`, leaving current design params untouched and reporting `params_applied` + clamp warnings.
   - `set_script` surfaces `"console"` array when the script calls `console.log(...)`.
   - `protocol.rs::every_tool_is_listed_with_a_schema` passes for all new schema fields.
