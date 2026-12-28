# Topic 4: CAD DSL Completeness & MCP Tool Parity

**Status:** Draft (pending spec review)
**Branch:** `topic/4-cad-dsl-and-mcp-parity`
**Scope:** `anvil-core`, `anvil-cad`, `anvil-sim`, `anvil-mcp` (plus minor `anvil-app` field wiring)

## 1. Goal

Close the remaining modeling, simulation-authoring, and MCP workflow gaps discovered in the engine audit:

1. **Custom materials on `.part()` / `.payload()`:** Accept a custom material object (inheriting optional preset defaults via `base`) with custom `density_g_cm3`, `friction`, `restitution`, `youngs_modulus_mpa`, `yield_strength_mpa`, and `layer_yield_ratio`.
2. **Joint springs, damping, passive friction & arbitrary gravity vectors:** Support `stiffness`, `damping`, `rest_pos`, and `friction` on `revolute` and `prismatic` joints, and allow `gravity: [gx, gy, gz]` (`m/s²`) on `.test()` and `.scene()`.
3. **Exact collider preservation & prop colliders:** Unify compound hull caps (`4096`), preserve exact colliders across rack base-bar subtractions and convex-×-convex intersections (dropping stale `GearMeta` on `intersect`), and give `props.aaBattery()` and `props.m3Bolt()` exact `CompoundConvex` colliders.
4. **MCP parity & ergonomic inspection:**
   - Fair per-pair interference representation + `interference_by_pair` summary instead of global 20-event crowding.
   - `steps` selector (`1`-based indices) on `get_build_guide` so assemblies with > 8 steps can inspect any subset.
   - Transient `params` overrides on `measure`, `analyze_printability`, `render_views`, `export_model`, and `get_build_guide` (matching `run_simulation` and `analyze_stress`).
   - Surface `console.log` output on script success (not only on error).
   - `importStl(path, opts?)` / `import3mf(path, opts?)` options (`scale`, `weld_tol_mm`) and multi-part `import3mfParts(path, opts?)`.

---

## 2. Detailed Design

### 2.1 Custom Materials (`anvil-core`, `anvil-cad`)

- **`crates/anvil-core/src/types.rs` (`Material`):**
  - Add two optional override fields:
    - `#[serde(default, skip_serializing_if = "Option::is_none")] pub yield_strength_mpa: Option<f32>`
    - `#[serde(default, skip_serializing_if = "Option::is_none")] pub layer_yield_ratio: Option<f32>`
  - Extract helper `preset_yield_mpa(name: &str) -> f32` and `preset_layer_yield_ratio(name: &str) -> f32`.
  - `Material::yield_strength_mpa(&self) -> f32`: returns `self.yield_strength_mpa.unwrap_or_else(|| preset_yield_mpa(&self.name))`.
  - `Material::layer_yield_strength_mpa(&self) -> f32`: returns `self.yield_strength_mpa() * self.layer_yield_ratio.unwrap_or_else(|| preset_layer_yield_ratio(&self.name))`.
- **`crates/anvil-cad/src/assembly.rs` (`parse_material` in `add_part`):**
  - `material` option accepts either:
    - A preset string (`"PLA"`, `"PETG"`, `"ABS"`, `"ASA"`, `"TPU"`, `"rubber"`, `"silicone"`, `"aluminum"`, `"steel"`), or
    - An object with keys `["base", "name", "density_g_cm3", "friction", "restitution", "youngs_modulus_mpa", "yield_strength_mpa", "layer_yield_ratio"]`:
      - Start from `base` (if present, `Material::try_preset(base)` — unknown `base` is rejected), else `Material::default()`.
      - Capture `base_yield = mat.yield_strength_mpa()` and `base_ratio = preset_layer_yield_ratio(&mat.name)` before changing `mat.name` so renaming a custom material based on e.g. `"Aluminum"` retains Aluminum's yield and isotropic ratio unless overridden.
      - Set `mat.name`: explicit non-empty `name` if provided, else keep `base`'s name if `base` was given, else `"Custom"`.
      - Validate overrides:
        - `density_g_cm3`: positive finite `f32` (`f32_positive`)
        - `friction`: non-negative finite `f32` (`f32_non_neg`)
        - `restitution`: finite `0.0..=1.0`
        - `youngs_modulus_mpa`: positive finite `f32` (`f32_positive`)
        - `yield_strength_mpa`: positive finite `f32` (`f32_positive`) -> `Some(v)` (else `Some(base_yield)` if `name` changed)
        - `layer_yield_ratio`: finite `> 0.0 && <= 1.0` (`f32_positive` + `<= 1.0`) -> `Some(v)` (else `Some(base_ratio)` if `name` changed)
- **`anvil-sim`:** Stress solver already reads `part.material.youngs_modulus_mpa`, `part.material.yield_strength_mpa()`, and `part.material.layer_yield_strength_mpa()`, and physics reads `part.material.friction`, `restitution`, and `effective_density_g_cm3(...)`, so custom materials work automatically across mass, physics, and stress!

### 2.2 Joint Springs, Damping, Friction & Custom Gravity Vector (`anvil-core`, `anvil-cad`, `anvil-sim`)

- **`crates/anvil-core/src/types.rs` (`JointDef`):**
  - Add optional passive mechanical fields (all `#[serde(default, skip_serializing_if = "Option::is_none")]`):
    - `pub stiffness: Option<f32>` — spring constant (`N·m/rad` for `revolute`, `N/mm` for `prismatic`, `>= 0.0`).
    - `pub damping: Option<f32>` — viscous damping (`N·m·s/rad` for `revolute`, `N·s/mm` for `prismatic`, `>= 0.0`).
    - `pub rest_pos: Option<f32>` — spring rest coordinate relative to initial pose (`rad` for `revolute`, `mm` for `prismatic`, default `0.0` when `stiffness` is set).
    - `pub friction: Option<f32>` — Coulomb dry friction torque (`N·m` for `revolute`) or force (`N` for `prismatic`, `>= 0.0`).
- **Validation (`anvil-cad/src/assembly.rs` & `anvil-sim/src/physics.rs`):**
  - Reject `stiffness`, `damping`, `rest_pos`, or `friction` on any joint kind other than `Revolute` or `Prismatic`.
  - Reject negative or non-finite `stiffness`, `damping`, `friction`; reject non-finite `rest_pos`.
  - Reject `rest_pos` without `stiffness > 0` (to catch typos where a user sets `rest_pos` expecting a spring without giving `stiffness`).
  - Reject combining `motor_velocity` with `stiffness`, `damping`, or `rest_pos` on the same joint (ambiguous drive vs. passive spring on one Rapier joint axis).
- **Simulation (`crates/anvil-sim/src/physics.rs`):**
  - Unit conversion to SI:
    - `Revolute`: `k_si = stiffness`, `c_si = damping`, `rest_si = rest_pos`, `f_si = friction`.
    - `Prismatic`: `k_si = stiffness * 1000.0` (`N/m`), `c_si = damping * 1000.0` (`N·s/m`), `rest_si = rest_pos * SCALE` (`m`), `f_si = friction` (`N`).
  - In `rapier_joint(plan, link, driven_by_train)`:
    - If `Motor::of(def)` is `Some` and `!driven_by_train`: keep existing velocity motor setup.
    - Else if `!driven_by_train` and `(stiffness > 0 || damping > 0)`:
      - Configure Rapier implicit `MotorModel::ForceBased` spring-damper:
        `.motor_model(axis, MotorModel::ForceBased).motor(axis, rest_si, 0.0, k_si, c_si)`.
      - Note: if `friction` is ALSO set on this spring joint, do NOT clamp the spring force with `motor_max_force`; instead apply passive Coulomb friction in `substep` along the joint axis (see below).
    - Else if `!driven_by_train` and `friction > 0`:
      - Configure Rapier implicit dry-friction brake:
        `.motor_model(axis, MotorModel::ForceBased).motor_velocity(axis, 0.0, MOTOR_DAMPING).motor_max_force(axis, f_si)`.
  - In `substep`: for any non-train-driven `Revolute`/`Prismatic` joint that has BOTH `(stiffness/damping or motor_velocity)` AND `friction > 0.0`, apply equal-and-opposite Coulomb friction torque/force along the world joint axis opposing relative angular/linear velocity, clamped so friction never reverses the relative velocity in one substep (`|impulse| <= m_eff * |v_rel|`).
  - Passive `stiffness`, `damping`, `rest_pos`, and `friction` are preserved when `test.motors == Some(false)` (only `motor_velocity` is disabled by `motors: false`).
  - If `driven_by_train` is true and a joint has `stiffness`/`damping`/`friction`, emit a clear setup warning in `joint_setup_warnings` that kinematic drivetrain coupling overrides passive spring/friction on that joint (unless `contact_mode: "full_contact"`).
- **Custom Gravity Vector (`SimTestDef`, `PhysicsSceneDef`, `SimResolvedInfo`):**
  - Add `#[serde(default, skip_serializing_if = "Option::is_none")] pub gravity_mps2: Option<[f32; 3]>` on `SimTestDef` and `PhysicsSceneDef` (forwarded in `PhysicsSceneDef::to_sim_test()`).
  - Add `#[serde(default)] pub gravity_mps2: [f32; 3]` on `SimResolvedInfo` (no `skip_serializing_if`, so QuickJS `STRICT_INPUTS` always sees `res.resolved.gravity_mps2`).
  - In `anvil-cad/src/assembly.rs` (`add_test` & `add_scene`):
    - Accept `gravity` as either `boolean` (`true` => `gravity: true, gravity_mps2: None`; `false` => `gravity: false, gravity_mps2: None`) or `[gx, gy, gz]` (`f32` finite vector => `gravity_mps2: Some(v)`, `gravity: v != [0.0; 3]`).
  - In `anvil-sim/src/physics.rs`:
    - Validate `test.gravity_mps2` has all finite components.
    - Resolve `gravity_vec = if !plan.test.gravity { Vector::ZERO } else { plan.test.gravity_mps2.map(vector).unwrap_or(GRAVITY) }`.
    - Populate `resolved.gravity_mps2 = gravity_vec.to_array()` and pass `gravity: gravity_vec` into `PhysicsWorld`.

### 2.3 Collider Preservation & Exact Prop Colliders (`anvil-cad`)

- **Unify compound hull limit (`geom.rs`, `gears.rs`, `assembly.rs`):**
  - Define `pub const MAX_COLLIDER_HULLS: usize = 4096;` in `geom.rs`, removing `MAX_COMPOUND_UNION_HULLS = 512` and `gears.rs`'s duplicate private constant so `union_compound_collider`, `append_collider_solid`, and `gears.rs` all share `MAX_COLLIDER_HULLS = 4096`.
- **Rack keepout zone (`geom.rs`, `gears.rs`):**
  - Generalize `GearZone` into `pub(crate) enum ToothKeepout { Radial(GearZone), Linear(RackZone) }` where `RackZone` stores `{ origin: DVec3, y_axis: DVec3, z_axis: DVec3, root_y: f64, half_thickness: f64 }` in the rack's current coordinates (transformed rigidly by similarity maps).
  - `RackZone::is_safe_cutter(solid)` returns true when all vertices of `solid` lie strictly below the tooth roots (`(p - origin).dot(y_axis) < root_y - GEAR_ZONE_EPS`) or outside axial thickness (`|(p - origin).dot(z_axis)| >= half_thickness - GEAR_ZONE_EPS`), so drilling mounting holes in a rack's base bar preserves its exact per-tooth `CompoundConvex` collider!
  - `RackZone::is_safe_attachment(solid)` uses the same check for `union_all`.
- **Non-gear `subtract_all` & `intersect` (`geom.rs`):**
  - In `subtract_all`:
    - If all cutters are empty or have AABBs disjoint from `self`'s bounds, preserve `(self.collider_hint, self.gear, self.keepout)` unconditionally (works for ANY solid, not just gears!).
    - Else if `keepout` says all cutters stay clear of teeth (`is_safe_cutter`), preserve `(self.collider_hint, self.gear, keepout)`.
    - Else if the resulting `manifold` is convex (`result.is_convex()`), set `collider_hint = Some(ColliderHint::ConvexHull)`, `gear = None`, `keepout = None`.
    - Else drop to `(None, None, None)` (`AutoVhacd`).
  - In `intersect(&self, other)`:
    - Always drop `gear: None, keepout: None` (intersecting can slice off teeth or alter gear thickness).
    - If `!manifold.is_empty()` and both `self.is_convex()` and `other.is_convex()`, set `collider_hint = Some(ColliderHint::ConvexHull)` (intersection of convex sets is convex); otherwise `None`.
- **Exact colliders on `props.aaBattery()` and `props.m3Bolt()` (`bindings.rs`):**
  - `prop_aa_battery()`: union body cylinder (`r = 7.25, h = 49.0`) with positive terminal button (`r = 2.75, h = 2.0` translated to `z = 48.5`, overlapping cleanly into the body by 0.5 mm). Produces exact `Ø14.5 × 50.5 mm` geometry and automatic `ColliderHint::CompoundConvex` (2 convex hulls).
  - `prop_m3_bolt(length_mm)`: union shank cylinder (`r = 1.5, h = length_mm + 0.5`) with cap head (`r = 2.75, h = 3.0` translated to `z = length_mm`, overlapping by 0.5 mm; clamp overlap to `length_mm.min(0.5)` when `length_mm < 0.5`). Produces exact geometry and automatic `ColliderHint::CompoundConvex` (2 convex hulls).

### 2.4 MCP Parity & Multi-Part Imports (`anvil-core`, `anvil-cad`, `anvil-mcp`)

- **Fair per-pair interference summary (`crates/anvil-mcp/src/summary.rs`):**
  - In `summary::simulation(result)`:
    - Group `result.interference_events` by canonical pair `(part_a, part_b)` to build `interference_by_pair`: sorted by `min_signed_distance_mm` ascending, each entry containing `{ part_a, part_b, count, min_signed_distance_mm, first_time_s, worst_time_s, last_time_s }`.
    - For `interference_events` (still capped at `MAX_EVENTS = 20`): first pick the single worst (deepest) event from each distinct pair (ordered by `min_signed_distance_mm`, up to 20), then fill any remaining slots up to 20 with the next deepest unselected events across all pairs, then sort the final list chronologically by `time_s`.
- **`steps` selector on `get_build_guide` (`crates/anvil-mcp/src/{requests.rs,images.rs,server.rs}`):**
  - Add `pub steps: Option<Vec<usize>>` to `GetBuildGuideRequest` (1-based step numbers, 1..=8 unique valid indices).
  - Validate against `steps.len()` in `BuildStepsPlan::render` (or before rendering): reject empty list, > 8 entries, duplicates, `0`, or `> total_steps`.
  - When `steps` is `Some(indices)`, render those exact steps in the caller's order instead of `spread(...)`.
- **Transient `params` on inspection & export tools (`crates/anvil-mcp/src/{requests.rs,server.rs}`):**
  - Add `pub params: Option<ParamOverrides>` to `MeasureRequest`, `AnalyzePrintabilityRequest`, `RenderViewsRequest`, `ExportModelRequest`, and `GetBuildGuideRequest`.
  - Use `design.evaluate_for_case_params(&params)`:
    - `measure` & `export_model`: evaluate on staged copy if `params` is `Some`, call `staged.insert_fields(&mut fields)` when `params` was given.
    - `analyze_printability` & `get_build_guide`: evaluate on staged copy if `params` is `Some`, emit `params_applied` + warnings, and skip GUI bridge sync (`"bridge_synced": false`) when `staged.params_changed` is `true` (matching `run_simulation` and `analyze_stress`).
    - `render_views`: merge `scene.params` (if `scene_name` is set) with `request.params` (request overrides scene), evaluate once via `design.evaluate_for_case_params(&merged)`, emit `params_applied` + warnings, and skip GUI bridge sync when `params_changed` is `true`.
- **`console` log capture on script success (`anvil-core`, `anvil-cad`, `anvil-mcp`):**
  - Add `#[serde(default, skip_serializing_if = "Vec::is_empty")] pub console: Vec<String>` on `Assembly`.
  - In `anvil-cad/src/runtime.rs::run`: before returning `Ok(assembly)`, move `host.console.take()` into `assembly.console`.
  - In `anvil-mcp/src/summary.rs::assembly`: when `!assembly.console.is_empty()`, include `"console": assembly.console` in the returned JSON object (automatically surfaced by `set_script`, `load_script_file`, `update_params`, and `get_state`).
- **`importStl(path, opts?)`, `import3mf(path, opts?)`, and `import3mfParts(path, opts?)` (`anvil-cad`):**
  - Add `ImportOptions { pub scale: f64, pub weld_tol_mm: f64 }` with `Default` `{ scale: 1.0, weld_tol_mm: 1e-5 }`:
    - `scale`: finite, `> 0.0`.
    - `weld_tol_mm`: finite, `1e-7..=1.0`.
  - Update `MeshBuilder` to take `weld_tol_mm` (computing `weld_scale = 1.0 / weld_tol_mm`) and multiply input coordinates by `scale`.
  - Parse `<object name="...">` into `Object3mf.name: Option<String>` in `import.rs`.
  - Add `pub fn import_3mf_parts(path: &str, opts: &ImportOptions, exec: &ExecutionContext) -> Result<Vec<(String, Solid)>>`:
    - Each build item (or fallback model object) produces one `(name, Solid)` entry; if a build item's object has sub-components, union its own sub-solids into that item's `Solid`.
    - Name comes from `<object name="...">` (trimmed, if non-empty), else `"object_<id>"`; duplicate names are disambiguated as `<name>_2`, `<name>_3`, etc.
    - `import_3mf` delegates to `import_3mf_parts` and unions the resulting solids (zero duplicated archive/XML logic!).
  - Expose in `bindings.rs`:
    - `importStl(path, opts?)`
    - `import3mf(path, opts?)`
    - `import3mfParts(path, opts?)` -> JS array of `{ name, solid }` objects (respecting `allow_file_imports`, triangle limits, and `api_reference.md`).
- **Docs updates:**
  - Update `crates/anvil-cad/src/api_reference.md` (custom material objects, joint `stiffness`/`damping`/`rest_pos`/`friction`, `gravity: [gx, gy, gz]`, `importStl`/`import3mf` options, `import3mfParts`).
  - Update `crates/anvil-mcp/src/workflow.md` and tool descriptions (`measure`, `analyze_printability`, `render_views`, `export_model`, `get_build_guide`, `run_simulation`, `set_script`).

---

## 3. Test Plan

1. **`anvil-core`:**
   - Custom `Material` serde round-trip (`yield_strength_mpa`, `layer_yield_ratio`), `JointDef` spring/damping/rest_pos/friction round-trip, `SimTestDef` & `PhysicsSceneDef` `gravity_mps2` round-trip, `Assembly.console` skip-when-empty.
2. **`anvil-cad`:**
   - Custom material object parsing (with `base`, standalone custom, renamed `base` retaining base yield/ratio, invalid bounds rejected).
   - Joint `stiffness`/`damping`/`rest_pos`/`friction` parsing & rejection on non-revolute/prismatic, negative values, `rest_pos` without `stiffness`, and `motor_velocity` + `stiffness` conflict.
   - `gravity: [0, -9.81, 0]` and `gravity: false` on `.test()` and `.scene()`.
   - Rack base-bar hole subtraction preserves `CompoundConvex`, gear+boss union past 512 hulls up to 4096 works, `intersect` drops `gear` and preserves `ConvexHull` for convex×convex, `props.aaBattery()` and `props.m3Bolt()` report `collider_kind == "compound_convex"`.
   - `console.log(...)` captured on `Assembly.console` on success.
   - `importStl` with `{ scale: 25.4, weld_tol_mm: 1e-3 }` and `import3mfParts` returning named separate solids from a multi-part 3MF archive.
3. **`anvil-sim`:**
   - Revolute spring (`stiffness`, `damping`, `rest_pos`) pulls displaced arm toward `rest_pos` and settles.
   - Prismatic spring + passive `friction` joint resists small push below friction threshold and moves above it, remaining active when `motors: Some(false)`.
   - Custom `gravity_mps2: [0, 9.81, 0]` accelerates a free body along `+Y` and reports `resolved.gravity_mps2`.
   - Custom `Material` (`yield_strength_mpa`, `layer_yield_ratio`, `youngs_modulus_mpa`, `friction`) affects stress safety factors, deflection, and sliding physics.
4. **`anvil-mcp`:**
   - `summary::simulation` guarantees every interfering pair appears in `interference_events` and populates `interference_by_pair`.
   - `get_build_guide` with `steps: [2, 3]` renders only those steps (`steps_shown: [2, 3]`) and rejects invalid/duplicate/empty `steps`.
   - Transient `params` works on `measure`, `analyze_printability`, `render_views` (including layered on `scene_name`), `export_model`, and `get_build_guide`, leaving current design params untouched and reporting `params_applied` + clamp warnings.
   - `set_script` surfaces `"console"` array when the script calls `console.log(...)`.
