# Working with Anvil

Anvil turns a JavaScript script into watertight, printable parts, then lets you look at them,
measure them, check them for 3D printing, analyze structural stress, simulate them, generate build
guides and export them. The server holds one design at a time, and every tool works on that design.

1. `set_script` evaluates a complete script and makes it the current design. An error leaves the
   previous design in place and names the script line. `load_script_file` does the same for a file.
   Any `console.log(...)` output is surfaced in `"console"` (up to 20 lines / 2048 bytes per line).
   Scripts can import `.stl`/`.3mf` meshes via `importStl(path, { scale?, weld_tol_mm? })`,
   `import3mf(path, opts?)`, or multi-part `import3mfParts(path, opts?)`, define custom material
   objects on `.part()`/`.payload()`, and stage realistic reference objects via `props.phone()`,
   `props.aaBattery()`, `props.m3Bolt()`, `props.bearing608()`, etc. Part summaries include
   `collider_kind` — check that gears and racks keep `"compound_convex"` rather than falling back
   to `"auto_vhacd"` when testing tooth contact. `tests`, `scenes`, and `stress_cases` list what
   the script declares for verification, interactive Physics mode, and `analyze_stress`.
2. `render_views` shows the design. Look at every new shape before you rely on it. Use
   `orthographic: true` for distortion-free alignment checks, `section_plane` for internal features,
   `hidden_parts` and `part_opacity` (e.g. `{"outer_shell": 0.25}`) to see through surrounding
   parts, `explode_factor` for assemblies and `custom_camera` for close-ups.
   `scene_name` previews a `.scene()` in one call, with its staged `params`, its `view` and a grid
   if it has a `ground_plane`. Given `views`, `custom_camera` or `show_grid` take precedence.
   `render_views`, `measure`, `analyze_printability`, `get_build_guide`, and `export_model` also
   accept transient `params` overrides on a throwaway copy (reporting `params_applied` and leaving
   the loaded design untouched).
3. `measure` gives exact gaps, overlaps, sizes and masses, including `closest_point_a_mm`,
   `closest_point_b_mm`, and `relation` (`"fixed"`, `"coupled"`, `"jointed"`, or `"unrelated"`) on
   each clearance pair. `analyze_printability` checks overhangs, bridges, vertical wall thickness
   (`min_wall_estimate_mm` + `min_wall_point_mm`) separately from horizontal floor/roof thickness
   (`min_floor_estimate_mm`), bed fit (`fits_bed` / `layout_fits_bed`), and clearances, and shows
   the overhangs from below. Pass `print_mode: "in_place"` to evaluate a print-in-place assembly on
   one shared build plate, or `auto_orient: true` to orient each part onto its best print face
   first (as `export_model` does for `layout: "print"`).
4. `analyze_stress` estimates static bending/shear von Mises stress, FDM layer peel and interlayer
   shear (`max_layer_shear_mpa`), tip deflection (`max_deflection_mm`), and Euler buckling
   (`buckling_load_n` / `buckling_safety_factor` under axial compression) on a single part under a
   force vector, returning `method`, `confidence` (`"approximate"` or `"low"` when multi-member
   frames, disconnected shells, open meshes, or detached loads weaken beam-theory accuracy),
   `assumptions`, `support_source`, `load_source`, safety factors (checked against
   `min_safety_factor`, default `1.5`), and a 2-view FEA stress heatmap with a colorbar legend, a
   red force arrow, a green support pin and an amber ring at the peak.
   `stress_name` runs a `.stress()` case of the script, and any other field given with it replaces
   that of the case. Giving another `part` also drops the case's `point_mm` and `layer_normal`,
   which belong to the original part. Without arguments the first case runs. For a load of your own,
   give `part` and `force_n`. Set `layer_normal` when the part is not printed in its assembled
   orientation (or declare `print_up` on the part). Use `resolution` (`"fast"`, `"standard"`, or
   `"fine"`) to control cross-section and display mesh density, and `ghost_parts` / `hide_parts` to
   manage surrounding part visibility.
5. `run_simulation` runs a `.test()` of the script, or an `override_test`, and reports `status`
   (`"passed"`, `"failed"`, or `"completed"` when no explicit assertions were declared), neutral
   world and local per-part motion telemetry (`part_summaries`), `force_sweep` entries, `warnings`
   (such as stalled motors), `failures` (divergence, interference jams, `expect` bounds, and
   `check()` failures), `interference_by_pair` (per-pair counts, worst depth, and time span
   alongside fair per-pair `interference_events`), `pair_clearances` + `clearance_snapshots`,
   `resolved` (actual built colliders, ignored contact pairs, default motor limits, sweep push,
   ground Z, and `gravity_mps2`), and collisions with images of key moments. Use `contacts: true`
   on a mechanical joint when parent and child should physically collide (e.g. a lid hitting a
   backstop), passive `stiffness`/`damping`/`rest_pos`/`friction` on revolute/prismatic joints for
   return springs and friction hinges, `gravity: [gx, gy, gz]` for tilted/non-Earth gravity, and
   `allow_overlap` / `clearance_samples` on `.test()` to tune per-pair tolerances and sampling
   density. Add declarative `expect` bounds
   or a JS `check(res, params)` predicate in `.test()` (or as a JS function string such as
   `"(res, params) => ..."` in `override_test.check`) to verify mechanisms behave as intended — inside
   `check()`, parts are keyed by name in `res.parts` (whereas MCP JSON uses the `part_summaries`
   array), `res.sweep_force_n` identifies sweep entries (`null` on the main run), and
   `res.min_observed_clearance_mm` is `null` when clearance was not sampled.
   Tests, stress cases and scene previews with `params` use a copy of the design rebuilt with those
   values, and the result lists the values in effect as `params_applied`, with a warning for each
   one that was limited to the range of its parameter. The current design keeps its parameters, so
   when they differ the result is not shown in the Anvil window (`"bridge_synced": false`). Also
   declare curated `.scene()` presets (e.g., motorized kinematics vs. freehand full-contact cranking, or
   held-housing hinge play vs. desk balance) so the user gets dedicated one-click playgrounds in
   Physics mode separate from automated `.test()` checks, and check each with `render_views` and
   `scene_name`. `timeout_s` limits the wall-clock time of a run (default 30 s).
6. `get_build_guide` builds the printed parts list, hardware BOM (`asm.bom()`), ordered assembly
   steps (`asm.step()`, or auto-generated from topology), printable Markdown and a step-by-step
   visual assembly sheet. Pass `steps: [1, 2, ...]` (up to 8 1-based step numbers) to render a
   specific subset on multi-step assemblies, and set `step_progress` (0 to 1, e.g. 0.5) to see the
   parts on their way in, with dashed lines to where they seat.
7. `export_model` writes `.3mf` (separate named, colored parts) or `.stl` (one merged mesh). Pass
   `layout: "print"` (with optional `part_spacing_mm`, `auto_orient` default `true`, `bed_size_mm`,
   and `overhang_angle_deg`) to orient printable parts onto `Z = 0` (honouring `print_up`) and pack
   them side-by-side for direct slicing, reporting `packed_bounds_mm`.

Declare every dimension worth tuning with `param()`. `update_params` then changes it without
resending the script.

`open_window` opens an Anvil window with a live preview of the current design, and `close_window`
closes it. All other tools also work headless. When a design session starts with no window connected
(`"gui_connected": false` in `get_state`) and the user has not stated a preference, it is helpful to
ask whether they want a live preview window or to work headless.

If the user has the Anvil window open, changes appear there live and results say
`"bridge_synced": true`. When the user has pinned notes on the 3D model, active `user_annotations`
are automatically attached to tool responses (and returned by `get_state`), each with a part, a
point in mm and a text. Address them promptly and call `clear_annotations` once they are dealt with.
`get_state` with `pull_from_gui` adopts edits that the user made in the window. A window with a
design from outside this session is left unchanged: results then say `"bridge_synced": false` with a
`bridge_error`, and `open_window` opens a separate window.
