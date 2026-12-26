# Working with Anvil

Anvil turns a JavaScript script into watertight, printable parts, then lets you look at them,
measure them, check them for 3D printing, analyze structural stress, simulate them, generate build
guides and export them. The server holds one design at a time, and every tool works on that design.

1. `set_script` evaluates a complete script and makes it the current design. An error leaves the
   previous design in place and names the script line. `load_script_file` does the same for a file.
   Scripts can also import existing `.stl`/`.3mf` meshes via `importStl(path)` / `import3mf(path)`
   and stage realistic reference objects via `props.phone()`, `props.bearing608()`, etc. Part
   summaries include `collider_kind` — check that gears and racks keep `"compound_convex"` rather
   than falling back to `"auto_vhacd"` when testing tooth contact.
2. `render_views` shows the design. Look at every new shape before you rely on it. Use
   `orthographic: true` for distortion-free alignment checks, `section_plane` for internal features,
   `hidden_parts` and `part_opacity` (e.g. `{"outer_shell": 0.25}`) to see through surrounding
   parts, `explode_factor` for assemblies and `custom_camera` for close-ups.
3. `measure` gives exact gaps, overlaps, sizes and masses, including `closest_point_a_mm` and
   `closest_point_b_mm` on each clearance pair. `analyze_printability` checks overhangs, wall
   thickness (including `min_wall_point_mm` for the thinnest spot), bed fit and clearances, and
   shows the overhangs from below (multi-part assemblies are laid out flat so lower parts do not
   hide upper undersides).
4. `analyze_stress` estimates static bending/shear von Mises stress and FDM Z-layer-line peel risk
   on a single part under a force vector, returning safety factors and a 2-view FEA stress heatmap
   with a colorbar legend. Use `resolution` (`"fast"`, `"standard"`, or `"fine"`) to control
   cross-section and display mesh density, and `ghost_parts` / `hide_parts` to manage surrounding
   part visibility.
5. `run_simulation` runs a `.test()` of the script, or an `override_test`, and reports tipping,
   motion, `warnings` (such as stalled motors), `expectation_failures` and collisions with images of
   key moments. Add `expect` motion assertions in `.test()` to verify mechanisms move as intended.
6. `get_build_guide` builds the printed parts list, hardware BOM (`asm.bom()`), ordered assembly
   steps (`asm.step()`, or auto-generated from topology), printable Markdown and a step-by-step
   visual assembly sheet.
7. `export_model` writes `.3mf` (separate named, colored parts) or `.stl` (one merged mesh). Pass
   `layout: "print"` (with optional `part_spacing_mm` and `auto_orient`, default `true`) to
   auto-orient printable parts flat onto `Z = 0` and pack them side-by-side for direct slicing.

Declare every dimension worth tuning with `param()`. `update_params` then changes it without
resending the script.

If the user has the Anvil window open, changes appear there live and results say
`"bridge_synced": true`. When the user has pinned notes on the 3D model, active `user_annotations`
are automatically attached to tool responses (and returned by `get_state`), each with a part, a
point in mm and a text. Address them promptly and call `clear_annotations` once they are dealt with.
`get_state` with `pull_from_gui` adopts edits that the user made in the window.
