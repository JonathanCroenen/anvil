# Working with Anvil

Anvil turns a JavaScript script into watertight, printable parts, then lets you look at them,
measure them, check them for 3D printing, simulate them and export them. The server holds one design
at a time, and every tool works on that design.

1. `set_script` evaluates a complete script and makes it the current design. An error leaves the
   previous design in place and names the script line. `load_script_file` does the same for a file.
   Part summaries include `collider_kind` — check that gears and racks keep `"compound_convex"`
   rather than falling back to `"auto_vhacd"` when testing tooth contact.
2. `render_views` shows the design. Look at every new shape before you rely on it. Use
   `orthographic: true` for distortion-free alignment checks, `section_plane` for internal features,
   `explode_factor` for assemblies and `custom_camera` for close-ups.
3. `measure` gives exact gaps, overlaps, sizes and masses. `analyze_printability` checks overhangs,
   wall thickness, bed fit and clearances, and shows the overhangs from below (multi-part assemblies
   are laid out flat so lower parts do not hide upper undersides).
4. `run_simulation` runs a `.test()` of the script, or an `override_test`, and reports tipping,
   motion, `warnings` (such as stalled motors), `expectation_failures` and collisions with images of
   key moments. Add `expect` motion assertions in `.test()` to verify mechanisms move as intended.
5. `export_model` writes `.3mf` (separate named, colored parts) or `.stl` (one merged mesh). Pass
   `layout: "print"` (with optional `part_spacing_mm`) to drop all parts onto `Z = 0` and pack them
   side-by-side for direct slicing.

Declare every dimension worth tuning with `param()`. `update_params` then changes it without
resending the script.

If the user has the Anvil window open, changes appear there live and results say
`"bridge_synced": true`. The user can click on the model to leave notes: `get_state` returns them as
`annotations`, each with a part, a point in mm and a text. Read them when the user refers to
something in the window, and use `clear_annotations` once they are dealt with. `get_state` with
`pull_from_gui` adopts edits that the user made in the window.
