---
name: anvil-cad
description: Parametric 3D CAD, rendering, printability, stress analysis, physics simulation, build guides, and STL/3MF export via the Anvil MCP server.
---

# Anvil CAD

Anvil builds watertight 3D models from JavaScript scripts (millimeters, `+Z` up) and provides tools to render, measure, check printability, estimate static/layer-line stress, simulate mechanisms, generate build guides, and export `.stl`/`.3mf`.

## Notes

- **API reference:** Anvil's JavaScript API is specific to Anvil — read `references/api_reference.md` (or call `get_api_reference`) before writing scripts. `references/workflow.md` summarizes the MCP tools and their options.
- **Tunable dimensions:** Dimensions declared with `param()` can be adjusted later via `update_params` or in the GUI without rewriting the script.
- **Visual inspection:** `render_views` supports orthographic projection, section planes, per-part hiding/opacity, exploded views, custom cameras, and previewing named `.scene()` presets.
- **Print & stress orientation:** Printability and FDM layer-peel checks default to each part's modeled orientation (`+Z` up) unless `print_up` is set on the part (or `auto_orient` / `layer_normal` is passed).
- **Physics tests vs. interactive scenes:** Automated checks live in `.test()` (with optional per-test `fixed_parts`, `params`, `motors`, `expect` bounds, and a sandboxed JS `check(res, params)` predicate; runs without explicit assertions report neutral `status: "completed"` alongside world/local per-part kinematics, and `run_simulation` takes a wall-clock `timeout_s`, default 30 s), while `.scene()` can define interactive Physics playgrounds for the GUI. Keeping joints and stops physically real (rather than locking poses globally) makes interactive dragging behave naturally. For dynamic concave/filleted parts (like notched stands), `union()` of convex solids keeps an exact `compound_convex` collider automatically, and `.part()`/`.payload()` also accept custom convex collider solids via `collider: [piece1, ...]` so visual and physics meshes stay identical.
- **Build guides & export:** Optional `asm.bom()` and `asm.step()` metadata enrich `get_build_guide`, and `export_model` supports `layout: "print"` to auto-orient and pack printable parts on a bed.
- **Preview window:** `open_window` opens a live preview of the current design and `close_window` closes it. When a session starts with no window connected and the user hasn't stated a preference, it's helpful to ask whether they want a window opened or to work headless.
- **Live GUI & annotations:** When the `anvil` desktop window is open, edits mirror there live (`bridge_synced: true`). Any `user_annotations` returned in tool responses or `get_state` are notes pinned on the 3D model by the user (clearable with `clear_annotations`). Saved `.js` scripts can also be opened directly with `anvil <script.js>`.
