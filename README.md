# Anvil

Agent-agnostic, single-binary Rust parametric CAD, rigid-body physics, structural stress, and 3D-printability studio — built for AI agents via MCP and humans via a native desktop app.

## Architecture

- **`anvil-core`**: Shared parametric assembly IR, Z-up millimeter geometry utilities, binary STL & multi-part/multi-color 3MF exporters (assembled or auto-packed print-plate layout), BOM & assembly build-guide generators, stress/load types, and localhost IPC bridge protocol.
- **`anvil-cad`**: Statically linked `manifold3d` watertight CSG/2D-profile kernel + 3D-printing standard library (involute spur & helical gears, racks with compound-convex colliders preserved across convex unions & hub bores, rounded boxes, hex nut traps, countersinks, fillets/chamfers, threads), binary/ASCII STL & 3MF mesh import (`importStl`, `import3mf`), staging props (`props.phone()`, `props.bearing608()`, etc.), BOM/build-step DSL, and sandboxed embedded QuickJS (`rquickjs`).
- **`anvil-sim`**: `rapier3d` + `parry3d` physics, stress & printability engine — filament mass/infill computation, revolute/prismatic/fixed/spherical/gear/rack-and-pinion joints, stiff `full_contact` working-load gear meshing, world/local motion telemetry, `expect` / JS `check(res, params)` assertions, stall warnings, interactive implicit spring-drag (`LiveSim`), force sweeps, cross-section + FDM Z-layer-line stress analysis (`analyze_stress`), and overhang/thin-wall/floating-shell/bed-fit printability reports.
- **`anvil-render`**: Shared `wgpu` CAD PBR renderer supporting both live interactive `eframe`/`egui` viewports and headless offscreen PNG renders (`iso`, `front`, `back`, `left`, `right`, `top`, `bottom`, perspective & orthographic projections, 2x2 contact sheets, stencil-masked section cuts, exploded views, overhang & FEA stress heatmaps, per-part visibility/opacity overrides, and simulation keyframes).
- **`anvil-mcp`**: Official Rust MCP server (`rmcp`, stdio transport) exposing 13 tools for the closed-loop `design → render → measure → print-check → stress → simulate → build-guide → export` workflow. Bridges live to an open `anvil` desktop window or runs completely headless.
- **`anvil-app`**: Single shippable `anvil` binary with native GUI (`anvil` / `anvil open`, parameter sliders, script editor, Undo/Redo, live physics Play/Poke/Grab spring-drag, Printability, Stress heatmap, Build It step-by-step viewer), MCP server (`anvil mcp`), and headless CLI subcommands (`render`, `sim`, `check`, `stress`, `guide`, `export`).

## Quick Start

```bash
# Build single native release binary
cargo build --release -p anvil-app

# Launch native desktop app (also starts localhost MCP bridge on 127.0.0.1:27842)
./target/release/anvil open examples/phone_stand.js

# Run as MCP server over stdio (bridges to open GUI if running, or headless otherwise)
./target/release/anvil mcp

# Headless CLI workflows
./target/release/anvil render examples/meshing_gears.js --view sheet --ortho --out preview.png
./target/release/anvil sim examples/phone_stand.js
./target/release/anvil sim examples/meshing_gears.js --mode full
./target/release/anvil check examples/phone_stand.js --nozzle 0.4 --overhang 45
./target/release/anvil stress examples/phone_stand.js --part stand --force 0,10,0 --out stress.png
./target/release/anvil guide examples/meshing_gears.js --out build_guide.md
./target/release/anvil export examples/meshing_gears.js --layout print --out gears_plate.3mf
```

## Connecting an AI Agent (MCP)

Add `anvil mcp` as a stdio MCP server in Claude Code, Gemini CLI, Codex, Cursor, or any MCP-compatible client:

```json
{
  "mcpServers": {
    "anvil": {
      "command": "/home/jonathan/Dev/anvil/target/release/anvil",
      "args": ["mcp"]
    }
  }
}
```

### Exposed MCP Tools (13)
- `get_api_reference` — full JS parametric CAD, gear, import, props, BOM, step, joint, and physics DSL reference
- `set_script` / `load_script_file` / `update_params` — author and parametrically tune assemblies (with `collider_kind` reporting)
- `get_state` / `clear_annotations` — inspect active design state and user click-to-annotate 3D pins
- `render_views` — offscreen `wgpu` renders (single view, custom camera, 2x2 contact sheet, orthographic, section plane, exploded view, overhang heatmap)
- `measure` — exact mesh-to-mesh clearances, bounds, volumes, masses, and centers of mass
- `analyze_printability` — overhangs, bed fit, thin walls, floating shells, clearances + print-laid-out underside/bottom heatmap PNG
- `analyze_stress` — static bending/shear von Mises stress & FDM Z-layer delamination safety factors + 2-view FEA heatmap PNG
- `run_simulation` — Rapier3D physics tests, force sweeps, joint/gear kinematics, world/local motion telemetry, `expect` & JS `check(res, params)` assertions, stall warnings, swept interference + keyframe grid PNG
- `get_build_guide` — printed parts list, hardware BOM, ordered assembly steps, Markdown guide + step-by-step visual assembly sheet PNG
- `export_model` — print-ready binary `.stl` and multi-part/multi-color `.3mf` (`assembled` or auto-packed `print` plate layout)
