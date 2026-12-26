# Anvil

Agent-agnostic, single-binary Rust parametric CAD, rigid-body physics, and 3D-printability studio — built for AI agents via MCP and humans via a native desktop app.

## Architecture

- **`anvil-core`**: Shared parametric assembly IR, Z-up millimeter geometry utilities, binary STL & multi-part/multi-color 3MF exporters, and localhost IPC bridge protocol.
- **`anvil-cad`**: Statically linked `manifold3d` watertight CSG/2D-profile kernel + 3D-printing standard library (involute spur & helical gears, racks, rounded boxes, hex nut traps, countersinks, fillets/chamfers, threads) + sandboxed embedded QuickJS (`rquickjs`) scripting engine.
- **`anvil-sim`**: `rapier3d` + `parry3d` physics & printability engine — filament mass/infill computation, revolute/prismatic/fixed/spherical/gear/rack-and-pinion joints, drivetrain & full tooth-contact modes, tipping force sweeps, swept clearance & interference checking, overhang angle, thin-wall, floating-island, and bed-fit printability reports.
- **`anvil-render`**: Shared `wgpu` CAD PBR renderer supporting both live interactive `eframe`/`egui` viewports and headless offscreen PNG renders (`iso`, `front`, `back`, `left`, `right`, `top`, `bottom`, 2x2 contact sheets, stencil-masked section cuts, exploded views, overhang heatmaps, and simulation keyframes).
- **`anvil-mcp`**: Official Rust MCP server (`rmcp`, stdio transport) exposing 11 tools for the closed-loop `design → render → measure → print-check → simulate → export` workflow. Bridges live to an open `anvil` desktop window or runs completely headless.
- **`anvil-app`**: Single shippable `anvil` binary with native GUI (`anvil` / `anvil open`), MCP server (`anvil mcp`), and headless CLI subcommands (`render`, `sim`, `check`, `export`).

## Quick Start

```bash
# Build single native release binary
cargo build --release -p anvil-app

# Launch native desktop app (also starts localhost MCP bridge on 127.0.0.1:27842)
./target/release/anvil open examples/phone_stand.js

# Run as MCP server over stdio (bridges to open GUI if running, or headless otherwise)
./target/release/anvil mcp

# Headless CLI workflows
./target/release/anvil render examples/meshing_gears.js --view sheet --out preview.png
./target/release/anvil sim examples/phone_stand.js
./target/release/anvil sim examples/meshing_gears.js --mode full
./target/release/anvil check examples/phone_stand.js --nozzle 0.4 --overhang 45
./target/release/anvil export examples/meshing_gears.js --out gears.3mf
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

### Exposed MCP Tools
- `get_api_reference` — full JS parametric CAD, gear, joint, and physics DSL reference
- `set_script` / `load_script_file` / `update_params` — author and parametrically tune assemblies
- `get_state` / `clear_annotations` — inspect active design state and user click-to-annotate 3D pins
- `render_views` — offscreen `wgpu` renders (single view, custom camera, 2x2 contact sheet, section plane, exploded view, overhang heatmap)
- `measure` — exact mesh-to-mesh clearances, bounds, volumes, masses, and centers of mass
- `analyze_printability` — overhangs, bed fit, thin walls, floating shells, clearances + overhang heatmap PNG
- `run_simulation` — Rapier3D tipping sweeps, joint/gear kinematics, swept interference + keyframe grid PNG
- `export_model` — print-ready binary `.stl` and multi-part/multi-color `.3mf`
