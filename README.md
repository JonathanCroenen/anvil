# Anvil

Agent-agnostic, single-binary Rust parametric CAD, physics simulation, and 3D-printability studio — built for AI agents via MCP and humans via a native desktop app.

## Architecture

- **`anvil-core`**: Shared parametric assembly IR, Z-up millimeter geometry utilities, binary STL & multi-part/multi-color 3MF exporters, and localhost IPC bridge protocol.
- **`anvil-cad`**: Statically linked `manifold3d` watertight CSG/2D-profile kernel + 3D-printing standard library (involute spur gears, racks, rounded boxes, hex nut traps, countersinks, threads) + sandboxed embedded QuickJS (`rquickjs`) scripting engine.
- **`anvil-sim`**: `rapier3d` + `parry3d` physics & printability engine — realistic filament mass/infill computation, revolute/prismatic/fixed/spherical/gear/rack-and-pinion joints, tipping force sweeps, swept clearance & interference checking, overhang angle & bed-fit printability reports.
- **`anvil-render`**: Shared `wgpu` CAD PBR renderer supporting both live interactive `eframe`/`egui` viewports and headless offscreen PNG renders (`iso`, `front`, `side`, `top`, `section`, `exploded`, `overhang_heatmap`, and simulation keyframes).
- **`anvil-mcp`**: Official Rust MCP server (`rmcp`, stdio transport) exposing the full `design → render → measure → print-check → simulate → export` closed loop. Bridges live to an open `anvil` desktop window or runs completely headless.
- **`anvil-app`**: Single shippable `anvil` binary with native GUI (`anvil`), MCP server (`anvil mcp`), and CLI subcommands (`eval`, `sim`, `print-check`, `render`, `export`).

## Quick Start

```bash
# Launch native desktop app (also starts localhost MCP bridge on 127.0.0.1:27842)
cargo run --release -- examples/phone_stand.js

# Run as MCP server for Gemini, Claude Code, Codex, Cursor, etc.
anvil mcp

# Headless CLI workflows
anvil eval examples/meshing_gears.js
anvil sim examples/phone_stand.js
anvil print-check examples/phone_stand.js
anvil render examples/meshing_gears.js --view iso --out preview.png
anvil export examples/meshing_gears.js --out gears.3mf
```
