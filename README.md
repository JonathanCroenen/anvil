<div align="center">
  <img src="assets/anvil.svg" alt="Anvil logo" width="88" />
  <h1>Anvil</h1>
  <p>
    <strong>Agent-agnostic, single-binary Rust parametric CAD, rigid-body physics, structural stress, and 3D-printability studio.</strong><br/>
    Built for AI agents over MCP and humans via a live native desktop viewport.
  </p>
  <p>
    <a href="#showcase">Showcase</a> •
    <a href="#why-anvil">Capabilities</a> •
    <a href="#quick-start">Quick Start</a> •
    <a href="#connecting-an-ai-agent-mcp">MCP Setup</a> •
    <a href="#mcp-tools-15">MCP Tools</a> •
    <a href="#architecture">Architecture</a>
  </p>
</div>

Anvil gives AI coding agents and mechanical designers a fast, watertight, closed-loop engineering environment in a single native executable:

```text
design (JS + manifold3d) → render (wgpu) → measure → print-check → stress → simulate (rapier3d) → build-guide → export (.3mf / .stl)
```

---

## Showcase

Both models below were designed, inspected, stress-checked, and rendered directly inside Anvil via its MCP server and headless `wgpu` renderer.

### 1. Two-Stage Planetary Gear Drive (Maxon EC 45 Flat 60W)
*Exact 11.11:1 reduction — 15 watertight printed parts plus DIN 912 bolts, DIN 934 hex nuts, 683ZZ & 608-2RS bearings, and motor payload.*

<table>
  <tr>
    <td width="46%" align="center">
      <img src="assets/showcase/planetary_exploded.png" alt="Exploded isometric view of the two-stage planetary gear drive" /><br/>
      <sub><strong>Exploded assembly</strong> — nested stage 1 &amp; 2 sun/planet/ring gears, carriers, bearings, fasteners, and output hub</sub>
    </td>
    <td width="54%" align="center">
      <img src="assets/showcase/planetary_section.png" alt="Orthographic front and isometric axial cross-section with hatched cuts" /><br/>
      <sub><strong>Hatched axial cross-section</strong> — stencil-masked section cuts exposing bearing seats, through-bolts, and shaft engagement</sub>
    </td>
  </tr>
</table>

<p align="center">
  <img src="assets/showcase/planetary_build_steps.png" alt="8-step visual assembly guide with slide-in guide lines" width="100%" /><br/>
  <sub><strong>Generated visual build guide</strong> — ordered 8-step installation sequence with translucent context and motion guide lines</sub>
</p>

### 2. Google Pixel 8 Pro MagSafe + Flush Kickstand Case
*Included in [`examples/pixel8_pro_magsafe_case.js`](examples/pixel8_pro_magsafe_case.js) — support-free PETG shell with drop-in captive M1.6 dowel-pin hinge, integrated viewing-angle hard-stops, and recessed MagSafe ring pocket.*

<table>
  <tr>
    <td width="50%" align="center">
      <img src="assets/showcase/pixel8_case_rear.png" alt="Rear 3/4 view of the Pixel 8 Pro case with orange U-frame kickstand deployed" /><br/>
      <sub><strong>Rear 3/4 view</strong> — flush-recessed U-frame kickstand deployed against angled backplate hard-stops</sub>
    </td>
    <td width="50%" align="center">
      <img src="assets/showcase/pixel8_case_sheet.png" alt="2x2 contact sheet showing iso, front, right, and top views" /><br/>
      <sub><strong>2×2 contact sheet</strong> — multi-angle inspection with translucent phone payload and MagSafe coil alignment</sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="assets/showcase/pixel8_case_stress.png" alt="2-view structural stress and FDM layer-peel heatmap with colorbar" /><br/>
      <sub><strong>Structural &amp; FDM layer-line stress</strong> — von Mises &amp; interlayer peel safety factors with load, support, and peak-stress markers</sub>
    </td>
    <td width="50%" align="center">
      <img src="assets/showcase/pixel8_case_print.png" alt="Auto-oriented print plate underside and bottom overhang check" /><br/>
      <sub><strong>Auto-oriented printability check</strong> — zero-support underside &amp; overhang verification on the build plate</sub>
    </td>
  </tr>
</table>

---

## Why Anvil

- **Watertight Parametric CSG + 3D-Printing Standard Library** — Statically linked `manifold3d` kernel driven by sandboxed QuickJS (`rquickjs`). Ships with 2D/3D fillets and chamfers, involute spur/helical/internal gears, racks, hex nut traps, countersinks, threads, STL and multi-part 3MF imports (`importStl`, `import3mf`, `import3mfParts`), custom materials, and real-world staging payloads (`props.phone()`, `props.bearing608()`, etc.).
- **MCP-First Live Desktop Viewport** — Run completely headless, or let an agent call `open_window` to stream live edits, camera angles, section planes, overhang heatmaps, and stress plots into a native `wgpu` + `egui` desktop app. Toggle **Follow** mode to track the agent's camera, and click directly on the 3D mesh to leave spatial annotations for the agent to read via `get_state`.
- **Interactive & Automated Rigid-Body Physics** — Powered by `rapier3d` + `parry3d`. Supports revolute, prismatic, fixed, spherical, gear, and rack-and-pinion joints with passive springs/friction, custom gravity vectors, interactive drag/poke/anchor playgrounds via `.scene()`, force sweeps, neutral world/local telemetry, and sandboxed JavaScript `check(res, params)` pass/fail verdicts.
- **Honest Static Structural Analysis** — Estimates von Mises stress, FDM interlayer peel & shear along each part's `print_up` orientation, beam deflection, and Euler buckling — paired with explicit confidence levels and topology warnings when thin-beam assumptions are stretched.
- **Print-Ready Manufacturing Handoff** — Auto-oriented print-bed packing, overhang/thin-wall/floating-shell checks, Markdown + visual assembly guides, and binary `.stl` or multi-part/multi-color `.3mf` export.

---

## Quick Start

### Build & Install

Requires a Rust toolchain (edition 2024) and a C++ compiler/CMake for building the statically linked `manifold3d` kernel.

```bash
git clone https://github.com/JonathanCroenen/anvil.git
cd anvil

# Build the single native release binary
cargo build --release -p anvil-app

# Optional: put `anvil` on your PATH
ln -sf "$(pwd)/target/release/anvil" ~/.local/bin/anvil
```

### Launch the Desktop App

```bash
# Open an empty MCP-ready window (waits for an agent or File → Open)
anvil

# Or open one of the bundled example assemblies
anvil open examples/pixel8_pro_magsafe_case.js
anvil open examples/meshing_gears.js
anvil open examples/phone_stand.js
```

### Headless CLI Workflows

```bash
# Render a 2x2 orthographic contact sheet
anvil render examples/meshing_gears.js --view sheet --ortho --out preview.png

# Run physics tests (hybrid or stiff full-contact gear meshing)
anvil sim examples/phone_stand.js
anvil sim examples/meshing_gears.js --mode full

# Check FDM printability with auto-orientation
anvil check examples/pixel8_pro_magsafe_case.js --auto-orient --nozzle 0.4 --overhang 45

# Run static stress & FDM layer-line analysis + heatmap PNG
anvil stress examples/pixel8_pro_magsafe_case.js --case kickstand_hinge_load --resolution fine --out stress.png

# Generate Markdown BOM & step-by-step build guide
anvil guide examples/pixel8_pro_magsafe_case.js --out build_guide.md

# Export a print-ready multi-part 3MF plate
anvil export examples/pixel8_pro_magsafe_case.js --layout print --out case_plate.3mf
```

---

## Connecting an AI Agent (MCP)

Register `anvil mcp` as a stdio MCP server in Claude Code, Gemini CLI, Codex, Cursor, or any MCP-compatible host. By default, `anvil mcp` runs headless until the agent (or you) opens a live desktop window via `open_window`; pass `--no-bridge` to force headless-only mode.

**Claude Code**

```bash
claude mcp add --scope user anvil -- anvil mcp
```

**Generic MCP JSON config** (Cursor, Windsurf, Gemini CLI, etc.)

```json
{
  "mcpServers": {
    "anvil": {
      "command": "anvil",
      "args": ["mcp"]
    }
  }
}
```

*(If `anvil` is not on your `PATH`, set `"command"` to `/path/to/anvil/target/release/anvil`.)*

---

## MCP Tools (15)

| Tool | Purpose |
| --- | --- |
| `get_api_reference` | Returns the full JavaScript CAD, 2D/3D bevel, gear, mesh-import, material, BOM, `.step()`, `.scene()`, `.stress()`, and `.test()` DSL reference |
| `set_script` | Evaluate a parametric JS CAD script and sync the resulting assembly to the active window (if connected) |
| `load_script_file` | Load and evaluate a `.js` CAD script from disk |
| `update_params` | Update one or more `param(...)` values and re-evaluate the current design |
| `get_state` | Inspect active parameters, parts, bounding boxes, collider types, GUI connection status, and user 3D annotations |
| `open_window` | Launch (or adopt an idle) native Anvil desktop window synced to this MCP session |
| `close_window` | Close the desktop window owned by this MCP session |
| `clear_annotations` | Clear user-placed 3D viewport annotation pins after addressing them |
| `render_views` | Render offscreen `wgpu` PNGs: multi-view contact sheets, custom cameras, orthographic projection, hatched section cuts, exploded views, overhang heatmaps, per-part hiding/opacity, and `.scene()` previews |
| `measure` | Compute exact mesh-to-mesh clearances, closest points, bounding boxes, volumes, masses, and centers of mass |
| `analyze_printability` | Check overhangs, bed fit, thin walls, floating shells, and part clearances + render an auto-oriented underside/bottom heatmap PNG |
| `analyze_stress` | Evaluate static von Mises stress, FDM layer-line peel & shear safety factors, deflection, buckling, and confidence + render a 2-view FEA heatmap PNG |
| `run_simulation` | Run Rapier3D physics tests, force sweeps, joint/gear kinematics, world/local motion telemetry, `expect` / JS `check(res, params)` assertions, swept interference checks + render a keyframe grid PNG |
| `get_build_guide` | Return printed parts list, hardware BOM, ordered Markdown assembly steps + render a step-by-step visual assembly sheet PNG |
| `export_model` | Export print-ready binary `.stl` or multi-part/multi-color `.3mf` (`assembled` or auto-oriented `print` plate layout) |

---

## Architecture

| Crate | Responsibility |
| --- | --- |
| [`anvil-core`](crates/anvil-core) | Shared parametric assembly IR, Z-up millimeter geometry utilities, binary STL & multi-part/multi-color 3MF exporters, BOM & build-step choreography, stress/load/telemetry types, and localhost IPC bridge protocol |
| [`anvil-cad`](crates/anvil-cad) | Statically linked `manifold3d` watertight CSG & 2D-profile kernel, 3D-printing standard library, STL/3MF importers, staging props, and sandboxed QuickJS (`rquickjs`) evaluator + `check(res, params)` verdict runner |
| [`anvil-sim`](crates/anvil-sim) | `rapier3d` + `parry3d` physics engine, drivetrain/gear contact solver, interactive spring-drag (`LiveSim`), force sweeps, cross-section + FDM anisotropic stress analyzer, and printability/auto-orientation engine |
| [`anvil-render`](crates/anvil-render) | Shared `wgpu` CAD PBR renderer driving both the live `eframe`/`egui` viewport and headless offscreen PNG renders (stencil-masked hatched sections, exploded views, overhang & stress heatmaps, simulation keyframes) |
| [`anvil-mcp`](crates/anvil-mcp) | Official Rust MCP server (`rmcp`, stdio transport) exposing 15 tools plus bundled workflow resources, managing live desktop window lifecycle and Follow-mode view sync |
| [`anvil-app`](crates/anvil-app) | Single `anvil` executable combining the native desktop GUI (CAD, Physics, Print, Stress, and Build It modes, Parts outliner, 3D section gizmo, 3D click-to-annotate), `anvil mcp` server, and headless CLI subcommands |

## License

MIT — see [`Cargo.toml`](Cargo.toml).
