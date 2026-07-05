# OpenCAM

A desktop CAM (Computer-Aided Manufacturing) application built in Rust for CNC machining workflows. Load 3D models, select faces and edges, generate toolpaths, and export G-code — all from a single native application.

## Features

### Model Loading
- **STL files** — Standard triangle mesh format
- **STEP files** (.step, .stp) — Native B-rep CAD format parsed via the [truck](https://github.com/ricosjp/truck) geometry kernel, tessellated into triangle meshes with per-vertex normals

### 3D Viewer
- OpenGL-based 3D viewport with SolidWorks-style orbit/pan/zoom controls
- Real-time model rendering with physically-based materials
- Configurable grid overlay
- Face and edge loop selection via raycasting with coplanar flood-fill

### CAM Operations
- **Face Selection** — Click to select coplanar face regions with BFS connectivity
- **Edge Loop Selection** — Select individual boundary loops for contour operations
- **Align to Bed** — Orient a selected face downward (Z-down) for machining setup
- **Stock Definition** — Auto-size bounding stock with configurable XY padding and height
- **Work Coordinate System (WCS)** — Top-Center, Top-Left, or Top-Right presets relative to stock

### Toolpath Generation
- **Pocketing** — Inward-spiral offset clearing using [cavalier_contours](https://github.com/jbuckmccready/cavalier_contours) for robust 2D polygon offsetting, with shortest-path linking between passes
- **Contour** — Inside or outside profile cuts with Chaikin corner smoothing
- **Adaptive** — Alias for pocketing (placeholder for trochoidal clearing)
- **Facing** — Surface facing passes (placeholder)

### Toolpath Parameters
- Tool definition: diameter, corner radius, length, flute count
- Cutting parameters: spindle speed, feed rate, plunge rate, stepover ratio, depth of cut
- Path optimization: filter tolerance and morphological smoothing
- Multi-pass Z-depth with automatic depth layering

### G-Code Export
- Standard Fanuc-style G-code output (G0/G1)
- Metric (G21), absolute positioning (G90), XY plane (G17)
- Automatic feed rate management (separate plunge vs. cutting feeds)
- WCS-relative coordinates with G54 work offset
- Save dialog with auto-generated filename based on model and strategy

## Building

Requires Rust toolchain (tested with Rust 2021 edition).

```bash
cd opencam_viewer
cargo build --release
```

The release binary will be at `target/release/opencam_viewer.exe`.

## Usage

1. Launch the application
2. Click **Open File** to load an STL or STEP model
3. Click on the model to select faces (coplanar triangles are auto-grouped)
4. Switch to **Edge Loop** mode to select individual contours
5. Use **Align Face to Bed** to orient the part for machining
6. Click **Auto-Size Stock** to create a bounding stock block
7. Configure tool and cutting parameters in the right panel
8. Select a strategy (Pocket, Contour, etc.) and click **Generate Toolpath**
9. Click **Export G-Code** to save the NC file

### Controls
| Action | Input |
|--------|-------|
| Rotate | Middle mouse button or Right mouse drag |
| Pan | Ctrl + Middle mouse button |
| Zoom | Scroll wheel |
| Select | Left click |

## Architecture

| Module | Purpose |
|--------|---------|
| `main.rs` | Entry point, eframe window setup |
| `viewer.rs` | 3D viewport, egui UI panels, scene management |
| `loader.rs` | STL and STEP file parsing into triangle meshes |
| `topology.rs` | Mesh connectivity graph for coplanar face selection |
| `cam_geometry.rs` | Face/EdgeLoop boundary extraction from triangle sets |
| `toolpath.rs` | Toolpath strategies, G-code generation |
| `camera_control.rs` | SolidWorks-style orbit/pan/zoom camera |

## Dependencies

- **eframe / egui** — Native GUI framework
- **three-d** — OpenGL 3D rendering
- **truck-stepio / truck-meshalgo** — STEP file parsing and tessellation
- **cavalier_contours** — 2D polygon offsetting for toolpath generation
- **stl_io** — STL file reading
- **rfd** — Native file dialogs

## License

This project is licensed under the **GNU General Public License v3.0** — see the [LICENSE](LICENSE) file for full terms.

Copyright (C) 2026 Tibiaworx. You may use, modify, and distribute this software (including commercially), but any distributed derivative work must also be released as open source under the GPL.
