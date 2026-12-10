# AXIS // 3D CAD & URDF Workbench

Lightweight dark-mode 3D model visualizer and URDF/Xacro code inspector built with Three.js and Vite.

## Features

- Load and inspect `.stl`, `.obj`, `.glb`, `.gltf`, and `.urdf` models via **LOAD MODEL** or drag-and-drop.
- Source unit conversion (`m`, `mm`, `cm`, `in`), up-axis switching (`Z-Up` / `Y-Up`), and one-click **ZERO GROUND**.
- Built-in split/full **Code Visualizer & Live URDF Editor** (`amr.urdf.xacro`, `gazebo.xacro`, `nav2_params.yaml`, and live `sandbox.urdf` rendering).
- On-demand WebGL rendering (zero idle GPU usage) with wireframe, bounding-box dimensions, triangle counts, and coordinate frame overlays.

## Run Locally

```bash
cd visualizer
npm install
npm run dev
```

## Build

```bash
cd visualizer
npm run build
```
