# 3D Model Visualizer

Interactive browser-based 3D CAD and mesh visualizer built with Three.js and Vite.

## Features

- Load and inspect `.stl`, `.obj`, `.glb`, and `.gltf` models via **Open 3D File(s)** or drag-and-drop (supports multi-file assemblies).
- Source unit conversion (`m`, `mm`, `cm`, `in`), up-axis toggle (`Z-Up` / `Y-Up`), and one-click **Center & Ground**.
- Live bounding-box measurements (`X × Y × Z`), triangle counts, wireframe mode, bounding-box envelope, coordinate frames, and camera presets (`Iso`, `Front`, `Side`, `Top`, `Rear`, `Fit`).
- Includes a sample 6-wheel AMR CAD assembly (`cad/`, `ros2/amr_sim/`).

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
