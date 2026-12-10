# Campus AMR CAD, 3D Visualizer & ROS 2 / Gazebo + Nav2 Package

Rough parametric 3D CAD model, interactive Three.js 3D web visualizer, and ready-to-run ROS 2 Jazzy + Gazebo Harmonic + Nav2 simulation package.

## Folder Contents

- `visualizer/` — Interactive 3D CAD & Nav2 web visualizer (Three.js + Vite, runs on `localhost:4173` or GitHub Pages).
- `cad/campus_amr_assembly.step` — Full 3D assembly in millimeters (importable into **Fusion 360**, **Onshape**, SolidWorks, or FreeCAD).
- `cad/amr_preview.png` — 4-view rendered preview.
- `cad/build_amr_cad.py` — Parametric `build123d` CAD script that regenerates the STEP and STL meshes.
- `campus_amr_sim/` — Portable ROS 2 (`ament_cmake`) package with STL meshes (`m`), URDF/Xacro, Gazebo Harmonic plugins, `ros_gz_bridge` config, `slam_toolbox` config, and `nav2_params.yaml`.

## Run the 3D Visualizer Locally

```bash
cd visualizer
npm install
npm run dev
# Open http://localhost:4173
```

## Specifications Modeled

| Subsystem | Value |
|---|---|
| Frame | `800 × 480 mm` 3030 T-slot Al + `500 × 350 × 8 mm` UHMWPE belly skid |
| Overall Footprint | `800 mm (L) × 619 mm (W across drive wheels) × 607 mm (H)` |
| Ground Clearance | `125 mm` |
| Drivetrain | 6-wheel mid-drive diff-drive: `2 × 250×63 mm` PU drive wheels (`0.556 m` track) + `4 × 125×50 mm` corner swivel casters |
| Modules | `25.6V 36Ah` LiFePO4 battery, `420×280×140 mm` Quick-Dock Pod, `400×300×330 mm` 40L Al bin + 1500N actuator/ramp |
| Sensors | Unitree 4D LiDAR L2 (`Z = 0.575 m`, 360° unobstructed), OAK-D Lite RGB-D (`Z = 0.350 m`, -10° pitch), BNO085 IMU (`CoG`), NEO-M9N GNSS, 4× corner VL53L1X pods |
| Mass | `~40.2 kg` unloaded (`payload_mass` xacro arg supports `0.0` to `40.0 kg`) |

## Running on Your Simulation Device (ROS 2 Jazzy + Gazebo Harmonic)

1. Copy `campus_amr_sim/` into `~/ros2_ws/src/campus_amr_sim` on your Ubuntu 24.04 + ROS 2 Jazzy machine.
2. Install dependencies:
   ```bash
   sudo apt install ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
                    ros-jazzy-slam-toolbox ros-jazzy-xacro ros-jazzy-robot-state-publisher
   ```
3. Build & source:
   ```bash
   cd ~/ros2_ws
   colcon build --packages-select campus_amr_sim --symlink-install
   source install/setup.bash
   ```
4. Launch Gazebo + SLAM + Nav2:
   ```bash
   ros2 launch campus_amr_sim nav2_sim.launch.py
   # Optional: test with 40 kg payload mass
   ros2 launch campus_amr_sim nav2_sim.launch.py payload_mass:=40.0
   ```
5. Open `rviz2` in another terminal (set Fixed Frame to `map`, add `Map` on `/map`, `LaserScan` on `/scan`, `RobotModel`, and use **2D Goal Pose** to send Nav2 goals).
