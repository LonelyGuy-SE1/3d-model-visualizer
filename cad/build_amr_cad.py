#!/usr/bin/env python3
"""
Parametric rough 3D CAD generator for the Smart Campus AMR.
Matches specifications from IRF_.pptx and IRF_Project_Status_Presentation_Final1.pptx:
  - Frame: 800 x 480 mm 3030 T-slot aluminium (618 mm overall width incl. drive wheels)
  - Ground clearance: 125 mm (with 500x350x8 mm UHMWPE belly skid plate)
  - Drivetrain: 6-wheel mid-drive diff-drive (2x 250x63 mm PU wheels + 4x 125x50 mm casters)
  - Modules: 25.6V 36Ah LiFePO4 battery, 420x280x140 mm Quick-Dock Pod,
             400x300x330 mm 40L Al 5052-H32 bin + rear cradle & 1500N actuator
  - Sensors: Unitree 4D LiDAR L2 (360° mast), Luxonis OAK-D Lite RGB-D,
             u-blox NEO-M9N GNSS, 4x VL53L1X ToF corners, BNO085 IMU, E-stop & antennas

Coordinate convention for all exported meshes:
  +X = forward, +Y = left, +Z = up
  - Chassis/pod/bin/caster meshes are exported in `base_link` frame (origin at Z = 0.125 m above floor).
  - Drive wheel, LiDAR, and OAK-D meshes are exported centered at their respective link origins.
  - Full assembly STEP is exported in `base_footprint` frame (floor at Z = 0) in millimeters.
"""

from pathlib import Path
import math
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from build123d import (
    Align,
    Box,
    Compound,
    Cylinder,
    Location,
    export_step,
    export_stl,
)

ROOT = Path(__file__).resolve().parent.parent
CAD_DIR = ROOT / "cad"
MESH_DIR = ROOT / "campus_amr_sim" / "meshes"
PREVIEW_PATH = CAD_DIR / "amr_preview.png"

# Key dimensions in millimeters
WHEEL_RADIUS = 125.0
WHEEL_DIAMETER = 250.0
WHEEL_WIDTH = 63.0
TRACK_HALF = 278.0  # wheel center Y = +-278 mm (556 mm track width)

CASTER_RADIUS = 62.5
CASTER_WIDTH = 50.0
CASTER_X = 320.0
CASTER_Y = 185.0

FRAME_L = 800.0
FRAME_W = 480.0
RAIL_T = 30.0
GROUND_CLEARANCE = 125.0
SKID_T = 8.0
LOWER_RAIL_Z0 = GROUND_CLEARANCE + SKID_T  # 133 mm
UPPER_RAIL_Z0 = 250.0


def box_at(lx: float, wy: float, hz: float, cx: float, cy: float, cz: float):
    """Create a Box centered at (cx, cy, cz) in mm."""
    return Location((cx, cy, cz)) * Box(lx, wy, hz)


def cyl_z_at(r: float, h: float, cx: float, cy: float, cz: float):
    """Create a vertical Cylinder (along Z) centered at (cx, cy, cz) in mm."""
    return Location((cx, cy, cz)) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.CENTER))


def cyl_y_at(r: float, h: float, cx: float, cy: float, cz: float):
    """Create a horizontal Cylinder (along Y, e.g. wheel/axle) centered at (cx, cy, cz) in mm."""
    return Location((cx, cy, cz), (90, 0, 0)) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.CENTER))


def cyl_x_at(r: float, h: float, cx: float, cy: float, cz: float):
    """Create a horizontal Cylinder (along X) centered at (cx, cy, cz) in mm."""
    return Location((cx, cy, cz), (0, 90, 0)) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.CENTER))


def build_chassis_frame():
    """Build 3030 T-slot Al frame, UHMWPE skid plate, motors, swingarms, casters, and battery."""
    parts = []

    # 2x lower longitudinal 800 mm 3030 rails
    z_low = LOWER_RAIL_Z0 + RAIL_T / 2.0  # 148 mm
    y_rail = FRAME_W / 2.0 - RAIL_T / 2.0  # 225 mm
    for sy in (-1, 1):
        parts.append(box_at(FRAME_L, RAIL_T, RAIL_T, 0, sy * y_rail, z_low))

    # 2x upper longitudinal 800 mm 3030 rails
    z_high = UPPER_RAIL_Z0 + RAIL_T / 2.0  # 265 mm
    for sy in (-1, 1):
        parts.append(box_at(FRAME_L, RAIL_T, RAIL_T, 0, sy * y_rail, z_high))

    # Lower cross members (5x 420 mm)
    cross_w = FRAME_W - 2 * RAIL_T  # 420 mm
    for cx in (-385.0, -180.0, 0.0, 180.0, 385.0):
        parts.append(box_at(RAIL_T, cross_w, RAIL_T, cx, 0, z_low))

    # Upper cross members (front + pod support + rear)
    for cx in (-385.0, 35.0, 385.0):
        parts.append(box_at(RAIL_T, cross_w, RAIL_T, cx, 0, z_high))

    # Vertical uprights (30x30) connecting lower and upper rails
    upright_h = UPPER_RAIL_Z0 - (LOWER_RAIL_Z0 + RAIL_T)  # 87 mm
    z_up = (LOWER_RAIL_Z0 + RAIL_T) + upright_h / 2.0
    for cx in (-385.0, -100.0, 180.0, 385.0):
        for sy in (-1, 1):
            parts.append(box_at(RAIL_T, RAIL_T, upright_h, cx, sy * y_rail, z_up))

    # 8 mm UHMWPE belly skid plate (500 x 350 x 8 mm) at Z = 125..133 mm
    parts.append(box_at(500.0, 350.0, SKID_T, 0.0, 0.0, GROUND_CLEARANCE + SKID_T / 2.0))

    # 25.6V 36Ah LiFePO4 Battery Pack (147 x 203 x 145 mm) centered low
    parts.append(box_at(147.0, 203.0, 145.0, 60.0, 0.0, LOWER_RAIL_Z0 + 145.0 / 2.0))

    # 2x Yalu MY1016ZL 250W Geared Motors + offset swingarms + belt guards
    for sy in (-1, 1):
        # Motor body inside chassis
        parts.append(cyl_y_at(54.0, 130.0, 0.0, sy * 135.0, 215.0))
        # Offset swingarm plate bridging motor height (215 mm) to wheel axle (125 mm)
        parts.append(box_at(70.0, 14.0, 120.0, 0.0, sy * 238.0, 175.0))
        # Drive axle stub
        parts.append(cyl_y_at(12.0, 75.0, 0.0, sy * 250.0, WHEEL_RADIUS))

    # 4x Corner Swivel Casters (125x50 mm) + fork + spring-bogie shock
    for sx in (-1, 1):
        for sy in (-1, 1):
            cx, cy = sx * CASTER_X, sy * CASTER_Y
            # Caster wheel
            parts.append(cyl_y_at(CASTER_RADIUS, CASTER_WIDTH, cx, cy, CASTER_RADIUS))
            # Fork + mounting bracket up to lower frame
            parts.append(box_at(56.0, 64.0, 72.0, cx, cy, CASTER_RADIUS + 36.0))
            # Coilover shock visual
            parts.append(cyl_z_at(16.0, 80.0, cx - sx * 35.0, cy, 175.0))

    # 4x VL53L1X Corner ToF bumper pods (Z = 175 mm)
    for sx in (-1, 1):
        for sy in (-1, 1):
            parts.append(box_at(18.0, 28.0, 24.0, sx * 398.0, sy * 210.0, 175.0))

    # Sensor arch / LiDAR mast above Quick-Dock Pod (supports Unitree L2 at Z = 575 mm)
    arch_z0 = 420.0
    arch_top_z = 550.0
    arch_x = 220.0
    for sy in (-1, 1):
        parts.append(box_at(24.0, 24.0, arch_top_z - arch_z0, arch_x, sy * 110.0, (arch_z0 + arch_top_z) / 2.0))
    parts.append(box_at(95.0, 244.0, 12.0, arch_x, 0.0, arch_top_z))

    return Compound(children=parts)


def build_quick_dock_pod():
    """Build Basalt/PVC IP67 Quick-Dock Pod (280 x 420 x 140 mm) + E-stop + antennas + GNSS."""
    parts = []
    # Main pod enclosure at front deck (x = +210 mm, z = 280..420 mm)
    parts.append(box_at(280.0, 420.0, 140.0, 210.0, 0.0, 280.0 + 70.0))
    # E-Stop mushroom switch on front-left top of pod
    parts.append(cyl_z_at(18.0, 24.0, 300.0, 165.0, 432.0))
    parts.append(cyl_z_at(22.0, 12.0, 300.0, 165.0, 448.0))
    # u-blox NEO-M9N GNSS puck
    parts.append(cyl_z_at(24.0, 16.0, 120.0, -145.0, 428.0))
    # Dual Wi-Fi / 433 MHz SiK whip antennas (below 575 mm LiDAR plane)
    parts.append(cyl_z_at(5.0, 110.0, 100.0, 175.0, 475.0))
    parts.append(cyl_z_at(5.0, 95.0, 140.0, 175.0, 467.5))
    return Compound(children=parts)


def build_waste_bin_module():
    """Build 40L Al 5052-H32 Waste Bin (400 x 300 x 330 mm) + rear cradle + 1500N actuator + ramp."""
    parts = []
    # 40L Waste Bin (400 x 300 x 330 mm) in rear bay (x = -195 mm, z = 165..495 mm)
    parts.append(box_at(400.0, 300.0, 330.0, -195.0, 0.0, 165.0 + 165.0))
    # Rear pivot cradle arms
    for sy in (-1, 1):
        parts.append(box_at(360.0, 18.0, 25.0, -205.0, sy * 165.0, 175.0))
    # 24V 1500N Linear lift/dump actuator
    parts.append(Location((-140.0, 0.0, 240.0), (0, -32, 0)) * Cylinder(18.0, 220.0))
    # Passive drive-over intake flap / ramp at rear (300 mm ramp)
    parts.append(Location((-390.0, 0.0, 115.0), (0, 25, 0)) * Box(130.0, 280.0, 10.0))
    return Compound(children=parts)


def build_drive_wheel():
    """250 mm OD x 63 mm tread PU drive wheel centered at origin, axis along Y."""
    tire = cyl_y_at(WHEEL_RADIUS, WHEEL_WIDTH, 0, 0, 0)
    hub = cyl_y_at(70.0, WHEEL_WIDTH + 6.0, 0, 0, 0)
    return Compound(children=[tire, hub])


def build_lidar_l2():
    """Unitree 4D LiDAR L2 centered at origin."""
    base = cyl_z_at(37.5, 28.0, 0, 0, -10.0)
    dome = cyl_z_at(35.0, 34.0, 0, 0, 18.0)
    return Compound(children=[base, dome])


def build_oakd_lite():
    """Luxonis OAK-D Lite RGB-D bar (91 x 28 x 17.5 mm) centered at origin, lens facing +X."""
    body = box_at(17.5, 91.0, 28.0, 0, 0, 0)
    lenses = [cyl_x_at(6.0, 5.0, 10.0, dy, 0) for dy in (-30.0, 0.0, 30.0)]
    return Compound(children=[body] + lenses)


def export_mesh_meters(shape, out_path: Path, z_offset_mm: float = 0.0):
    """Export build123d shape to STL in meters (scaled by 0.001) after optional Z shift in mm."""
    tmp_mm = out_path.with_suffix(".tmp_mm.stl")
    shifted = Location((0, 0, z_offset_mm)) * shape if z_offset_mm != 0.0 else shape
    export_stl(shifted, str(tmp_mm), tolerance=0.25, angular_tolerance=0.25)
    mesh = trimesh.load_mesh(str(tmp_mm))
    mesh.apply_scale(0.001)
    mesh.export(str(out_path))
    tmp_mm.unlink(missing_ok=True)
    return mesh


def render_preview(meshes_with_colors, out_path: Path):
    """Render 4-view (Isometric, Side, Front, Top) preview image of the robot in meters."""
    fig = plt.figure(figsize=(14, 10), dpi=160)
    fig.patch.set_facecolor("#11161d")

    views = [
        ("Isometric View", 26, -42),
        ("Side View (+X Right)", 6, -90),
        ("Front View (+X Toward Viewer)", 10, 0),
        ("Top View (+X Right)", 90, -90),
    ]

    # Compute overall bounds
    all_pts = np.vstack([m.vertices for m, _ in meshes_with_colors])
    mins, maxs = all_pts.min(axis=0), all_pts.max(axis=0)
    center = (mins + maxs) / 2.0
    span = max((maxs - mins).max() * 0.62, 0.35)

    for idx, (title, elev, azim) in enumerate(views, start=1):
        ax = fig.add_subplot(2, 2, idx, projection="3d")
        ax.set_facecolor("#181f29")
        for mesh, color in meshes_with_colors:
            verts = mesh.vertices
            faces = mesh.faces
            # Decimate mildly if huge
            step = max(1, len(faces) // 2500)
            tris = verts[faces[::step]]
            poly = Poly3DCollection(tris, facecolor=color, edgecolor="#0d1117", linewidths=0.12, alpha=0.95)
            ax.add_collection3d(poly)

        ax.set_xlim(center[0] - span, center[0] + span)
        ax.set_ylim(center[1] - span, center[1] + span)
        ax.set_zlim(0.0, center[2] + span * 1.1)
        ax.view_init(elev=elev, azim=azim)
        ax.set_title(title, color="#e6edf3", fontsize=11, pad=8)
        ax.set_xlabel("X (m)", color="#8b949e", fontsize=8)
        ax.set_ylabel("Y (m)", color="#8b949e", fontsize=8)
        ax.set_zlabel("Z (m)", color="#8b949e", fontsize=8)
        ax.tick_params(colors="#8b949e", labelsize=7)
        for pane in (ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane):
            pane.set_facecolor((0.10, 0.13, 0.17, 0.4))
            pane.set_edgecolor((0.22, 0.27, 0.34, 0.5))

    fig.suptitle(
        "Smart Campus AMR — Rough CAD Model (800×618×565 mm | 250 mm Mid-Drive + 4×125 mm Casters)",
        color="#f0f6fc",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )
    plt.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(str(out_path), facecolor=fig.get_facecolor())
    plt.close(fig)


def main():
    CAD_DIR.mkdir(parents=True, exist_ok=True)
    MESH_DIR.mkdir(parents=True, exist_ok=True)

    chassis = build_chassis_frame()
    pod = build_quick_dock_pod()
    bin_mod = build_waste_bin_module()
    wheel = build_drive_wheel()
    lidar = build_lidar_l2()
    oakd = build_oakd_lite()

    # Full assembly STEP in base_footprint (floor at Z=0, units = mm)
    placed_parts = [
        chassis,
        pod,
        bin_mod,
        Location((0.0, TRACK_HALF, WHEEL_RADIUS)) * wheel,
        Location((0.0, -TRACK_HALF, WHEEL_RADIUS)) * wheel,
        Location((220.0, 0.0, 575.0)) * lidar,
        Location((375.0, 0.0, 350.0), (0, 10, 0)) * oakd,
    ]
    assembly = Compound(children=placed_parts)
    step_path = CAD_DIR / "campus_amr_assembly.step"
    export_step(assembly, str(step_path))

    # Export URDF/Gazebo STL meshes in meters
    # Chassis, pod, and bin are exported relative to base_link (Z_base_link = +0.125 m above floor)
    m_chassis = export_mesh_meters(chassis, MESH_DIR / "chassis_frame.stl", z_offset_mm=-WHEEL_RADIUS)
    m_pod = export_mesh_meters(pod, MESH_DIR / "quick_dock_pod.stl", z_offset_mm=-WHEEL_RADIUS)
    m_bin = export_mesh_meters(bin_mod, MESH_DIR / "waste_bin.stl", z_offset_mm=-WHEEL_RADIUS)
    m_wheel = export_mesh_meters(wheel, MESH_DIR / "drive_wheel.stl", z_offset_mm=0.0)
    m_lidar = export_mesh_meters(lidar, MESH_DIR / "lidar_l2.stl", z_offset_mm=0.0)
    m_oakd = export_mesh_meters(oakd, MESH_DIR / "oakd_lite.stl", z_offset_mm=0.0)

    # Shift base_link meshes back to floor Z=0 for preview rendering
    def shifted(m, dx=0.0, dy=0.0, dz=0.0, pitch_deg=0.0):
        mc = m.copy()
        if pitch_deg != 0.0:
            rot = trimesh.transformations.rotation_matrix(math.radians(pitch_deg), [0, 1, 0])
            mc.apply_transform(rot)
        mc.apply_translation([dx, dy, dz])
        return mc

    preview_list = [
        (shifted(m_chassis, dz=0.125), "#7d8590"),
        (shifted(m_pod, dz=0.125), "#2f81f7"),
        (shifted(m_bin, dz=0.125), "#3fb950"),
        (shifted(m_wheel, dy=TRACK_HALF * 0.001, dz=0.125), "#24292f"),
        (shifted(m_wheel, dy=-TRACK_HALF * 0.001, dz=0.125), "#24292f"),
        (shifted(m_lidar, dx=0.220, dz=0.575), "#f85149"),
        (shifted(m_oakd, dx=0.375, dz=0.350, pitch_deg=10.0), "#d29922"),
    ]
    render_preview(preview_list, PREVIEW_PATH)

    print("Exported STEP:", step_path)
    print("Exported STLs in:", MESH_DIR)
    print("Rendered preview:", PREVIEW_PATH)


if __name__ == "__main__":
    main()
