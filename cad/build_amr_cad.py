#!/usr/bin/env python3
"""
Parametric 3D CAD generator for a 6-wheel mid-drive AMR platform.
All subsystems are positioned with explicit mechanical clearances (zero interpenetration).

Coordinate convention for exported meshes:
  +X = forward, +Y = left, +Z = up
  - Chassis/pod/payload meshes are exported in `base_link` frame (origin at Z = 0.125 m above floor).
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
MESH_DIR = ROOT / "ros2" / "amr_sim" / "meshes"
PREVIEW_PATH = CAD_DIR / "amr_preview.png"

# Key dimensions in millimeters
WHEEL_RADIUS = 125.0
WHEEL_WIDTH = 63.0
TRACK_HALF = 282.0  # inner wheel face at +-250.5 mm (10.5 mm clear of 480 mm frame)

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
UPPER_RAIL_Z0 = 285.0
DECK_T = 6.0
DECK_TOP_Z = UPPER_RAIL_Z0 + RAIL_T + DECK_T  # 321 mm


def box_at(lx: float, wy: float, hz: float, cx: float, cy: float, cz: float):
    return Location((cx, cy, cz)) * Box(lx, wy, hz)


def cyl_z_at(r: float, h: float, cx: float, cy: float, cz: float):
    return Location((cx, cy, cz)) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.CENTER))


def cyl_y_at(r: float, h: float, cx: float, cy: float, cz: float):
    return Location((cx, cy, cz), (90, 0, 0)) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.CENTER))


def cyl_x_at(r: float, h: float, cx: float, cy: float, cz: float):
    return Location((cx, cy, cz), (0, 90, 0)) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.CENTER))


def build_chassis_frame():
    """Build 3030 T-slot Al frame, deck plate, UHMWPE skid, motors, swingarms, casters, and battery."""
    parts = []

    z_low = LOWER_RAIL_Z0 + RAIL_T / 2.0  # 148 mm
    z_high = UPPER_RAIL_Z0 + RAIL_T / 2.0  # 300 mm
    y_rail = FRAME_W / 2.0 - RAIL_T / 2.0  # 225 mm
    cross_w = FRAME_W - 2 * RAIL_T  # 420 mm

    # Lower & upper 800 mm 3030 longitudinal rails
    for sy in (-1, 1):
        parts.append(box_at(FRAME_L, RAIL_T, RAIL_T, 0, sy * y_rail, z_low))
        parts.append(box_at(FRAME_L, RAIL_T, RAIL_T, 0, sy * y_rail, z_high))

    # Lower 420 mm cross members (between longitudinal rails)
    for cx in (-385.0, -190.0, 0.0, 190.0, 385.0):
        parts.append(box_at(RAIL_T, cross_w, RAIL_T, cx, 0, z_low))

    # Upper 420 mm cross members
    for cx in (-385.0, -100.0, 100.0, 385.0):
        parts.append(box_at(RAIL_T, cross_w, RAIL_T, cx, 0, z_high))

    # 8x Vertical 3030 uprights (Z = 163..285 mm)
    upright_h = UPPER_RAIL_Z0 - (LOWER_RAIL_Z0 + RAIL_T)  # 122 mm
    z_up = (LOWER_RAIL_Z0 + RAIL_T) + upright_h / 2.0
    for cx in (-385.0, -190.0, 190.0, 385.0):
        for sy in (-1, 1):
            parts.append(box_at(RAIL_T, RAIL_T, upright_h, cx, sy * y_rail, z_up))

    # 6 mm Aluminium Top Deck Plate (Z = 315..321 mm)
    parts.append(box_at(FRAME_L, FRAME_W, DECK_T, 0.0, 0.0, UPPER_RAIL_Z0 + RAIL_T + DECK_T / 2.0))

    # 8 mm UHMWPE belly skid plate (500 x 350 x 8 mm, Z = 125..133 mm)
    parts.append(box_at(500.0, 350.0, SKID_T, 0.0, 0.0, GROUND_CLEARANCE + SKID_T / 2.0))

    # 25.6V 36Ah LiFePO4 Battery Pack (147 x 203 x 145 mm) between x=0 and x=+190 cross-members
    parts.append(box_at(147.0, 203.0, 145.0, 95.0, 0.0, LOWER_RAIL_Z0 + 145.0 / 2.0))

    # 2x Yalu 250W Geared Motors inside rear-mid bay (x = -85 mm) + external offset swingarms
    for sy in (-1, 1):
        parts.append(cyl_y_at(54.0, 128.0, -85.0, sy * 135.0, 219.0))
        # Offset swingarm plate outside 480 mm frame (y = +-244.5 mm), clear of wheels (+-250.5 mm)
        parts.append(box_at(135.0, 9.0, 70.0, -42.5, sy * 244.5, 192.0))
        # Drive axle stub spanning swingarm (y=244.5) to wheel inner face (y=250.5)
        parts.append(cyl_y_at(12.0, 6.0, 0.0, sy * 247.5, WHEEL_RADIUS))

    # 4x Corner Swivel Casters (125x50 mm, Z = 0..125 mm) + fork up to lower rail bottom (Z = 133 mm)
    for sx in (-1, 1):
        for sy in (-1, 1):
            cx, cy = sx * CASTER_X, sy * CASTER_Y
            parts.append(cyl_y_at(CASTER_RADIUS, CASTER_WIDTH, cx, cy, CASTER_RADIUS))
            parts.append(box_at(56.0, 62.0, 70.5, cx, cy, CASTER_RADIUS + 35.25))
            # Corner spring-bogie shock inside side rail bay
            parts.append(cyl_z_at(14.0, upright_h - 4.0, sx * 290.0, sy * y_rail, z_up))

    # 4x Corner ToF bumper pods mounted flush outside lower frame corners
    for sx in (-1, 1):
        for sy in (-1, 1):
            parts.append(box_at(16.0, 28.0, 24.0, sx * 408.0, sy * 195.0, z_low))

    # Front nose bracket for OAK-D Lite
    parts.append(box_at(12.0, 100.0, 24.0, 406.0, 0.0, 305.0))

    # Rigid LiDAR arch mounted on top of Quick-Dock Pod (Z = 461..707 mm)
    arch_z0 = 461.0
    arch_top_z = 698.0
    arch_x = 220.0
    for sy in (-1, 1):
        parts.append(box_at(24.0, 24.0, arch_top_z - arch_z0, arch_x, sy * 110.0, (arch_z0 + arch_top_z) / 2.0))
    parts.append(box_at(95.0, 244.0, 12.0, arch_x, 0.0, arch_top_z + 6.0))

    return Compound(children=parts)


def build_quick_dock_pod():
    """IP67 Quick-Dock Pod (280 x 420 x 140 mm) sitting flush on deck plate (Z = 321..461 mm)."""
    parts = []
    z0 = DECK_TOP_Z  # 321 mm
    parts.append(box_at(280.0, 420.0, 140.0, 240.0, 0.0, z0 + 70.0))
    # E-Stop switch
    parts.append(cyl_z_at(18.0, 20.0, 330.0, 165.0, z0 + 150.0))
    parts.append(cyl_z_at(22.0, 12.0, 330.0, 165.0, z0 + 166.0))
    # GNSS puck
    parts.append(cyl_z_at(24.0, 16.0, 150.0, -145.0, z0 + 148.0))
    # Dual RF whip antennas
    parts.append(cyl_z_at(5.0, 110.0, 140.0, 175.0, z0 + 195.0))
    parts.append(cyl_z_at(5.0, 95.0, 175.0, 175.0, z0 + 187.5))
    return Compound(children=parts)


def build_payload_bay_module():
    """40L Payload Bay (400 x 300 x 330 mm) sitting cleanly on top deck cradle (Z = 341..671 mm)."""
    parts = []
    z_deck = DECK_TOP_Z  # 321 mm
    # Cradle rails flanking payload bay on top deck (Z = 321..341 mm)
    for sy in (-1, 1):
        parts.append(box_at(400.0, 18.0, 20.0, -185.0, sy * 162.0, z_deck + 10.0))
    # Floor cradle cross-bars (Z = 321..341 mm)
    for cx in (-350.0, -20.0):
        parts.append(box_at(24.0, 306.0, 20.0, cx, 0.0, z_deck + 10.0))
    # 40L Payload Bay (400 x 300 x 330 mm) above cradle (Z = 341..671 mm)
    parts.append(box_at(400.0, 300.0, 330.0, -185.0, 0.0, z_deck + 20.0 + 165.0))
    # 24V 1500N Linear lift actuator in gap between payload bay and pod
    parts.append(Location((48.0, 0.0, z_deck + 85.0), (0, -20, 0)) * Cylinder(16.0, 160.0))
    # Rear intake ramp behind rear frame (x < -405 mm)
    parts.append(Location((-450.0, 0.0, 220.0), (0, 24, 0)) * Box(10.0, 280.0, 160.0))
    return Compound(children=parts)


def build_drive_wheel():
    tire = cyl_y_at(WHEEL_RADIUS, WHEEL_WIDTH, 0, 0, 0)
    hub = cyl_y_at(70.0, WHEEL_WIDTH, 0, 0, 0)
    return Compound(children=[tire, hub])


def build_lidar_l2():
    base = cyl_z_at(37.5, 28.0, 0, 0, -10.0)
    dome = cyl_z_at(35.0, 34.0, 0, 0, 18.0)
    return Compound(children=[base, dome])


def build_oakd_lite():
    body = box_at(17.5, 91.0, 28.0, 0, 0, 0)
    lenses = [cyl_x_at(6.0, 5.0, 10.0, dy, 0) for dy in (-30.0, 0.0, 30.0)]
    return Compound(children=[body] + lenses)


def export_mesh_meters(shape, out_path: Path, z_offset_mm: float = 0.0):
    tmp_mm = out_path.with_suffix(".tmp_mm.stl")
    shifted = Location((0, 0, z_offset_mm)) * shape if z_offset_mm != 0.0 else shape
    export_stl(shifted, str(tmp_mm), tolerance=0.25, angular_tolerance=0.25)
    mesh = trimesh.load_mesh(str(tmp_mm))
    mesh.apply_scale(0.001)
    mesh.export(str(out_path))
    tmp_mm.unlink(missing_ok=True)
    return mesh


def verify_no_intersections(named_shapes):
    """Verify major assembly subsystems have zero solid intersection volume."""
    for i in range(len(named_shapes)):
        n1, s1 = named_shapes[i]
        for j in range(i + 1, len(named_shapes)):
            n2, s2 = named_shapes[j]
            inter = s1.intersect(s2)
            vol = sum(sol.volume for sol in inter.solids()) if inter else 0.0
            if vol > 1.0:  # > 1 mm^3 tolerance
                raise RuntimeError(f"Physical collision detected between {n1} and {n2}: {vol:.1f} mm^3")
            print(f"Clearance OK: {n1} <-> {n2} (overlap={vol:.2f} mm^3)")


def render_preview(meshes_with_colors, out_path: Path):
    fig = plt.figure(figsize=(14, 10), dpi=150)
    fig.patch.set_facecolor("#090a0d")
    views = [
        ("Isometric View", 26, -42),
        ("Side View (+X Right)", 6, -90),
        ("Front View (+X Toward Viewer)", 10, 0),
        ("Top View (+X Right)", 90, -90),
    ]
    all_pts = np.vstack([m.vertices for m, _ in meshes_with_colors])
    mins, maxs = all_pts.min(axis=0), all_pts.max(axis=0)
    center = (mins + maxs) / 2.0
    span = max((maxs - mins).max() * 0.62, 0.35)

    for idx, (title, elev, azim) in enumerate(views, start=1):
        ax = fig.add_subplot(2, 2, idx, projection="3d")
        ax.set_facecolor("#101216")
        for mesh, color in meshes_with_colors:
            verts = mesh.vertices
            faces = mesh.faces
            step = max(1, len(faces) // 2500)
            tris = verts[faces[::step]]
            poly = Poly3DCollection(tris, facecolor=color, edgecolor="#090a0d", linewidths=0.12, alpha=0.95)
            ax.add_collection3d(poly)
        ax.set_xlim(center[0] - span, center[0] + span)
        ax.set_ylim(center[1] - span, center[1] + span)
        ax.set_zlim(0.0, center[2] + span * 1.1)
        ax.view_init(elev=elev, azim=azim)
        ax.set_title(title, color="#e8eaed", fontsize=11, pad=8)
        ax.tick_params(colors="#7d8590", labelsize=7)
        for pane in (ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane):
            pane.set_facecolor((0.07, 0.08, 0.10, 0.45))
            pane.set_edgecolor((0.18, 0.21, 0.25, 0.5))

    fig.suptitle("6-Wheel Differential AMR — CAD Assembly", color="#e8eaed", fontsize=13, fontweight="bold", y=0.98)
    plt.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(str(out_path), facecolor=fig.get_facecolor())
    plt.close(fig)


def main():
    CAD_DIR.mkdir(parents=True, exist_ok=True)
    MESH_DIR.mkdir(parents=True, exist_ok=True)

    chassis = build_chassis_frame()
    pod = build_quick_dock_pod()
    payload_bay = build_payload_bay_module()
    wheel = build_drive_wheel()
    lidar = build_lidar_l2()
    oakd = build_oakd_lite()

    wheel_l = Location((0.0, TRACK_HALF, WHEEL_RADIUS)) * wheel
    wheel_r = Location((0.0, -TRACK_HALF, WHEEL_RADIUS)) * wheel
    lidar_placed = Location((220.0, 0.0, 735.0)) * lidar
    oakd_placed = Location((424.0, 0.0, 305.0), (0, 10, 0)) * oakd

    verify_no_intersections([
        ("chassis", chassis),
        ("pod", pod),
        ("payload_bay", payload_bay),
        ("wheel_left", wheel_l),
        ("wheel_right", wheel_r),
        ("lidar", lidar_placed),
        ("oakd", oakd_placed),
    ])

    assembly = Compound(children=[chassis, pod, payload_bay, wheel_l, wheel_r, lidar_placed, oakd_placed])
    step_path = CAD_DIR / "amr_assembly.step"
    export_step(assembly, str(step_path))

    m_chassis = export_mesh_meters(chassis, MESH_DIR / "chassis_frame.stl", z_offset_mm=-WHEEL_RADIUS)
    m_pod = export_mesh_meters(pod, MESH_DIR / "quick_dock_pod.stl", z_offset_mm=-WHEEL_RADIUS)
    m_payload = export_mesh_meters(payload_bay, MESH_DIR / "payload_bay.stl", z_offset_mm=-WHEEL_RADIUS)
    m_wheel = export_mesh_meters(wheel, MESH_DIR / "drive_wheel.stl", z_offset_mm=0.0)
    m_lidar = export_mesh_meters(lidar, MESH_DIR / "lidar_l2.stl", z_offset_mm=0.0)
    m_oakd = export_mesh_meters(oakd, MESH_DIR / "oakd_lite.stl", z_offset_mm=0.0)

    def shifted(m, dx=0.0, dy=0.0, dz=0.0, pitch_deg=0.0):
        mc = m.copy()
        if pitch_deg != 0.0:
            mc.apply_transform(trimesh.transformations.rotation_matrix(math.radians(pitch_deg), [0, 1, 0]))
        mc.apply_translation([dx, dy, dz])
        return mc

    render_preview([
        (shifted(m_chassis, dz=0.125), "#7d8590"),
        (shifted(m_pod, dz=0.125), "#2563eb"),
        (shifted(m_payload, dz=0.125), "#10b981"),
        (shifted(m_wheel, dy=TRACK_HALF * 0.001, dz=0.125), "#1e293b"),
        (shifted(m_wheel, dy=-TRACK_HALF * 0.001, dz=0.125), "#1e293b"),
        (shifted(m_lidar, dx=0.220, dz=0.735), "#ef4444"),
        (shifted(m_oakd, dx=0.424, dz=0.305, pitch_deg=10.0), "#f59e0b"),
    ], PREVIEW_PATH)

    print("Exported STEP:", step_path)


if __name__ == "__main__":
    main()
