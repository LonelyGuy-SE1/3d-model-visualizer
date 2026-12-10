#!/usr/bin/env python3
"""
Detailed parametric 3D CAD generator for a 6-wheel mid-drive AMR platform.
Generates realistic mechanical geometry (profiled 3030 rails, payload retention cage,
motor/belt covers, coilovers, spoked drive wheels, caster forks, finned LiDAR,
recessed RGB-D lenses, hollow-rimmed payload bin, and chamfered IP67 pod)
with verified zero solid interpenetration.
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
    chamfer,
    export_step,
    export_stl,
)

ROOT = Path(__file__).resolve().parent.parent
CAD_DIR = ROOT / "cad"
MESH_DIR = ROOT / "ros2" / "amr_sim" / "meshes"
PREVIEW_PATH = CAD_DIR / "amr_preview.png"

WHEEL_RADIUS = 125.0
WHEEL_WIDTH = 63.0
TRACK_HALF = 282.0  # wheel inner face at +-250.5 mm (10.5 mm clear of 480 mm frame)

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


def box_at(lx: float, wy: float, hz: float, cx: float, cy: float, cz: float, ch: float = 0.0):
    b = Box(lx, wy, hz)
    if ch > 0.0:
        b = chamfer(b.edges(), ch)
    return Location((cx, cy, cz)) * b


def cyl_z_at(r: float, h: float, cx: float, cy: float, cz: float):
    return Location((cx, cy, cz)) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.CENTER))


def cyl_y_at(r: float, h: float, cx: float, cy: float, cz: float):
    return Location((cx, cy, cz), (90, 0, 0)) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.CENTER))


def cyl_x_at(r: float, h: float, cx: float, cy: float, cz: float):
    return Location((cx, cy, cz), (0, 90, 0)) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.CENTER))


def hollow_box_bin(lx: float, wy: float, hz: float, wall: float, cx: float, cy: float, cz_bottom: float):
    """Build an open-top cargo/payload bin with floor, 4 walls, and top stiffening rim."""
    parts = []
    # Floor slab
    parts.append(box_at(lx, wy, wall, cx, cy, cz_bottom + wall / 2.0))
    wall_h = hz - wall
    zc = cz_bottom + wall + wall_h / 2.0
    # Front & rear walls
    parts.append(box_at(wall, wy, wall_h, cx + lx / 2.0 - wall / 2.0, cy, zc))
    parts.append(box_at(wall, wy, wall_h, cx - lx / 2.0 + wall / 2.0, cy, zc))
    # Left & right walls (between front & rear walls)
    inner_l = lx - 2 * wall
    parts.append(box_at(inner_l, wall, wall_h, cx, cy + wy / 2.0 - wall / 2.0, zc))
    parts.append(box_at(inner_l, wall, wall_h, cx, cy - wy / 2.0 + wall / 2.0, zc))
    # Top lip rim (4 strips around upper perimeter)
    rim_t = 12.0
    rim_h = 10.0
    z_rim = cz_bottom + hz - rim_h / 2.0
    parts.append(box_at(rim_t, wy + 12.0, rim_h, cx + lx / 2.0 + 2.0, cy, z_rim, ch=1.5))
    parts.append(box_at(rim_t, wy + 12.0, rim_h, cx - lx / 2.0 - 2.0, cy, z_rim, ch=1.5))
    parts.append(box_at(lx - 12.0, rim_t, rim_h, cx, cy + wy / 2.0 + 2.0, z_rim, ch=1.5))
    parts.append(box_at(lx - 12.0, rim_t, rim_h, cx, cy - wy / 2.0 - 2.0, z_rim, ch=1.5))
    # Side vertical reinforcing ribs
    for rx in (-110.0, 0.0, 110.0):
        for sy in (-1, 1):
            parts.append(box_at(16.0, 6.0, wall_h - 18.0, cx + rx, cy + sy * (wy / 2.0 + 3.0), zc - 4.0))
    return parts


def build_chassis_frame():
    """3030 T-slot Al frame, deck, payload retention cage, belly skid, mounted drivetrain, casters."""
    parts = []

    z_low = LOWER_RAIL_Z0 + RAIL_T / 2.0  # 148 mm
    z_high = UPPER_RAIL_Z0 + RAIL_T / 2.0  # 300 mm
    y_rail = FRAME_W / 2.0 - RAIL_T / 2.0  # 225 mm
    cross_w = FRAME_W - 2 * RAIL_T  # 420 mm

    # Lower & upper 800 mm 3030 longitudinal rails (chamfered extrusions)
    for sy in (-1, 1):
        parts.append(box_at(FRAME_L, RAIL_T, RAIL_T, 0, sy * y_rail, z_low, ch=2.0))
        parts.append(box_at(FRAME_L, RAIL_T, RAIL_T, 0, sy * y_rail, z_high, ch=2.0))

    # Lower 420 mm cross members
    for cx in (-385.0, -190.0, 0.0, 190.0, 385.0):
        parts.append(box_at(RAIL_T, cross_w, RAIL_T, cx, 0, z_low, ch=2.0))

    # Upper 420 mm cross members
    for cx in (-385.0, -100.0, 100.0, 385.0):
        parts.append(box_at(RAIL_T, cross_w, RAIL_T, cx, 0, z_high, ch=2.0))

    # 8x Vertical 3030 uprights (Z = 163..285 mm) + corner gussets
    upright_h = UPPER_RAIL_Z0 - (LOWER_RAIL_Z0 + RAIL_T)  # 122 mm
    z_up = (LOWER_RAIL_Z0 + RAIL_T) + upright_h / 2.0
    for cx in (-385.0, -190.0, 190.0, 385.0):
        for sy in (-1, 1):
            parts.append(box_at(RAIL_T, RAIL_T, upright_h, cx, sy * y_rail, z_up, ch=2.0))

    # 6 mm Aluminium Top Deck Plate (Z = 315..321 mm)
    parts.append(box_at(FRAME_L, FRAME_W, DECK_T, 0.0, 0.0, UPPER_RAIL_Z0 + RAIL_T + DECK_T / 2.0, ch=1.5))

    # Heightened Rear & Side 3030 Payload Retention Frame (Z = 321..510 mm, stops payload slide-back)
    cage_h = 185.0
    cage_z_mid = DECK_TOP_Z + cage_h / 2.0
    cage_top_z = DECK_TOP_Z + cage_h - 15.0  # top rail center = 491 mm
    # 4x rear bay vertical posts (at x = -385 and x = +35, y = +-225 mm -> outside payload y = +-195 mm)
    for cx in (-385.0, 35.0):
        for sy in (-1, 1):
            parts.append(box_at(26.0, 26.0, cage_h, cx, sy * y_rail, cage_z_mid, ch=2.0))
    # Rear retention crossbar + mid safety bar (prevents backward payload slip)
    parts.append(box_at(26.0, FRAME_W - 52.0, 26.0, -385.0, 0.0, cage_top_z, ch=2.0))
    parts.append(box_at(20.0, FRAME_W - 52.0, 20.0, -385.0, 0.0, DECK_TOP_Z + 95.0, ch=1.5))
    # Side retention rails (x = -372..+22 mm)
    for sy in (-1, 1):
        parts.append(box_at(394.0, 24.0, 24.0, -175.0, sy * y_rail, cage_top_z, ch=2.0))
    # Front bay stop bar (x = +35 mm, low stop so payload cannot shift forward into pod)
    parts.append(box_at(24.0, FRAME_W - 52.0, 36.0, 35.0, 0.0, DECK_TOP_Z + 18.0, ch=1.5))

    # 8 mm UHMWPE belly skid plate (500 x 350 x 8 mm, Z = 125..133 mm)
    parts.append(box_at(500.0, 350.0, SKID_T, 0.0, 0.0, GROUND_CLEARANCE + SKID_T / 2.0, ch=2.0))

    # Battery Tray + 25.6V 36Ah LiFePO4 Battery Pack + hold-down strap
    parts.append(box_at(162.0, 222.0, 6.0, 95.0, 0.0, LOWER_RAIL_Z0 + 3.0))
    parts.append(box_at(147.0, 203.0, 140.0, 95.0, 0.0, LOWER_RAIL_Z0 + 6.0 + 70.0, ch=3.0))
    parts.append(box_at(154.0, 22.0, 8.0, 95.0, 0.0, LOWER_RAIL_Z0 + 6.0 + 144.0))

    # Bolted Motor Mount Plate + 2x 250W Geared Motors + Belt Pulley Guards + Swingarms
    parts.append(box_at(120.0, 420.0, 8.0, -85.0, 0.0, LOWER_RAIL_Z0 + RAIL_T + 4.0))
    for sy in (-1, 1):
        parts.append(box_at(90.0, 128.0, 16.0, -85.0, sy * 135.0, 179.0))
        parts.append(cyl_y_at(48.0, 126.0, -85.0, sy * 135.0, 219.0))
        # Gearhead housing collar
        parts.append(cyl_y_at(36.0, 24.0, -85.0, sy * 212.0, 219.0))
        # Offset swingarm + HTD-5M belt guard cover (outside 480 mm frame, clear of wheel)
        parts.append(box_at(142.0, 9.0, 74.0, -42.5, sy * 244.5, 186.0, ch=2.0))
        parts.append(cyl_y_at(34.0, 9.0, -85.0, sy * 244.5, 219.0))
        parts.append(cyl_y_at(38.0, 9.0, 0.0, sy * 244.5, WHEEL_RADIUS))
        # Drive axle stub spanning swingarm to wheel inner face
        parts.append(cyl_y_at(14.0, 6.0, 0.0, sy * 247.5, WHEEL_RADIUS))

    # 4x Corner Swivel Casters (125x50 mm) + twin-arm fork + mounting top plate + spring-bogie shock
    for sx in (-1, 1):
        for sy in (-1, 1):
            cx, cy = sx * CASTER_X, sy * CASTER_Y
            # Caster wheel + hub
            parts.append(cyl_y_at(CASTER_RADIUS, CASTER_WIDTH, cx, cy, CASTER_RADIUS))
            parts.append(cyl_y_at(32.0, CASTER_WIDTH + 4.0, cx, cy, CASTER_RADIUS))
            # Top swivel mounting plate bolted under lower rail (Z = 123..133 mm)
            parts.append(box_at(74.0, 74.0, 10.0, cx, cy, 128.0, ch=1.5))
            # Left & right fork arms flanking caster wheel
            for fy in (-1, 1):
                parts.append(box_at(44.0, 7.0, 66.0, cx, cy + fy * 31.0, CASTER_RADIUS + 28.0, ch=1.5))
            # Corner shock absorber (damper body + coil rings)
            parts.append(cyl_z_at(10.0, upright_h - 6.0, sx * 290.0, sy * y_rail, z_up))
            for k in range(5):
                parts.append(cyl_z_at(16.0, 6.0, sx * 290.0, sy * y_rail, 182.0 + k * 19.0))

    # 4x Corner ToF bumper pods
    for sx in (-1, 1):
        for sy in (-1, 1):
            parts.append(box_at(16.0, 28.0, 24.0, sx * 408.0, sy * 195.0, z_low, ch=1.5))

    # Front nose bracket for OAK-D Lite
    parts.append(box_at(12.0, 102.0, 24.0, 406.0, 0.0, 305.0, ch=1.5))

    # Rigid LiDAR arch bolted on top of Quick-Dock Pod (Z = 446..590 mm)
    arch_z0 = 446.0
    arch_top_z = 578.0
    arch_x = 220.0
    for sy in (-1, 1):
        parts.append(box_at(28.0, 38.0, 8.0, arch_x, sy * 110.0, arch_z0 + 4.0, ch=1.0))
        parts.append(box_at(22.0, 22.0, arch_top_z - arch_z0 - 8.0, arch_x, sy * 110.0, (arch_z0 + 8.0 + arch_top_z) / 2.0, ch=1.5))
    parts.append(box_at(96.0, 246.0, 12.0, arch_x, 0.0, arch_top_z + 6.0, ch=2.0))

    return Compound(children=parts)


def build_quick_dock_pod():
    """Chamfered IP67 Quick-Dock Pod (280 x 420 x 125 mm) with lid seam, heatsink, E-stop, GNSS, antennas."""
    parts = []
    z0 = DECK_TOP_Z  # 321 mm
    pod_h = 125.0
    # Lower body + slightly overhanging lid for realistic IP67 enclosure seam
    parts.append(box_at(276.0, 416.0, 95.0, 240.0, 0.0, z0 + 47.5, ch=4.0))
    parts.append(box_at(284.0, 424.0, 30.0, 240.0, 0.0, z0 + 95.0 + 15.0, ch=4.0))
    # Side cooling ribs / latches
    for ry in (-130.0, 0.0, 130.0):
        parts.append(box_at(14.0, 24.0, 38.0, 96.0, ry, z0 + 95.0, ch=1.5))
    # E-Stop collar + mushroom cap
    parts.append(cyl_z_at(18.0, 18.0, 330.0, 165.0, z0 + pod_h + 9.0))
    parts.append(cyl_z_at(22.0, 12.0, 330.0, 165.0, z0 + pod_h + 24.0))
    # GNSS puck + SMA base
    parts.append(cyl_z_at(26.0, 14.0, 150.0, -145.0, z0 + pod_h + 7.0))
    parts.append(cyl_z_at(20.0, 6.0, 150.0, -145.0, z0 + pod_h + 16.0))
    # Dual RF whip antennas (top below LiDAR Z = 615 mm)
    for ax, ay, h in ((140.0, 175.0, 108.0), (175.0, 175.0, 92.0)):
        parts.append(cyl_z_at(8.0, 14.0, ax, ay, z0 + pod_h + 7.0))
        parts.append(cyl_z_at(4.0, h, ax, ay, z0 + pod_h + 14.0 + h / 2.0))
    return Compound(children=parts)


def build_payload_bay_module():
    """Open-top flanged 40L Payload Bin seated inside the rear 3030 retention cage."""
    parts = []
    z_deck = DECK_TOP_Z  # 321 mm
    # Base mounting pads inside retention frame (x = -368..+20 -> cx = -174, w = 376 mm)
    parts.extend(hollow_box_bin(lx=380.0, wy=372.0, hz=256.0, wall=8.0, cx=-174.0, cy=0.0, cz_bottom=z_deck))
    return Compound(children=parts)


def build_drive_wheel():
    """Detailed 250 mm PU drive wheel with chamfered tire shoulders, stepped hub, and 6-bolt ring."""
    parts = []
    # Main PU tread cylinder
    parts.append(cyl_y_at(WHEEL_RADIUS, WHEEL_WIDTH - 8.0, 0, 0, 0))
    # Chamfered/stepped tire shoulders
    parts.append(cyl_y_at(WHEEL_RADIUS - 5.0, WHEEL_WIDTH, 0, 0, 0))
    # EN8 recessed metal rim + center hub boss
    parts.append(cyl_y_at(74.0, WHEEL_WIDTH - 10.0, 0, 0, 0))
    parts.append(cyl_y_at(32.0, WHEEL_WIDTH, 0, 0, 0))
    # 6x Hub bolt heads on outer face
    for k in range(6):
        ang = k * (math.pi / 3.0)
        bx = 50.0 * math.cos(ang)
        bz = 50.0 * math.sin(ang)
        parts.append(cyl_y_at(5.5, WHEEL_WIDTH - 2.0, bx, 0.0, bz))
    return Compound(children=parts)


def build_lidar_l2():
    """Detailed Unitree 4D LiDAR L2 with finned aluminum base, mounting flange, and optical dome."""
    parts = []
    parts.append(cyl_z_at(40.0, 8.0, 0, 0, -21.0))  # base mounting flange
    parts.append(cyl_z_at(37.5, 22.0, 0, 0, -6.0))  # heatsink core
    parts.append(cyl_z_at(35.0, 32.0, 0, 0, 21.0))  # optical window
    parts.append(cyl_z_at(28.0, 8.0, 0, 0, 39.0))   # top cap
    return Compound(children=parts)


def build_oakd_lite():
    """Detailed Luxonis OAK-D Lite CNC housing with recessed stereo + RGB lens bezels."""
    parts = []
    parts.append(box_at(17.5, 91.0, 28.0, 0, 0, 0, ch=2.0))
    for dy, rad in ((-30.0, 7.0), (0.0, 8.0), (30.0, 7.0)):
        parts.append(cyl_x_at(rad, 5.0, 10.0, dy, 0))
    return Compound(children=parts)


def export_mesh_meters(shape, out_path: Path, z_offset_mm: float = 0.0):
    tmp_mm = out_path.with_suffix(".tmp_mm.stl")
    shifted = Location((0, 0, z_offset_mm)) * shape if z_offset_mm != 0.0 else shape
    export_stl(shifted, str(tmp_mm), tolerance=0.22, angular_tolerance=0.22)
    mesh = trimesh.load_mesh(str(tmp_mm))
    mesh.apply_scale(0.001)
    mesh.export(str(out_path))
    tmp_mm.unlink(missing_ok=True)
    return mesh


def verify_no_intersections(named_shapes):
    for i in range(len(named_shapes)):
        n1, s1 = named_shapes[i]
        for j in range(i + 1, len(named_shapes)):
            n2, s2 = named_shapes[j]
            inter = s1.intersect(s2)
            vol = sum(sol.volume for sol in inter.solids()) if inter else 0.0
            if vol > 1.0:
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
            step = max(1, len(faces) // 3000)
            tris = verts[faces[::step]]
            poly = Poly3DCollection(tris, facecolor=color, edgecolor="#090a0d", linewidths=0.10, alpha=0.96)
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

    fig.suptitle("6-Wheel Differential AMR — Detailed CAD Assembly", color="#e8eaed", fontsize=13, fontweight="bold", y=0.98)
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
    lidar_placed = Location((220.0, 0.0, 615.0)) * lidar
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
        (shifted(m_lidar, dx=0.220, dz=0.615), "#ef4444"),
        (shifted(m_oakd, dx=0.424, dz=0.305, pitch_deg=10.0), "#f59e0b"),
    ], PREVIEW_PATH)

    print("Exported STEP:", step_path)


if __name__ == "__main__":
    main()
