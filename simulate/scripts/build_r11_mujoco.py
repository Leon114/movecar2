"""Build MuJoCo R11 full-car model (with QR camera & crane) integrated into CUMT arena."""

import json
from math import atan2, degrees
from pathlib import Path
import struct
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from PIL import Image, ImageDraw
import trimesh


SIMULATE = Path(__file__).resolve().parents[1]
ASSETS = SIMULATE / "assets"
RAW_MESH_DIR = ASSETS / "meshes" / "r11"
MJ_MESH_DIR = ASSETS / "meshes" / "r11_mj"
OUTPUTS = SIMULATE / "outputs"
KIN_PATH = OUTPUTS / "r11_kinematics.json"
TREE_PATH = OUTPUTS / "r11_assembly_tree.json"

LINKS = (
    "link0_base",
    "link1_yaw",
    "link2_z",
    "link3_r",
    "link4_finger_left",
    "link5_finger_right",
)


def fmt(vals):
    return " ".join(f"{float(v):.6f}" for v in vals)


def decimate_mesh_voxel(mesh: trimesh.Trimesh, max_faces: int) -> trimesh.Trimesh:
    """Fast numpy vertex-clustering decimation (keeps exact scale/bounds, drops micro-tessellation)."""
    if len(mesh.faces) <= max_faces:
        return mesh
    verts = np.asarray(mesh.vertices, dtype=np.float64)
    faces = np.asarray(mesh.faces, dtype=np.int64)
    span = verts.max(axis=0) - verts.min(axis=0)
    # Choose voxel size heuristically and refine until under max_faces
    voxel = max(float(span.max()) / 260.0, 0.0005)
    for _ in range(8):
        q = np.floor((verts - verts.min(axis=0)) / voxel).astype(np.int64)
        _, inv, counts = np.unique(q, axis=0, return_inverse=True, return_counts=True)
        new_f = inv[faces]
        # Drop degenerate triangles
        valid = (new_f[:, 0] != new_f[:, 1]) & (new_f[:, 1] != new_f[:, 2]) & (new_f[:, 0] != new_f[:, 2])
        new_f = new_f[valid]
        # Deduplicate triangles (order-insensitive)
        sorted_f = np.sort(new_f, axis=1)
        _, uniq_idx = np.unique(sorted_f, axis=0, return_index=True)
        new_f = new_f[uniq_idx]
        if len(new_f) <= max_faces:
            # Average vertices per occupied voxel
            new_v = np.zeros((len(counts), 3), dtype=np.float64)
            np.add.at(new_v, inv, verts)
            new_v /= counts[:, None]
            return trimesh.Trimesh(vertices=new_v, faces=new_f, process=False)
        voxel *= 1.35
    new_v = np.zeros((len(counts), 3), dtype=np.float64)
    np.add.at(new_v, inv, verts)
    new_v /= counts[:, None]
    return trimesh.Trimesh(vertices=new_v, faces=new_f, process=False)


def sw_m_to_body(pts_m, origin_sw_m):
    """Right-handed SW (+Y up, -Z trays, +Z QR cam) -> MuJoCo Body (+X W-front, +Y A-trays, +Z up)."""
    pts = np.asarray(pts_m, dtype=np.float64)
    x_sw, y_sw, z_sw = pts[..., 0], pts[..., 1], pts[..., 2]
    ox, oy, oz = origin_sw_m
    xb = x_sw - ox
    yb = -(z_sw - oz)
    zb = y_sw - oy
    return np.stack([xb, yb, zb], axis=-1)


def sw_dir_to_body(vec):
    v = np.asarray(vec, dtype=np.float64)
    out = np.array([v[0], -v[2], v[1]], dtype=np.float64)
    n = np.linalg.norm(out)
    return out / n if n > 1e-12 else out


def sw_box_mm_to_body_center_half(box_mm, origin_sw_m):
    p0 = sw_m_to_body(np.asarray(box_mm["min"]) / 1000.0, origin_sw_m)
    p1 = sw_m_to_body(np.asarray(box_mm["max"]) / 1000.0, origin_sw_m)
    lo = np.minimum(p0, p1)
    hi = np.maximum(p0, p1)
    return (lo + hi) * 0.5, (hi - lo) * 0.5


def main():
    sys.stdout.reconfigure(encoding="utf-8", line_buffering=True)
    kin = json.loads(KIN_PATH.read_text(encoding="utf-8"))
    b0 = np.asarray(kin["stl_summary"]["link0_base"]["bounds_m"], dtype=np.float64)

    # Robot body origin: XY centered on link0_base footprint, Z=0 at wheel contact patch
    origin_sw_m = (
        float((b0[0, 0] + b0[1, 0]) * 0.5),
        float(b0[0, 1]),
        float((b0[0, 2] + b0[1, 2]) * 0.5),
    )

    yaw_axis_b = sw_m_to_body(np.asarray(kin["yaw_axis_center_mm"]) / 1000.0, origin_sw_m)
    r_axis_b = sw_dir_to_body(kin["r_extension_axis"])
    r_axis_b[2] = 0.0
    r_axis_b /= np.linalg.norm(r_axis_b)
    cad_arm_deg = degrees(atan2(r_axis_b[1], r_axis_b[0]))

    fl_pivot_b = sw_m_to_body(np.asarray(kin["finger_left_pivot_mm"]) / 1000.0, origin_sw_m)
    fr_pivot_b = sw_m_to_body(np.asarray(kin["finger_right_pivot_mm"]) / 1000.0, origin_sw_m)
    maix_pos_b = sw_m_to_body(np.asarray(kin["maixcam"]["lens_front_mm"]) / 1000.0, origin_sw_m)
    qr_pos_b = sw_m_to_body(np.asarray(kin["qr_camera"]["lens_front_mm"]) / 1000.0, origin_sw_m)
    qr_dir_b = sw_dir_to_body(kin["qr_camera"]["view_direction"])

    # In R11, MGN9H slider is fixed on link2_z while the 200mm rail+rack (link3_r) slides FORWARD (+r_axis_b)
    rail_c, rail_h = sw_box_mm_to_body_center_half(kin["r_rail_box_mm"], origin_sw_m)
    sl_c, sl_h = sw_box_mm_to_body_center_half(kin["r_slider_box_mm"], origin_sw_m)
    rail_s = float(np.dot(rail_c - yaw_axis_b, r_axis_b))
    sl_s = float(np.dot(sl_c - yaw_axis_b, r_axis_b))
    # Moving rail spans [rail_s - 0.100, rail_s + 0.100] at q=0; fixed slider spans [sl_s - 0.023, sl_s + 0.023]
    r_slide_min = round(min(0.0, (sl_s + 0.023) - (rail_s + 0.100)), 4)  # slight backward margin (~-0.002 m)
    r_slide_max = round(max(0.140, (sl_s - 0.023) - (rail_s - 0.100)), 4)  # full forward extension (~+0.152 m)

    # Exact circular jaw pocket center measured from link4/link5 STL inner arc:
    # s_pocket = 158.0 mm along r_axis_b, q_pocket = 48.6 mm along r_perp, z = 167.7 mm (jaw z=[163.2, 172.2])
    r_perp = np.array([-r_axis_b[1], r_axis_b[0], 0.0], dtype=np.float64)
    s_pocket = 0.1580
    q_pocket = 0.0486
    z_pocket = 0.1677
    grip_center_b = np.array([
        yaw_axis_b[0] + s_pocket * r_axis_b[0] + q_pocket * r_perp[0],
        yaw_axis_b[1] + s_pocket * r_axis_b[1] + q_pocket * r_perp[1],
        z_pocket,
    ], dtype=np.float64)
    claw_z_bottom_b = 0.1632

    # Z downward stroke: CAD is at top (~4.7 mm below top); floor pickup needs finger bottom ~12 mm above floor
    z_slide_min = -0.004
    z_slide_max = round(max(0.152, claw_z_bottom_b - 0.008), 4)

    # Tray cup centers in body frame & cylindrical coords relative to Yaw axis
    trays_body = []
    for idx, cup in enumerate(kin["tray_cups_mm"], 1):
        pt_b = sw_m_to_body(np.array([cup["x_mm"], cup["y_mm"], cup["z_mm"]]) / 1000.0, origin_sw_m)
        rel = pt_b - yaw_axis_b
        rad_m = float(np.hypot(rel[0], rel[1]))
        ang_deg = degrees(atan2(rel[1], rel[0]))
        trays_body.append({
            "slot": idx,
            "pos_body_m": pt_b.round(6).tolist(),
            "yaw_from_x_deg": round(ang_deg, 3),
            "yaw_from_cad_deg": round(ang_deg - cad_arm_deg, 3),
            "radius_from_yaw_mm": round(rad_m * 1000.0, 2),
            "inner_r_mm": cup["inner_r_mm"],
        })

    # Transform & decimate the 6 visual STLs into local body frames
    MJ_MESH_DIR.mkdir(parents=True, exist_ok=True)
    frame_origins = {
        "link0_base": np.zeros(3),
        "link1_yaw": yaw_axis_b,
        "link2_z": yaw_axis_b,
        "link3_r": yaw_axis_b,
        "link4_finger_left": fl_pivot_b,
        "link5_finger_right": fr_pivot_b,
    }
    face_caps = {
        "link0_base": 55_000,
        "link1_yaw": 25_000,
        "link2_z": 35_000,
        "link3_r": 25_000,
        "link4_finger_left": 10_000,
        "link5_finger_right": 10_000,
    }
    mesh_bounds_local = {}
    rebuild_meshes = "--rebuild-meshes" in sys.argv
    for name in LINKS:
        out_stl = MJ_MESH_DIR / f"{name}.stl"
        if out_stl.exists() and not rebuild_meshes:
            m_opt = trimesh.load_mesh(out_stl, file_type="stl", process=False)
            mesh_bounds_local[name] = m_opt.bounds.round(6).tolist()
            continue
        m = trimesh.load_mesh(RAW_MESH_DIR / f"{name}.stl", file_type="stl", process=False)
        v_body = sw_m_to_body(m.vertices, origin_sw_m) - frame_origins[name]
        m_local = trimesh.Trimesh(vertices=v_body, faces=m.faces, process=False)
        m_opt = decimate_mesh_voxel(m_local, face_caps[name])
        m_opt.export(out_stl, file_type="stl")
        mesh_bounds_local[name] = m_opt.bounds.round(6).tolist()
        print(f"  网格 {name}: {len(m.faces):,} -> {len(m_opt.faces):,} 三角面 ({out_stl.stat().st_size/1024:.0f} KB)", flush=True)

    # Extract exact collision primitives for R-rack tail, MaixCAM, Z-column, tray cups, and chassis
    base_bounds = np.asarray(mesh_bounds_local["link0_base"])
    base_c = (base_bounds[0] + base_bounds[1]) * 0.5
    base_h = (base_bounds[1] - base_bounds[0]) * 0.5

    # Rack tail box in link3_r local frame (relative to yaw_axis_b)
    # Use oriented box aligned with r_axis_b for exact rack geometry!
    rack_raw = sw_m_to_body(np.asarray(kin["r_rack_box_mm"]["center"]) / 1000.0, origin_sw_m) - yaw_axis_b
    # Rack is 200 mm long along r_axis_b, ~16 mm wide, 31.5 mm tall
    rack_len = 0.200
    rack_w = 0.016
    rack_h_z = 0.0315
    maix_c_b, maix_h_b = sw_box_mm_to_body_center_half(kin["maixcam"]["world_box_mm"], origin_sw_m)
    maix_c_rel = maix_c_b - yaw_axis_b
    claw_c_b, claw_h_b = sw_box_mm_to_body_center_half(kin["claw_frame_box_mm"], origin_sw_m)
    claw_c_rel = claw_c_b - yaw_axis_b
    col_c_b, col_h_b = sw_box_mm_to_body_center_half(kin["z_column_box_mm"], origin_sw_m)
    col_c_rel = col_c_b - yaw_axis_b
    tray_c_b, tray_h_b = sw_box_mm_to_body_center_half(kin["tray_bracket_box_mm"], origin_sw_m)

    # Local XY axes aligned with r_axis_b for oriented collision boxes
    rx, ry = float(r_axis_b[0]), float(r_axis_b[1])
    xyaxes_r = f"{rx:.6f} {ry:.6f} 0 {-ry:.6f} {rx:.6f} 0"

    # Grip center & MaixCAM lens (shift camera 3 mm below front lens face so lens mesh isn't clipped)
    grip_rel = grip_center_b - yaw_axis_b
    maix_rel = maix_pos_b - yaw_axis_b - np.array([0.0, 0.0, 0.003])
    fl_rel = fl_pivot_b - yaw_axis_b
    fr_rel = fr_pivot_b - yaw_axis_b

    # Build 3 real hollow physical tray cups (floor at z=0.0878m, 15mm tall CAD walls + flared funnel rim, inner r=27.8mm)
    cup_floor_z = 0.0878
    cup_wall_h = 0.015
    cup_inner_r = 0.0278
    cup_wall_t = 0.004
    tray_cup_geoms = []
    for t in trays_body:
        tx, ty, _ = t["pos_body_m"]
        sl = t["slot"]
        tray_cup_geoms.append(
            f'      <geom name="r11_cup{sl}_floor" type="cylinder" pos="{tx:.6f} {ty:.6f} {cup_floor_z - 0.003:.6f}" '
            f'size="0.029 0.003" group="3" rgba="0.95 0.8 0.1 0.4" contype="2" conaffinity="1" '
            f'friction="1.2 0.015 0.0005" class="arena_contact" />'
        )
        n_sides = 8
        seg_half_w = (cup_inner_r + cup_wall_t * 0.5) * np.tan(np.pi / n_sides) + 0.001
        r_mid = cup_inner_r + cup_wall_t * 0.5
        for k in range(n_sides):
            ang = 2.0 * np.pi * k / n_sides
            ca, sa = float(np.cos(ang)), float(np.sin(ang))
            wx = tx + r_mid * ca
            wy = ty + r_mid * sa
            wz = cup_floor_z + cup_wall_h * 0.5
            # Local X = radial outward (ca, sa, 0), Local Y = tangent (-sa, ca, 0)
            tray_cup_geoms.append(
                f'      <geom name="r11_cup{sl}_w{k}" type="box" pos="{wx:.6f} {wy:.6f} {wz:.6f}" '
                f'size="{cup_wall_t*0.5:.6f} {seg_half_w:.6f} {cup_wall_h*0.5:.6f}" '
                f'xyaxes="{ca:.6f} {sa:.6f} 0 {-sa:.6f} {ca:.6f} 0" group="3" '
                f'rgba="0.95 0.8 0.1 0.3" contype="2" conaffinity="1" friction="0.8 0.01 0.0002" class="arena_contact" />'
            )
    tray_cups_xml = "\n".join(tray_cup_geoms)

    # Build physical curved contact pads on left (-q) and right (+q) claw fingers around pocket center (s=158, q=48.6, z=167.7)
    # Inner gripping radius = 14.5 mm (matches 15.0 mm workpiece upper neck for form-closure + friction grip!)
    pad_inner_r = 0.0145
    pad_t = 0.005
    pad_w = 0.009
    pad_h = 0.0085

    def make_finger_pads(side_sign: int, piv_b: np.ndarray, prefix: str) -> str:
        """side_sign=-1 for left finger (-q side), +1 for right finger (+q side)."""
        lines = []
        # 3 tangent pads at -38°, 0°, +38° around the side of the circular pocket
        for idx, deg_off in enumerate((-38.0, 0.0, 38.0)):
            rad = np.radians(deg_off)
            # Outward normal from pocket center toward finger pad
            n_dir = side_sign * np.cos(rad) * r_perp + np.sin(rad) * r_axis_b
            n_dir /= np.linalg.norm(n_dir)
            t_dir = np.array([-n_dir[1], n_dir[0], 0.0])
            pad_center_b = grip_center_b + (pad_inner_r + pad_t * 0.5) * n_dir
            pos_local = pad_center_b - piv_b
            lines.append(
                f'              <geom name="{prefix}_pad{idx}" type="box" pos="{fmt(pos_local)}" '
                f'size="{pad_t*0.5:.6f} {pad_w*0.5:.6f} {pad_h*0.5:.6f}" '
                f'xyaxes="{n_dir[0]:.6f} {n_dir[1]:.6f} 0 {t_dir[0]:.6f} {t_dir[1]:.6f} 0" '
                f'group="3" rgba="0.2 0.9 0.3 0.55" contype="8" conaffinity="1" '
                f'friction="1.6 0.02 0.001" class="arena_contact" />'
            )
        return "\n".join(lines)

    fl_pads_xml = make_finger_pads(-1, fl_pivot_b, "r11_fl")
    fr_pads_xml = make_finger_pads(+1, fr_pivot_b, "r11_fr")

    # Collision bitmasks:
    # - arena_elements uses default contype=1, conaffinity=1
    # - Robot collision geoms use group="3" (hidden in visual renders unless toggled),
    #   contype="2" conaffinity="1" for chassis & hollow 3-tray cups (holds workpieces!)
    #   contype="4" conaffinity="7" for crane body collision audit
    #   contype="8" conaffinity="1" for claw finger grip pads (grasps workpieces only!)
    robot_xml = f"""<?xml version='1.0' encoding='utf-8'?>
<mujocoinclude>
  <!-- Auto-generated from SolidWorks R11 (02_含五档扫码相机试装/QR01_R11扫码摄像头五档试装.SLDASM) -->
  <!-- Body frame: +X=W(车头), +Y=A(左·3托盘侧), -Y=D(右·QR扫码相机侧), +Z=上, Z=0为地面接触面 -->
  <asset>
    <mesh name="r11_link0_base" file="meshes/r11_mj/link0_base.stl" />
    <mesh name="r11_link1_yaw" file="meshes/r11_mj/link1_yaw.stl" />
    <mesh name="r11_link2_z" file="meshes/r11_mj/link2_z.stl" />
    <mesh name="r11_link3_r" file="meshes/r11_mj/link3_r.stl" />
    <mesh name="r11_link4_fl" file="meshes/r11_mj/link4_finger_left.stl" />
    <mesh name="r11_link5_fr" file="meshes/r11_mj/link5_finger_right.stl" />
  </asset>

  <worldbody>
    <body name="r11_base" pos="0 0 0">
      <joint name="car_x" type="slide" axis="1 0 0" range="-1.25 1.25" damping="2.0" />
      <joint name="car_y" type="slide" axis="0 1 0" range="-1.25 1.25" damping="2.0" />
      <joint name="car_yaw" type="hinge" axis="0 0 1" limited="false" damping="0.3" />
      <inertial pos="0 0 0.06" mass="3.8" diaginertia="0.04 0.04 0.06" />

      <!-- Visual mesh -->
      <geom name="r11_vis_base" type="mesh" mesh="r11_link0_base" rgba="0.18 0.22 0.27 1" contype="0" conaffinity="0" />

      <!-- Lightweight chassis collision envelope (below tray cups) + 3 real hollow physical tray cups -->
      <geom name="r11_col_chassis" type="box" pos="{fmt([base_c[0], base_c[1], 0.048])}" size="{fmt([base_h[0], base_h[1], 0.038])}" group="3" rgba="0.2 0.6 0.9 0.2" contype="2" conaffinity="1" />
{tray_cups_xml}

      <!-- 3 Fixed tray cup floor center sites & optional virtual loaded-puck collision proxies (disabled during physics sim) -->
      <site name="r11_tray_1" pos="{fmt([trays_body[0]['pos_body_m'][0], trays_body[0]['pos_body_m'][1], cup_floor_z])}" size="0.005" rgba="1 0.85 0.1 0.9" />
      <site name="r11_tray_2" pos="{fmt([trays_body[1]['pos_body_m'][0], trays_body[1]['pos_body_m'][1], cup_floor_z])}" size="0.005" rgba="1 0.85 0.1 0.9" />
      <site name="r11_tray_3" pos="{fmt([trays_body[2]['pos_body_m'][0], trays_body[2]['pos_body_m'][1], cup_floor_z])}" size="0.005" rgba="1 0.85 0.1 0.9" />
      <geom name="r11_tray_puck_1" type="cylinder" pos="{fmt([trays_body[0]['pos_body_m'][0], trays_body[0]['pos_body_m'][1], cup_floor_z + 0.035])}" size="0.025 0.035" group="3" rgba="0.9 0.2 0.2 0.4" contype="0" conaffinity="0" />
      <geom name="r11_tray_puck_2" type="cylinder" pos="{fmt([trays_body[1]['pos_body_m'][0], trays_body[1]['pos_body_m'][1], cup_floor_z + 0.035])}" size="0.025 0.035" group="3" rgba="0.2 0.4 0.9 0.4" contype="0" conaffinity="0" />
      <geom name="r11_tray_puck_3" type="cylinder" pos="{fmt([trays_body[2]['pos_body_m'][0], trays_body[2]['pos_body_m'][1], cup_floor_z + 0.035])}" size="0.025 0.035" group="3" rgba="0.2 0.8 0.3 0.4" contype="0" conaffinity="0" />

      <!-- Side QR Wide-Angle Camera: HQ-USB-1080HD-1 (OV2775 2.8um, EFL=2.3mm, F/2.0, FOV=130±15° diag, TV Dist<12.2%, ObjDist=70cm-inf) -->
      <!-- 4:3 MJPG 640x480 crop (matching jetson_vision/vision_config.json): sensor=4.032x3.024mm -> exact pinhole VFOV=66.64°, HFOV=82.52° -->
      <site name="r11_qr_cam_site" pos="{fmt(qr_pos_b)}" size="0.005" rgba="0.1 0.9 0.9 1" />
      <camera name="r11_qr_cam" pos="{fmt(qr_pos_b)}" xyaxes="-1 0 0 0 0 1" focal="0.0023 0.0023" sensorsize="0.004032 0.003024" resolution="640 480" />

      <!-- Crane Link 1: Yaw Turntable (ID 5) -->
      <body name="r11_yaw" pos="{fmt(yaw_axis_b)}">
        <joint name="crane_yaw" type="hinge" axis="0 0 1" range="-270 270" damping="0.1" />
        <inertial pos="0 0 0.12" mass="0.65" diaginertia="0.004 0.004 0.002" />
        <geom name="r11_vis_yaw" type="mesh" mesh="r11_link1_yaw" rgba="0.72 0.76 0.80 1" contype="0" conaffinity="0" />
        <geom name="r11_col_col" type="box" pos="{fmt(col_c_rel)}" size="{fmt(col_h_b)}" group="3" rgba="0.6 0.6 0.7 0.3" contype="4" conaffinity="0" />

        <!-- Crane Link 2: Z Vertical Carriage (ID 7; positive = downward stroke) -->
        <body name="r11_z" pos="0 0 0" gravcomp="1">
          <joint name="crane_z" type="slide" axis="0 0 -1" range="{z_slide_min:.4f} {z_slide_max:.4f}" damping="0.2" />
          <inertial pos="0 0 0.22" mass="0.55" diaginertia="0.003 0.003 0.003" />
          <geom name="r11_vis_z" type="mesh" mesh="r11_link2_z" rgba="0.14 0.42 0.56 1" contype="0" conaffinity="0" />

          <!-- Crane Link 3: R Radial Extension Arm + MaixCAM + Claw Base (ID 6; 0=CAD retracted, +0.152=extended) -->
          <body name="r11_r" pos="0 0 0" gravcomp="1">
            <joint name="crane_r" type="slide" axis="{fmt(r_axis_b)}" range="{r_slide_min:.4f} {r_slide_max:.4f}" damping="0.2" />
            <inertial pos="{fmt(claw_c_rel)}" mass="0.35" diaginertia="0.002 0.002 0.002" />
            <geom name="r11_vis_r" type="mesh" mesh="r11_link3_r" rgba="0.90 0.66 0.18 1" contype="0" conaffinity="0" />

            <!-- Crane audit collision geometries (do not block workpieces: conaffinity=2 collides with tray proxies only) -->
            <geom name="r11_col_rack" type="box" pos="{fmt(rack_raw)}" size="{fmt([rack_len*0.5, rack_w*0.5, rack_h_z*0.5])}" xyaxes="{xyaxes_r}" group="3" rgba="0.95 0.5 0.1 0.45" contype="4" conaffinity="2" />
            <geom name="r11_col_maix" type="box" pos="{fmt(maix_c_rel)}" size="{fmt(maix_h_b)}" group="3" rgba="0.8 0.3 0.9 0.35" contype="4" conaffinity="2" />
            <geom name="r11_col_claw_c" type="box" pos="{fmt(claw_c_rel)}" size="{fmt(claw_h_b)}" group="3" rgba="0.9 0.2 0.2 0.35" contype="4" conaffinity="2" />

            <!-- Exact circular jaw pocket center site & Downward MaixCAM Pro camera -->
            <site name="r11_grip_center" pos="{fmt(grip_rel)}" size="0.005" rgba="1 0.15 0.15 0.95" />
            <site name="r11_maix_site" pos="{fmt(maix_rel)}" size="0.005" rgba="0.9 0.2 0.9 1" />
            <camera name="r11_maix_cam" pos="{fmt(maix_rel)}" xyaxes="{ry:.6f} {-rx:.6f} 0 {rx:.6f} {ry:.6f} 0" fovy="58" />

            <!-- Claw Link 4 & 5: Symmetrically Coupled Gear Fingers with Real Friction Contact Pads -->
            <body name="r11_finger_left" pos="{fmt(fl_rel)}" gravcomp="1">
              <joint name="claw_left" type="hinge" axis="0 0 1" range="-43 12" damping="0.15" armature="0.005" />
              <inertial pos="0 0 -0.02" mass="0.03" diaginertia="0.0001 0.0001 0.0001" />
              <geom name="r11_vis_fl" type="mesh" mesh="r11_link4_fl" rgba="0.92 0.94 0.96 1" contype="0" conaffinity="0" />
{fl_pads_xml}
            </body>
            <body name="r11_finger_right" pos="{fmt(fr_rel)}" gravcomp="1">
              <joint name="claw_right" type="hinge" axis="0 0 1" range="-12 43" damping="0.15" armature="0.005" />
              <inertial pos="0 0 -0.02" mass="0.03" diaginertia="0.0001 0.0001 0.0001" />
              <geom name="r11_vis_fr" type="mesh" mesh="r11_link5_fr" rgba="0.86 0.90 0.94 1" contype="0" conaffinity="0" />
{fr_pads_xml}
            </body>
          </body>
        </body>
      </body>
    </body>
  </worldbody>

  <tendon>
    <fixed name="claw_sym">
      <joint joint="claw_left" coef="0.5" />
      <joint joint="claw_right" coef="-0.5" />
    </fixed>
  </tendon>

  <equality>
    <joint name="claw_gear_couple" joint1="claw_right" joint2="claw_left" polycoef="0 -1 0 0 0" />
  </equality>

  <actuator>
    <position name="act_car_x" joint="car_x" kp="35000" kv="500" />
    <position name="act_car_y" joint="car_y" kp="35000" kv="500" />
    <position name="act_car_yaw" joint="car_yaw" kp="4000" kv="25" />
    <position name="act_crane_yaw" joint="crane_yaw" kp="400" kv="20" />
    <position name="act_crane_z" joint="crane_z" kp="6000" kv="150" />
    <position name="act_crane_r" joint="crane_r" kp="6000" kv="150" />
    <position name="act_claw" tendon="claw_sym" kp="16.0" kv="0.50" forcerange="-2.5 2.5" />
  </actuator>
</mujocoinclude>
"""
    (ASSETS / "r11_robot.xml").write_text(robot_xml, encoding="utf-8")

    # Write combined r11_arena_world.xml
    world_xml = """<?xml version='1.0' encoding='utf-8'?>
<mujoco model="CUMT Logistics R11 Full Vehicle Arena">
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast" iterations="80" cone="elliptic">
    <flag multiccd="enable" />
  </option>
  <visual>
    <global offwidth="1600" offheight="1200" azimuth="-40" elevation="-48" />
    <quality numslices="64" offsamples="4" />
    <headlight active="0" />
  </visual>
  <include file="arena_elements.xml" />
  <include file="r11_robot.xml" />
</mujoco>
"""
    (ASSETS / "r11_arena_world.xml").write_text(world_xml, encoding="utf-8")

    # Save transformed MuJoCo geometry metadata for planners
    mj_meta = {
        "origin_sw_m": list(origin_sw_m),
        "chassis_bounds_body_m": base_bounds.round(6).tolist(),
        "chassis_size_mm": ((base_bounds[1] - base_bounds[0]) * 1000.0).round(2).tolist(),
        "yaw_axis_body_m": yaw_axis_b.round(6).tolist(),
        "cad_arm_angle_from_x_deg": round(cad_arm_deg, 4),
        "r_axis_body": r_axis_b.round(6).tolist(),
        "r_slide_range_m": [r_slide_min, r_slide_max],
        "z_slide_range_m": [z_slide_min, z_slide_max],
        "grip_center_cad_body_m": grip_center_b.round(6).tolist(),
        "grip_s_cad_m": s_pocket,
        "grip_q_cad_m": q_pocket,
        "grip_radius_cad_mm": round(float(np.hypot(grip_rel[0], grip_rel[1])) * 1000.0, 2),
        "grip_z_cad_mm": round(float(grip_center_b[2]) * 1000.0, 2),
        "claw_z_bottom_cad_mm": round(claw_z_bottom_b * 1000.0, 2),
        "tray_cup_floor_z_m": cup_floor_z,
        "trays": trays_body,
        "qr_cam_pos_body_m": qr_pos_b.round(6).tolist(),
        "qr_cam_dir_body": qr_dir_b.round(6).tolist(),
        "qr_cam_spec": {
            "model": "HQ-USB-1080HD-1",
            "sensor": "OV2775 (1920x1080, 2.8um)",
            "efl_mm": 2.3,
            "f_no": 2.0,
            "sensor_16_9_mm": [5.376, 3.024],
            "sensor_4_3_mm": [4.032, 3.024],
            "resolution_config": [640, 480],
            "resolution_default": [1280, 720],
            "vfov_pinhole_deg": 66.64,
            "hfov_4_3_pinhole_deg": 82.52,
            "hfov_16_9_pinhole_deg": 98.89,
            "dfov_spec_deg": "130+-15",
            "tv_distortion_pct": "<12.2%",
            "object_distance_cm": "70-inf",
            "module_size_mm": [35.0, 15.0, 13.1],
        },
        "maix_cam_pos_body_m": maix_pos_b.round(6).tolist(),
    }
    (OUTPUTS / "r11_mujoco_meta.json").write_text(
        json.dumps(mj_meta, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print("\n=== MuJoCo R11 关键参数 ===")
    print(f"  底盘尺寸: {mj_meta['chassis_size_mm']} mm (300×300启停区余量检查)")
    print(f"  Yaw 轴心(车体坐标): {mj_meta['yaw_axis_body_m']} m, CAD初始臂角={mj_meta['cad_arm_angle_from_x_deg']:.2f}°")
    print(f"  R 行程: {mj_meta['r_slide_range_m']} m, Z 行程: {mj_meta['z_slide_range_m']} m")
    print(f"  夹爪抓心(CAD态): R={mj_meta['grip_radius_cad_mm']} mm, Z={mj_meta['grip_z_cad_mm']} mm, 指底Z={mj_meta['claw_z_bottom_cad_mm']} mm")
    print(f"  QR 相机位置: {mj_meta['qr_cam_pos_body_m']} m, 朝向: {mj_meta['qr_cam_dir_body']}")
    for t in trays_body:
        print(f"  托盘 {t['slot']}: pos={t['pos_body_m']}, R={t['radius_from_yaw_mm']} mm, yaw_from_x={t['yaw_from_x_deg']}°, yaw_from_cad={t['yaw_from_cad_deg']}°")

    # Load into MuJoCo safely on non-ASCII Windows paths & render verification proofs!
    from r11_runtime import load_r11_arena
    model = load_r11_arena(ASSETS)
    data = mujoco.MjData(model)

    def set_pose(cx, cy, cyaw_rad, kyaw_rad, kz, kr, kclaw=0.0):
        data.joint("car_x").qpos[0] = cx
        data.joint("car_y").qpos[0] = cy
        data.joint("car_yaw").qpos[0] = cyaw_rad
        data.joint("crane_yaw").qpos[0] = kyaw_rad
        data.joint("crane_z").qpos[0] = kz
        data.joint("crane_r").qpos[0] = kr
        data.joint("claw_left").qpos[0] = kclaw
        data.joint("claw_right").qpos[0] = -kclaw
        mujoco.mj_forward(model, data)

    # 1) Render Overview: car in Start Zone 1 (+1.05, +1.05), facing +Y (North), R=0 (CAD retracted inside 300x300)
    set_pose(1.05, 1.05, np.pi / 2, 0.0, 0.0, 0.0)
    with mujoco.Renderer(model, width=1000, height=750) as ren:
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0.25, 0.25, 0.15]
        cam.distance = 3.0
        cam.azimuth = -55
        cam.elevation = -38
        ren.update_scene(data, camera=cam)
        img_arena = ren.render().copy()
        Image.fromarray(img_arena).save(OUTPUTS / "r11_arena_overview.png")

        # Close-up of R11 car in Start Zone 1 (0=retracted!)
        cam.lookat[:] = [1.05, 1.05, 0.16]
        cam.distance = 0.72
        cam.azimuth = -135
        cam.elevation = -26
        ren.update_scene(data, camera=cam)
        Image.fromarray(ren.render().copy()).save(OUTPUTS / "r11_start1_closeup.png")

    # 2) Render LIVE QR Camera View in front of arena_task_board (pos=(1.20, 0, 0.1325))
    set_pose(0.88, 0.0, np.pi / 2, 0.0, 0.0, 0.0)
    with mujoco.Renderer(model, width=640, height=480) as ren:
        ren.update_scene(data, camera="r11_qr_cam")
        Image.fromarray(ren.render().copy()).save(OUTPUTS / "r11_qr_cam_view.png")

    # 3) Render LIVE MaixCAM View over Rough Processing Zone (0, -1.125) with crane pointing South (-Y_arena)
    # Use negative claw_left (-0.50 rad) for true un-crossed wide open!
    kyaw_work_south = np.radians(-90.0 - cad_arm_deg)
    set_pose(0.0, -0.82, 0.0, kyaw_work_south, 0.02, 0.08, -0.50)
    with mujoco.Renderer(model, width=640, height=480) as ren:
        ren.update_scene(data, camera="r11_maix_cam")
        Image.fromarray(ren.render().copy()).save(OUTPUTS / "r11_maix_cam_view.png")

    print("R11_MUJOCO_BUILD_OK", flush=True)


if __name__ == "__main__":
    main()
