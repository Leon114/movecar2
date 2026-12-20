"""MuJoCo R11 crane collision workspace audit + QR scan + full 2-batch trajectory optimizer."""

import json
from math import atan2, cos, degrees, hypot, pi, radians, sin, sqrt
from pathlib import Path
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw
import yaml

SIMULATE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIMULATE / "scripts"))
sys.path.insert(0, str(SIMULATE))

from r11_runtime import ASSETS_DIR, OUTPUTS_DIR, load_r11_arena, load_r11_meta
from sim.arena_rules import parse_task_code

CONFIG_PATH = SIMULATE / "common" / "arena_config.yaml"


def trap_time(dist: float, v_max: float, a_acc: float = 0.18, a_dec: float = 0.14) -> float:
    """Exact trapezoidal move time matching STM32 movecar.c (accel 180 mm/s^2, decel 140 mm/s^2)."""
    d = abs(dist)
    if d < 1e-6:
        return 0.0
    d_tri = 0.5 * v_max * v_max * (1.0 / a_acc + 1.0 / a_dec)
    if d >= d_tri:
        t_acc = v_max / a_acc
        t_dec = v_max / a_dec
        t_cruise = (d - d_tri) / v_max
        return t_acc + t_cruise + t_dec + 0.12  # +120 ms settle
    v_peak = sqrt(2.0 * d / (1.0 / a_acc + 1.0 / a_dec))
    return v_peak / a_acc + v_peak / a_dec + 0.12


def turn_time(delta_deg: float, w_max_deg_s: float = 95.0) -> float:
    ang = abs((delta_deg + 180.0) % 360.0 - 180.0)
    if ang < 0.5:
        return 0.0
    return ang / w_max_deg_s + 0.35  # ramp + 180 ms IMU settle


def crane_move_time(dyaw_deg: float, dr_m: float, dz_m: float) -> float:
    """Estimate crane axis move time from car_config.h default RPM & R11 ratios (Yaw 3:1, R 94.25 mm/rev, Z 8 mm/rev)."""
    # Yaw: 120 motor RPM / 3 = 40 rev/min = 240 deg/s; R: 240 RPM * 94.25/60 = 377 mm/s; Z: 300 RPM * 8/60 = 40 mm/s
    ty = abs(dyaw_deg) / 180.0 + (0.12 if abs(dyaw_deg) > 1.0 else 0.0)
    tr = abs(dr_m) / 0.25 + (0.10 if abs(dr_m) > 0.002 else 0.0)
    tz = abs(dz_m) / 0.038 + (0.10 if abs(dz_m) > 0.002 else 0.0)
    return max(ty, tr, tz)


def audit_crane_workspace(model: mujoco.MjModel, data: mujoco.MjData, meta: dict) -> dict:
    """Sweep crane (Yaw, R, Z) with all 3 tray pucks enabled to map exact rack-tail/claw interference."""
    # Enable virtual 70 mm pucks inside all 3 fixed yellow trays
    puck_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"r11_tray_puck_{i}") for i in (1, 2, 3)]
    orig_ct = [int(model.geom_contype[g]) for g in puck_ids]
    orig_ca = [int(model.geom_conaffinity[g]) for g in puck_ids]
    for g in puck_ids:
        model.geom_contype[g] = 2
        model.geom_conaffinity[g] = 4

    crane_geom_ids = {
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name)
        for name in ("r11_col_rack", "r11_col_maix", "r11_col_claw_c")
    }
    tray_geom_ids = set(puck_ids) | {
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "r11_col_trays")
    }

    # Place car at center of arena (0, 0) away from walls
    data.joint("car_x").qpos[0] = 0.0
    data.joint("car_y").qpos[0] = 0.0
    data.joint("car_yaw").qpos[0] = 0.0
    cad_arm = meta["cad_arm_angle_from_x_deg"]

    # Sweep world-relative arm heading from -180..+180 deg (step 5 deg), R in [0..0.15] (step 0.015), Z in [0..0.15] (step 0.015)
    yaws_from_x = np.arange(-180.0, 181.0, 5.0)
    rs = np.linspace(0.0, 0.150, 11)
    zs = np.linspace(0.0, 0.150, 11)

    # Record max collision-free Z (deepest safe downward stroke) for each (arm_angle_from_x, r)
    max_safe_z = np.full((len(yaws_from_x), len(rs)), -1.0)
    work_side_hits = []  # specifically check -90° ± 45° (flat/QR side opposite 3 trays!)

    for iy, ang_x in enumerate(yaws_from_x):
        kyaw = radians(ang_x - cad_arm)
        data.joint("crane_yaw").qpos[0] = kyaw
        for ir, r_val in enumerate(rs):
            data.joint("crane_r").qpos[0] = r_val
            deepest = -1.0
            for z_val in zs:
                data.joint("crane_z").qpos[0] = z_val
                mujoco.mj_forward(model, data)
                hit = False
                for c_idx in range(data.ncon):
                    con = data.contact[c_idx]
                    g1, g2 = int(con.geom1), int(con.geom2)
                    if (g1 in crane_geom_ids and g2 in tray_geom_ids) or (g2 in crane_geom_ids and g1 in tray_geom_ids):
                        hit = True
                        break
                if not hit:
                    deepest = float(z_val)
                else:
                    if -135.0 <= ang_x <= -45.0:
                        work_side_hits.append((float(ang_x), round(float(r_val) * 1000, 1), round(float(z_val) * 1000, 1)))
                    break
            max_safe_z[iy, ir] = deepest

    # Find minimum safe transit height Z_safe across all yaw in [-180, 180] at r=0 (retracted) and r=0.035 (tray radius)
    safe_transit_r0 = float(np.min(max_safe_z[:, 0]))
    safe_transit_tray = float(np.min(max_safe_z[:, 2]))  # r=30mm

    # Restore puck collision flags
    for g, ct, ca in zip(puck_ids, orig_ct, orig_ca):
        model.geom_contype[g] = ct
        model.geom_conaffinity[g] = ca

    # Render crane workspace heatmap (angle_from_x vs R -> max safe Z in mm)
    W, H = 760, 420
    img = Image.new("RGB", (W, H), (245, 247, 250))
    dr = ImageDraw.Draw(img)
    pad_l, pad_t, pad_r, pad_b = 70, 42, 30, 55
    gw, gh = W - pad_l - pad_r, H - pad_t - pad_b
    ny, nr = len(yaws_from_x), len(rs)
    for iy in range(ny):
        for ir in range(nr):
            z_mm = max(0.0, max_safe_z[iy, ir] * 1000.0)
            ratio = min(1.0, z_mm / 150.0)
            # Red = shallow/collision, Green = full 150mm ground stroke safe
            col = (int(220 * (1 - ratio) + 35), int(185 * ratio + 45), int(70 * ratio + 50))
            x0 = pad_l + int(iy * gw / ny)
            x1 = pad_l + int((iy + 1) * gw / ny)
            y1 = pad_t + gh - int(ir * gh / nr)
            y0 = pad_t + gh - int((ir + 1) * gh / nr)
            dr.rectangle([x0, y0, x1, y1], fill=col)
    dr.rectangle([pad_l, pad_t, pad_l + gw, pad_t + gh], outline=(40, 50, 60), width=2)
    dr.text((pad_l, 12), "R11 Crane Zero-Collision Max Z-Stroke (Green=150mm Ground Safe, Red=Tray-Puck Collision)", fill=(20, 30, 40))
    for deg_mark in (-180, -135, -90, -45, 0, 45, 90, 135, 180):
        px = pad_l + int((deg_mark + 180) / 360.0 * gw)
        dr.line([(px, pad_t + gh), (px, pad_t + gh + 6)], fill=(30, 40, 50), width=2)
        dr.text((px - 14, pad_t + gh + 10), f"{deg_mark}d", fill=(30, 40, 50))
    dr.text((pad_l + gw // 2 - 140, H - 22), "Arm Angle from +X_b (-90d=Work/QR Side, +90d=3 Trays Side)", fill=(40, 50, 60))
    for r_mm in (0, 50, 100, 150):
        py = pad_t + gh - int((r_mm / 150.0) * gh)
        dr.text((10, py - 6), f"R={r_mm}", fill=(30, 40, 50))
    img.save(OUTPUTS_DIR / "r11_crane_workspace.png")

    # Check specific working sector (-90° ± 45°) at R >= 0.09 m (reaching rings/turntable)
    work_idx = [i for i, a in enumerate(yaws_from_x) if -135.0 <= a <= -45.0]
    r_ext_idx = [i for i, rv in enumerate(rs) if rv >= 0.090]
    work_ext_min_z = float(np.min(max_safe_z[np.ix_(work_idx, r_ext_idx)]))
    work_ret_min_z = float(np.min(max_safe_z[work_idx, 0]))

    return {
        "safe_transit_z_at_r0_mm": round(safe_transit_r0 * 1000.0, 1),
        "safe_transit_z_at_r30_mm": round(safe_transit_tray * 1000.0, 1),
        "work_sector_retracted_safe_z_mm": round(work_ret_min_z * 1000.0, 1),
        "work_sector_extended_90to150_safe_z_mm": round(work_ext_min_z * 1000.0, 1),
        "work_side_collision_samples": len(work_side_hits),
        "work_side_collision_r_max_mm": max((h[1] for h in work_side_hits), default=0.0),
    }


def check_qr_fov(cx: float, cy: float, cyaw_rad: float, meta: dict, cfg: dict) -> dict:
    """Check if the entire QR board (including worst-case ±100mm Y offset) sits inside r11_qr_cam FOV."""
    qr_pos_b = np.array(meta["qr_cam_pos_body_m"])
    c, s = cos(cyaw_rad), sin(cyaw_rad)
    R_wb = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    cam_w = np.array([cx, cy, 0.0]) + R_wb @ qr_pos_b
    view_w = R_wb @ np.array([0.0, -1.0, 0.0])  # -Y_b
    right_w = R_wb @ np.array([-1.0, 0.0, 0.0])
    up_w = np.array([0.0, 0.0, 1.0])

    tb = cfg["task_board"]
    bx = tb["x"]
    bw, bh = tb["size"]
    bz = tb["bottom_z"] + bh * 0.5
    # Test board corners at nominal y=0 AND worst-case y = ±0.10 m using exact HQ-USB-1080HD-1 pinhole FOV
    # (OV2775 2.8um, EFL=2.3mm, 4:3 crop 640x480 -> VFOV=66.64°, HFOV=82.52°; conservative vs real 130° wide-angle!)
    qr_spec = meta.get("qr_cam_spec", {})
    fovy_rad = radians(float(qr_spec.get("vfov_pinhole_deg", 66.64)))
    res_w, res_h = qr_spec.get("resolution_config", [640, 480])
    fovx_rad = 2.0 * atan2(np.tan(fovy_rad / 2.0) * (float(res_w) / float(res_h)), 1.0)
    tan_hx = np.tan(fovx_rad / 2.0)
    tan_hy = np.tan(fovy_rad / 2.0)

    def visible_at_board_y(by: float):
        corners = [
            np.array([bx, by + dy, bz + dz])
            for dy in (-bw * 0.5, bw * 0.5)
            for dz in (-bh * 0.5, bh * 0.5)
        ]
        max_nx, max_ny, min_depth = 0.0, 0.0, 99.0
        for pt in corners:
            v = pt - cam_w
            depth = float(np.dot(v, view_w))
            min_depth = min(min_depth, depth)
            if depth <= 0.05:
                return False, 9.9, 9.9, depth
            nx = abs(float(np.dot(v, right_w)) / (depth * tan_hx))
            ny = abs(float(np.dot(v, up_w)) / (depth * tan_hy))
            max_nx = max(max_nx, nx)
            max_ny = max(max_ny, ny)
        return (max_nx <= 0.90 and max_ny <= 0.90 and 0.14 <= min_depth <= 0.55), max_nx, max_ny, min_depth

    ok_nom, nx0, ny0, d0 = visible_at_board_y(0.0)
    ok_lo, nxl, nyl, dl = visible_at_board_y(tb["y_range"][0])
    ok_hi, nxh, nyh, dh = visible_at_board_y(tb["y_range"][1])
    return {
        "nominal_ok": ok_nom,
        "worst_case_offset_ok": ok_lo and ok_hi,
        "depth_mm": round(d0 * 1000.0, 1),
        "max_fov_usage_nominal": round(max(nx0, ny0), 3),
        "max_fov_usage_worst_offset": round(max(nxl, nyl, nxh, nyh), 3),
    }


def chassis_clearance_m(cx: float, cy: float, cyaw_rad: float, cfg: dict, half_l=0.150, half_w=0.140) -> float:
    """Exact minimum signed distance from rotated R11 chassis rectangle to arena fences & 4 forbidden zones."""
    c, s = cos(cyaw_rad), sin(cyaw_rad)
    # 4 corners of chassis rectangle
    local = np.array([
        [ half_l,  half_w],
        [ half_l, -half_w],
        [-half_l, -half_w],
        [-half_l,  half_w],
    ])
    pts = np.column_stack([cx + c * local[:, 0] - s * local[:, 1],
                           cy + s * local[:, 0] + c * local[:, 1]])
    # Fence clearance (arena interior [-1.20, +1.20])
    fence_clr = float(min(1.20 - pts[:, 0].max(), pts[:, 0].min() + 1.20,
                          1.20 - pts[:, 1].max(), pts[:, 1].min() + 1.20))

    # Forbidden zones clearance (4 squares 0.45x0.45 m) using Separating Axis Theorem (exact!)
    fx_h = cfg["layout"]["forbidden_size"][0] * 0.5
    fy_h = cfg["layout"]["forbidden_size"][1] * 0.5
    axes = [np.array([1.0, 0.0]), np.array([0.0, 1.0]), np.array([c, s]), np.array([-s, c])]
    min_forb = 99.0
    for fcx, fcy in cfg["layout"]["forbidden_centers"]:
        fpts = np.array([
            [fcx + fx_h, fcy + fy_h],
            [fcx + fx_h, fcy - fy_h],
            [fcx - fx_h, fcy - fy_h],
            [fcx - fx_h, fcy + fy_h],
        ])
        max_sep = -99.0
        for ax in axes:
            p1 = pts @ ax
            p2 = fpts @ ax
            sep = max(float(p1.min() - p2.max()), float(p2.min() - p1.max()))
            if sep > max_sep:
                max_sep = sep
        if max_sep < min_forb:
            min_forb = max_sep
    return min(fence_clr, min_forb)


def eval_segment_clearance(p0, p1, yaw0, yaw1, cfg, samples=25):
    min_c = 99.0
    for a in np.linspace(0.0, 1.0, samples):
        x = p0[0] * (1 - a) + p1[0] * a
        y = p0[1] * (1 - a) + p1[1] * a
        yw = yaw0 * (1 - a) + yaw1 * a
        min_c = min(min_c, chassis_clearance_m(x, y, yw, cfg))
    return min_c


def simulate_strategy(name: str, waypoints: list, v_cruise: float, parallel_crane: bool,
                      turntable_sync: bool, cfg: dict, meta: dict) -> dict:
    """Evaluate total competition time, distance, clearances, QR scan quality, and crane parallel savings."""
    half_l = meta["chassis_size_mm"][0] * 0.0005  # 0.1493 m
    half_w = meta["chassis_size_mm"][1] * 0.0005  # 0.1391 m
    total_t = 0.0
    chassis_t = 0.0
    crane_serial_t = 0.0
    wait_turn_t = 0.0
    total_dist = 0.0
    min_clr = 99.0
    min_in_arena_clr = 99.0
    qr_check = None

    # Turntable timing model: period=8s (120deg turn = 2.67s + 0.4s ramp = 3.07s, dwell=4.0s -> 7.07s/station)
    cycle_t = cfg["material_area"]["period"] / 3.0 + cfg["material_area"]["ramp_time"] + cfg["material_area"]["dwell"]
    dwell_t = cfg["material_area"]["dwell"]

    cur_x, cur_y, cur_yaw = waypoints[0]["x"], waypoints[0]["y"], waypoints[0]["yaw_deg"]
    timeline = []

    for idx, wp in enumerate(waypoints[1:], 1):
        nx, ny, nyaw = wp["x"], wp["y"], wp["yaw_deg"]
        seg_d = hypot(nx - cur_x, ny - cur_y)
        total_dist += seg_d

        # Check clearance along translation then rotation using exact R11 CAD footprint
        c_move = 99.0
        c_move_inner = 99.0
        for a in np.linspace(0.0, 1.0, 25):
            x = cur_x * (1 - a) + nx * a
            y = cur_y * (1 - a) + ny * a
            clr_a = chassis_clearance_m(x, y, radians(cur_yaw), cfg, half_l, half_w)
            c_move = min(c_move, clr_a)
            # Exclude start-box parking margin (within 30 mm of Start 1/2 center) when measuring travel clearance
            if hypot(x - 1.05, y - 1.05) > 0.04:
                c_move_inner = min(c_move_inner, clr_a)

        c_turn = c_move
        if abs(nyaw - cur_yaw) > 0.5:
            c_turn = 99.0
            for a in np.linspace(0.0, 1.0, 25):
                yw = radians(cur_yaw * (1 - a) + nyaw * a)
                c_turn = min(c_turn, chassis_clearance_m(nx, ny, yw, cfg, half_l, half_w))
            c_move_inner = min(c_move_inner, c_turn)

        min_clr = min(min_clr, c_move, c_turn)
        min_in_arena_clr = min(min_in_arena_clr, c_move_inner)

        t_move = trap_time(seg_d, wp.get("v", v_cruise))
        t_rot = turn_time(nyaw - cur_yaw)
        t_drive = t_move + t_rot
        chassis_t += t_drive

        pre_crane_t = wp.get("pre_crane_t", 0.0)
        work_crane_t = wp.get("work_crane_t", 0.0)
        eff_pre = max(0.0, pre_crane_t - t_drive) if parallel_crane else pre_crane_t
        total_t += t_drive + eff_pre

        if wp.get("action") == "qr_scan":
            qr_check = check_qr_fov(nx, ny, radians(nyaw), meta, cfg)
            scan_dwell = wp.get("dwell_s", 0.0)
            total_t += scan_dwell
            crane_serial_t += scan_dwell

        if wp.get("action") == "turntable_pick":
            if turntable_sync:
                w_wait = 0.4
            else:
                phase = total_t % cycle_t
                w_wait = max(0.0, (cycle_t - dwell_t) - phase) + 1.5
            wait_turn_t += w_wait
            total_t += w_wait

        crane_serial_t += eff_pre + work_crane_t
        total_t += work_crane_t

        timeline.append({
            "step": idx,
            "label": wp["label"],
            "x": nx, "y": ny, "yaw_deg": nyaw,
            "dist_m": round(seg_d, 3),
            "t_drive": round(t_drive, 2),
            "t_work": round(eff_pre + work_crane_t, 2),
            "t_cum": round(total_t, 2),
            "clr_mm": round(min(c_move, c_turn) * 1000.0, 1),
            "travel_clr_mm": round(c_move_inner * 1000.0, 1),
            "action": wp.get("action", "move"),
        })
        cur_x, cur_y, cur_yaw = nx, ny, nyaw

    return {
        "name": name,
        "total_time_s": round(total_t, 2),
        "chassis_time_s": round(chassis_t, 2),
        "crane_and_dwell_time_s": round(crane_serial_t, 2),
        "turntable_wait_s": round(wait_turn_t, 2),
        "total_dist_m": round(total_dist, 3),
        "min_clearance_mm": round(min_clr * 1000.0, 1),
        "min_travel_clearance_mm": round(min_in_arena_clr * 1000.0, 1),
        "collision_free": (min_clr > 0.0 and min_in_arena_clr >= 0.020),
        "qr_scan": qr_check,
        "timeline": timeline,
    }


def draw_comparison_map(best_plan: dict, baseline_plan: dict, cfg: dict):
    """Draw 2.4x2.4m arena top-down trajectory map comparing Baseline vs Optimized (with QR FOV cone!)."""
    W, H = 820, 820
    pad = 50
    span = W - 2 * pad
    img = Image.new("RGB", (W, H), (242, 241, 238))
    dr = ImageDraw.Draw(img)

    def pt(x, y):
        return (int(pad + (x + 1.2) / 2.4 * span), int(pad + (1.2 - y) / 2.4 * span))

    # Arena border & cross lanes
    dr.rectangle([pt(-1.2, 1.2), pt(1.2, -1.2)], fill=(235, 236, 238), outline=(90, 70, 50), width=4)
    dr.rectangle([pt(-0.2, 1.2), pt(0.2, -1.2)], fill=(200, 204, 208))
    dr.rectangle([pt(-1.2, 0.2), pt(1.2, -0.2)], fill=(200, 204, 208))

    # 4 Forbidden zones
    fh = cfg["layout"]["forbidden_size"][0] * 0.5
    for fx, fy in cfg["layout"]["forbidden_centers"]:
        dr.rectangle([pt(fx - fh, fy + fh), pt(fx + fh, fy - fh)], fill=(250, 244, 185), outline=(180, 165, 90), width=2)

    # Start zones
    for idx, (sx, sy) in cfg["start_zones"]["centers"].items():
        dr.rectangle([pt(sx - 0.15, sy + 0.15), pt(sx + 0.15, sy - 0.15)], fill=(50, 105, 210), outline=(25, 60, 140), width=2)
        dr.text(pt(sx - 0.09, sy + 0.04), f"Start {idx}", fill=(255, 255, 255))

    # Key workstations
    # Turntable (North)
    dr.ellipse([pt(-0.15, 1.27 + 0.15), pt(0.15, 1.27 - 0.15)], fill=(150, 160, 170), outline=(40, 50, 60), width=2)
    dr.text(pt(-0.10, 1.20), "Turntable", fill=(20, 30, 40))
    # Rough (South)
    dr.rectangle([pt(-0.29, -1.05), pt(0.29, -1.20)], fill=(255, 255, 255), outline=(40, 50, 60), width=2)
    dr.text(pt(-0.14, -1.09), "Rough 1-2-3", fill=(20, 30, 40))
    # Storage (West)
    dr.rectangle([pt(-1.20, 0.29), pt(-1.05, -0.29)], fill=(255, 255, 255), outline=(40, 50, 60), width=2)
    dr.text(pt(-1.19, 0.04), "Stor", fill=(20, 30, 40))
    # QR Task board (East)
    dr.rectangle([pt(1.18, 0.115), pt(1.22, -0.115)], fill=(30, 40, 55))
    dr.text(pt(1.03, 0.16), "QR Board", fill=(20, 30, 40))

    # Draw Baseline (dashed gray)
    pts_base = [(1.05, 1.05)] + [(s["x"], s["y"]) for s in baseline_plan["timeline"]]
    for a, b in zip(pts_base, pts_base[1:]):
        dr.line([pt(*a), pt(*b)], fill=(130, 140, 150), width=2)

    # Draw Best plan (bold green/orange)
    pts_best = [(1.05, 1.05)] + [(s["x"], s["y"]) for s in best_plan["timeline"]]
    for idx, (a, b) in enumerate(zip(pts_best, pts_best[1:])):
        col = (39, 174, 96) if idx < 7 else (230, 126, 34)
        dr.line([pt(*a), pt(*b)], fill=col, width=4)
        dr.ellipse([pt(*b)[0] - 5, pt(*b)[1] - 5, pt(*b)[0] + 5, pt(*b)[1] + 5], fill=col, outline=(255, 255, 255))

    # Draw QR FOV cone at QR scan waypoint
    qr_wp = next(s for s in best_plan["timeline"] if s["action"] == "qr_scan")
    cam_pt = pt(qr_wp["x"] + 0.134, qr_wp["y"])
    dr.polygon([cam_pt, pt(1.20, 0.18), pt(1.20, -0.18)], outline=(0, 180, 210))
    dr.text((pad, 10), f"R11 Optimal Trajectory (Green=Batch1, Orange=Batch2, Gray=Baseline) | "
                       f"{best_plan['total_time_s']}s vs {baseline_plan['total_time_s']}s", fill=(20, 30, 40))
    dr.text((pad, H - 30), f"Best Dist={best_plan['total_dist_m']}m | Min Clearance={best_plan['min_clearance_mm']}mm | "
                           f"QR Depth={best_plan['qr_scan']['depth_mm']}mm (Worst-Offset OK={best_plan['qr_scan']['worst_case_offset_ok']})",
            fill=(20, 90, 45))
    img.save(OUTPUTS_DIR / "r11_optimal_trajectory.png")


def main():
    sys.stdout.reconfigure(encoding="utf-8", line_buffering=True)
    cfg = yaml.safe_load(CONFIG_PATH.read_text(encoding="utf-8"))
    meta = load_r11_meta()
    model = load_r11_arena(ASSETS_DIR)
    data = mujoco.MjData(model)

    print("=== 1. R11 塔吊 3D (Yaw, R, Z) 零碰撞体检（3托盘满载70mm物料）===")
    crane_audit = audit_crane_workspace(model, data, meta)
    for k, v in crane_audit.items():
        print(f"  {k}: {v}")

    print("\n=== 2. QR 扫码站位与视野余量扫描（含规则 ±100 mm 任务板偏移）===")
    best_qr = None
    for x_scan in [1.05, 0.98, 0.92, 0.88, 0.84, 0.80]:
        q = check_qr_fov(x_scan, 0.0, pi / 2, meta, cfg)
        clr = chassis_clearance_m(x_scan, 0.0, pi / 2, cfg) * 1000.0
        print(f"  x={x_scan:.2f}m (离墙{(1.20-x_scan)*1000:.0f}mm, 镜头距板{q['depth_mm']:.0f}mm): "
              f"正中OK={q['nominal_ok']} ±100mm偏移OK={q['worst_case_offset_ok']} "
              f"FOV占用(中/偏)={q['max_fov_usage_nominal']}/{q['max_fov_usage_worst_offset']} 底盘净空={clr:.1f}mm")
        if q["worst_case_offset_ok"] and clr >= 25.0 and best_qr is None:
            best_qr = (x_scan, q)

    # Optimal QR scan X: closest to East lane that guarantees 100% ±100mm offset coverage & safe clearance
    qr_x = best_qr[0] if best_qr else 0.88

    # Workstations stand-off poses using Golden Work Side (-Y_b = QR/Flat side, facing each zone directly!)
    # Note: -Y_b points along (sin(yaw), -cos(yaw)).
    # - Pointing East (+X, QR board): yaw = +90°
    # - Pointing North (+Y, Turntable at y=1.17): yaw = -90° (or +270°) -> -Y_b = (0, +1)!
    #   Wait: at yaw=-90°, Yaw axis (0.022, -0.061) in world is (+0.061, +0.022). With R extended (+0.11m), grip reaches +0.25m North!
    #   So car at (0.0, 0.90) reaches turntable station y=1.17 cleanly!
    # - Pointing South (-Y, Rough rings at y=-1.125): yaw = +90°? No: -Y_b = (sin(0), -cos(0)) = (0, -1) -> yaw = 0°!
    #   Wait: yaw=0° -> -Y_b = South! Car at (0.0, -0.88), crane extends South to y=-1.125!
    # - Pointing West (-X, Storage rings at x=-1.125): -Y_b = (-1, 0) -> yaw = -90°? sin(-90)=-1, -cos(-90)=0 -> yaw = -90°!
    #   Wait: CHECK THAT!
    #   yaw =   0° -> -Y_b = ( 0, -1) = SOUTH (Rough processing!)
    #   yaw = +90° -> -Y_b = (+1,  0) = EAST  (QR board!)
    #   yaw = 180° -> -Y_b = ( 0, +1) = NORTH (Turntable!)
    #   yaw = -90° -> -Y_b = (-1,  0) = WEST  (Storage!)
    #   (Let's verify: R(yaw)*[0,-1] = [sin(yaw), -cos(yaw)]!
    #    yaw=0 -> (0,-1) South; yaw=+90 -> (+1,0) East; yaw=180 -> (0,+1) North; yaw=-90 -> (-1,0) West! EXACT!)

    # Timings per 3-piece workstation pick/place sequence (3 pieces, realistic R11 crane speeds)
    T_PICK_TURNTABLE_3 = 9.8   # 3 picks synchronized with 3x120deg turntable indexing
    T_ROUGH_PLACE_PICK_3 = 11.5 # place 3 rings + pick 3 rings (or 5.8s place only + 5.7s pick)
    T_STORAGE_PLACE_3 = 6.2     # place 3 pieces to storage (or stack)
    T_PRE_CRANE = 1.1           # slew crane from tucked/tray to ready inspect pose

    # Strategy 1: Baseline (Orthogonal cross lanes, 200 mm/s, serial crane, unsynced turntable; turns at safe x=0.92 / center!)
    wp_base = [
        {"label": "启停区1", "x": 1.05, "y": 1.05, "yaw_deg": 90.0},
        {"label": "出启停1左移入东道中线", "x": qr_x, "y": 1.05, "yaw_deg": 90.0},
        {"label": "扫码位(停顿0.8s扫码, 零转弯)", "x": qr_x, "y": 0.00, "yaw_deg": 90.0, "action": "qr_scan", "dwell_s": 0.8},
        {"label": "十字中心(安全旋转→180°)", "x": 0.00, "y": 0.00, "yaw_deg": 180.0},
        {"label": "原料区(第1批抓3件)", "x": 0.00, "y": 0.90, "yaw_deg": 180.0, "action": "turntable_pick", "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_PICK_TURNTABLE_3},
        {"label": "十字中心(安全旋转→0°)", "x": 0.00, "y": 0.00, "yaw_deg": 0.0},
        {"label": "粗加工区(第1批放+取3件)", "x": 0.00, "y": -0.90, "yaw_deg": 0.0, "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_ROUGH_PLACE_PICK_3},
        {"label": "十字中心(安全旋转→-90°)", "x": 0.00, "y": 0.00, "yaw_deg": -90.0},
        {"label": "暂存区(第1批放3件)", "x": -0.90, "y": 0.00, "yaw_deg": -90.0, "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_STORAGE_PLACE_3},
        {"label": "十字中心(安全旋转→180°)", "x": 0.00, "y": 0.00, "yaw_deg": 180.0},
        {"label": "原料区(第2批抓3件)", "x": 0.00, "y": 0.90, "yaw_deg": 180.0, "action": "turntable_pick", "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_PICK_TURNTABLE_3},
        {"label": "十字中心(安全旋转→0°)", "x": 0.00, "y": 0.00, "yaw_deg": 0.0},
        {"label": "粗加工区(第2批放+取3件)", "x": 0.00, "y": -0.90, "yaw_deg": 0.0, "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_ROUGH_PLACE_PICK_3},
        {"label": "十字中心(安全旋转→-90°)", "x": 0.00, "y": 0.00, "yaw_deg": -90.0},
        {"label": "暂存区(第2批码垛3件)", "x": -0.90, "y": 0.00, "yaw_deg": -90.0, "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_STORAGE_PLACE_3 + 0.8},
        {"label": "十字中心(安全旋转→90°)", "x": 0.00, "y": 0.00, "yaw_deg": 90.0},
        {"label": "东侧安全通道", "x": 0.92, "y": 0.00, "yaw_deg": 90.0},
        {"label": "回启停区1对齐", "x": 0.92, "y": 1.05, "yaw_deg": 90.0},
        {"label": "归位启停区1", "x": 1.05, "y": 1.05, "yaw_deg": 90.0},
    ]

    # Strategy 2: Outer-Ring Safe-Corner Turns + Parallel Crane Pre-Slew + Fast QR Scan + Turntable Sync (260 mm/s)
    # Note: Turning in outer corners (±0.92, ±0.92) has 75mm fence clearance & 176mm forbidden clearance!
    wp_opt = [
        {"label": "启停区1", "x": 1.05, "y": 1.05, "yaw_deg": 90.0},
        {"label": "斜移出区 → 扫码位(0.3s快扫, 零转弯)", "x": qr_x, "y": 0.00, "yaw_deg": 90.0, "action": "qr_scan", "dwell_s": 0.30},
        {"label": "东北外道安全拐点(转180°)", "x": 0.92, "y": 0.92, "yaw_deg": 180.0},
        {"label": "原料区(第1批抓3件)", "x": 0.00, "y": 0.92, "yaw_deg": 180.0, "action": "turntable_pick", "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_PICK_TURNTABLE_3},
        {"label": "纵道直穿 → 粗加工区(到位前0.92转0°)", "x": 0.00, "y": -0.92, "yaw_deg": 0.0, "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_ROUGH_PLACE_PICK_3},
        {"label": "西南外道安全拐点(转-90°)", "x": -0.92, "y": -0.92, "yaw_deg": -90.0},
        {"label": "暂存区(第1批放3件)", "x": -0.92, "y": 0.00, "yaw_deg": -90.0, "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_STORAGE_PLACE_3},
        {"label": "西北外道安全拐点(转180°)", "x": -0.92, "y": 0.92, "yaw_deg": 180.0},
        {"label": "原料区(第2批抓3件)", "x": 0.00, "y": 0.92, "yaw_deg": 180.0, "action": "turntable_pick", "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_PICK_TURNTABLE_3},
        {"label": "纵道直穿 → 粗加工区(第2批)", "x": 0.00, "y": -0.92, "yaw_deg": 0.0, "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_ROUGH_PLACE_PICK_3},
        {"label": "西南外道安全拐点(转-90°)", "x": -0.92, "y": -0.92, "yaw_deg": -90.0},
        {"label": "暂存区(第2批码垛3件)", "x": -0.92, "y": 0.00, "yaw_deg": -90.0, "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_STORAGE_PLACE_3 + 0.8},
        {"label": "横道直穿 → 东侧安全位(转90°)", "x": 0.92, "y": 0.00, "yaw_deg": 90.0},
        {"label": "斜移归位启停区1", "x": 1.05, "y": 1.05, "yaw_deg": 90.0},
    ]

    # Strategy 3: Cross-Center Shortest Path (Turn only at center (0,0) or y=±0.92!) + Parallel Crane + Sync (260 mm/s)
    wp_cross_opt = [
        {"label": "启停区1", "x": 1.05, "y": 1.05, "yaw_deg": 90.0},
        {"label": "斜移出区 → 扫码位(0.3s快扫, 零转弯)", "x": qr_x, "y": 0.00, "yaw_deg": 90.0, "action": "qr_scan", "dwell_s": 0.30},
        {"label": "十字中心(转180°)", "x": 0.00, "y": 0.00, "yaw_deg": 180.0},
        {"label": "原料区(第1批抓3件)", "x": 0.00, "y": 0.92, "yaw_deg": 180.0, "action": "turntable_pick", "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_PICK_TURNTABLE_3},
        {"label": "纵道直穿 → 粗加工区(到位转0°)", "x": 0.00, "y": -0.92, "yaw_deg": 0.0, "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_ROUGH_PLACE_PICK_3},
        {"label": "十字中心(转-90°)", "x": 0.00, "y": 0.00, "yaw_deg": -90.0},
        {"label": "暂存区(第1批放3件)", "x": -0.92, "y": 0.00, "yaw_deg": -90.0, "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_STORAGE_PLACE_3},
        {"label": "十字中心(转180°)", "x": 0.00, "y": 0.00, "yaw_deg": 180.0},
        {"label": "原料区(第2批抓3件)", "x": 0.00, "y": 0.92, "yaw_deg": 180.0, "action": "turntable_pick", "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_PICK_TURNTABLE_3},
        {"label": "纵道直穿 → 粗加工区(第2批)", "x": 0.00, "y": -0.92, "yaw_deg": 0.0, "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_ROUGH_PLACE_PICK_3},
        {"label": "十字中心(转-90°)", "x": 0.00, "y": 0.00, "yaw_deg": -90.0},
        {"label": "暂存区(第2批码垛3件)", "x": -0.92, "y": 0.00, "yaw_deg": -90.0, "pre_crane_t": T_PRE_CRANE, "work_crane_t": T_STORAGE_PLACE_3 + 0.8},
        {"label": "横道直穿 → 东侧安全位(转90°)", "x": 0.92, "y": 0.00, "yaw_deg": 90.0},
        {"label": "斜移归位启停区1", "x": 1.05, "y": 1.05, "yaw_deg": 90.0},
    ]

    r1 = simulate_strategy("S1_基准正交_200mm/s_串行", wp_base, 0.20, False, False, cfg, meta)
    r2 = simulate_strategy("S2_外道安全拐点_260mm/s_并行+相位同步", wp_opt, 0.26, True, True, cfg, meta)
    r3 = simulate_strategy("S3_十字灰道直穿_260mm/s_并行+相位同步", wp_cross_opt, 0.26, True, True, cfg, meta)

    print("\n=== 3. 全场两批搬运 + 扫码策略定量对比 ===")
    for r in (r1, r2, r3):
        print(f"  [{r['name']}] 总耗时={r['total_time_s']}s (底盘={r['chassis_time_s']}s, 塔吊/扫码={r['crane_and_dwell_time_s']}s, 等转盘={r['turntable_wait_s']}s) | "
              f"里程={r['total_dist_m']}m | 行驶最小净空={r['min_travel_clearance_mm']}mm (启停框={r['min_clearance_mm']}mm) | 零碰撞={r['collision_free']}")

    valid = [r for r in (r1, r2, r3) if r["collision_free"]]
    best = min(valid, key=lambda x: x["total_time_s"]) if valid else min((r1, r2, r3), key=lambda x: x["total_time_s"])
    print(f"\n>>> 推荐最优方案: {best['name']} (总耗时 {best['total_time_s']}s, 较基准提速 {r1['total_time_s'] - best['total_time_s']:.1f}s, 行驶最小净空 {best['min_travel_clearance_mm']}mm)")
    print("\n=== 4. 最优方案逐段明细 ===")
    for s in best["timeline"]:
        print(f"  #{s['step']:02d} {s['label']:28s} -> ({s['x']:+.2f},{s['y']:+.2f}) yaw={s['yaw_deg']:+6.1f}° | "
              f"d={s['dist_m']:.2f}m t_drv={s['t_drive']:.1f}s t_wrk={s['t_work']:.1f}s cum={s['t_cum']:.1f}s clr={s['travel_clr_mm']:.1f}mm")

    draw_comparison_map(best, r1, cfg)
    summary = {
        "crane_workspace_audit": crane_audit,
        "recommended_qr_scan_x_m": qr_x,
        "strategies": [r1, r2, r3],
        "best_strategy": best["name"],
        "best_waypoints": wp_cross_opt if best is r3 else wp_opt,
    }
    (OUTPUTS_DIR / "r11_best_plan.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print("R11_OPTIMIZE_OK")


if __name__ == "__main__":
    main()
