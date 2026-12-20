"""Interactive MuJoCo viewer for R11 full-car arena (supports crisp MOVEC+TURN playback of r11_best_plan.json)."""

import argparse
import json
from math import hypot, radians, sqrt
from pathlib import Path
import sys
from time import perf_counter, sleep

import mujoco
from mujoco import viewer

SIMULATE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIMULATE / "scripts"))
sys.path.insert(0, str(SIMULATE))

from arena_runtime import reset_arena_round
from r11_runtime import OUTPUTS_DIR, load_r11_arena, load_r11_meta
from sim.r11_physics_sim import R11PhysicsController


def wrap_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def trap_profile_frac(t: float, dist: float, v_max: float = 0.26, a_acc: float = 0.18, a_dec: float = 0.14):
    """Exact STM32 movecar.c trapezoidal distance progress in [0, 1] and total duration."""
    if dist < 1e-6:
        return 1.0, 0.0
    d_tri = 0.5 * v_max * v_max * (1.0 / a_acc + 1.0 / a_dec)
    if dist >= d_tri:
        t_acc = v_max / a_acc
        t_dec = v_max / a_dec
        t_cruise = (dist - d_tri) / v_max
        t_tot = t_acc + t_cruise + t_dec
        if t <= 0.0:
            s = 0.0
        elif t < t_acc:
            s = 0.5 * a_acc * t * t
        elif t < t_acc + t_cruise:
            s = 0.5 * a_acc * t_acc * t_acc + v_max * (t - t_acc)
        elif t < t_tot:
            rem = t_tot - t
            s = dist - 0.5 * a_dec * rem * rem
        else:
            s = dist
        return min(1.0, max(0.0, s / dist)), t_tot
    v_peak = sqrt(2.0 * dist / (1.0 / a_acc + 1.0 / a_dec))
    t_acc = v_peak / a_acc
    t_dec = v_peak / a_dec
    t_tot = t_acc + t_dec
    if t <= 0.0:
        s = 0.0
    elif t < t_acc:
        s = 0.5 * a_acc * t * t
    elif t < t_tot:
        rem = t_tot - t
        s = dist - 0.5 * a_dec * rem * rem
    else:
        s = dist
    return min(1.0, max(0.0, s / dist)), t_tot


def build_replay_segments(wps: list, cad_arm_deg: float, work_pause_scale: float = 0.25):
    """Split waypoints into strict sequential MOVEC (yaw-locked) -> TURN (in-place) -> WORK/SCAN phases."""
    kyaw_work = radians(-90.0 - cad_arm_deg)
    kyaw_tuck = 0.0
    segs = []
    cx, cy, cyaw = wps[0]["x"], wps[0]["y"], wps[0]["yaw_deg"]
    for idx, wp in enumerate(wps[1:], 1):
        nx, ny, nyaw = wp["x"], wp["y"], wp["yaw_deg"]
        d = hypot(nx - cx, ny - cy)
        is_work = wp.get("work_crane_t", 0.0) > 0.0
        target_kyaw = kyaw_work if is_work else kyaw_tuck
        target_kr = 0.08 if is_work else 0.0
        target_kz = 0.03 if is_work else 0.0

        # Phase 1: Pure translation (yaw strictly locked — zero drifting!)
        if d > 1e-4:
            _, t_move = trap_profile_frac(0.0, d)
            segs.append({
                "kind": "move", "label": f"#{idx:02d} MOVEC -> {wp['label']}",
                "x0": cx, "y0": cy, "x1": nx, "y1": ny, "dist": d,
                "yaw0": cyaw, "yaw1": cyaw, "dur": t_move + 0.12,
                "kyaw": target_kyaw, "kr": 0.0, "kz": 0.02,
            })

        # Phase 2: Pure in-place TURN (shortest angle, zero XY slip!)
        dyaw = wrap_deg(nyaw - cyaw)
        if abs(dyaw) > 0.5:
            t_turn = abs(dyaw) / 95.0 + 0.25
            segs.append({
                "kind": "turn", "label": f"#{idx:02d} TURN {dyaw:+.0f}° ({wp['label']})",
                "x0": nx, "y0": ny, "x1": nx, "y1": ny, "dist": 0.0,
                "yaw0": cyaw, "yaw1": cyaw + dyaw, "dur": t_turn,
                "kyaw": target_kyaw, "kr": 0.0, "kz": 0.02,
            })
            cyaw = cyaw + dyaw

        # Phase 3: Workstation / QR Scan dwell
        dwell = wp.get("dwell_s", 0.0) + wp.get("work_crane_t", 0.0) * work_pause_scale
        if dwell > 0.05:
            segs.append({
                "kind": "dwell", "label": f"#{idx:02d} 作业: {wp['label']}",
                "x0": nx, "y0": ny, "x1": nx, "y1": ny, "dist": 0.0,
                "yaw0": cyaw, "yaw1": cyaw, "dur": dwell,
                "kyaw": target_kyaw, "kr": target_kr, "kz": target_kz,
            })
        cx, cy = nx, ny
    return segs


def run_physics_viewer(
    speed: float = 2.0,
    strict_order: bool = True,
    loop: bool = False,
    start_zone: int = 1,
    noise: bool = False,
    use_real_vision: bool = True,
    manual_task_code: bool = True,
    task_code: str | None = None,
) -> None:
    """Run the full 2-batch closed-loop rigid-body physics + real-camera SIL simulation in MuJoCo 3D viewer."""
    model = load_r11_arena()
    data = mujoco.MjData(model)
    dt = float(model.opt.timestep)
    steps_per_frame = max(1, round((max(0.1, speed) / 60.0) / dt))

    class ViewerClosed(Exception):
        pass

    with viewer.launch_passive(model, data) as win:
        # Nice initial isometric camera covering the whole arena
        win.cam.lookat[:] = [0.0, 0.0, 0.12]
        win.cam.distance = 3.1
        win.cam.azimuth = -40.0
        win.cam.elevation = -42.0

        step_counter = 0
        frame_t0 = perf_counter()

        def on_step(m: mujoco.MjModel, d: mujoco.MjData, _status: str) -> None:
            nonlocal step_counter, frame_t0
            step_counter += 1
            if step_counter >= steps_per_frame:
                step_counter = 0
                if not win.is_running():
                    raise ViewerClosed()
                win.sync()
                elapsed = perf_counter() - frame_t0
                sleep(max(0.0, (1.0 / 60.0) - elapsed))
                frame_t0 = perf_counter()

        ctrl = R11PhysicsController(
            model=model,
            data=data,
            step_hook=on_step,
            strict_turntable_order=strict_order,
            verbose=True,
            config_override={"active_start_zone": start_zone},
            parking_noise_xy_m=0.015 if noise else 0.0,
            parking_noise_yaw_deg=1.5 if noise else 0.0,
            vision_noise_m=0.0004 if (noise and not use_real_vision) else 0.0,
            use_real_vision=use_real_vision,
            save_sil_debug=True,
            manual_task_code=manual_task_code,
            task_code=task_code,
        )

        try:
            while win.is_running():
                ctrl.run_full_match()
                if not loop:
                    print("真物理+真相机SIL闭环仿真已完成！可继续在 3D 窗口中自由旋转检查码垛效果，关闭窗口退出。", flush=True)
                    while win.is_running():
                        ctrl.wait(1.0 / 60.0)
                    break
        except ViewerClosed:
            pass
        finally:
            ctrl.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--physics", action="store_true", help="运行真物理抓取/三托盘运载/放料/双层码垛 + 真相机SIL闭环仿真(默认手动任务码直奔原料区)")
    parser.add_argument("--task-code", type=str, default=None, help="手动指定12位任务码，例如 321+132+231+312 (默认读取配置)")
    parser.add_argument("--qr-scan", action="store_true", help="启用旧规则：先绕行至东侧二维码板实图扫码再前往原料区")
    parser.add_argument("--no-sil", action="store_true", help="关闭真相机渲染SIL，回退到旧版无相机解析模式")
    parser.add_argument("--start-zone", type=int, choices=(1, 2), default=1, help="出发与返回启停区编号 (1 或 2)")
    parser.add_argument("--noise", action="store_true", help="注入实车级 ±15mm/±1.5° 停偏噪声（SIL模式下由真相机二级复合定位实时修正）")
    parser.add_argument("--any-order", action="store_true", help="原料区转盘不限抓取顺序(谁到内侧工位先抓谁，更省时间)")
    parser.add_argument("--loop", action="store_true", help="真物理仿真完成后自动循环重跑")
    parser.add_argument("--replay", action="store_true", help="按真实 MOVEC+TURN 分段回放运动学最优轨迹")
    parser.add_argument("--speed", type=float, default=2.0, help="仿真/回放倍速 (默认 2.0x)")
    args = parser.parse_args()

    if args.physics:
        run_physics_viewer(
            speed=args.speed,
            strict_order=not args.any_order,
            loop=args.loop,
            start_zone=args.start_zone,
            noise=args.noise,
            use_real_vision=not args.no_sil,
            manual_task_code=not args.qr_scan,
            task_code=args.task_code,
        )
        return

    model = load_r11_arena()
    data = mujoco.MjData(model)
    meta = load_r11_meta()
    controller = reset_arena_round(model, data)

    plan_path = OUTPUTS_DIR / "r11_best_plan.json"
    wps = json.loads(plan_path.read_text(encoding="utf-8"))["best_waypoints"] if plan_path.exists() else [
        {"x": 1.05, "y": 1.05, "yaw_deg": 90.0}
    ]

    act_x = model.actuator("act_car_x").id
    act_y = model.actuator("act_car_y").id
    act_yaw = model.actuator("act_car_yaw").id
    act_kyaw = model.actuator("act_crane_yaw").id
    act_kz = model.actuator("act_crane_z").id
    act_kr = model.actuator("act_crane_r").id
    act_claw = model.actuator("act_claw").id

    def init_car_pose():
        x0, y0, yaw0 = wps[0]["x"], wps[0]["y"], radians(wps[0]["yaw_deg"])
        data.joint("car_x").qpos[0] = x0
        data.joint("car_y").qpos[0] = y0
        data.joint("car_yaw").qpos[0] = yaw0
        data.joint("crane_yaw").qpos[0] = 0.0
        data.joint("crane_z").qpos[0] = 0.0
        data.joint("crane_r").qpos[0] = 0.0
        data.joint("claw_left").qpos[0] = 0.0
        data.joint("claw_right").qpos[0] = 0.0
        # Sync actuator setpoints to initial pose so car stays locked in Start Zone 1 (zero drift!)
        data.ctrl[act_x] = x0
        data.ctrl[act_y] = y0
        data.ctrl[act_yaw] = yaw0
        data.ctrl[act_kyaw] = 0.0
        data.ctrl[act_kz] = 0.0
        data.ctrl[act_kr] = 0.0
        data.ctrl[act_claw] = 0.0
        mujoco.mj_forward(model, data)

    init_car_pose()
    segs = build_replay_segments(wps, meta["cad_arm_angle_from_x_deg"]) if args.replay else []
    seg_idx = 0
    seg_t = 0.0
    if segs:
        print(f"开始回放 ({args.speed:.1f}x): {segs[0]['label']}", flush=True)

    steps_per_frame = max(1, round(1 / (60 * model.opt.timestep)))

    with viewer.launch_passive(model, data) as win:
        while win.is_running():
            t0 = perf_counter()
            with win.lock():
                if segs:
                    seg = segs[seg_idx]
                    dt = steps_per_frame * model.opt.timestep * max(0.1, args.speed)
                    seg_t += dt
                    if seg["kind"] == "move":
                        u, _ = trap_profile_frac(seg_t, seg["dist"])
                        tx = seg["x0"] + (seg["x1"] - seg["x0"]) * u
                        ty = seg["y0"] + (seg["y1"] - seg["y0"]) * u
                        tyaw = radians(seg["yaw0"])
                    elif seg["kind"] == "turn":
                        u = min(1.0, seg_t / max(0.05, seg["dur"] - 0.15))
                        # Smooth cosine S-curve for in-place IMU turn
                        u_s = 0.5 - 0.5 * __import__("math").cos(u * 3.141592653589793)
                        tx, ty = seg["x1"], seg["y1"]
                        tyaw = radians(seg["yaw0"] + (seg["yaw1"] - seg["yaw0"]) * u_s)
                    else:
                        tx, ty, tyaw = seg["x1"], seg["y1"], radians(seg["yaw1"])

                    data.ctrl[act_x] = tx
                    data.ctrl[act_y] = ty
                    data.ctrl[act_yaw] = tyaw
                    data.ctrl[act_kyaw] = seg["kyaw"]
                    data.ctrl[act_kr] = seg["kr"]
                    data.ctrl[act_kz] = seg["kz"]
                    data.ctrl[act_claw] = -0.58 if seg["kind"] == "dwell" and seg["kr"] > 0.01 else 0.0

                    if seg_t >= seg["dur"]:
                        seg_t = 0.0
                        seg_idx = (seg_idx + 1) % len(segs)
                        if seg_idx == 0:
                            init_car_pose()
                        print(f"  -> {segs[seg_idx]['label']}", flush=True)

                for _ in range(steps_per_frame):
                    controller.update()
                    mujoco.mj_step(model, data)
                controller.refresh_second_batch()
            win.sync()
            sleep(max(0.0, steps_per_frame * model.opt.timestep - (perf_counter() - t0)))


if __name__ == "__main__":
    main()
