"""Full closed-loop rigid-body physics controller for the CUMT R11 vehicle in MuJoCo.

No weld hacks or teleportation: all grasping, lifting, tray carrying during chassis
driving/turning, ground placement, and Batch-2 stacking happen through real MuJoCo
contact physics between the 6 finger pads, 3 hollow tray cups, turntable, floor,
and the 6 hourglass workpieces.
"""

from __future__ import annotations

import json
import math
from random import Random
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Callable

import mujoco
import numpy as np
import yaml

SIMULATE = Path(__file__).resolve().parents[1]
if str(SIMULATE) not in sys.path:
    sys.path.insert(0, str(SIMULATE))
if str(SIMULATE / "scripts") not in sys.path:
    sys.path.insert(0, str(SIMULATE / "scripts"))

from common.arena_geometry import load_config, piece_name
from r11_runtime import load_r11_arena, load_r11_meta
from sim.arena_rules import ArenaReferee, Placement, RingResult, TurntableController, parse_task_code
from sim.r11_sil_vision import COLOR_NAME_BY_ID, R11SilVision


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def smoothstep(u: float) -> float:
    u = max(0.0, min(1.0, u))
    return 0.5 - 0.5 * math.cos(math.pi * u)


def save_bgr_unicode(path: Path, bgr: np.ndarray) -> None:
    """Save BGR image safely even when Windows path contains Chinese characters (avoids cv2.imwrite Unicode bug)."""
    from PIL import Image
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(bgr[:, :, ::-1]).save(path)


@dataclass
class PieceScoreReport:
    batch: int
    stage: str
    piece: str
    color: str
    target_ring: int
    offset_mm: float
    ring: int
    points: int
    tilt_deg: float
    fallen: bool
    z_mm: float
    stack_valid: bool | None = None


class TurntableStateEstimator:
    """Real-world portable (Jetson / STM32) online turntable observer & multi-step predictor.

    Uses ONLY timestamped camera workpiece XY observations (works with both full-disc and
    partial-FOV downward wrist camera `r11_maix_cam`!):
    - Learns the rigid 120-deg color layout on the disc as soon as any 2 colors are seen,
      allowing ANY single visible color to track all 3 color angles continuously!
    - Auto-identifies rotation direction (+1 CCW / -1 CW) and exact TURN->DWELL edge timestamp.
    - Tracks `dwell_clock_synced` so we never commit during an unknown-age initial dwell.
    """

    DWELL_RULE_S = 4.0

    def __init__(self, disc_center: tuple[float, float], station_radius: float = 0.10):
        self.cx, self.cy = float(disc_center[0]), float(disc_center[1])
        self.station_r = float(station_radius)
        self.reset()

    def reset(self) -> None:
        self.phase: str = "UNKNOWN"   # "UNKNOWN", "TURN", "DWELL"
        self.dir_sign: int = 1        # +1 CCW, -1 CW (auto-identified on first TURN)
        self.dir_known: bool = False
        self.dwell_clock_synced: bool = False
        self.t_dwell_start: float | None = None
        self.last_dwell_phase: float | None = None
        self.t_turn_start: float | None = None
        self.turn_start_phase: float | None = None
        self.turn_start_angles: dict[int, float] = {}
        self.dwell_id: int = 0
        self.est_turn_s: float = 3.07
        self.est_cycle_s: float | None = None
        self.t_dwell_anchor: float | None = None
        self.dwell_clock_drift_pad: float = 0.0
        self.prev_t: float | None = None
        self.prev_disc_phase: float | None = None
        self.prev_angles: dict[int, float] = {}
        self.last_seen_t: float | None = None
        self.still_frames: int = 0
        self.move_frames: int = 0
        self.omega_ema: float = 0.0
        self._omega_has_sample: bool = False
        # Rigid 120-deg relative offset of each color_id (1,2,3) w.r.t. color 1
        self.rel_offset_rad: dict[int, float] = {}
        # Remembered angles (all 3 colors once rigid layout is known)
        self.last_angles: dict[int, float] = {}
        # Remembered latest directly-observed world XY per color
        self.last_raw_xy: dict[int, tuple[float, float]] = {}

    def notify_vision_pause(self) -> None:
        """Reset finite-difference history when camera temporarily looks away (e.g. placing into tray)."""
        self.prev_t = None
        self.prev_disc_phase = None
        self.prev_angles = {}
        self.still_frames = 0
        self.move_frames = 0
        self.omega_ema = 0.0
        self._omega_has_sample = False

    def reset_for_new_batch(self) -> None:
        """Reset per-batch color layout & dwell clock while preserving identified turntable direction & cycle period."""
        saved_dir = self.dir_sign
        saved_dir_known = self.dir_known
        saved_turn_s = self.est_turn_s
        saved_cycle_s = self.est_cycle_s
        saved_anchor = self.t_dwell_anchor
        self.reset()
        self.dir_sign = saved_dir
        self.dir_known = saved_dir_known
        self.est_turn_s = saved_turn_s
        self.est_cycle_s = saved_cycle_s
        self.t_dwell_anchor = saved_anchor

    def _try_lock_rigid_layout(self, cur_angles: dict[int, float]) -> None:
        """Once any 2 colors are seen simultaneously at ~120 deg separation, lock all 3 slots."""
        if len(self.rel_offset_rad) == 3 or len(cur_angles) < 2:
            return
        cids = sorted(cur_angles.keys())
        c1, c2 = cids[0], cids[1]
        d12 = wrap_pi(cur_angles[c2] - cur_angles[c1])
        two_pi_3 = 2.0 * math.pi / 3.0
        if abs(abs(d12) - two_pi_3) > math.radians(38.0):
            return
        sign = 1.0 if d12 > 0.0 else -1.0
        c3 = 6 - c1 - c2
        # Build offsets relative to c1, then shift so color 1 has offset 0.0
        raw = {c1: 0.0, c2: sign * two_pi_3, c3: -sign * two_pi_3}
        base = raw[1]
        self.rel_offset_rad = {cid: wrap_pi(ang - base) for cid, ang in raw.items()}

    def observe(
        self,
        t_now: float,
        piece_xy_by_color: dict[int, tuple[float, float]],
        ignore_color: int | None = None,
    ) -> None:
        """Feed one camera frame (~20-30 Hz) of visible turntable workpiece XY positions."""
        cur_angles: dict[int, float] = {}
        for cid, (px, py) in piece_xy_by_color.items():
            if cid == ignore_color:
                continue
            r_disc = math.hypot(px - self.cx, py - self.cy)
            if not (0.045 <= r_disc <= 0.145):
                continue
            cur_angles[cid] = math.atan2(py - self.cy, px - self.cx)
            self.last_raw_xy[cid] = (px, py)

        if not cur_angles:
            self.prev_t = None
            self.prev_disc_phase = None
            self.prev_angles = {}
            self.still_frames = 0
            self.move_frames = 0
            self._omega_has_sample = False
            if self.last_seen_t is not None and (t_now - self.last_seen_t) > 0.40:
                self.phase = "UNKNOWN"
            return

        self.last_seen_t = t_now
        self._try_lock_rigid_layout(cur_angles)

        # Compute continuous disc phase using rigid 120-deg layout when known
        disc_phase: float | None = None
        if len(self.rel_offset_rad) == 3:
            sx = sum(math.cos(ang - self.rel_offset_rad[cid]) for cid, ang in cur_angles.items())
            sy = sum(math.sin(ang - self.rel_offset_rad[cid]) for cid, ang in cur_angles.items())
            disc_phase = math.atan2(sy, sx)
            self.last_angles = {
                cid: wrap_pi(disc_phase + off) for cid, off in self.rel_offset_rad.items()
            }
        else:
            self.last_angles.update(cur_angles)

        if self.prev_t is None or t_now - self.prev_t < 0.025:
            if self.prev_t is None:
                self.prev_t = t_now
                self.prev_disc_phase = disc_phase
                self.prev_angles = cur_angles
            return

        dt = t_now - self.prev_t
        omega: float | None = None
        if disc_phase is not None and self.prev_disc_phase is not None:
            omega = wrap_pi(disc_phase - self.prev_disc_phase) / dt
        else:
            omegas = []
            for cid, ang in cur_angles.items():
                if cid in self.prev_angles:
                    omegas.append(wrap_pi(ang - self.prev_angles[cid]) / dt)
            if omegas:
                omega = float(np.median(omegas))

        self.prev_t = t_now
        self.prev_disc_phase = disc_phase
        self.prev_angles = cur_angles
        if omega is None or abs(math.degrees(omega)) > 110.0:
            # Physically impossible angular velocity (> 110 deg/s) -> reject crane-slew/edge-clip glitch!
            return

        if self._omega_has_sample:
            self.omega_ema = 0.55 * self.omega_ema + 0.45 * omega
        else:
            self.omega_ema = omega
            self._omega_has_sample = True
        abs_deg_s = abs(math.degrees(self.omega_ema))

        if abs_deg_s < 4.5:
            self.still_frames += 1
            self.move_frames = 0
            still_need = 2 if dt >= 0.08 else 3
            if self.still_frames >= still_need and self.phase != "DWELL":
                was_turn = self.phase == "TURN"
                rot_deg = 0.0
                if disc_phase is not None and self.turn_start_phase is not None:
                    rot_deg = abs(math.degrees(wrap_pi(disc_phase - self.turn_start_phase)))
                else:
                    for cid, ang in cur_angles.items():
                        if cid in self.turn_start_angles:
                            rot_deg = max(rot_deg, abs(math.degrees(wrap_pi(ang - self.turn_start_angles[cid]))))
                # Physical 120-deg turn invariant:
                # - If disc_phase stayed within < 40 deg of last_dwell_phase, it is GUARANTEED to be the SAME dwell!
                # - If disc_phase jumped > 40 deg from last_dwell_phase, a genuine NEW dwell definitely started!
                same_dwell = (
                    disc_phase is not None
                    and self.last_dwell_phase is not None
                    and abs(math.degrees(wrap_pi(disc_phase - self.last_dwell_phase))) < 40.0
                )
                jumped_station = (
                    disc_phase is not None
                    and self.last_dwell_phase is not None
                    and abs(math.degrees(wrap_pi(disc_phase - self.last_dwell_phase))) >= 40.0
                )
                turn_dur = (t_now - self.t_turn_start) if self.t_turn_start is not None else 99.0
                if (not same_dwell) and (jumped_station or (was_turn and turn_dur >= 0.20 and rot_deg >= 4.0)):
                    prev_dwell_t = self.t_dwell_start if self.dwell_clock_synced else None
                    self.phase = "DWELL"
                    self.t_dwell_start = t_now - (0.14 if dt >= 0.08 else 0.12)
                    self.dwell_clock_synced = True
                    self.dwell_clock_drift_pad = 0.0
                    self.dwell_id += 1
                    self.t_dwell_anchor = self.t_dwell_start
                    if prev_dwell_t is not None:
                        cyc = self.t_dwell_start - prev_dwell_t
                        if 5.5 <= cyc <= 9.5:
                            self.est_cycle_s = cyc if self.est_cycle_s is None else (0.5 * self.est_cycle_s + 0.5 * cyc)
                    if disc_phase is not None:
                        self.last_dwell_phase = disc_phase
                    if was_turn and self.t_turn_start is not None and turn_dur >= 1.2 and rot_deg >= 40.0:
                        self.est_turn_s = max(1.8, min(4.5, self.t_dwell_start - self.t_turn_start))
                        if self.est_cycle_s is None:
                            self.est_cycle_s = self.est_turn_s + self.DWELL_RULE_S
                elif not was_turn:
                    # Arrived while already stationary: extrapolate from Batch-1 cycle anchor if available!
                    self.phase = "DWELL"
                    if disc_phase is not None and self.last_dwell_phase is None:
                        self.last_dwell_phase = disc_phase
                    if (not self.dwell_clock_synced) and (self.est_cycle_s is not None) and (self.t_dwell_anchor is not None):
                        k_cyc = round((t_now - self.t_dwell_anchor) / self.est_cycle_s)
                        pred_start = self.t_dwell_anchor + k_cyc * self.est_cycle_s
                        age = t_now - pred_start
                        if -0.25 <= age <= 3.3:
                            self.t_dwell_start = max(pred_start, t_now - 3.3)
                            self.dwell_clock_synced = True
                            # Conservative drift pad proportional to elapsed cycles (~0.06s/cycle, capped 0.45s)
                            self.dwell_clock_drift_pad = min(0.45, max(0.25, abs(k_cyc) * 0.055))
                    if self.t_dwell_start is None:
                        self.t_dwell_start = t_now - 0.14
                else:
                    # Same dwell or brief glitch: restore DWELL without corrupting original t_dwell_start!
                    self.phase = "DWELL"
        elif abs_deg_s > 10.0:
            self.move_frames += 1
            self.still_frames = 0
            if self.move_frames >= 2:
                self.dir_sign = 1 if self.omega_ema > 0 else -1
                self.dir_known = True
                if self.phase != "TURN":
                    self.phase = "TURN"
                    self.t_turn_start = t_now - (0.12 if dt >= 0.08 else 0.08)
                    self.turn_start_phase = disc_phase
                    self.turn_start_angles = dict(cur_angles)

    def dwell_left(self, t_now: float, require_synced: bool = False) -> float:
        """Estimated remaining stationary seconds before turntable starts turning again."""
        if self.phase != "DWELL" or self.t_dwell_start is None:
            return 0.0
        if require_synced and not self.dwell_clock_synced:
            return 0.0
        return max(0.0, self.DWELL_RULE_S - self.dwell_clock_drift_pad - (t_now - self.t_dwell_start))

    def predict_stop_xy(self, color_id: int, steps_ahead: int) -> tuple[float, float] | None:
        """Predict world XY of color_id after `steps_ahead` (0, 1, 2...) 120-deg turntable turns."""
        if color_id not in self.last_angles:
            return None
        ang = self.last_angles[color_id]
        canon = (-math.pi / 2.0, math.pi / 6.0, 5.0 * math.pi / 6.0)
        if self.phase == "DWELL":
            idx0 = min(range(3), key=lambda i: abs(wrap_pi(ang - canon[i])))
            idx_k = (idx0 + self.dir_sign * steps_ahead) % 3
            pred_ang = canon[idx_k]
        else:
            best_i, best_d = 0, 999.0
            for i, ca in enumerate(canon):
                d = ((ca - ang) * self.dir_sign) % (2.0 * math.pi)
                if d > 2.0 * math.pi - 0.09:
                    d = 0.0
                if d < best_d:
                    best_d, best_i = d, i
            idx_k = (best_i + self.dir_sign * max(0, steps_ahead - 1)) % 3
            pred_ang = canon[idx_k]
        return (
            self.cx + self.station_r * math.cos(pred_ang),
            self.cy + self.station_r * math.sin(pred_ang),
        )


class R11PhysicsController:
    """Closed-loop MuJoCo physics controller for R11 chassis + 3-DOF crane + gripper."""

    # Safe crane travel heights & claw angles (synced to latest R11 real-hardware measurements:
    # Yaw in [-280, +115] deg, R in [0, 142] mm, Z_min=-64.0 mm, Z_safe=-60.0 mm [+10.0 mm over tray pieces, +7.8 mm over turntable!])
    Z_TRAY_REST_ZERO_M = 0.0554  # crane_z where real_z=0
    Z_SAFE = -0.0046          # real -60.0 mm safe top (4 mm margin off -64 mm soft stop): grip_z=172.3 mm, fl_bot=167.8 mm (+10.0 mm above tray pieces, +7.8 mm above turntable!)
    CLAW_OPEN = -0.38         # compact wide-open (inner clear r~41.9 mm = +16.9 mm around 25 mm rim, 35% faster!)
    CLAW_TRAY_PASS = -0.44    # symmetric +13.4 mm clearance to BOTH own & neighbor tray pieces
    CLAW_IBVS = -0.52         # slightly wider open during IBVS visual centering (zero finger occlusion of 50mm cap!)
    CLAW_INSPECT = -0.62      # wide open for unobstructed MaixCAM ring & turntable overview observation
    CLAW_CLOSED = 0.08        # closed clamping target
    NECK_HEIGHT = 0.055       # default strategy ("junction"): 55 mm sphere-frustum junction ("center" uses 35 mm)
    JAW_CLOSED_S_OFFSET = 0.00090
    # Outward R bypass radius for collision-free front-only (-yaw) unloading of Tray 1/2 past occupied Trays 2/3
    R_TRAY_BYPASS = 0.088     # 88 mm -> +28.7 mm radial clearance outside Tray 2/3 pieces, claw base +46 mm above!
    YAW_TRAY_CLEAR = math.radians(-50.0)  # clear past Tray 3 (-13.9 deg) before retracting R=0
    YAW_CCW_OVERSHOOT_TRAY = math.radians(15.0)  # real-hardware verified CCW anti-backlash overshoot on trays
    YAW_CCW_OVERSHOOT_WORK = math.radians(12.0)  # CCW anti-backlash overshoot on work-side ground rings/stacks

    # Chassis & crane motion speeds (calibrated to real STM32 + X42S Emm_V5 @ 500 kbps CAN: ~180 RPM wheels)
    V_XY = 0.75               # m/s
    A_XY = 1.60               # m/s^2 (4.4x below tray tipping limit 7.0 m/s^2)
    W_YAW = 2.30              # rad/s
    A_YAW = 3.50              # rad/s^2
    CRANE_YAW_RATE = 3.8      # rad/s (default for form-locked "junction" grip; "center" uses 2.4 rad/s)
    CRANE_YAW_EMPTY = 5.2     # rad/s (empty claw return — zero payload!)
    CRANE_R_RATE = 0.42       # m/s (MGN9 linear rail + rack)
    CRANE_Z_RATE = 0.34       # m/s

    # Standoff coordinate along axis perpendicular to workstation (leaves >40 mm to forbidden squares,
    # puts all 3 rings strictly inside crane_r in [0.005, 0.130] m <= 0.142 m, and guarantees >= 19 mm radial
    # clearance around already-stacked towers during r=0 crane yaw swings in ANY placement order!)
    STANDOFF = 0.83

    # Safe outside-orbit S1 turntable pickup pose (optimized for real R_max=142 mm & Z_SAFE=-49 mm):
    # - 161 mm north fence clr, 81 mm disc clr, aligned on central x=0 lane!
    # - R=0 at EVERY Yaw in [-200, -50] deg stays >= +47.6 mm OUTSIDE the r=125 mm spinning piece orbit!
    # - S1 sits dead-center in R stroke at r~86.9 mm (+87mm to 0, +55mm to 142mm -> zero nudges even at +-25mm noise!)
    # - r11_maix_cam directly watches S1 from R=0 (+49.1 mm clear of spinning pieces!)
    TT_POSE = (0.00, 0.86, 180.0)

    def __init__(
        self,
        model: mujoco.MjModel | None = None,
        data: mujoco.MjData | None = None,
        step_hook: Callable[[mujoco.MjModel, mujoco.MjData, str], None] | None = None,
        milestone_hook: Callable[[str, mujoco.MjModel, mujoco.MjData], None] | None = None,
        strict_turntable_order: bool = True,
        verbose: bool = True,
        config_override: dict | None = None,
        parking_noise_xy_m: float = 0.0,
        parking_noise_yaw_deg: float = 0.0,
        vision_noise_m: float = 0.0,
        use_real_vision: bool = True,
        save_sil_debug: bool = False,
        manual_task_code: bool = True,
        task_code: str | None = None,
        grip_strategy: str = "junction",
        startup_yaw_bias_deg: float = 0.0,
        auto_cal_yaw: bool = False,
        yaw_backlash_deg: float = 0.0,
        yaw_harness_hyst_deg: float = 0.0,
        anti_backlash_mode: str = "both_ccw",
        yaw_cw_ff_deg: float = 4.0,
        tray_slot_order: str = "123",
        turntable_mode: str = "s1_outside",
        standoff_m: float | None = None,
    ):
        self.grip_strategy = str(grip_strategy).strip().lower()
        self.startup_yaw_bias_rad = math.radians(float(startup_yaw_bias_deg))
        self.auto_cal_yaw = bool(auto_cal_yaw)
        self.yaw_backlash_rad = math.radians(max(0.0, float(yaw_backlash_deg)))
        self.yaw_harness_hyst_rad = math.radians(max(0.0, float(yaw_harness_hyst_deg)))
        self.anti_backlash_mode = str(anti_backlash_mode).strip().lower()
        self.yaw_cw_ff_rad = math.radians(float(yaw_cw_ff_deg))
        self.tray_slot_order = str(tray_slot_order).strip()
        self.turntable_mode = str(turntable_mode).strip().lower()
        if standoff_m is not None:
            self.STANDOFF = float(standoff_m)
        if self.turntable_mode == "dual_s1_s3":
            self.TT_POSE = (-0.18, 0.98, 150.0)
        elif self.turntable_mode == "dual_s1_s2":
            self.TT_POSE = (0.30, 1.04, 180.0)
        elif self.turntable_mode == "s1_outside":
            self.TT_POSE = (0.00, 0.86, 180.0)
        else:
            raise ValueError(f"Unsupported turntable_mode: {turntable_mode}")
        self._motor_yaw_rad: float = 0.0
        self._shaft_yaw_rad: float = self.startup_yaw_bias_rad
        self.crane_yaw_offset_rad = 0.0  # software-estimated compensation for startup_yaw_bias_rad
        self.last_yaw_cal_report: dict | None = None
        if self.grip_strategy == "center":
            self.NECK_HEIGHT = 0.035
            self.JAW_CLOSED_S_OFFSET = 0.00290
            self.CRANE_YAW_RATE = 2.4
        elif self.grip_strategy == "junction":
            self.NECK_HEIGHT = 0.055
            self.JAW_CLOSED_S_OFFSET = 0.00090
            self.CRANE_YAW_RATE = 3.8
        else:
            raise ValueError(f"Unsupported grip_strategy: {grip_strategy} (use 'center' or 'junction')")
        self.model = model if model is not None else load_r11_arena()
        self.data = data if data is not None else mujoco.MjData(self.model)
        self.meta = load_r11_meta()
        self.cfg = load_config()
        if config_override:
            for k, v in config_override.items():
                if isinstance(v, dict) and isinstance(self.cfg.get(k), dict):
                    self.cfg[k].update(v)
                else:
                    self.cfg[k] = v
        if task_code is not None:
            self.cfg["task_board"]["code"] = str(task_code).strip()
        self.start_zone = int(self.cfg.get("active_start_zone", 1))
        if self.start_zone not in (1, 2):
            raise ValueError(f"Unsupported active_start_zone: {self.start_zone}")
        self.parking_noise_xy_m = float(parking_noise_xy_m)
        self.parking_noise_yaw_deg = float(parking_noise_yaw_deg)
        self.vision_noise_m = float(vision_noise_m)
        self.use_real_vision = bool(use_real_vision)
        self.save_sil_debug = bool(save_sil_debug)
        self.manual_task_code = bool(manual_task_code)
        self.noise_rng = Random(int(self.cfg["placement"]["seed"]) + 999)
        self.tt = TurntableController(self.model, self.data, self.cfg)
        self.referee = ArenaReferee(self.cfg)
        self.task = parse_task_code(self.cfg["task_board"]["code"])
        self.sil_vision = R11SilVision(self.model, self.data) if self.use_real_vision else None

        self.step_hook = step_hook
        self.milestone_hook = milestone_hook
        self.strict_turntable_order = strict_turntable_order
        self.verbose = verbose

        self.dt = float(self.model.opt.timestep)
        self.status_text = "INIT"
        self.events: list[dict] = []
        self.reports: list[PieceScoreReport] = []
        self.batch1_storage_results: dict[int, tuple[Placement, RingResult]] = {}

        # Joint & actuator indices
        m = self.model
        self.j_cx = m.joint("car_x").qposadr[0]
        self.j_cy = m.joint("car_y").qposadr[0]
        self.j_cyaw = m.joint("car_yaw").qposadr[0]
        self.j_yaw = m.joint("crane_yaw").qposadr[0]
        self.j_z = m.joint("crane_z").qposadr[0]
        self.j_r = m.joint("crane_r").qposadr[0]
        self.j_fl = m.joint("claw_left").qposadr[0]
        self.j_fr = m.joint("claw_right").qposadr[0]

        self.a_cx = m.actuator("act_car_x").id
        self.a_cy = m.actuator("act_car_y").id
        self.a_cyaw = m.actuator("act_car_yaw").id
        self.a_yaw = m.actuator("act_crane_yaw").id
        self.a_z = m.actuator("act_crane_z").id
        self.a_r = m.actuator("act_crane_r").id
        self.a_claw = m.actuator("act_claw").id

        # Kinematics constants
        self.yaw_ax_b = np.array(self.meta["yaw_axis_body_m"], dtype=float)
        self.s0 = float(self.meta["grip_s_cad_m"])
        self.q0 = float(self.meta["grip_q_cad_m"])
        self.z0 = float(self.meta["grip_z_cad_mm"]) / 1000.0
        self.cad_arm_rad = math.radians(float(self.meta["cad_arm_angle_from_x_deg"]))
        yaw_rng = self.meta.get("yaw_range_deg", [-280.0, 115.0])
        self.yaw_min = math.radians(float(yaw_rng[0]))
        self.yaw_max = math.radians(float(yaw_rng[1]))
        self.r_min, self.r_max = [float(x) for x in self.meta["r_slide_range_m"]]
        self.z_min, self.z_max = [float(x) for x in self.meta["z_slide_range_m"]]
        self.cup_floor_z = float(self.meta["tray_cup_floor_z_m"])
        self.trays_xy = {
            int(t["slot"]): np.array(t["pos_body_m"][:2], dtype=float)
            for t in self.meta["trays"]
        }

        # State tracking & strict rule-compliance logs
        self.batch1_cleared_turntable = False
        self.qr_verified = False
        self.decoded_qr_code: str | None = None
        self.detected_rings: dict[str, dict[int, tuple[float, float]]] = {}
        self.sil_debug_images: dict[str, str] = {}
        self._tt_vision_active: bool = False
        self._crane_moving: bool = False
        self._saved_tt_debug: bool = False
        self.tt_est = TurntableStateEstimator(
            self.cfg["material_area"]["center"],
            float(self.cfg["material_area"]["station_radius"]),
        )
        self._last_obs_t = -1.0
        self._grasped_color_id: int | None = None
        self.double_pick_count: int = 0
        self.chassis_nudges: int = 0
        self.crane_only_comps: int = 0
        self.max_injected_park_err_mm: float = 0.0
        # Exact R11 chassis (r11_base STL) 4 outer corners for live 2400x2400 mm boundary audit
        self._chassis_corners_b = np.array(
            [[-0.1490, -0.1386], [0.1495, -0.1386], [0.1495, 0.1396], [-0.1490, 0.1396]],
            dtype=float,
        )
        self.max_chassis_boundary_over_mm: float = -999.0
        self.crane_yaw_min_seen_deg: float = 999.0
        self.crane_yaw_max_seen_deg: float = -999.0
        self.crane_r_max_seen_mm: float = -999.0
        self.crane_z_min_seen_mm: float = 999.0
        self.actual_orders: dict[str, list[int]] = {
            "b1_pick": [], "b1_rough_place": [], "b1_rough_repick": [], "b1_storage_place": [],
            "b2_pick": [], "b2_rough_place": [], "b2_rough_repick": [], "b2_storage_place": [],
        }

    def close(self) -> None:
        if self.sil_vision is not None:
            self.sil_vision.close()

    def log(self, msg: str) -> None:
        self.status_text = msg
        self.events.append({"t": round(float(self.data.time), 3), "msg": msg})
        if self.verbose:
            print(f"[t={self.data.time:6.2f}s] {msg}", flush=True)

    # ------------------------------------------------------------------
    # Low-level stepping & coordinate helpers
    # ------------------------------------------------------------------
    def reset_to_start(self) -> None:
        """Reset arena + turntable and spawn R11 cleanly in active Start Zone (1 or 2)."""
        self.tt.reset()
        self.events.clear()
        self.reports.clear()
        self.batch1_storage_results.clear()
        self.batch1_cleared_turntable = False
        self.qr_verified = False
        self.decoded_qr_code = None
        self.detected_rings.clear()
        self.sil_debug_images.clear()
        self._tt_vision_active = False
        self._crane_moving = False
        self._saved_tt_debug = False
        if self.sil_vision is not None:
            for k in self.sil_vision.stats:
                self.sil_vision.stats[k] = 0
        self.tt_est.reset()
        self._last_obs_t = -1.0
        self._grasped_color_id = None
        self.double_pick_count = 0
        self.chassis_nudges = 0
        self.crane_only_comps = 0
        self.max_injected_park_err_mm = 0.0
        self.max_chassis_boundary_over_mm = -999.0
        self.crane_yaw_min_seen_deg = 999.0
        self.crane_yaw_max_seen_deg = -999.0
        self.crane_r_max_seen_mm = -999.0
        self.crane_z_min_seen_mm = 999.0
        self.crane_yaw_offset_rad = 0.0
        self._motor_yaw_rad = 0.0
        self._shaft_yaw_rad = self.startup_yaw_bias_rad
        self.last_yaw_cal_report = None
        self.noise_rng = Random(int(self.cfg["placement"]["seed"]) + 999)
        for k in self.actual_orders:
            self.actual_orders[k].clear()

        sx, sy = self.cfg["start_zones"]["centers"][self.start_zone]
        syaw = math.pi / 2.0  # +90 deg: right side (-Y_b, QR cam & work side) faces +X (east QR board)
        # Confirmed legal 300x300x400 mm start zero pose: Yaw=0 deg, R=0 mm, Z=0 mm, claw closed (298.5 x 287.3 x 392.8 mm!)
        d = self.data
        d.qpos[self.j_cx] = sx
        d.qpos[self.j_cy] = sy
        d.qpos[self.j_cyaw] = syaw
        d.qpos[self.j_yaw] = self.startup_yaw_bias_rad  # physical crane starts biased by startup_yaw_bias_deg!
        d.qpos[self.j_r] = 0.0
        d.qpos[self.j_z] = self.Z_TRAY_REST_ZERO_M  # real-hardware tray-rest zero
        d.qpos[self.j_fl] = 0.0
        d.qpos[self.j_fr] = 0.0

        d.ctrl[self.a_cx] = sx
        d.ctrl[self.a_cy] = sy
        d.ctrl[self.a_cyaw] = syaw
        d.ctrl[self.a_yaw] = self.startup_yaw_bias_rad
        d.ctrl[self.a_r] = 0.0
        d.ctrl[self.a_z] = self.Z_TRAY_REST_ZERO_M
        d.ctrl[self.a_claw] = 0.0
        mujoco.mj_forward(self.model, d)

    def _step_one(self) -> None:
        self.tt.update()
        if self.batch1_cleared_turntable and not self.tt.second_batch_loaded:
            if self.tt.refresh_second_batch():
                self.log("转盘已停稳且第一批已清盘 -> 自动上料第二批工件")
        mujoco.mj_step(self.model, self.data)
        # Live 2400x2400 mm ([-1.200, +1.200] m) chassis boundary audit (new rule: chassis must never cross!)
        cx_a = float(self.data.qpos[self.j_cx])
        cy_a = float(self.data.qpos[self.j_cy])
        cyaw_a = float(self.data.qpos[self.j_cyaw])
        ca, sa = math.cos(cyaw_a), math.sin(cyaw_a)
        wx_c = cx_a + ca * self._chassis_corners_b[:, 0] - sa * self._chassis_corners_b[:, 1]
        wy_c = cy_a + sa * self._chassis_corners_b[:, 0] + ca * self._chassis_corners_b[:, 1]
        over_mm = (max(float(wx_c.max()), float(-wx_c.min()), float(wy_c.max()), float(-wy_c.min())) - 1.200) * 1000.0
        if over_mm > self.max_chassis_boundary_over_mm:
            self.max_chassis_boundary_over_mm = over_mm
        # Live R11 real-hardware joint envelope audit (Yaw in [-280, +115] deg, R <= 142 mm, real Z >= -54 mm)
        cy_deg = math.degrees(float(self.data.qpos[self.j_yaw]))
        cr_mm = float(self.data.qpos[self.j_r]) * 1000.0
        cz_real_mm = (float(self.data.qpos[self.j_z]) - self.Z_TRAY_REST_ZERO_M) * 1000.0
        if cy_deg < self.crane_yaw_min_seen_deg:
            self.crane_yaw_min_seen_deg = cy_deg
        if cy_deg > self.crane_yaw_max_seen_deg:
            self.crane_yaw_max_seen_deg = cy_deg
        if cr_mm > self.crane_r_max_seen_mm:
            self.crane_r_max_seen_mm = cr_mm
        if cz_real_mm < self.crane_z_min_seen_mm:
            self.crane_z_min_seen_mm = cz_real_mm
        if self.use_real_vision:
            # Real-camera SIL: render & process r11_maix_cam frames at 10 Hz while parked & crane stationary!
            # (10 Hz cuts GPU/OpenCV load in half vs 20 Hz while ALSO reducing finite-diff velocity jitter!)
            if (
                self._tt_vision_active
                and (not self._crane_moving)
                and self.sil_vision is not None
                and (self.data.time - self._last_obs_t >= 0.100)
            ):
                self._last_obs_t = float(self.data.time)
                disc_z = float(self.cfg["material_area"]["height"])
                want_dbg = self.save_sil_debug and (not self._saved_tt_debug)
                det = self.sil_vision.detect_colors_world(z_plane=disc_z + 0.070, min_area=300, draw_debug=want_dbg)
                obs = {cid: info["world_xy"] for cid, info in det.items()}
                self.tt_est.observe(float(self.data.time), obs, ignore_color=self._grasped_color_id)
                if want_dbg and len(det) >= 2 and self.sil_vision.last_color_bgr is not None:
                    p = SIMULATE / "outputs" / "r11_sil_tt_color.png"
                    save_bgr_unicode(p, self.sil_vision.last_color_bgr)
                    self.sil_debug_images["tt_color"] = str(p)
                    self._saved_tt_debug = True
        else:
            # Legacy non-SIL oracle observation mode (only when use_real_vision=False)
            if self.data.time - self._last_obs_t >= 0.030:
                self._last_obs_t = float(self.data.time)
                cx_d, cy_d = self.cfg["material_area"]["center"]
                disc_z = float(self.cfg["material_area"]["height"])
                batch_on_disc = 2 if self.tt.second_batch_loaded else 1
                obs = {}
                for cid in (1, 2, 3):
                    p = self.data.body(piece_name(batch_on_disc, cid)).xpos
                    if (disc_z - 0.005 <= p[2] <= disc_z + 0.008) and math.hypot(p[0] - cx_d, p[1] - cy_d) < 0.145:
                        obs[cid] = (float(p[0]), float(p[1]))
                self.tt_est.observe(float(self.data.time), obs, ignore_color=self._grasped_color_id)
        if self.step_hook is not None:
            self.step_hook(self.model, self.data, self.status_text)

    def wait(self, dur_s: float) -> None:
        n = max(1, int(round(dur_s / self.dt)))
        for _ in range(n):
            self._step_one()

    def car_pose(self) -> tuple[float, float, float]:
        d = self.data
        return float(d.qpos[self.j_cx]), float(d.qpos[self.j_cy]), float(d.qpos[self.j_cyaw])

    def world_to_body(self, pt_w: np.ndarray) -> np.ndarray:
        cx, cy, cyaw = self.car_pose()
        dx = float(pt_w[0]) - cx
        dy = float(pt_w[1]) - cy
        c = math.cos(-cyaw)
        s = math.sin(-cyaw)
        return np.array([c * dx - s * dy, s * dx + c * dy, float(pt_w[2])], dtype=float)

    def ik_body(self, target_b: np.ndarray, branch: str = "auto", closed_jaw: bool = False) -> tuple[float, float, float]:
        """Analytical 3-DOF crane IK with branch selection & closed-jaw radial pocket calibration:
        - 'auto': shortest wrapped angle in [-180, +180] deg (used for trays)
        - 'front': maps work-side targets continuously into [-240, -50] deg (sweeps in front of Tray 3)
        - 'rear': maps work-side targets continuously into [+120, +265] deg (sweeps behind Tray 1,
                  enabling collision-free Tray 1 -> Tray 2 -> Tray 3 strict-order unloading!)
        - closed_jaw=True: compensates the +0.90 mm outward shift of the clamped finger pocket center!
        """
        dx = float(target_b[0] - self.yaw_ax_b[0])
        dy = float(target_b[1] - self.yaw_ax_b[1])
        L = math.hypot(dx, dy)
        if L <= self.q0 + 1e-4:
            raise ValueError(f"Crane IK unreachable: L={L*1000:.1f}mm <= q0={self.q0*1000:.1f}mm")
        s_t = math.sqrt(L * L - self.q0 * self.q0)
        s_eff = self.s0 + (self.JAW_CLOSED_S_OFFSET if closed_jaw else 0.0)
        crane_r = s_t - s_eff
        arm_ang = math.atan2(dy, dx) - math.atan2(self.q0, s_t)
        crane_yaw = wrap_pi(arm_ang - self.cad_arm_rad)
        if branch == "front":
            if crane_yaw > math.radians(100.0):
                crane_yaw -= 2.0 * math.pi
        elif branch == "rear":
            # Legacy rear (+169..+237 deg) exceeds real +115 deg harness limit; fold cleanly into front branch!
            if crane_yaw > math.radians(100.0):
                crane_yaw -= 2.0 * math.pi
        if not (self.yaw_min - 1e-3 <= crane_yaw <= self.yaw_max + 1e-3):
            raise ValueError(
                f"Crane Yaw out of range: {math.degrees(crane_yaw):.1f}deg not in "
                f"[{math.degrees(self.yaw_min):.1f}, {math.degrees(self.yaw_max):.1f}]"
            )
        crane_z = self.z0 - float(target_b[2])
        if not (self.r_min - 1e-3 <= crane_r <= self.r_max + 1e-3):
            raise ValueError(f"Crane R out of range: {crane_r*1000:.1f}mm not in [{self.r_min*1000:.1f}, {self.r_max*1000:.1f}]")
        if not (self.z_min - 1e-3 <= crane_z <= self.z_max + 1e-3):
            raise ValueError(f"Crane Z out of range: {crane_z*1000:.1f}mm not in [{self.z_min*1000:.1f}, {self.z_max*1000:.1f}]")
        crane_yaw = max(self.yaw_min, min(self.yaw_max, crane_yaw))
        crane_r = max(self.r_min, min(self.r_max, crane_r))
        crane_z = max(self.z_min, min(self.z_max, crane_z))
        return crane_yaw, crane_r, crane_z

    def can_reach_world(self, pt_w: np.ndarray, margin_r: float = 0.002) -> bool:
        """Check whether world 3D point is physically reachable by the crane from current car pose."""
        tb = self.world_to_body(pt_w)
        dx = float(tb[0] - self.yaw_ax_b[0])
        dy = float(tb[1] - self.yaw_ax_b[1])
        L = math.hypot(dx, dy)
        if L <= self.q0 + 1e-3:
            return False
        cr = math.sqrt(L * L - self.q0 * self.q0) - self.s0
        cz = self.z0 - float(tb[2])
        return (self.r_min + margin_r <= cr <= self.r_max - margin_r) and (self.z_min <= cz <= self.z_max)

    def ik_world(self, pt_w: np.ndarray, branch: str = "front", closed_jaw: bool = False) -> tuple[float, float, float]:
        return self.ik_body(self.world_to_body(pt_w), branch=branch, closed_jaw=closed_jaw)

    def ik_tray(self, slot: int, z_above_floor: float, closed_jaw: bool = False) -> tuple[float, float, float]:
        tx, ty = self.trays_xy[slot]
        return self.ik_body(np.array([tx, ty, self.cup_floor_z + z_above_floor], dtype=float), branch="auto", closed_jaw=closed_jaw)

    # ------------------------------------------------------------------
    # Smooth motion primitives (trapezoidal chassis + cosine crane)
    # ------------------------------------------------------------------
    def move_crane(
        self,
        yaw: float | None = None,
        r: float | None = None,
        z: float | None = None,
        claw: float | None = None,
        dur_s: float | None = None,
        settle_s: float = 0.03,
        empty_fast: bool = False,
    ) -> None:
        d = self.data
        sm = self._motor_yaw_rad
        tm = sm if yaw is None else (float(yaw) - self.crane_yaw_offset_rad)
        sr, sz, sc = float(d.ctrl[self.a_r]), float(d.ctrl[self.a_z]), float(d.ctrl[self.a_claw])
        tr = sr if r is None else float(r)
        tz = sz if z is None else float(z)
        tc = sc if claw is None else float(claw)

        # Long-travel harness elasticity: >90 deg sweep from work side (<-60 deg) directly onto tray side (>-30 deg)
        long_return = (
            yaw is not None
            and self.yaw_harness_hyst_rad > 1e-6
            and (sm + self.crane_yaw_offset_rad) < math.radians(-60.0)
            and float(yaw) > math.radians(-30.0)
            and (float(yaw) - (sm + self.crane_yaw_offset_rad)) > math.radians(90.0)
        )

        if dur_s is None:
            yaw_rate = self.CRANE_YAW_EMPTY if empty_fast else self.CRANE_YAW_RATE
            t_y = abs(tm - sm) / yaw_rate
            t_r = abs(tr - sr) / self.CRANE_R_RATE
            t_z = abs(tz - sz) / self.CRANE_Z_RATE
            t_c = abs(tc - sc) / 3.8
            dur_s = max(0.06, t_y, t_r, t_z, t_c)

        n = max(1, int(round(dur_s / self.dt)))
        B = self.yaw_backlash_rad
        was_moving = self._crane_moving
        self._crane_moving = True
        try:
            for k in range(1, n + 1):
                u = smoothstep(k / n)
                m_k = sm + (tm - sm) * u
                m_phys = m_k + self.startup_yaw_bias_rad
                if B > 1e-6:
                    # Exact real-hardware asymmetric backlash play: CCW (+Yaw) engages 0 lag; CW (-Yaw) lags +B
                    if m_phys > self._shaft_yaw_rad:
                        self._shaft_yaw_rad = m_phys
                    elif m_phys + B < self._shaft_yaw_rad:
                        self._shaft_yaw_rad = m_phys + B
                else:
                    self._shaft_yaw_rad = m_phys
                out_yaw = self._shaft_yaw_rad - (self.yaw_harness_hyst_rad * u if long_return else 0.0)
                d.ctrl[self.a_yaw] = max(self.yaw_min, min(self.yaw_max, out_yaw))
                d.ctrl[self.a_r] = sr + (tr - sr) * u
                d.ctrl[self.a_z] = sz + (tz - sz) * u
                d.ctrl[self.a_claw] = sc + (tc - sc) * u
                self._step_one()
            self._motor_yaw_rad = tm
            if long_return:
                self._shaft_yaw_rad = max(self.yaw_min, min(self.yaw_max, self._shaft_yaw_rad - self.yaw_harness_hyst_rad))
        finally:
            self._crane_moving = was_moving
            if self._tt_vision_active and not was_moving:
                self.tt_est.notify_vision_pause()

        if settle_s > 0:
            self.wait(settle_s)

    def _ccw_pre_yaw(self, target_yaw: float, overshoot_rad: float) -> float | None:
        """If currently CW of (target_yaw - 3 deg), return CCW anti-backlash pre-target (target - overshoot)."""
        cur_logical = self._motor_yaw_rad + self.crane_yaw_offset_rad
        if cur_logical > target_yaw - math.radians(3.0):
            return max(self.yaw_min + math.radians(2.0), target_yaw - overshoot_rad)
        return None

    def drive_xy(self, tx: float, ty: float) -> None:
        """Pure translational MOVEC with smooth trapezoidal velocity profile (zero yaw drift)."""
        d = self.data
        sx, sy = float(d.ctrl[self.a_cx]), float(d.ctrl[self.a_cy])
        dist_m = math.hypot(tx - sx, ty - sy)
        if dist_m < 1e-4:
            return
        v = self.V_XY
        a = self.A_XY
        t_acc = v / a
        if dist_m <= v * t_acc:
            t_acc = math.sqrt(dist_m / a)
            t_cruise = 0.0
        else:
            t_cruise = (dist_m - v * t_acc) / v
        total_t = 2.0 * t_acc + t_cruise
        n = max(1, int(round(total_t / self.dt)))
        for k in range(1, n + 1):
            t = k * self.dt
            if t < t_acc:
                s = 0.5 * a * t * t
            elif t < t_acc + t_cruise:
                s = 0.5 * a * t_acc * t_acc + v * (t - t_acc)
            else:
                tr = max(0.0, total_t - t)
                s = dist_m - 0.5 * a * tr * tr
            u = max(0.0, min(1.0, s / dist_m))
            d.ctrl[self.a_cx] = sx + (tx - sx) * u
            d.ctrl[self.a_cy] = sy + (ty - sy) * u
            self._step_one()
        d.ctrl[self.a_cx] = tx
        d.ctrl[self.a_cy] = ty
        self.wait(0.05)

    def turn_to(self, target_yaw_deg: float) -> None:
        """Pure in-place TURN with smooth S-curve so carried tray workpieces experience minimal jerk."""
        d = self.data
        syaw = float(d.ctrl[self.a_cyaw])
        delta = wrap_pi(math.radians(target_yaw_deg) - syaw)
        if abs(delta) < 1e-4:
            return
        tyaw = syaw + delta
        dur_s = max(0.35, abs(delta) / self.W_YAW * 1.35)
        n = max(1, int(round(dur_s / self.dt)))
        for k in range(1, n + 1):
            u = smoothstep(k / n)
            d.ctrl[self.a_cyaw] = syaw + delta * u
            self._step_one()
        d.ctrl[self.a_cyaw] = tyaw
        self.wait(0.06)

    def drive_waypoints(
        self,
        waypoints: list[tuple[float, float, float]],
        workstation: str | None = None,
        skip_tuck: bool = False,
    ) -> None:
        """Execute sequential MOVEC -> TURN waypoints, with optional real-world parking noise + 2-stage localization."""
        if not skip_tuck:
            # Tuck safely on the EMPTY front-work side (Yaw=-155 deg, R=0, Z_SAFE) so fingers (fl_bot=152.8mm)
            # NEVER sweep over loaded tray pieces (top=157.8mm) AND arm is pre-aimed for the next workstation!
            tuck_y, tuck_r = math.radians(-155.0), 0.0
            if abs(float(self.data.ctrl[self.a_z]) - self.Z_SAFE) > 0.005:
                self.move_crane(z=self.Z_SAFE, settle_s=0.02, empty_fast=True)
            if abs(float(self.data.ctrl[self.a_r]) - tuck_r) > 0.01 or abs(float(self.data.ctrl[self.a_yaw]) - tuck_y) > 0.15:
                self.move_crane(r=tuck_r, z=self.Z_SAFE, settle_s=0.01, empty_fast=True)
                self.move_crane(yaw=tuck_y, r=tuck_r, z=self.Z_SAFE, settle_s=0.02, empty_fast=True)

        for idx, (wx, wy, wyaw_deg) in enumerate(waypoints):
            is_last = idx == len(waypoints) - 1
            if is_last and workstation is not None and (self.parking_noise_xy_m > 0 or self.parking_noise_yaw_deg > 0):
                ex = self.noise_rng.uniform(-self.parking_noise_xy_m, self.parking_noise_xy_m)
                ey = self.noise_rng.uniform(-self.parking_noise_xy_m, self.parking_noise_xy_m)
                eyaw = self.noise_rng.uniform(-self.parking_noise_yaw_deg, self.parking_noise_yaw_deg)
                self.max_injected_park_err_mm = max(self.max_injected_park_err_mm, math.hypot(ex, ey) * 1000.0)
                self.drive_xy(wx + ex, wy + ey)
                self.turn_to(wyaw_deg + eyaw)
                if self.use_real_vision:
                    self._visual_localize_workstation(workstation, (wx, wy, wyaw_deg), has_noise=True)
                else:
                    self._two_stage_localize(workstation, (wx, wy, wyaw_deg), (ex, ey, eyaw))
            else:
                self.drive_xy(wx, wy)
                self.turn_to(wyaw_deg)
                if is_last and workstation is not None and self.use_real_vision:
                    self._visual_localize_workstation(workstation, (wx, wy, wyaw_deg), has_noise=False)

    def _inspect_black_rings(self, workstation: str) -> dict[int, tuple[float, float]]:
        """Render real 320x240 r11_maix_cam frame above nominal Ring 2 and run cumt_ring_detector."""
        assert self.sil_vision is not None
        # Body-frame nominal Ring 2 is ALWAYS (0.0, -(1.125 - STANDOFF)) = (0.0, -0.295) at both Rough & Storage!
        nom_y_b = -(1.125 - self.STANDOFF)
        cy, cr, _ = self.ik_body(np.array([0.0, nom_y_b, self.NECK_HEIGHT]), branch="front")
        if self.anti_backlash_mode == "both_ccw":
            pre_y = self._ccw_pre_yaw(cy, self.YAW_CCW_OVERSHOOT_WORK)
            if pre_y is not None:
                self.move_crane(yaw=pre_y, r=0.0, z=self.Z_SAFE, claw=self.CLAW_INSPECT, settle_s=0.01, empty_fast=True)
        self.move_crane(yaw=cy, r=cr, z=self.Z_SAFE, claw=self.CLAW_INSPECT, settle_s=0.02, empty_fast=True)

        rings = self.sil_vision.detect_target_rings_world(max_rings=3, draw_debug=self.save_sil_debug)
        if self.save_sil_debug and self.sil_vision.last_ring_bgr is not None:
            tag = "rough" if workstation == "rough" else "storage"
            p = SIMULATE / "outputs" / f"r11_sil_{tag}_rings.png"
            save_bgr_unicode(p, self.sil_vision.last_ring_bgr)
            self.sil_debug_images[f"{tag}_rings"] = str(p)

        # Assign detected rings to {1, 2, 3} by body-frame X coordinate (+0.15 -> Ring 1, 0.0 -> Ring 2, -0.15 -> Ring 3)
        nom_xb = {1: 0.15, 2: 0.0, 3: -0.15}
        ring_map: dict[int, tuple[float, float]] = {}
        if len(rings) == 3:
            rings_sorted = sorted(
                rings,
                key=lambda rg: float(self.world_to_body(np.array([rg["world_xy"][0], rg["world_xy"][1], 0.0]))[0]),
                reverse=True,
            )
            p1 = np.array(rings_sorted[0]["world_xy"], dtype=float)
            p2 = np.array(rings_sorted[1]["world_xy"], dtype=float)
            p3 = np.array(rings_sorted[2]["world_xy"], dtype=float)
            # Rigid 150.0 mm collinear mat model (pure vision): Ring 2 is dead-center & unoccluded,
            # while Ring 1 is partially covered by the left finger -> fit center + unit axis!
            d_axis = p1 - p3
            d_len = float(np.linalg.norm(d_axis))
            if 0.285 <= d_len <= 0.315:
                u = d_axis / d_len
                # Weighted least-squares centroid along the rigid 150mm template (Ring 2 weight=2.0, R3=1.0, R1=0.6)
                c_est = (0.6 * (p1 - 0.15 * u) + 2.0 * p2 + 1.0 * (p3 + 0.15 * u)) / 3.6
                ring_map[1] = (float(c_est[0] + 0.15 * u[0]), float(c_est[1] + 0.15 * u[1]))
                ring_map[2] = (float(c_est[0]), float(c_est[1]))
                ring_map[3] = (float(c_est[0] - 0.15 * u[0]), float(c_est[1] - 0.15 * u[1]))
            else:
                for rid, rg in zip((1, 2, 3), rings_sorted):
                    ring_map[rid] = rg["world_xy"]
        else:
            for rg in rings:
                bx = float(self.world_to_body(np.array([rg["world_xy"][0], rg["world_xy"][1], 0.0]))[0])
                rid = min((1, 2, 3), key=lambda k: abs(bx - nom_xb[k]))
                ring_map[rid] = rg["world_xy"]
            # Fallback: individually hover over any missed ring and detect it centered
            for rid in (1, 2, 3):
                if rid in ring_map:
                    continue
                cy_i, cr_i, _ = self.ik_body(np.array([nom_xb[rid], nom_y_b, self.NECK_HEIGHT]), branch="front")
                self.move_crane(yaw=cy_i, r=cr_i, z=self.Z_SAFE, claw=self.CLAW_INSPECT, settle_s=0.03, empty_fast=True)
                sub = self.sil_vision.detect_target_rings_world(max_rings=1)
                if sub:
                    ring_map[rid] = sub[0]["world_xy"]
                else:
                    raise RuntimeError(f"SIL cumt_ring_detector failed to detect ring {rid} at {workstation}")

        return ring_map

    def _inspect_storage_batch1_towers(self) -> dict[int, tuple[float, float]]:
        """Visually locate all 3 Batch-1 lower workpieces at Storage via r11_maix_cam sub-pixel HSV IBVS.

        Sweeps Ring 1 -> Ring 2 -> Ring 3 continuously in one pass and breaks after 1 frame when centered (< 4 px).
        """
        assert self.sil_vision is not None
        nom_y_b = -(1.125 - self.STANDOFF)
        nom_xb = {1: 0.15, 2: 0.0, 3: -0.15}
        tower_map: dict[int, tuple[float, float]] = {}
        # Sweep monotonically 1 -> 2 -> 3 to minimize yaw travel time
        jobs_by_ring = sorted(self.task.first_batch, key=lambda j: j.storage_target)
        for job in jobs_by_ring:
            rid = job.storage_target
            cy, cr, _ = self.ik_body(np.array([nom_xb[rid], nom_y_b, 0.070 + self.NECK_HEIGHT]), branch="front")
            self.move_crane(yaw=cy, r=cr, z=self.Z_SAFE, claw=self.CLAW_IBVS, settle_s=0.01, empty_fast=True)
            vis_xy: tuple[float, float] | None = None
            for _ in range(2):
                det = self.sil_vision.detect_single_color_subpixel(job.color, z_plane=0.070, min_area=280)
                if det is None:
                    break
                vis_xy = det["world_xy"]
                if det["err_center_px"] < 4.5:
                    break
                cy, cr, _ = self.ik_world(np.array([vis_xy[0], vis_xy[1], 0.070 + self.NECK_HEIGHT]), branch="front")
                is_close = (abs(cy - float(self.data.ctrl[self.a_yaw])) < 0.12) and (abs(cr - float(self.data.ctrl[self.a_r])) < 0.015)
                self.move_crane(
                    yaw=cy, r=cr, z=self.Z_SAFE, claw=self.CLAW_IBVS,
                    dur_s=0.05 if is_close else None, settle_s=0.01, empty_fast=True,
                )
            if vis_xy is None:
                raise RuntimeError(f"SIL failed to detect Batch-1 lower piece {job.color} on storage ring {rid}")
            tower_map[rid] = vis_xy
        return tower_map

    def _visual_localize_workstation(
        self,
        workstation: str,
        nom_pose: tuple[float, float, float],
        has_noise: bool,
    ) -> None:
        """Pure visual SIL 2-stage composite localization using real r11_maix_cam frames (zero ground truth!)."""
        assert self.sil_vision is not None
        nom_y_b = -(1.125 - self.STANDOFF)

        if workstation in ("rough", "storage_b1"):
            ring_map = self._inspect_black_rings(workstation)
            b1 = self.world_to_body(np.array([ring_map[1][0], ring_map[1][1], 0.0]))
            b2 = self.world_to_body(np.array([ring_map[2][0], ring_map[2][1], 0.0]))
            b3 = self.world_to_body(np.array([ring_map[3][0], ring_map[3][1], 0.0]))
            dx_b = float(b2[0])
            dy_b = float(b2[1] - nom_y_b)
            vis_err_mm = math.hypot(dx_b, dy_b) * 1000.0
            dyaw_deg = math.degrees(math.atan2(float(b1[1] - b3[1]), float(b1[0] - b3[0])))
            all_reach = all(
                self.can_reach_world(np.array([xy[0], xy[1], self.NECK_HEIGHT]), margin_r=0.005)
                for xy in ring_map.values()
            )
            if has_noise:
                if all_reach and vis_err_mm <= 12.5 and abs(dyaw_deg) <= 1.6:
                    self.crane_only_comps += 1
                    self.log(
                        f"  [SIL实图二级定位:{workstation}] 视觉测偏={vis_err_mm:.1f}mm/{-dyaw_deg:+.2f}° "
                        f"-> 3黑环全可达, 免挪车由塔吊逆解直接补偿"
                    )
                else:
                    self.chassis_nudges += 1
                    cx, cy_car, cyaw = self.car_pose()
                    dx_w = math.cos(cyaw) * dx_b - math.sin(cyaw) * dy_b
                    dy_w = math.sin(cyaw) * dx_b + math.cos(cyaw) * dy_b
                    rx = self.noise_rng.uniform(-0.0025, 0.0025)
                    ry = self.noise_rng.uniform(-0.0025, 0.0025)
                    ryaw = self.noise_rng.uniform(-0.25, 0.25)
                    self.log(
                        f"  [SIL实图二级定位:{workstation}] 视觉测偏={vis_err_mm:.1f}mm/{-dyaw_deg:+.2f}° "
                        f"(可达={all_reach}) -> 触发一次底盘视觉微调并复扫靶环"
                    )
                    self.drive_xy(cx + dx_w + rx, cy_car + dy_w + ry)
                    self.turn_to(math.degrees(cyaw) + dyaw_deg + ryaw)
                    ring_map = self._inspect_black_rings(workstation)
            else:
                self.log(
                    f"  [SIL黑环视觉检测:{workstation}] 实图3环定位完成 (Ring2体偏={vis_err_mm:.2f}mm, 倾偏={-dyaw_deg:+.2f}°)"
                )
            self.detected_rings[workstation] = ring_map

        elif workstation == "storage_b2":
            # Batch 2 Storage: Batch-1 cylinders cover the black bullseyes -> visually locate Batch-1 top caps!
            tower_map = self._inspect_storage_batch1_towers()
            b1 = self.world_to_body(np.array([tower_map[1][0], tower_map[1][1], 0.0]))
            b2 = self.world_to_body(np.array([tower_map[2][0], tower_map[2][1], 0.0]))
            b3 = self.world_to_body(np.array([tower_map[3][0], tower_map[3][1], 0.0]))
            dx_b = float(b2[0])
            dy_b = float(b2[1] - nom_y_b)
            vis_err_mm = math.hypot(dx_b, dy_b) * 1000.0
            dyaw_deg = math.degrees(math.atan2(float(b1[1] - b3[1]), float(b1[0] - b3[0])))
            all_reach = all(
                self.can_reach_world(np.array([xy[0], xy[1], 0.070 + self.NECK_HEIGHT]), margin_r=0.005)
                for xy in tower_map.values()
            )
            if has_noise:
                if all_reach and vis_err_mm <= 12.5 and abs(dyaw_deg) <= 1.6:
                    self.crane_only_comps += 1
                    self.log(
                        f"  [SIL实图二级定位:storage_b2] 下层工件视觉测偏={vis_err_mm:.1f}mm/{-dyaw_deg:+.2f}° "
                        f"-> 全可达, 免挪车直接视觉码垛"
                    )
                else:
                    self.chassis_nudges += 1
                    cx, cy_car, cyaw = self.car_pose()
                    dx_w = math.cos(cyaw) * dx_b - math.sin(cyaw) * dy_b
                    dy_w = math.sin(cyaw) * dx_b + math.cos(cyaw) * dy_b
                    rx = self.noise_rng.uniform(-0.0025, 0.0025)
                    ry = self.noise_rng.uniform(-0.0025, 0.0025)
                    ryaw = self.noise_rng.uniform(-0.25, 0.25)
                    self.log(
                        f"  [SIL实图二级定位:storage_b2] 下层工件视觉测偏={vis_err_mm:.1f}mm/{-dyaw_deg:+.2f}° "
                        f"(可达={all_reach}) -> 触发一次底盘视觉微调并复扫顶面"
                    )
                    self.drive_xy(cx + dx_w + rx, cy_car + dy_w + ry)
                    self.turn_to(math.degrees(cyaw) + dyaw_deg + ryaw)
                    tower_map = self._inspect_storage_batch1_towers()
            else:
                self.log(f"  [SIL码垛顶面检测:storage_b2] 3个底层工件顶面亚像素IBVS定位完成 (中位偏={vis_err_mm:.2f}mm)")
            self.detected_rings["storage_b2"] = tower_map

        elif workstation == "turntable" and has_noise:
            cx_d, cy_d = self.cfg["material_area"]["center"]
            st_r = float(self.cfg["material_area"]["station_radius"])
            disc_z = float(self.cfg["material_area"]["height"])
            pts_tt = [np.array([cx_d, cy_d - st_r, disc_z + self.NECK_HEIGHT])]
            if self.turntable_mode == "dual_s1_s3":
                pts_tt.append(np.array([cx_d + st_r * math.cos(math.radians(150.0)), cy_d + st_r * math.sin(math.radians(150.0)), disc_z + self.NECK_HEIGHT]))
            elif self.turntable_mode == "dual_s1_s2":
                pts_tt.append(np.array([cx_d + st_r * math.cos(math.radians(30.0)), cy_d + st_r * math.sin(math.radians(30.0)), disc_z + self.NECK_HEIGHT]))
            if all(self.can_reach_world(p, margin_r=0.008) for p in pts_tt):
                self.crane_only_comps += 1
                self.log(f"  [SIL实图二级定位:turntable/{self.turntable_mode}] 目标工位可达裕度充足 -> 免挪车, 交给转盘IBVS实时对中")
            else:
                self.chassis_nudges += 1
                rx = self.noise_rng.uniform(-0.0025, 0.0025)
                ry = self.noise_rng.uniform(-0.0025, 0.0025)
                ryaw = self.noise_rng.uniform(-0.25, 0.25)
                self.log(f"  [SIL实图二级定位:turntable/{self.turntable_mode}] 停车偏离可达区 -> 触发一次底盘视觉微调")
                self.drive_xy(nom_pose[0] + rx, nom_pose[1] + ry)
                self.turn_to(nom_pose[2] + ryaw)

    def _two_stage_localize(
        self,
        workstation: str,
        nom_pose: tuple[float, float, float],
        err_pose: tuple[float, float, float],
    ) -> None:
        """Two-stage real-world composite localization (MaixCAM visual check + crane IK vs chassis nudge):
        - If all workstation targets stay comfortably inside crane R stroke AND err <= 14 mm / 1.8 deg:
          keep chassis STILL (avoid mecanum micro-slip!) and let crane 3-DOF IK absorb the entire error!
        - Otherwise: perform ONE single chassis micro-nudge (with realistic +-2.5 mm residual slip).
        """
        ex, ey, eyaw = err_pose
        err_mm = math.hypot(ex, ey) * 1000.0
        # Check physical reachability of all required targets from current noisy pose
        all_reach = True
        if workstation == "turntable":
            cx_d, cy_d = self.cfg["material_area"]["center"]
            st_r = float(self.cfg["material_area"]["station_radius"])
            disc_z = float(self.cfg["material_area"]["height"])
            pts = [
                np.array([cx_d, cy_d - st_r, disc_z + self.NECK_HEIGHT]),
                np.array([cx_d + st_r * math.cos(math.radians(150.0)), cy_d + st_r * math.sin(math.radians(150.0)), disc_z + self.NECK_HEIGHT]),
            ]
            all_reach = all(self.can_reach_world(p, margin_r=0.004) for p in pts)
        elif workstation in ("rough", "storage"):
            zone_key = "rough_processing" if workstation == "rough" else "temporary_storage"
            pts = [np.array([xy[0], xy[1], self.NECK_HEIGHT]) for xy in self.cfg[zone_key]["target_centers"].values()]
            all_reach = all(self.can_reach_world(p, margin_r=0.005) for p in pts)

        if all_reach and err_mm <= 14.0 and abs(eyaw) <= 1.8:
            self.crane_only_comps += 1
            self.log(f"  [二级复合定位:{workstation}] 停车偏({ex*1000:+.1f},{ey*1000:+.1f})mm/{eyaw:+.2f}° -> 全靶可达, 免挪车由塔吊逆解直接补偿")
            return

        # Single chassis micro-nudge with realistic +-2.5 mm / +-0.25 deg mecanum residual slip
        self.chassis_nudges += 1
        rx = self.noise_rng.uniform(-0.0025, 0.0025)
        ry = self.noise_rng.uniform(-0.0025, 0.0025)
        ryaw = self.noise_rng.uniform(-0.25, 0.25)
        self.log(
            f"  [二级复合定位:{workstation}] 停车偏({ex*1000:+.1f},{ey*1000:+.1f})mm/{eyaw:+.2f}° "
            f"(可达={all_reach}) -> 触发一次底盘视觉微调"
        )
        self.drive_xy(nom_pose[0] + rx, nom_pose[1] + ry)
        self.turn_to(nom_pose[2] + ryaw)

    def _noisy_xy(self, xy: tuple[float, float] | np.ndarray, n_frames: int = 4) -> tuple[float, float]:
        """Simulate realistic MaixCAM multi-frame centroid averaging (4 frames ~ 0.1 s -> 2x lower jitter!)."""
        if self.vision_noise_m <= 0.0:
            return float(xy[0]), float(xy[1])
        dx = sum(self.noise_rng.uniform(-self.vision_noise_m, self.vision_noise_m) for _ in range(n_frames)) / n_frames
        dy = sum(self.noise_rng.uniform(-self.vision_noise_m, self.vision_noise_m) for _ in range(n_frames)) / n_frames
        return float(xy[0]) + dx, float(xy[1]) + dy

    # ------------------------------------------------------------------
    # Physical grasp, tray store, tray retrieve, ring place & stack
    # ------------------------------------------------------------------
    def _piece_state(self, body_name: str) -> tuple[np.ndarray, float]:
        b = self.data.body(body_name)
        pos = b.xpos.copy()
        xmat = b.xmat.reshape(3, 3)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(xmat[2, 2])))))
        return pos, tilt

    def _bodies_in_contact(self, body_a: str, body_b: str) -> bool:
        ba = self.model.body(body_a).id
        bb = self.model.body(body_b).id
        for i in range(self.data.ncon):
            c = self.data.contact[i]
            b1 = int(self.model.geom_bodyid[c.geom1])
            b2 = int(self.model.geom_bodyid[c.geom2])
            if (b1 == ba and b2 == bb) or (b1 == bb and b2 == ba):
                return True
        return False

    def _pick_at_world(
        self,
        body_name: str,
        branch: str = "front",
        fast_already_hovered: bool = False,
        color_name: str | None = None,
        base_z: float | None = None,
        approx_xy: tuple[float, float] | None = None,
    ) -> None:
        """Open claw, move above workpiece, IBVS-center via real r11_maix_cam, descend, close, and lift."""
        if self.use_real_vision:
            assert self.sil_vision is not None and color_name is not None and base_z is not None and approx_xy is not None
            cy, cr, cz = self.ik_world(np.array([approx_xy[0], approx_xy[1], base_z + self.NECK_HEIGHT]), branch=branch)
            if not fast_already_hovered:
                pre_y = self._ccw_pre_yaw(cy, self.YAW_CCW_OVERSHOOT_WORK) if self.anti_backlash_mode == "both_ccw" else None
                if base_z > 0.05:
                    self.move_crane(r=0.0, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01, empty_fast=True)
                    if pre_y is not None:
                        self.move_crane(yaw=pre_y, r=0.0, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01, empty_fast=True)
                    self.move_crane(yaw=cy, r=0.0, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01, empty_fast=True)
                    self.move_crane(yaw=cy, r=0.0, z=self.Z_SAFE, claw=self.CLAW_IBVS, settle_s=0.01, empty_fast=True)
                    self.move_crane(yaw=cy, r=cr, z=self.Z_SAFE, claw=self.CLAW_IBVS, settle_s=0.02, empty_fast=True)
                else:
                    self.move_crane(z=self.Z_SAFE, claw=self.CLAW_IBVS, settle_s=0.01, empty_fast=True)
                    if pre_y is not None:
                        self.move_crane(yaw=pre_y, r=0.0, z=self.Z_SAFE, claw=self.CLAW_IBVS, settle_s=0.01, empty_fast=True)
                    self.move_crane(yaw=cy, r=cr, z=self.Z_SAFE, claw=self.CLAW_IBVS, settle_s=0.02, empty_fast=True)
            else:
                # Ensure fingers are wide enough for zero-occlusion top-cap IBVS
                if float(self.data.ctrl[self.a_claw]) > self.CLAW_IBVS + 0.05:
                    self.move_crane(z=self.Z_SAFE, claw=self.CLAW_IBVS, dur_s=0.04, settle_s=0.01, empty_fast=True)

            # Up to 3 real-camera IBVS micro-centering steps (CCW anti-backlash aware so CW micro-steps never stall in deadband!)
            z_top = base_z + 0.070
            for _it in range(3):
                det = self.sil_vision.detect_single_color_subpixel(color_name, z_plane=z_top, min_area=260)
                if det is None:
                    break
                vx, vy = det["world_xy"]
                cy, cr, cz = self.ik_world(np.array([vx, vy, base_z + self.NECK_HEIGHT]), branch=branch)
                cur_log = self._motor_yaw_rad + self.crane_yaw_offset_rad
                if self.anti_backlash_mode == "both_ccw" and cy < cur_log - math.radians(0.25):
                    # Back up CCW overshoot (-10 deg) then approach +Yaw so shaft leaves CW deadband cleanly!
                    pre_ibvs = max(self.yaw_min + math.radians(2.0), cy - math.radians(10.0))
                    self.move_crane(yaw=pre_ibvs, r=cr, z=self.Z_SAFE, claw=self.CLAW_IBVS, settle_s=0.01, empty_fast=True)
                    self.move_crane(yaw=cy, r=cr, z=self.Z_SAFE, claw=self.CLAW_IBVS, settle_s=0.01, empty_fast=True)
                else:
                    is_close = (abs(cy - cur_log) < 0.12) and (abs(cr - float(self.data.ctrl[self.a_r])) < 0.015)
                    self.move_crane(
                        yaw=cy, r=cr, z=self.Z_SAFE, claw=self.CLAW_IBVS,
                        dur_s=0.05 if is_close else None, settle_s=0.01, empty_fast=True,
                    )
                if det["err_center_px"] < 2.5:
                    break

            # Descend vertically around the neck (tightening to CLAW_OPEN in parallel), clamp, and lift!
            desc_t = max(0.09, abs(cz - float(self.data.ctrl[self.a_z])) / self.CRANE_Z_RATE)
            self.move_crane(yaw=cy, r=cr, z=cz, claw=self.CLAW_OPEN, dur_s=desc_t, settle_s=0.02)
            self.move_crane(yaw=cy, r=cr, z=cz, claw=self.CLAW_CLOSED, dur_s=0.13, settle_s=0.06)
            self.move_crane(yaw=cy, r=cr, z=self.Z_SAFE, claw=self.CLAW_CLOSED, dur_s=desc_t, settle_s=0.02)

            lifted_pos, _ = self._piece_state(body_name)
            if lifted_pos[2] < base_z + 0.008:
                raise RuntimeError(f"Physical grasp failed on {body_name}: z base={base_z:.4f}, after={lifted_pos[2]:.4f}")
            return

        # Legacy non-SIL mode
        p_pos, _ = self._piece_state(body_name)
        px, py = self._noisy_xy(p_pos)
        cy, cr, cz = self.ik_world(np.array([px, py, p_pos[2] + self.NECK_HEIGHT]), branch=branch)

        if not fast_already_hovered:
            self.move_crane(z=self.Z_SAFE, claw=self.CLAW_OPEN, settle_s=0.01, empty_fast=True)
            self.move_crane(yaw=cy, r=cr, z=self.Z_SAFE, claw=self.CLAW_OPEN, settle_s=0.02, empty_fast=True)

        p_pos, _ = self._piece_state(body_name)
        px, py = self._noisy_xy(p_pos)
        cy, cr, cz = self.ik_world(np.array([px, py, p_pos[2] + self.NECK_HEIGHT]), branch=branch)
        is_close = (abs(cy - float(self.data.ctrl[self.a_yaw])) < 0.12) and (abs(cr - float(self.data.ctrl[self.a_r])) < 0.015)
        self.move_crane(
            yaw=cy, r=cr, z=self.Z_SAFE, claw=self.CLAW_OPEN,
            dur_s=0.05 if is_close else None, settle_s=0.01, empty_fast=True,
        )

        desc_t = max(0.09, abs(cz - float(self.data.ctrl[self.a_z])) / self.CRANE_Z_RATE)
        self.move_crane(yaw=cy, r=cr, z=cz, claw=self.CLAW_OPEN, dur_s=desc_t, settle_s=0.02)
        self.move_crane(yaw=cy, r=cr, z=cz, claw=self.CLAW_CLOSED, dur_s=0.13, settle_s=0.06)
        self.move_crane(yaw=cy, r=cr, z=self.Z_SAFE, claw=self.CLAW_CLOSED, dur_s=desc_t, settle_s=0.02)

        lifted_pos, _ = self._piece_state(body_name)
        if lifted_pos[2] < p_pos[2] + 0.008:
            raise RuntimeError(f"Physical grasp failed on {body_name}: z before={p_pos[2]:.4f}, after={lifted_pos[2]:.4f}")

    def _place_into_tray(self, slot: int, body_name: str, direct_retract: bool = False, bypass_trays: bool = False) -> None:
        """Carry grasped workpiece cleanly into hollow tray cup (calibrated closed-jaw center + CCW anti-backlash!)."""
        ty, tr, tz = self.ik_tray(slot, self.NECK_HEIGHT + 0.0004, closed_jaw=True)
        use_tray_ccw = self.anti_backlash_mode in ("tray_only", "both_ccw", "tray_ccw_work_ff")
        if bypass_trays:
            # Carrying piece past already-occupied front trays (e.g. tray_slot_order='321' storing into T2/T1):
            # swing past Tray 3 outside tray circle at R_TRAY_BYPASS -> align to slot Yaw -> retract R=tr!
            self.move_crane(r=self.R_TRAY_BYPASS, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01)
            if use_tray_ccw:
                pre_y = self._ccw_pre_yaw(ty, self.YAW_CCW_OVERSHOOT_TRAY)
                if pre_y is not None:
                    self.move_crane(yaw=pre_y, r=self.R_TRAY_BYPASS, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01)
            self.move_crane(yaw=ty, r=self.R_TRAY_BYPASS, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01)
            self.move_crane(yaw=ty, r=tr, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.02)
        elif direct_retract:
            if use_tray_ccw:
                pre_y = self._ccw_pre_yaw(ty, self.YAW_CCW_OVERSHOOT_TRAY)
                if pre_y is not None:
                    self.move_crane(yaw=pre_y, r=tr, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01)
            self.move_crane(yaw=ty, r=tr, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.02)
        else:
            # Retract R first before yaw swing to prevent centrifugal/Coriolis slip
            self.move_crane(r=0.0, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01)
            if use_tray_ccw:
                pre_y = self._ccw_pre_yaw(ty, self.YAW_CCW_OVERSHOOT_TRAY)
                if pre_y is not None:
                    self.move_crane(yaw=pre_y, r=0.0, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01)
            self.move_crane(yaw=ty, r=tr, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.02)
        # Descend gently to cup floor, compact release, lift straight up (+10.0 mm above loaded tray piece at Z=-60 mm!)
        self.move_crane(yaw=ty, r=tr, z=tz, claw=self.CLAW_CLOSED, dur_s=0.14, settle_s=0.04)
        self.move_crane(yaw=ty, r=tr, z=tz, claw=self.CLAW_OPEN, dur_s=0.10, settle_s=0.04)
        self.move_crane(yaw=ty, r=tr, z=self.Z_SAFE, claw=self.CLAW_OPEN, dur_s=0.12, settle_s=0.01, empty_fast=True)

        p_pos, tilt = self._piece_state(body_name)
        p_b = self.world_to_body(p_pos)
        err_mm = float(np.linalg.norm(p_b[:2] - self.trays_xy[slot])) * 1000.0
        if err_mm > 8.0 or tilt > 10.0:
            raise RuntimeError(f"Tray {slot} placement anomaly for {body_name}: err={err_mm:.2f}mm, tilt={tilt:.2f}deg")

    def _pick_from_tray(self, slot: int, body_name: str) -> None:
        """Re-pick workpiece physically out of hollow tray cup directly from above (+10.0 mm clearance at Z=-60 mm!)."""
        if self.use_real_vision:
            ty, tr, tz = self.ik_tray(slot, self.NECK_HEIGHT, closed_jaw=False)
        else:
            p_pos, _ = self._piece_state(body_name)
            p_b = self.world_to_body(p_pos)
            ty, tr, tz = self.ik_body(np.array([p_b[0], p_b[1], p_b[2] + self.NECK_HEIGHT]), branch="auto")

        use_tray_ccw = self.anti_backlash_mode in ("tray_only", "both_ccw", "tray_ccw_work_ff")
        self.move_crane(z=self.Z_SAFE, claw=self.CLAW_OPEN, settle_s=0.01, empty_fast=True)
        if use_tray_ccw:
            pre_y = self._ccw_pre_yaw(ty, self.YAW_CCW_OVERSHOOT_TRAY)
            if pre_y is not None:
                self.move_crane(yaw=pre_y, r=tr, z=self.Z_SAFE, claw=self.CLAW_OPEN, settle_s=0.01, empty_fast=True)
        self.move_crane(yaw=ty, r=tr, z=self.Z_SAFE, claw=self.CLAW_OPEN, settle_s=0.02, empty_fast=True)
        self.move_crane(yaw=ty, r=tr, z=tz, claw=self.CLAW_OPEN, dur_s=0.14, settle_s=0.02)
        self.move_crane(yaw=ty, r=tr, z=tz, claw=self.CLAW_CLOSED, dur_s=0.13, settle_s=0.06)
        self.move_crane(yaw=ty, r=tr, z=self.Z_SAFE, claw=self.CLAW_CLOSED, dur_s=0.15, settle_s=0.02)

        lifted_pos, _ = self._piece_state(body_name)
        if lifted_pos[2] < self.cup_floor_z + 0.008:
            raise RuntimeError(f"Tray {slot} re-pick failed for {body_name}: z={lifted_pos[2]:.4f}")

    def _place_at_world(
        self,
        target_xy: tuple[float, float],
        base_z: float,
        body_name: str,
        branch: str = "front",
        bypass_trays: bool = False,
    ) -> None:
        """Carry grasped workpiece to world (x, y, base_z) strictly inside Yaw in [-280, +115] deg!"""
        tx, ty = self._noisy_xy(target_xy)
        cy, cr, cz = self.ik_world(
            np.array([tx, ty, base_z + self.NECK_HEIGHT + 0.0003]),
            branch="front",
            closed_jaw=True,
        )
        # Work-side backlash strategy:
        # - 'both_ccw': overshoot -12 deg past cy at R=0, then approach +Yaw (CCW) -> zero backlash error!
        # - 'tray_ccw_work_ff': subtract nominal CW backlash feedforward while swinging CW onto cy
        cy_cmd = cy
        work_pre_y: float | None = None
        if self.anti_backlash_mode == "both_ccw":
            work_pre_y = max(self.yaw_min + math.radians(2.0), cy - self.YAW_CCW_OVERSHOOT_WORK)
        elif self.anti_backlash_mode == "tray_ccw_work_ff":
            cur_logical = self._motor_yaw_rad + self.crane_yaw_offset_rad
            if cur_logical > cy:
                cy_cmd = max(self.yaw_min + math.radians(1.0), cy - self.yaw_cw_ff_rad)

        if bypass_trays:
            # Extend R outward outside the tray circle -> swing -yaw past Tray 3 -> retract R=0 -> finish!
            self.move_crane(r=self.R_TRAY_BYPASS, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01)
            self.move_crane(yaw=self.YAW_TRAY_CLEAR, r=self.R_TRAY_BYPASS, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01)
            self.move_crane(yaw=self.YAW_TRAY_CLEAR, r=0.0, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01)
            if work_pre_y is not None:
                self.move_crane(yaw=work_pre_y, r=0.0, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01)
            self.move_crane(yaw=cy_cmd, r=0.0, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01)
            self.move_crane(yaw=cy_cmd, r=cr, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.02)
        else:
            # Retract R=0 first -> swing Yaw -> extend R (guarantees >= 19 mm clearance around stacked towers!)
            self.move_crane(r=0.0, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01)
            if work_pre_y is not None:
                self.move_crane(yaw=work_pre_y, r=0.0, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01)
            self.move_crane(yaw=cy_cmd, r=0.0, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01)
            self.move_crane(yaw=cy_cmd, r=cr, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.02)
        # Controlled gentle descent (ultra-gentle for 2-layer stacking, crisp for ground rings)
        if base_z > 0.01:
            desc_t = max(0.26, abs(cz - self.Z_SAFE) / 0.26)
            self.move_crane(yaw=cy_cmd, r=cr, z=cz, claw=self.CLAW_CLOSED, dur_s=desc_t, settle_s=0.07)
            self.move_crane(yaw=cy_cmd, r=cr, z=cz, claw=self.CLAW_OPEN, dur_s=0.15, settle_s=0.06)
        else:
            desc_t = max(0.20, abs(cz - self.Z_SAFE) / 0.30)
            self.move_crane(yaw=cy_cmd, r=cr, z=cz, claw=self.CLAW_CLOSED, dur_s=desc_t, settle_s=0.05)
            self.move_crane(yaw=cy_cmd, r=cr, z=cz, claw=self.CLAW_OPEN, dur_s=0.13, settle_s=0.04)
        self.move_crane(yaw=cy_cmd, r=cr, z=self.Z_SAFE, claw=self.CLAW_OPEN, dur_s=0.13, settle_s=0.01, empty_fast=True)

    # ------------------------------------------------------------------
    # Competition stages
    # ------------------------------------------------------------------
    def verify_qr_scan(self) -> str:
        """Decode CUMT 12-digit task code from real rendered 640x480 r11_qr_cam frame via WideAngleQrDecoder."""
        if self.use_real_vision:
            assert self.sil_vision is not None
            decoded, res = self.sil_vision.scan_qr_code()
            if self.save_sil_debug and self.sil_vision.last_qr_bgr is not None:
                p = SIMULATE / "outputs" / "r11_sil_qr.png"
                save_bgr_unicode(p, self.sil_vision.last_qr_bgr)
                self.sil_debug_images["qr"] = str(p)
            if not decoded:
                raise RuntimeError(f"SIL HQ-USB-1080HD-1 QR decoding failed: {res}")
            self.qr_verified = True
            self.decoded_qr_code = decoded
            self.task = parse_task_code(decoded)
            self.log(
                f"侧置扫码相机(HQ-USB-1080HD-1)实图SIL解码成功 [{res.get('method', 'QR')}]: "
                f"任务码={decoded} (已覆盖加载为实时比赛任务)"
            )
            return decoded

        cam_id = self.model.camera("r11_qr_cam").id
        cam_pos = self.data.cam_xpos[cam_id]
        cam_mat = self.data.cam_xmat[cam_id].reshape(3, 3)  # cols: +X_right, +Y_up, +Z_back (-Z forward)
        ss = self.model.cam_sensorsize[cam_id]
        intr = self.model.cam_intrinsic[cam_id]
        if ss[0] > 0.0 and ss[1] > 0.0 and intr[0] > 0.0 and intr[1] > 0.0:
            tan_x = float(0.5 * ss[0] / intr[0])
            tan_y = float(0.5 * ss[1] / intr[1])
        else:
            fovy = math.radians(float(self.model.cam_fovy[cam_id]))
            res_cam = self.model.cam_resolution[cam_id]
            aspect = float(res_cam[0]) / float(res_cam[1]) if (res_cam[0] > 0 and res_cam[1] > 0) else (640.0 / 480.0)
            tan_y = math.tan(fovy * 0.5)
            tan_x = tan_y * aspect

        bx = float(self.cfg["task_board"]["x"])
        bw, bh = [float(v) for v in self.cfg["task_board"]["size"]]
        bz = float(self.cfg["task_board"]["bottom_z"]) + bh * 0.5
        all_in = True
        for sy in (-0.5 * bw, 0.5 * bw):
            for sz in (-0.5 * bh, 0.5 * bh):
                pt = np.array([bx, sy, bz + sz])
                rel = cam_mat.T @ (pt - cam_pos)
                depth = -rel[2]
                if depth <= 0.05 or abs(rel[0]) > depth * tan_x or abs(rel[1]) > depth * tan_y:
                    all_in = False
        self.qr_verified = all_in
        code = self.cfg["task_board"]["code"]
        self.decoded_qr_code = code
        self.log(f"侧置扫码相机(HQ-USB-1080HD-1)扫描完成: FOV全覆盖={all_in}, 识别任务码={code}")
        return code

    def _slot_seq(self) -> tuple[int, int, int]:
        return (3, 2, 1) if self.tray_slot_order == "321" else (1, 2, 3)

    def _wait_and_pick_turntable(self, batch: int, needed_jobs: list[Placement]) -> dict[int, Placement]:
        """Turntable pickup supporting both outside-orbit S1-only and Z=-60mm dual-station (S1+S3 / S1+S2) modes."""
        remaining = list(needed_jobs)
        tray_map: dict[int, Placement] = {}  # slot (1..3) -> Placement
        slot_seq = self._slot_seq()
        slot_idx = 0
        cx_disc, cy_disc = self.cfg["material_area"]["center"]
        st_r = float(self.cfg["material_area"]["station_radius"])
        disc_z = float(self.cfg["material_area"]["height"])
        s1_xy = (cx_disc, cy_disc - st_r)
        s2_xy = (cx_disc + st_r * math.cos(math.radians(30.0)), cy_disc + st_r * math.sin(math.radians(30.0)))
        s3_xy = (cx_disc + st_r * math.cos(math.radians(150.0)), cy_disc + st_r * math.sin(math.radians(150.0)))

        if self.turntable_mode == "dual_s1_s3":
            watch_stations = [("S1", s1_xy), ("S3", s3_xy)]
            # Midpoint between S1 and S3 keeps BOTH stations inside 320x240 FOV at Z_SAFE=-60mm (+7.8mm over pieces!)
            watch_xy = (0.5 * (s1_xy[0] + s3_xy[0]), 0.5 * (s1_xy[1] + s3_xy[1]))
            cy_watch, cr_watch, _ = self.ik_world(np.array([watch_xy[0], watch_xy[1], disc_z + self.NECK_HEIGHT]), branch="front")
            watch_claw = self.CLAW_INSPECT
        elif self.turntable_mode == "dual_s1_s2":
            watch_stations = [("S1", s1_xy), ("S2", s2_xy)]
            watch_xy = (0.5 * (s1_xy[0] + s2_xy[0]), 0.5 * (s1_xy[1] + s2_xy[1]))
            cy_watch, cr_watch, _ = self.ik_world(np.array([watch_xy[0], watch_xy[1], disc_z + self.NECK_HEIGHT]), branch="front")
            watch_claw = self.CLAW_INSPECT
        else:
            watch_stations = [("S1", s1_xy)]
            cy_watch, _, _ = self.ik_world(np.array([s1_xy[0], s1_xy[1], disc_z + self.NECK_HEIGHT]), branch="front")
            cr_watch = 0.0
            watch_claw = self.CLAW_CLOSED

        def move_to_watch() -> None:
            if float(self.data.ctrl[self.a_r]) > 0.01:
                self.move_crane(r=0.0, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01, empty_fast=True)
            self.move_crane(yaw=cy_watch, r=0.0, z=self.Z_SAFE, claw=watch_claw, settle_s=0.01, empty_fast=True)
            if cr_watch > 0.005:
                self.move_crane(yaw=cy_watch, r=cr_watch, z=self.Z_SAFE, claw=watch_claw, settle_s=0.02, empty_fast=True)

        self.move_crane(r=0.0, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.01, empty_fast=True)
        move_to_watch()
        self.log(f"Batch {batch} 原料区SIL监测中 [{self.turntable_mode}]: 监测 {[k for k, _ in watch_stations]} 等待目标工件停稳...")

        # Per-station arrival & dwell tracking
        st_state = {
            k: {"cid": None, "xy": None, "still": 0, "fresh": False, "t_dwell": None}
            for k, _ in watch_stations
        }
        last_dwell_t_start: float | None = None
        last_dwell_pick_cnt = 0
        timeout_t = self.data.time + 130.0

        while remaining:
            if self.data.time > timeout_t:
                raise TimeoutError(
                    f"Timed out waiting for turntable pieces in batch {batch}: {remaining}"
                )

            self.wait(0.10)
            t_now = float(self.data.time)

            # Single 10 Hz real-camera observation across all watched stations
            vis_det: dict[int, tuple[float, float]] = {}
            if self.use_real_vision:
                assert self.sil_vision is not None
                want_dbg = self.save_sil_debug and (not self._saved_tt_debug)
                det = self.sil_vision.detect_colors_world(z_plane=disc_z + 0.070, min_area=220, draw_debug=want_dbg)
                if want_dbg and len(det) >= 1 and self.sil_vision.last_color_bgr is not None:
                    p = SIMULATE / "outputs" / "r11_sil_tt_color.png"
                    save_bgr_unicode(p, self.sil_vision.last_color_bgr)
                    self.sil_debug_images["tt_color"] = str(p)
                    self._saved_tt_debug = True
                for cid, info in det.items():
                    vis_det[cid] = info["world_xy"]
            else:
                for cid in (1, 2, 3):
                    p = self.data.body(piece_name(batch, cid)).xpos
                    if p[2] > 0.075:
                        vis_det[cid] = (float(p[0]), float(p[1]))

            # Update per-station stillness & fresh-dwell detectors
            picked_choice: tuple[str, Placement, tuple[float, float], float, float] | None = None
            candidates = [remaining[0]] if self.strict_turntable_order else list(remaining)
            min_d_left = 1.65 if self.turntable_mode != "s1_outside" else 1.75

            for st_name, st_xy in watch_stations:
                st = st_state[st_name]
                found: tuple[int, tuple[float, float]] | None = None
                best_d = 0.048
                for cid, (px, py) in vis_det.items():
                    d_st = math.hypot(px - st_xy[0], py - st_xy[1])
                    if d_st < best_d:
                        best_d = d_st
                        found = (cid, (px, py))

                if found is None:
                    st["cid"] = None
                    st["xy"] = None
                    st["still"] = 0
                    st["fresh"] = True
                    st["t_dwell"] = None
                    continue

                cid, xy = found
                if st["cid"] != cid or st["xy"] is None:
                    if st["cid"] is not None:
                        st["fresh"] = True
                    st["cid"] = cid
                    st["xy"] = xy
                    st["still"] = 0
                    st["t_dwell"] = None
                    continue

                step_mm = math.hypot(xy[0] - st["xy"][0], xy[1] - st["xy"][1]) * 1000.0
                st["xy"] = xy
                if step_mm > 1.8:
                    st["fresh"] = True
                    st["still"] = 0
                    st["t_dwell"] = None
                    continue

                st["still"] += 1
                if st["still"] == 2 and st["fresh"]:
                    st["t_dwell"] = t_now - 0.20
                elif (
                    st["still"] >= 2
                    and st["t_dwell"] is None
                    and last_dwell_t_start is not None
                    and (t_now - last_dwell_t_start) < 3.5
                ):
                    # Inherit shared turntable dwell start time right after returning from a same-dwell 1st pick!
                    st["t_dwell"] = last_dwell_t_start

                if st["t_dwell"] is None or st["still"] < 2:
                    continue

                d_left = 4.0 - (t_now - st["t_dwell"])
                matched = next((j for j in candidates if j.color_id == cid), None)
                if matched is not None and d_left >= min_d_left and picked_choice is None:
                    picked_choice = (st_name, matched, xy, d_left, st["t_dwell"])

            if picked_choice is not None:
                st_name, picked_job, xy, d_left, td_start = picked_choice
                next_slot = slot_seq[slot_idx]
                fill_bypass = (self.tray_slot_order == "321") and (next_slot in (2, 1))
                bname = piece_name(batch, picked_job.color_id)
                if last_dwell_t_start is not None and abs(td_start - last_dwell_t_start) < 0.6:
                    last_dwell_pick_cnt += 1
                    if last_dwell_pick_cnt == 2:
                        self.double_pick_count += 1
                else:
                    last_dwell_t_start = td_start
                    last_dwell_pick_cnt = 1

                self.log(
                    f"Batch {batch} 原料区抓取[{self.turntable_mode}/{st_name}] {picked_job.color}({bname}) "
                    f"[余量={d_left:.2f}s] -> 放入托盘 {next_slot}"
                )
                self._grasped_color_id = picked_job.color_id
                try:
                    self._pick_at_world(
                        bname,
                        branch="front",
                        fast_already_hovered=False,
                        color_name=picked_job.color,
                        base_z=disc_z,
                        approx_xy=xy,
                    )
                    if batch == 1 and slot_idx == 0 and self.milestone_hook:
                        self.milestone_hook("turntable_pick", self.model, self.data)
                    self._place_into_tray(next_slot, bname, direct_retract=False, bypass_trays=fill_bypass)
                finally:
                    self._grasped_color_id = None
                self.actual_orders[f"b{batch}_pick"].append(picked_job.color_id)
                tray_map[next_slot] = picked_job
                remaining.remove(picked_job)
                slot_idx += 1
                for st in st_state.values():
                    st["cid"] = None
                    st["xy"] = None
                    st["still"] = 0
                    st["fresh"] = False
                    st["t_dwell"] = None
                if remaining:
                    move_to_watch()

        if batch == 1:
            self.batch1_cleared_turntable = True
            if self.milestone_hook:
                self.milestone_hook("tray_carry", self.model, self.data)
        return tray_map

    def _run_rough_zone(self, batch: int, tray_map: dict[int, Placement]) -> dict[int, Placement]:
        """100% Rule-Compliant Strict Order: unload trays in exact task order & re-pick in exact task order!"""
        rough_centers = (
            self.detected_rings["rough"]
            if self.use_real_vision
            else self.cfg["rough_processing"]["target_centers"]
        )
        placed_bodies: list[tuple[Placement, str]] = []
        slot_seq = self._slot_seq()

        # 1. Unload in STRICT task-code order (1->2->3 needs R-bypass on T1,T2; 3->2->1 needs ZERO R-bypass!)
        for slot in slot_seq:
            job = tray_map[slot]
            bname = piece_name(batch, job.color_id)
            tgt_xy = tuple(rough_centers[job.rough_target])
            bypass = (self.tray_slot_order != "321") and (slot in (1, 2))
            mode_tag = "front+R外绕" if bypass else "front直出"
            self.log(
                f"Batch {batch} 粗加工正序放料: 托盘{slot} {job.color}({bname}) -> 粗加工{job.rough_target}号环 ({mode_tag})"
            )
            self._pick_from_tray(slot, bname)
            self._place_at_world(tgt_xy, 0.0, bname, branch="front", bypass_trays=bypass)
            self.actual_orders[f"b{batch}_rough_place"].append(job.color_id)
            placed_bodies.append((job, bname))

        # Let all 3 settle cleanly & adjudicate with official ArenaReferee
        self.wait(0.25)
        if batch == 1 and self.milestone_hook:
            self.milestone_hook("rough_placed", self.model, self.data)

        for job, bname in placed_bodies:
            pos, _ = self._piece_state(bname)
            body_z = self.data.body(bname).xmat.reshape(3, 3)[:, 2]
            res = self.referee.score(pos[:2], "rough_processing", job.rough_target, body_z)
            self.reports.append(
                PieceScoreReport(
                    batch=batch,
                    stage="rough",
                    piece=bname,
                    color=job.color,
                    target_ring=job.rough_target,
                    offset_mm=round(res.offset * 1000.0, 2),
                    ring=res.ring,
                    points=res.points,
                    tilt_deg=round(res.tilt_deg, 2),
                    fallen=res.fallen,
                    z_mm=round(float(pos[2]) * 1000.0, 2),
                )
            )
            self.log(
                f"  [裁判评分] Batch {batch} 粗加工{job.rough_target}号环 {job.color}: "
                f"偏移={res.offset*1000:.2f}mm, {res.ring}环({res.points}分), 倾角={res.tilt_deg:.2f}°"
            )

        # 2. Re-pick from Rough Rings in STRICT task-code order -> Trays in slot_seq!
        new_tray_map: dict[int, Placement] = {}
        for slot, (job, bname) in zip(slot_seq, placed_bodies):
            approx_xy = tuple(rough_centers[job.rough_target])
            fill_bypass = (self.tray_slot_order == "321") and (slot in (2, 1))
            self.log(
                f"Batch {batch} 粗加工正序回取: {job.color}({bname}) [暂存目标={job.storage_target}号环] -> 放入托盘{slot}"
            )
            self._pick_at_world(
                bname,
                branch="front",
                color_name=job.color,
                base_z=0.0,
                approx_xy=approx_xy,
            )
            self._place_into_tray(slot, bname, bypass_trays=fill_bypass)
            self.actual_orders[f"b{batch}_rough_repick"].append(job.color_id)
            new_tray_map[slot] = job

        return new_tray_map

    def _run_storage_zone(self, batch: int, tray_map: dict[int, Placement]) -> None:
        """100% Rule-Compliant Strict Order: unload trays onto Storage Rings (Batch 2 stacks physically!)."""
        if self.use_real_vision:
            storage_centers = self.detected_rings["storage_b1" if batch == 1 else "storage_b2"]
        else:
            storage_centers = self.cfg["temporary_storage"]["target_centers"]
        placed_bodies: list[tuple[Placement, str]] = []
        slot_seq = self._slot_seq()

        for slot in slot_seq:
            job = tray_map[slot]
            bname = piece_name(batch, job.color_id)
            bypass = (self.tray_slot_order != "321") and (slot in (1, 2))
            mode_tag = "front+R外绕" if bypass else "front直出"
            if batch == 1:
                tgt_xy = tuple(storage_centers[job.storage_target])
                base_z = 0.0
                action_str = f"暂存{job.storage_target}号环(底层)"
            elif self.use_real_vision:
                # Pure visual SIL: use visually-measured Batch-1 top-cap center (zero ground truth!)
                tgt_xy = tuple(storage_centers[job.storage_target])
                base_z = 0.070
                action_str = f"暂存{job.storage_target}号环(SIL视觉顶面码垛 z=70.0mm)"
            else:
                lower_name = piece_name(1, job.color_id)
                lower_pos, _ = self._piece_state(lower_name)
                ring_xy = storage_centers[job.storage_target]
                tgt_xy = (
                    0.3 * float(lower_pos[0]) + 0.7 * float(ring_xy[0]),
                    0.3 * float(lower_pos[1]) + 0.7 * float(ring_xy[1]),
                )
                base_z = float(lower_pos[2]) + 0.070
                action_str = f"暂存{job.storage_target}号环(码垛叠放于{lower_name}顶面 z={base_z*1000:.1f}mm)"

            self.log(f"Batch {batch} 暂存区正序放料: 托盘{slot} {job.color}({bname}) -> {action_str} ({mode_tag})")
            self._pick_from_tray(slot, bname)
            self._place_at_world(tgt_xy, base_z, bname, branch="front", bypass_trays=bypass)
            self.actual_orders[f"b{batch}_storage_place"].append(job.color_id)
            placed_bodies.append((job, bname))

        # Let the stack settle under gravity for 0.35 s, then run official ArenaReferee!
        self.wait(0.35)
        if batch == 2 and self.milestone_hook:
            self.milestone_hook("storage_stack", self.model, self.data)

        for job, bname in placed_bodies:
            pos, _ = self._piece_state(bname)
            body_z = self.data.body(bname).xmat.reshape(3, 3)[:, 2]
            res = self.referee.score(pos[:2], "temporary_storage", job.storage_target, body_z)

            stack_valid: bool | None = None
            if batch == 1:
                self.batch1_storage_results[job.color_id] = (job, res)
                self.log(
                    f"  [裁判评分] Batch 1 暂存{job.storage_target}号环 {job.color}: "
                    f"偏移={res.offset*1000:.2f}mm, {res.ring}环({res.points}分), 倾角={res.tilt_deg:.2f}°"
                )
            else:
                lower_job, lower_res = self.batch1_storage_results[job.color_id]
                lower_name = piece_name(1, job.color_id)
                lower_pos, _ = self._piece_state(lower_name)
                has_contact = self._bodies_in_contact(bname, lower_name)
                stable = (
                    has_contact
                    and (not res.fallen)
                    and res.tilt_deg < 10.0
                    and abs(float(pos[2]) - (float(lower_pos[2]) + 0.070)) < 0.004
                )
                stack_valid = self.referee.valid_storage_stack(job, lower_job, lower_res, stable_contact=stable)
                self.log(
                    f"  [裁判评分] Batch 2 暂存{job.storage_target}号环码垛 {job.color}: "
                    f"偏移={res.offset*1000:.2f}mm, z={pos[2]*1000:.1f}mm, 倾角={res.tilt_deg:.2f}°, "
                    f"真实接触={has_contact}, 码垛有效={stack_valid}"
                )

            self.reports.append(
                PieceScoreReport(
                    batch=batch,
                    stage="storage_stack" if batch == 2 else "storage",
                    piece=bname,
                    color=job.color,
                    target_ring=job.storage_target,
                    offset_mm=round(res.offset * 1000.0, 2),
                    ring=res.ring,
                    points=res.points,
                    tilt_deg=round(res.tilt_deg, 2),
                    fallen=res.fallen,
                    z_mm=round(float(pos[2]) * 1000.0, 2),
                    stack_valid=stack_valid,
                )
            )

    # ------------------------------------------------------------------
    # Full 2-batch match execution
    # ------------------------------------------------------------------
    def auto_calibrate_yaw_on_white_tray(self, tray_slot: int = 2, max_passes: int = 2, draw_debug: bool = False) -> dict:
        """Scheme 2: Automatic startup Crane Yaw zero self-calibration via White Tray RANSAC circle fitting.

        Steps (100% real-camera SIL, ZERO ground truth peeking):
          1. Lift Z to safe inspection height (-53 mm) and open claw wide (`CLAW_INSPECT`, zero occlusion on Tray 2).
          2. Move to nominal Tray 2 pose (Yaw=+19.3 deg, R=6.8 mm) where Tray 2 sits dead-center in the finger-free cavity.
          3. Fit the white tray cup rim circle via polarity-verified RANSAC (rejecting connecting bridges & shadows).
          4. Back-calculate `delta_yaw = dx_right_m / (s0 + r_tray)` and update `self.crane_yaw_offset_rad`.
          5. Re-center and confirm on pass 2 until residual < 0.08 deg!
        """
        assert self.sil_vision is not None, "White-tray visual self-calibration requires use_real_vision=True"
        ty_nom, tr_nom, _ = self.ik_tray(tray_slot, self.NECK_HEIGHT, closed_jaw=False)
        s_t = self.s0 + tr_nom  # lever arm along +r_axis (~164.8 mm at real R=0 Tray 2)

        # Match real-car safe lift sequence: lift Z closed first past -20 mm off tray rim, then open claw mid-lift!
        self.move_crane(z=self.Z_TRAY_REST_ZERO_M - 0.022, claw=self.CLAW_CLOSED, settle_s=0.0, empty_fast=True)
        self.move_crane(z=self.Z_SAFE, claw=self.CLAW_INSPECT, settle_s=0.02, empty_fast=True)
        passes_log = []
        last_det = None
        for it in range(1, max_passes + 1):
            # Always approach Tray 2 in CCW (+Yaw) direction (-15 deg overshoot) to eliminate mechanical backlash!
            if self.anti_backlash_mode in ("tray_only", "both_ccw", "tray_ccw_work_ff"):
                pre_y = self._ccw_pre_yaw(ty_nom, self.YAW_CCW_OVERSHOOT_TRAY)
                if pre_y is not None:
                    self.move_crane(yaw=pre_y, r=tr_nom, z=self.Z_SAFE, claw=self.CLAW_INSPECT, settle_s=0.02, empty_fast=True)
            # Wait 0.25 s after arrival so mast/yaw settles completely before snapping calibration frame!
            self.move_crane(yaw=ty_nom, r=tr_nom, z=self.Z_SAFE, claw=self.CLAW_INSPECT, settle_s=0.25, empty_fast=True)
            lbl = f"Pass{it} bias={math.degrees(self.startup_yaw_bias_rad):+.1f} off={math.degrees(self.crane_yaw_offset_rad):+.2f}"
            det = self.sil_vision.detect_white_tray_offset_arm_frame(
                z_rim=0.1028, r_outer_m=0.0291, draw_debug=draw_debug, label_text=lbl
            )
            if det is None:
                raise RuntimeError(f"White-tray RANSAC calibration failed on pass {it} (Tray {tray_slot})")
            # Exact first-order crane kinematics: dx_right = +s_t * e_yaw -> update offset!
            d_yaw_rad = float(det["dx_right_m"]) / s_t
            self.crane_yaw_offset_rad += d_yaw_rad
            e_r_mm = (self.q0 * d_yaw_rad - float(det["dy_fwd_m"])) * 1000.0
            passes_log.append({
                "pass": it,
                "mode": det["mode"],
                "coverage_deg": round(det["coverage_deg"], 1),
                "rmse_px": round(det["rmse_px"], 3),
                "du_px": round(det["du_px"], 2),
                "dv_px": round(det["dv_px"], 2),
                "delta_yaw_deg": round(math.degrees(d_yaw_rad), 3),
                "est_r_err_mm": round(e_r_mm, 2),
                "cum_offset_deg": round(math.degrees(self.crane_yaw_offset_rad), 3),
            })
            last_det = det
            if abs(math.degrees(d_yaw_rad)) < 0.08:
                break

        est_deg = math.degrees(self.crane_yaw_offset_rad)
        true_deg = math.degrees(self.startup_yaw_bias_rad)
        resid_deg = est_deg - true_deg
        report = {
            "tray_slot": tray_slot,
            "true_bias_deg": round(true_deg, 3),
            "est_offset_deg": round(est_deg, 3),
            "residual_deg": round(resid_deg, 3),
            "residual_arc_mm": round(abs(math.radians(resid_deg)) * 172.0, 2),
            "passes": passes_log,
            "final_mode": last_det["mode"] if last_det else None,
        }
        self.last_yaw_cal_report = report
        self.log(
            f"[方案2·白色托盘RANSAC自校准] 估计Yaw零偏={est_deg:+.3f}° "
            f"(真实={true_deg:+.2f}°, 残余误差={resid_deg:+.3f}° / {report['residual_arc_mm']:.2f}mm, "
            f"模式={report['final_mode']}, 迭代={len(passes_log)}次)"
        )
        return report

    def run_full_match(self) -> dict:
        """Run the complete 2-batch competition flow in closed-loop MuJoCo physics (Start Zone 1 or 2)."""
        self.reset_to_start()
        self.wait(0.20)  # settle spawn
        if self.auto_cal_yaw and self.use_real_vision:
            self.auto_calibrate_yaw_on_white_tray(tray_slot=2, max_passes=2, draw_debug=self.save_sil_debug)
            # Return cleanly to Start-Zero pose (Yaw=0, R=0) before exiting Start Zone!
            self.move_crane(yaw=0.0, r=0.0, z=self.Z_SAFE, claw=self.CLAW_CLOSED, settle_s=0.02, empty_fast=True)
        s = self.STANDOFF
        tx, ty, tyaw = self.TT_POSE
        sz = self.start_zone
        start_xy = self.cfg["start_zones"]["centers"][sz]

        # 1. Start Zone (1 or 2) -> Task Code & Turntable Dual-Station Pose (Batch 1)
        exit_y = 0.84 if sz == 1 else -0.85
        if self.manual_task_code:
            # New CUMT rule: task code is entered/flashed manually -> skip east QR board detour!
            code = self.cfg["task_board"]["code"]
            self.task = parse_task_code(code)
            self.decoded_qr_code = code
            self.qr_verified = True
            self.log(f"=== 阶段 1: 启停区 {sz} 发车 [手动/烧录任务码={code}] -> 直奔原料区 (Batch 1) ===")
            # Keep start-zero crane pose (Yaw=0, R=0) while exiting Start Zone to avoid corner wall overhang!
            self.drive_waypoints([(0.82, exit_y, 90.0)], skip_tuck=True)
            tt_wps = [(tx, 0.84, tyaw), (tx, ty, tyaw)] if sz == 1 else [(0.85, 0.84, 90.0), (tx, 0.84, tyaw), (tx, ty, tyaw)]
            self.drive_waypoints(tt_wps, workstation="turntable")
        else:
            self.log(f"=== 阶段 1: 启停区 {sz} 发车 -> 二维码扫码 ===")
            self.drive_waypoints([(0.82, exit_y, 90.0)], skip_tuck=True)
            self.drive_waypoints([(0.75, 0.00, 90.0)])
            self.wait(0.15)
            self.verify_qr_scan()
            self.log("=== 阶段 2: 前往原料区双工位停靠点 (Batch 1 严格顺序+预悬停+同停顿连抓) ===")
            self.drive_waypoints([(0.85, 0.84, 90.0), (tx, 0.84, tyaw), (tx, ty, tyaw)], workstation="turntable")
        tray_b1 = self._wait_and_pick_turntable(1, list(self.task.first_batch))

        # 3. Turntable -> Rough Processing (Batch 1, exit onto central cross lane x=0!)
        self.log("=== 阶段 3: 中央十字通道直行 -> 粗加工区 (Batch 1 正序放料与正序回取) ===")
        self.drive_waypoints([(0.00, 0.84, tyaw), (0.00, -s, 0.0)], workstation="rough")
        tray_b1_sorted = self._run_rough_zone(1, tray_b1)

        # 4. Rough Processing -> Temporary Storage (Batch 1, via SW outer corner (-0.85, -0.85))
        self.log("=== 阶段 4: 外通道 -> 暂存区 (Batch 1 正序底层放料) ===")
        self.drive_waypoints([(-0.85, -0.85, 0.0), (-s, 0.00, -90.0)], workstation="storage_b1" if self.use_real_vision else "storage")
        self._run_storage_zone(1, tray_b1_sorted)

        # 5. Temporary Storage -> Turntable Dual-Station Pose (Batch 2, via NW outer corner (-0.85, +0.84))
        self.log("=== 阶段 5: 外通道 -> 原料区双工位停靠点 (Batch 2 严格顺序+预悬停+同停顿连抓) ===")
        self.drive_waypoints([(-0.85, 0.84, -90.0), (tx, 0.84, tyaw), (tx, ty, tyaw)], workstation="turntable")
        tray_b2 = self._wait_and_pick_turntable(2, list(self.task.second_batch))

        # 6. Turntable -> Rough Processing (Batch 2, via central cross lane x=0)
        self.log("=== 阶段 6: 中央十字通道 -> 粗加工区 (Batch 2 正序放料与正序回取) ===")
        self.drive_waypoints([(0.00, 0.84, tyaw), (0.00, -s, 0.0)], workstation="rough")
        tray_b2_sorted = self._run_rough_zone(2, tray_b2)

        # 7. Rough Processing -> Temporary Storage (Batch 2 physical 2-layer stacking!)
        self.log("=== 阶段 7: 外通道 -> 暂存区 (Batch 2 正序真物理码垛叠放) ===")
        self.drive_waypoints([(-0.85, -0.85, 0.0), (-s, 0.00, -90.0)], workstation="storage_b2" if self.use_real_vision else "storage")
        self._run_storage_zone(2, tray_b2_sorted)

        # 8. Return to active Start Zone (1 or 2) via central X-axis lane (y=0) -> east lane (x=0.85) -> Start
        self.log(f"=== 阶段 8: 返回启停区 {sz} 停稳 ===")
        ret_y = 0.85 if sz == 1 else -0.85
        self.drive_waypoints([(0.85, 0.00, -90.0), (0.85, ret_y, -90.0), (start_xy[0], start_xy[1], -90.0)])
        self.wait(0.30)

        # Final re-audit of all 6 stacked pieces + strict CUMT rulebook order checks!
        final_stack_ok = 0
        for job in self.task.second_batch:
            b_up = piece_name(2, job.color_id)
            b_lo = piece_name(1, job.color_id)
            p_up, t_up = self._piece_state(b_up)
            p_lo, t_lo = self._piece_state(b_lo)
            ct = self._bodies_in_contact(b_up, b_lo)
            if ct and t_up < 10.0 and t_lo < 10.0 and abs(p_up[2] - (p_lo[2] + 0.070)) < 0.004:
                final_stack_ok += 1

        exp_b1 = [j.color_id for j in self.task.first_batch]
        exp_b2 = [j.color_id for j in self.task.second_batch]
        pickup_order_ok = (self.actual_orders["b1_pick"] == exp_b1 and self.actual_orders["b2_pick"] == exp_b2)
        rough_order_ok = (
            self.actual_orders["b1_rough_place"] == exp_b1
            and self.actual_orders["b2_rough_place"] == exp_b2
            and self.actual_orders["b1_rough_repick"] == exp_b1
            and self.actual_orders["b2_rough_repick"] == exp_b2
        )
        storage_order_ok = (
            self.actual_orders["b1_storage_place"] == exp_b1
            and self.actual_orders["b2_storage_place"] == exp_b2
        )

        cx, cy, cyaw = self.car_pose()
        start_err_mm = math.hypot(cx - start_xy[0], cy - start_xy[1]) * 1000.0
        total_ring_points = sum(r.points for r in self.reports)  # all 12 placements (incl. 3 stacked = 180 max)
        ground_ring_points = sum(r.points for r in self.reports if r.stage != "storage_stack")
        stack_valid_count = sum(1 for r in self.reports if r.stage == "storage_stack" and r.stack_valid)

        # Official CUMT scoring (p.4): 抓取顺序20 + 粗加工顺序10 + 暂存顺序10 + 码垛10 + 环数(pts/3, 满分60) + 回启停区10 = 120(不含20分文档)
        cumt_field_score = (
            (20 if pickup_order_ok else 0)
            + (10 if rough_order_ok else 0)
            + (10 if storage_order_ok else 0)
            + (10 if stack_valid_count == 3 and final_stack_ok == 3 else 0)
            + min(60.0, total_ring_points / 3.0)
            + (10 if start_err_mm <= 10.0 else 0)
        )

        summary = {
            "start_zone": sz,
            "use_real_vision": self.use_real_vision,
            "manual_task_code": self.manual_task_code,
            "task_code": self.cfg["task_board"]["code"],
            "decoded_qr_code": self.decoded_qr_code,
            "chassis_max_boundary_over_mm": round(self.max_chassis_boundary_over_mm, 2),
            "chassis_in_2400_bounds": self.max_chassis_boundary_over_mm <= 0.0,
            "grip_strategy": self.grip_strategy,
            "grip_height_mm": round(self.NECK_HEIGHT * 1000.0, 1),
            "yaw_backlash_deg": round(math.degrees(self.yaw_backlash_rad), 2),
            "yaw_harness_hyst_deg": round(math.degrees(self.yaw_harness_hyst_rad), 2),
            "anti_backlash_mode": self.anti_backlash_mode,
            "tray_slot_order": self.tray_slot_order,
            "turntable_mode": self.turntable_mode,
            "standoff_m": self.STANDOFF,
            "crane_yaw_range_seen_deg": [round(self.crane_yaw_min_seen_deg, 2), round(self.crane_yaw_max_seen_deg, 2)],
            "crane_r_max_seen_mm": round(self.crane_r_max_seen_mm, 2),
            "crane_z_min_seen_mm": round(self.crane_z_min_seen_mm, 2),
            "crane_limits_ok": (
                self.crane_yaw_min_seen_deg >= -280.5
                and self.crane_yaw_max_seen_deg <= 115.5
                and self.crane_r_max_seen_mm <= 142.5
                and self.crane_z_min_seen_mm >= -64.5
            ),
            "sil_vision_stats": dict(self.sil_vision.stats) if self.sil_vision is not None else None,
            "sil_debug_images": dict(self.sil_debug_images),
            "sim_time_s": round(float(self.data.time), 2),
            "qr_verified": self.qr_verified,
            "double_pick_count": self.double_pick_count,
            "chassis_nudges": self.chassis_nudges,
            "crane_only_comps": self.crane_only_comps,
            "max_injected_park_err_mm": round(self.max_injected_park_err_mm, 2),
            "pickup_order_ok": pickup_order_ok,
            "rough_order_ok": rough_order_ok,
            "storage_order_ok": storage_order_ok,
            "actual_orders": self.actual_orders,
            "ground_ring_points": ground_ring_points,
            "total_ring_points_12": total_ring_points,
            "cumt_field_score": round(cumt_field_score, 1),
            "cumt_field_max": 120.0,
            "stack_valid_count": stack_valid_count,
            "final_stack_intact_count": final_stack_ok,
            "max_offset_mm": round(max(r.offset_mm for r in self.reports), 2),
            "max_tilt_deg": round(max(r.tilt_deg for r in self.reports), 2),
            "fallen_count": sum(1 for r in self.reports if r.fallen),
            "return_start_err_mm": round(start_err_mm, 2),
            "reports": [asdict(r) for r in self.reports],
        }
        self.log(
            f"=== 闭环仿真完成! [启停区{sz}] 总耗时={summary['sim_time_s']}s, 赛场实操总分={summary['cumt_field_score']}/120 "
            f"(顺序全对={pickup_order_ok and rough_order_ok and storage_order_ok}, 12次靶环={total_ring_points}/180, "
            f"码垛={stack_valid_count}/3, 同停顿连抓={self.double_pick_count}次, 塔吊直补={self.crane_only_comps}/底盘微调={self.chassis_nudges}), "
            f"最大偏移={summary['max_offset_mm']}mm, 最大倾角={summary['max_tilt_deg']}°, 回启停区误差={summary['return_start_err_mm']}mm, "
            f"底盘2400界内={summary['chassis_in_2400_bounds']}({summary['chassis_max_boundary_over_mm']:+.2f}mm) ==="
        )
        return summary


def run_and_save_proof() -> dict:
    """Run full headless 2-batch physics simulation, render 4 milestone proofs, and save JSON report."""
    from PIL import Image

    out_dir = SIMULATE / "outputs"
    out_dir.mkdir(parents=True, exist_ok=True)

    captured: dict[str, str] = {}

    def on_milestone(name: str, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        renderer = mujoco.Renderer(model, height=720, width=1080)
        try:
            cam = mujoco.MjvCamera()
            mujoco.mjv_defaultCamera(cam)
            if name == "turntable_pick":
                cam.lookat[:] = [0.0, 1.05, 0.14]
                cam.distance = 0.78
                cam.azimuth = 140.0
                cam.elevation = -28.0
            elif name == "tray_carry":
                cam.lookat[:] = [0.0, 0.82, 0.14]
                cam.distance = 0.62
                cam.azimuth = -135.0
                cam.elevation = -34.0
            elif name == "rough_placed":
                cam.lookat[:] = [0.0, -1.04, 0.08]
                cam.distance = 0.78
                cam.azimuth = 135.0
                cam.elevation = -32.0
            elif name == "storage_stack":
                cam.lookat[:] = [-1.05, 0.0, 0.10]
                cam.distance = 0.78
                cam.azimuth = 38.0
                cam.elevation = -26.0
            renderer.update_scene(data, camera=cam)
            img = renderer.render()
            path = out_dir / f"r11_phys_{name}.png"
            Image.fromarray(img).save(path)
            captured[name] = str(path)
        finally:
            renderer.close()

    ctrl = R11PhysicsController(
        milestone_hook=on_milestone,
        strict_turntable_order=True,
        verbose=True,
        use_real_vision=True,
        save_sil_debug=True,
    )
    try:
        summary = ctrl.run_full_match()
    finally:
        ctrl.close()
    summary["milestone_renders"] = captured
    (out_dir / "r11_physics_report.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print("R11_PHYSICS_SIM_OK")
    return summary


if __name__ == "__main__":
    run_and_save_proof()
