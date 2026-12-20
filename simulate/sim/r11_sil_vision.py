"""Real-Camera Software-in-the-Loop (SIL) Vision Bridge for MuJoCo R11 Simulation.

Renders live pixel frames from MuJoCo's `r11_qr_cam` (HQ-USB-1080HD-1, 640x480) and
`r11_maix_cam` (MaixCAM Pro, 320x240) with all debug sites/collision proxies hidden,
and feeds them DIRECTLY into the real project vision code under `jetson_vision/maixcam_pc/`:
  - `qr_scanner.WideAngleQrDecoder`        (side wide-angle QR decoding)
  - `cumt_ring_detector.detect_cumt_rings` (white-board black concentric target rings)
  - `jetson_cumt_bridge._analyze_frame`    (HSV / upstream color workpiece localization)
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import cv2
import mujoco
import numpy as np

SIMULATE = Path(__file__).resolve().parents[1]
JETSON_PC = SIMULATE.parent / "jetson_vision" / "maixcam_pc"
if str(JETSON_PC) not in sys.path:
    sys.path.insert(0, str(JETSON_PC))

from cumt_ring_detector import detect_cumt_rings, draw_cumt_rings  # noqa: E402
from jetson_cumt_bridge import DEFAULT_CONFIG_PATH, _analyze_frame, _load_json_config  # noqa: E402
from pc_client import Vision  # noqa: E402
from qr_scanner import WideAngleQrDecoder  # noqa: E402
from white_tray_calibrator import draw_tray_calibration_debug, fit_white_tray_circle  # noqa: E402

COLOR_ID_BY_NAME = {"red": 1, "blue": 2, "green": 3}
COLOR_NAME_BY_ID = {1: "red", 2: "blue", 3: "green"}


class R11SilVision:
    """Persistent offscreen MuJoCo camera renderer wired to real `jetson_vision` pipelines."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData):
        self.model = model
        self.data = data

        # Real jetson_vision algorithms & config
        self.vcfg = _load_json_config(DEFAULT_CONFIG_PATH)
        self.vcfg.setdefault("ring_mode", "cumt_black")
        self.vision = Vision()
        self.qr_decoder = WideAngleQrDecoder(confirm_hits=1)

        # Clean real-camera scene options: hide all debug sites & collision proxy geoms (group 3)
        self.scene_opt = mujoco.MjvOption()
        mujoco.mjv_defaultOption(self.scene_opt)
        self.scene_opt.sitegroup[:] = 0
        self.scene_opt.geomgroup[3] = 0

        # Lazy persistent renderers (reused across calls for ~1.5 ms render latency)
        self._ren_arm: mujoco.Renderer | None = None
        self._ren_qr: mujoco.Renderer | None = None

        # Telemetry & latest debug frames
        self.stats = {
            "qr_frames": 0,
            "ring_frames": 0,
            "color_frames": 0,
        }
        self.last_qr_bgr: np.ndarray | None = None
        self.last_ring_bgr: np.ndarray | None = None
        self.last_color_bgr: np.ndarray | None = None
        self.last_tray_cal_bgr: np.ndarray | None = None

    def close(self) -> None:
        if self._ren_arm is not None:
            try:
                self._ren_arm.close()
            except Exception:
                pass
            self._ren_arm = None
        if self._ren_qr is not None:
            try:
                self._ren_qr.close()
            except Exception:
                pass
            self._ren_qr = None

    def _get_arm_renderer(self) -> mujoco.Renderer:
        if self._ren_arm is None:
            self._ren_arm = mujoco.Renderer(self.model, width=320, height=240)
        return self._ren_arm

    def _get_qr_renderer(self) -> mujoco.Renderer:
        if self._ren_qr is None:
            self._ren_qr = mujoco.Renderer(self.model, width=640, height=480)
        return self._ren_qr

    def render_bgr(self, cam_name: str, refresh_kinematics: bool = False) -> np.ndarray:
        """Render a live BGR frame from `r11_maix_cam` (320x240) or `r11_qr_cam` (640x480)."""
        if refresh_kinematics:
            mujoco.mj_kinematics(self.model, self.data)
            mujoco.mj_camlight(self.model, self.data)
        ren = self._get_qr_renderer() if cam_name == "r11_qr_cam" else self._get_arm_renderer()
        ren.update_scene(self.data, camera=cam_name, scene_option=self.scene_opt)
        rgb = ren.render()
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

    def pixel_to_world_plane(
        self,
        cam_name: str,
        u: float,
        v: float,
        w: int,
        h: int,
        z_plane: float,
    ) -> tuple[float, float] | None:
        """Exact pinhole back-projection from image pixel (u, v) onto horizontal plane z = z_plane."""
        cid = self.model.camera(cam_name).id
        cam_pos = self.data.cam_xpos[cid]
        cam_mat = self.data.cam_xmat[cid].reshape(3, 3)  # cols: +X_right, +Y_up, +Z_back (-Z forward)
        fovy = math.radians(float(self.model.cam_fovy[cid]))
        fy = (h * 0.5) / math.tan(fovy * 0.5)
        fx = fy
        cx_img = (w - 1.0) * 0.5
        cy_img = (h - 1.0) * 0.5
        ray_cam = np.array([(u - cx_img) / fx, -(v - cy_img) / fy, -1.0], dtype=float)
        ray_w = cam_mat @ ray_cam
        if abs(float(ray_w[2])) < 1e-6:
            return None
        t = (z_plane - float(cam_pos[2])) / float(ray_w[2])
        if t <= 0.0:
            return None
        hit = cam_pos + t * ray_w
        return float(hit[0]), float(hit[1])

    def grip_center_pixel(self, z_plane: float, w: int = 320, h: int = 240) -> tuple[float, float]:
        """Project the claw pocket center (`r11_grip_center` XY at `z_plane`) into `r11_maix_cam` pixels.

        Automatically accounts for any physical camera bracket offset (e.g., +3.5 mm right shift in top-down view)
        so IBVS centering targets the true claw center instead of raw optical center (159.5, 119.5)!
        """
        cid = self.model.camera("r11_maix_cam").id
        cam_pos = self.data.cam_xpos[cid]
        cam_mat = self.data.cam_xmat[cid].reshape(3, 3)
        grip_pos = self.data.site("r11_grip_center").xpos
        pt_w = np.array([float(grip_pos[0]), float(grip_pos[1]), float(z_plane)], dtype=float)
        rel = cam_mat.T @ (pt_w - cam_pos)
        depth = -float(rel[2])
        if depth <= 1e-4:
            return (w - 1.0) * 0.5, (h - 1.0) * 0.5
        fovy = math.radians(float(self.model.cam_fovy[cid]))
        fy = (h * 0.5) / math.tan(fovy * 0.5)
        fx = fy
        u = (w - 1.0) * 0.5 + (float(rel[0]) / depth) * fx
        v = (h - 1.0) * 0.5 - (float(rel[1]) / depth) * fy
        return float(u), float(v)

    # ------------------------------------------------------------------
    # 1. Side wide-angle QR decoding via jetson_vision/maixcam_pc/qr_scanner.py
    # ------------------------------------------------------------------
    def scan_qr_code(self) -> tuple[str | None, dict]:
        """Render real 640x480 r11_qr_cam frame and decode CUMT 12-digit task code via WideAngleQrDecoder."""
        bgr = self.render_bgr("r11_qr_cam", refresh_kinematics=True)
        self.stats["qr_frames"] += 1
        self.qr_decoder.reset_lock()
        res = self.qr_decoder.decode_frame(bgr)
        vis = bgr.copy()
        if res.get("bbox"):
            pts = np.array(res["bbox"], dtype=np.int32).reshape(-1, 1, 2)
            cv2.polylines(vis, [pts], True, (0, 220, 0), 2)
        if res.get("canonical"):
            cv2.putText(vis, f"QR: {res['canonical']}", (14, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (0, 220, 0), 2)
        self.last_qr_bgr = vis
        return res.get("canonical") if res.get("valid") else None, res

    # ------------------------------------------------------------------
    # 2. Downward CUMT black concentric target rings via cumt_ring_detector.py
    # ------------------------------------------------------------------
    def detect_target_rings_world(self, max_rings: int = 3, draw_debug: bool = True) -> list[dict]:
        """Render real 320x240 r11_maix_cam frame, run jetson_cumt_bridge/cumt_ring_detector,
        and return visually measured world (x, y) on z = 0 plane for every detected ring.
        """
        bgr = self.render_bgr("r11_maix_cam", refresh_kinematics=True)
        self.stats["ring_frames"] += 1
        cfg_snap = dict(self.vcfg, ring_mode="cumt_black")
        res = _analyze_frame(self.vision, bgr, "circles", cfg_snap)
        rings = res.get("detections", {}).get("cumt_rings") or []
        if max_rings != 3 and not rings:
            rings = detect_cumt_rings(bgr, max_rings=max_rings)

        out = []
        for rg in rings:
            wxy = self.pixel_to_world_plane("r11_maix_cam", rg["cx"], rg["cy"], 320, 240, 0.0)
            if wxy is None:
                continue
            item = dict(rg)
            item["world_xy"] = wxy
            out.append(item)
        if draw_debug:
            self.last_ring_bgr = draw_cumt_rings(bgr.copy(), rings)
        return out

    # ------------------------------------------------------------------
    # 3. Downward color workpiece detection via jetson_cumt_bridge.py / TransportCAR_OSS_1.0.py
    # ------------------------------------------------------------------
    def detect_colors_world(
        self,
        z_plane: float,
        min_area: int = 450,
        use_custom_hsv: bool = True,
        target_color: str | None = None,
        draw_debug: bool = False,
    ) -> dict[int, dict]:
        """Render real 320x240 r11_maix_cam frame, run jetson_vision color detector,
        and back-project each detected workpiece centroid onto z = z_plane.

        Returns {color_id (1=red, 2=blue, 3=green): {'px': (u, v), 'world_xy': (wx, wy), 'err_center_px': float}}.
        """
        bgr = self.render_bgr("r11_maix_cam", refresh_kinematics=False)
        self.stats["color_frames"] += 1
        cfg_snap = dict(self.vcfg, use_custom_hsv=use_custom_hsv, min_area=min_area)
        mode = "green" if (target_color == "green" and not use_custom_hsv) else "colors"
        res = _analyze_frame(self.vision, bgr, mode, cfg_snap)
        colors = res.get("detections", {}).get("colors") or {}

        u_ref, v_ref = self.grip_center_pixel(z_plane, 320, 240)
        vis = bgr.copy() if draw_debug else None
        out: dict[int, dict] = {}
        for cname, pt in colors.items():
            if pt is None:
                continue
            if target_color is not None and cname != target_color:
                continue
            u, v = float(pt[0]), float(pt[1])
            wxy = self.pixel_to_world_plane("r11_maix_cam", u, v, 320, 240, z_plane)
            if wxy is None:
                continue
            cid = COLOR_ID_BY_NAME[cname]
            err_c = math.hypot(u - u_ref, v - v_ref)
            out[cid] = {
                "color": cname,
                "px": (u, v),
                "world_xy": wxy,
                "err_center_px": err_c,
            }
            if vis is not None:
                cv2.circle(vis, (int(round(u)), int(round(v))), 7, (0, 255, 255), 2)
                cv2.putText(vis, cname[0].upper(), (int(round(u)) + 8, int(round(v))), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
        if vis is not None:
            cv2.drawMarker(vis, (int(round(u_ref)), int(round(v_ref))), (0, 255, 0), cv2.MARKER_CROSS, 12, 1)
            self.last_color_bgr = vis
        return out

    def detect_single_color_subpixel(
        self,
        color_name: str,
        z_plane: float,
        min_area: int = 450,
        draw_debug: bool = False,
    ) -> dict | None:
        """High-precision sub-pixel color top-cap centroid using jetson_vision HSV thresholds.

        When the camera is centered above a workpiece, computes the float moment centroid (m10/m00, m01/m00)
        from the exact same jetson_vision HSV mask so IBVS centering converges to < 0.3 mm!
        """
        bgr = self.render_bgr("r11_maix_cam", refresh_kinematics=True)
        self.stats["color_frames"] += 1
        hsv_cfg = self.vcfg.get("hsv") or {}
        gs = cv2.GaussianBlur(bgr, (5, 5), 0)
        hsv = cv2.cvtColor(gs, cv2.COLOR_BGR2HSV)
        eroded = cv2.erode(hsv, None, iterations=2)

        if color_name == "red":
            l1 = np.array(hsv_cfg.get("red_lower1", [156, 60, 60]), dtype=np.uint8)
            u1 = np.array(hsv_cfg.get("red_upper1", [180, 255, 255]), dtype=np.uint8)
            l2 = np.array(hsv_cfg.get("red_lower2", [0, 60, 60]), dtype=np.uint8)
            u2 = np.array(hsv_cfg.get("red_upper2", [6, 255, 255]), dtype=np.uint8)
            mask = cv2.bitwise_or(cv2.inRange(eroded, l1, u1), cv2.inRange(eroded, l2, u2))
        elif color_name == "green":
            lo = np.array(hsv_cfg.get("green_lower", [38, 80, 45]), dtype=np.uint8)
            hi = np.array(hsv_cfg.get("green_upper", [90, 255, 255]), dtype=np.uint8)
            mask = cv2.inRange(eroded, lo, hi)
        elif color_name == "blue":
            lo = np.array(hsv_cfg.get("blue_lower", [100, 100, 45]), dtype=np.uint8)
            hi = np.array(hsv_cfg.get("blue_upper", [124, 255, 255]), dtype=np.uint8)
            mask = cv2.inRange(eroded, lo, hi)
        else:
            return None

        found = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours = found[0] if len(found) == 2 else found[1]
        if not contours:
            return None
        # Prefer contour closest to image center among valid-area candidates (avoids adjacent same-color pieces)
        valid = [c for c in contours if cv2.contourArea(c) >= float(min_area)]
        if not valid:
            return None

        u_ref, v_ref = self.grip_center_pixel(z_plane, 320, 240)
        best_c = None
        best_d = 1e9
        best_uv = None
        for cnt in valid:
            M = cv2.moments(cnt)
            if M["m00"] <= 1e-6:
                continue
            u = float(M["m10"] / M["m00"])
            v = float(M["m01"] / M["m00"])
            d = math.hypot(u - u_ref, v - v_ref)
            if d < best_d:
                best_d = d
                best_c = cnt
                best_uv = (u, v)
        if best_uv is None:
            return None

        u, v = best_uv
        wxy = self.pixel_to_world_plane("r11_maix_cam", u, v, 320, 240, z_plane)
        if wxy is None:
            return None

        if draw_debug:
            vis = bgr.copy()
            cv2.drawContours(vis, [best_c], -1, (0, 255, 255), 1)
            cv2.drawMarker(vis, (int(round(u)), int(round(v))), (0, 0, 255), cv2.MARKER_CROSS, 10, 1)
            cv2.drawMarker(vis, (int(round(u_ref)), int(round(v_ref))), (0, 255, 0), cv2.MARKER_CROSS, 12, 1)
            self.last_color_bgr = vis
        return {
            "color": color_name,
            "px": (u, v),
            "world_xy": wxy,
            "err_center_px": best_d,
            "area": float(cv2.contourArea(best_c)),
        }

    # ------------------------------------------------------------------
    # 4. White-Tray Rim RANSAC Circle Fitting for Crane Yaw Self-Calibration
    # ------------------------------------------------------------------
    def detect_white_tray_offset_arm_frame(
        self,
        z_rim: float = 0.1028,
        r_outer_m: float = 0.0291,
        draw_debug: bool = False,
        label_text: str = "",
    ) -> dict | None:
        """Render real 320x240 r11_maix_cam frame above nominal Tray 2 and measure
        tray center offset (dx_right_m, dy_fwd_m) relative to claw pocket center in the
        arm/camera frame using ONLY white-tray RANSAC circle fitting (ZERO oracle!).
        """
        bgr = self.render_bgr("r11_maix_cam", refresh_kinematics=True)
        self.stats["ring_frames"] += 1

        cid = self.model.camera("r11_maix_cam").id
        cam_z = float(self.data.cam_xpos[cid][2])
        depth_m = cam_z - float(z_rim)
        if depth_m <= 0.04:
            return None

        fovy = math.radians(float(self.model.cam_fovy[cid]))
        fy = 120.0 / math.tan(fovy * 0.5)
        fx = fy
        expected_r_px = (float(r_outer_m) / depth_m) * fy
        u_grip, v_grip = self.grip_center_pixel(z_rim, 320, 240)

        res = fit_white_tray_circle(
            bgr,
            expected_r_outer_px=expected_r_px,
            roi_center_uv=(u_grip, v_grip),
            roi_half_wh=(64, 56),
        )
        if res is None:
            if draw_debug:
                self.last_tray_cal_bgr = draw_tray_calibration_debug(bgr, None, (u_grip, v_grip), label_text + " [FAIL]")
            return None

        du = float(res["cx"]) - u_grip
        dv = float(res["cy"]) - v_grip
        dx_right_m = (du / fx) * depth_m
        dy_fwd_m = -(dv / fy) * depth_m
        res["du_px"] = du
        res["dv_px"] = dv
        res["dx_right_m"] = dx_right_m
        res["dy_fwd_m"] = dy_fwd_m
        res["depth_m"] = depth_m
        res["grip_uv"] = (u_grip, v_grip)
        if draw_debug:
            self.last_tray_cal_bgr = draw_tray_calibration_debug(bgr, res, (u_grip, v_grip), label_text)
        return res
