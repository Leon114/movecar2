#!/usr/bin/env python3
"""Unified Jetson CUMT Vision Bridge (Python 3.6+ / JetPack 4 compatible).

Integrates:
  1. Arm recognition camera: MaixCAM Pro over USB NCM (10.184.132.1:9100, NV21)
     with automatic startup wait & disconnect recovery, OR local USB camera (--arm-usb <idx>),
     OR disabled (--no-arm-cam).
  2. Side wide-angle USB camera (--qr-cam /dev/cam_qr or 0): dedicated CUMT 12-digit QR scanner
     with automatic hot-plug recovery.
  3. STM32H7 bidirectional UART (--stm32-uart /dev/ttyTHS1 or /dev/ttyUSB0):
     receives [0x66, unit, color, sum] mode switches and sends 0x01/0x02/0x03/0x08/0x09 frames.
  4. Optional Wi-Fi debug video+telemetry stream (--wifi-port 9200) for PC debug_gui.py.
     With --wifi-auto-gate (default in run_cumt_bridge.sh), Wi-Fi streaming is automatically
     disabled whenever Jetson Wi-Fi radio is turned off (sudo codex-wifi-off).
  5. External hot-reloadable JSON config (vision_config.json) for target_u/v and optional
     custom HSV thresholds without modifying the SHA256-verified upstream algorithm file.
"""
import os
import sys
os.environ.setdefault('OPENBLAS_CORETYPE', 'ARMV8')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent / '.packages'))

import argparse
import json
import math
import signal
import socket
import subprocess
import threading
import time
import cv2
import numpy as np

from cumt_ring_detector import detect_cumt_rings, detect_cumt_three_rings
from pc_client import Vision
from protocol import receive_bytes, receive_json, send_json
from qr_scanner import SideQrCameraWorker
from white_tray_calibrator import fit_white_tray_circle
from uart_cumt import (
    Stm32UartLink,
    encode_material,
    encode_qr,
    encode_rings,
    encode_stack_materials,
    encode_turntable,
)
from wifi_stream_server import WifiStreamServer


DEFAULT_CONFIG_PATH = Path(__file__).resolve().parents[1] / 'vision_config.json'


def _load_json_config(path):
    if not path:
        return {}
    p = Path(path)
    if not p.is_file():
        return {}
    try:
        with open(str(p), 'r', encoding='utf-8') as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except Exception as exc:
        print('[CFG] WARNING: failed to parse %s: %s' % (p, exc), flush=True)
        return {}


def _save_json_config(path, data):
    if not path:
        return False
    p = Path(path)
    tmp = Path(str(p) + '.tmp')
    try:
        with open(str(tmp), 'w', encoding='utf-8') as f:
            json.dump(data, f, indent=2, ensure_ascii=False)
            f.write('\n')
        os.replace(str(tmp), str(p))
        return True
    except Exception as exc:
        print('[CFG] WARNING: failed to save %s: %s' % (p, exc), flush=True)
        return False


def _is_wifi_radio_enabled():
    """Returns True if NetworkManager Wi-Fi radio is enabled (or nmcli unavailable)."""
    try:
        proc = subprocess.run(
            ['/usr/bin/nmcli', '-t', '-f', 'WIFI', 'radio'],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=5,
        )
        out = proc.stdout.decode('utf-8', errors='ignore').strip().splitlines()
        if out:
            return out[0].strip().lower() == 'enabled'
    except Exception:
        pass
    return True


def _detect_color_custom_hsv(frame_bgr, color_name, hsv_cfg, min_area=2000, reject_border=True):
    """Drop-in customizable HSV centroid detector with border-strip (blue mat) rejection."""
    if frame_bgr is None:
        return None
    h_img, w_img = frame_bgr.shape[:2]
    gs = cv2.GaussianBlur(frame_bgr, (5, 5), 0)
    hsv = cv2.cvtColor(gs, cv2.COLOR_BGR2HSV)
    eroded = cv2.erode(hsv, None, iterations=2)
    if color_name == 'red':
        l1 = np.array(hsv_cfg.get('red_lower1', [156, 60, 60]), dtype=np.uint8)
        u1 = np.array(hsv_cfg.get('red_upper1', [180, 255, 255]), dtype=np.uint8)
        l2 = np.array(hsv_cfg.get('red_lower2', [0, 60, 60]), dtype=np.uint8)
        u2 = np.array(hsv_cfg.get('red_upper2', [6, 255, 255]), dtype=np.uint8)
        mask = cv2.bitwise_or(cv2.inRange(eroded, l1, u1), cv2.inRange(eroded, l2, u2))
    elif color_name == 'green':
        lo = np.array(hsv_cfg.get('green_lower', [38, 80, 45]), dtype=np.uint8)
        hi = np.array(hsv_cfg.get('green_upper', [90, 255, 255]), dtype=np.uint8)
        mask = cv2.inRange(eroded, lo, hi)
    elif color_name == 'blue':
        lo = np.array(hsv_cfg.get('blue_lower', [100, 100, 45]), dtype=np.uint8)
        hi = np.array(hsv_cfg.get('blue_upper', [124, 255, 255]), dtype=np.uint8)
        mask = cv2.inRange(eroded, lo, hi)
    else:
        return None

    found = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contours = found[0] if len(found) == 2 else found[1]
    if not contours:
        return None
    best = None
    best_area = 0.0
    for c in contours:
        area = float(cv2.contourArea(c))
        if area < float(min_area):
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        M = cv2.moments(c)
        if M['m00'] <= 1e-6:
            continue
        cx = float(M['m10'] / M['m00'])
        cy = float(M['m01'] / M['m00'])
        per = float(cv2.arcLength(c, True))
        circ = (4.0 * math.pi * area / (per * per)) if per > 1e-6 else 0.0
        if reject_border:
            # Reject outer-arena colored floor strips hugging image edges (e.g. left blue mat at u=17..47)
            if x <= 2 and (cx < 55.0 or circ < 0.45):
                continue
            if x + bw >= w_img - 2 and (cx > w_img - 55.0 or circ < 0.45):
                continue
            if y <= 2 and cy < 25.0 and circ < 0.45:
                continue
        if area > best_area:
            best_area = area
            best = (cx, cy)
    if best is None:
        return None
    return [int(round(best[0])), int(round(best[1]))]


def _make_waiting_frame(text_line1, text_line2=''):
    img = np.zeros((240, 320, 3), dtype=np.uint8)
    img[:] = (26, 28, 36)
    cv2.putText(img, text_line1[:36], (12, 112), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (80, 220, 255), 1)
    if text_line2:
        cv2.putText(img, text_line2[:40], (12, 140), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (180, 190, 200), 1)
    return img


class MaixCamArmClient(object):
    """Connects to MaixCAM Pro USB NCM server and yields BGR frames."""

    def __init__(self, host, port=9100, width=320, height=240, wire_format='nv21',
                 camera_fps=60, camera_buffers=1, quality=80):
        self.host = host
        self.port = int(port)
        self.width = int(width)
        self.height = int(height)
        self.wire_format = wire_format
        self.camera_fps = int(camera_fps)
        self.camera_buffers = int(camera_buffers)
        self.quality = int(quality)
        self.conn = None
        self.seq = 0

    def is_connected(self):
        return self.conn is not None

    def connect(self, timeout=3.0):
        self.close()
        conn = socket.create_connection((self.host, self.port), timeout=timeout)
        conn.settimeout(5.0)
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        capture_fmt = 'yuv' if self.wire_format == 'nv21' else 'rgb'
        send_json(conn, {
            'width': self.width, 'height': self.height, 'frames': 0,
            'quality': self.quality, 'camera_buffers': self.camera_buffers,
            'camera_fps': self.camera_fps, 'capture_format': capture_fmt,
            'coalesce_frames': True, 'wire_format': self.wire_format,
        })
        ready = receive_json(conn)
        if ready.get('kind') != 'ready':
            conn.close()
            raise RuntimeError('MaixCAM ready handshake failed')
        self.conn = conn
        self.seq = 0
        return ready

    def read_frame(self):
        header = receive_json(self.conn)
        if header.get('kind') != 'frame':
            raise RuntimeError('Unexpected header: %r' % (header,))
        raw = receive_bytes(self.conn)
        wf = header.get('wire_format', 'jpeg')
        if wf == 'nv21':
            frame = cv2.cvtColor(
                np.frombuffer(raw, dtype=np.uint8).reshape(self.height * 3 // 2, self.width),
                cv2.COLOR_YUV2BGR_NV21,
            )
        else:
            frame = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_COLOR)
        self.seq = header.get('seq', self.seq)
        return frame

    def finish_frame(self, result, stop=False):
        send_json(self.conn, dict(result, kind='result', seq=self.seq, stop=bool(stop)))
        receive_json(self.conn)  # consume ACK

    def close(self):
        if self.conn is not None:
            try:
                self.conn.close()
            except OSError:
                pass
            self.conn = None


def _compute_and_pack(unit, target_color, detections, qr_res, wire_cumt_ids, target_u, target_v, cfg_state=None):
    """Returns (uart_bytes_or_None, computed_dict)."""
    computed = {
        'center': None, 'ex_px': None, 'ey_px': None, 'tilt_dy': None,
        'uart_tx_hex': '', 'qr_locked': (qr_res or {}).get('locked_code'),
    }
    pkt = None

    if unit == 0x01:
        colors = detections.get('colors') or {}
        pts = [colors[k] for k in ('red', 'green', 'blue') if colors.get(k) is not None]
        if len(pts) == 3:
            cx = int(round(sum(p[0] for p in pts) / 3.0))
            cy = int(round(sum(p[1] for p in pts) / 3.0))
            pkt = encode_turntable(cx, cy)
            computed['center'] = [cx, cy]
            computed['ex_px'] = int(target_u - cx)
            computed['ey_px'] = int(target_v - cy)

    elif unit == 0x02:
        colors = detections.get('colors') or {}
        col = target_color or 'green'
        pt = colors.get(col)
        if pt is not None:
            pkt = encode_material(col, pt[0], pt[1], wire_cumt_ids=wire_cumt_ids)
            computed['center'] = [int(pt[0]), int(pt[1])]
            computed['ex_px'] = int(target_u - pt[0])
            computed['ey_px'] = int(target_v - pt[1])

    elif unit == 0x03:
        circles = detections.get('circles')
        if circles and len(circles) == 6:
            pkt = encode_rings(circles)
            cx, cy = int(circles[2]), int(circles[3])
            dy = int(circles[1]) - int(circles[5])
            computed['center'] = [cx, cy]
            computed['ex_px'] = int(target_u - cx)
            computed['ey_px'] = int(target_v - cy)
            computed['tilt_dy'] = dy

    elif unit == 0x08:
        colors = detections.get('colors') or {}
        pkt, info = encode_stack_materials(colors)
        if pkt is not None and info is not None:
            cx, cy = info['center']
            computed['center'] = [cx, cy]
            computed['ex_px'] = int(target_u - cx)
            computed['ey_px'] = int(target_v - cy)
            computed['tilt_dy'] = info['tilt_dy']
            computed['order_code'] = info['order_code']
            computed['order_names'] = info['order_names']

    elif unit == 0x09:
        locked = (qr_res or {}).get('locked_code')
        if locked:
            pkt, _ = encode_qr(locked)

    elif unit == 0x0A:
        wt = (detections or {}).get('white_tray')
        if wt and wt.get('valid'):
            cfg_s = cfg_state or {}
            depth_mm = float(cfg_s.get('tray_depth_mm', 190.7))
            off_r_mm = float(cfg_s.get('cam_off_r_mm', 3.5))
            off_f_mm = float(cfg_s.get('cam_off_f_mm', 5.0))
            sgn = -1.0 if cfg_s.get('cam_flip', False) else 1.0
            f_px = 120.0 / math.tan(math.radians(29.0))
            u_grip = 159.5 - (off_r_mm / max(40.0, depth_mm)) * f_px * sgn
            v_grip = 119.5 + (off_f_mm / max(40.0, depth_mm)) * f_px * sgn
            cx = float(wt['cx'])
            cy = float(wt['cy'])
            du_px = cx - u_grip
            dv_px = cy - v_grip
            dx_right_mm = (du_px * sgn / f_px) * depth_mm
            dy_fwd_mm = -(dv_px * sgn / f_px) * depth_mm
            # Empirically calibrated effective lever arm at tray rim (depth_mm=190.7 to base -> ~171 mm to rim) for 1-shot Pass-1 landing
            est_yaw_rad = dx_right_mm / 191.0
            est_yaw_deg = math.degrees(est_yaw_rad)
            est_r_mm = 48.6 * est_yaw_rad - dy_fwd_mm
            computed['center'] = [int(round(cx)), int(round(cy))]
            computed['ex_px'] = int(round(u_grip - cx))
            computed['ey_px'] = int(round(v_grip - cy))
            computed['tray_cal'] = {
                'u_grip': round(u_grip, 2),
                'v_grip': round(v_grip, 2),
                'du_px': round(du_px, 2),
                'dv_px': round(dv_px, 2),
                'dx_right_mm': round(dx_right_mm, 2),
                'dy_fwd_mm': round(dy_fwd_mm, 2),
                'est_yaw_err_deg': round(est_yaw_deg, 3),
                'est_r_err_mm': round(est_r_mm, 2),
                'depth_mm': round(depth_mm, 1),
            }

    if pkt is not None:
        computed['uart_tx_hex'] = pkt.hex()
    return pkt, computed


def _mode_for_unit(unit, target_color):
    if unit == 0x00 or unit == 0x09:
        return None
    if unit == 0x0A:
        return 'tray_cal'
    if unit == 0x02 and target_color == 'green':
        return 'green'
    if unit in (0x01, 0x02, 0x08):
        return 'colors'
    if unit == 0x03:
        return 'circles'
    return 'colors_circles'


def _analyze_frame(vision, frame, mode_str, cfg_state):
    if mode_str is None:
        return {'detections': {}, 'errors': {}}
    use_custom = bool(cfg_state.get('use_custom_hsv', False))
    ring_mode = str(cfg_state.get('ring_mode', 'cumt_black')).lower()

    res = {'detections': {}, 'errors': {}}
    if mode_str in ('colors', 'green', 'colors_circles', 'all'):
        if use_custom:
            hsv_cfg = cfg_state.get('hsv') or {}
            min_area = int(cfg_state.get('min_area', 2000))
            cols = ('green',) if mode_str == 'green' else ('red', 'green', 'blue')
            res['detections']['colors'] = {
                c: _detect_color_custom_hsv(frame, c, hsv_cfg, min_area=min_area) for c in cols
            }
        else:
            c_res = vision.analyze(frame, 'green' if mode_str == 'green' else 'colors')
            res['detections']['colors'] = c_res.get('detections', {}).get('colors', {})
            res['errors'].update(c_res.get('errors', {}))

    if mode_str in ('circles', 'colors_circles', 'all'):
        circles = None
        if ring_mode in ('cumt_black', 'auto'):
            rings = detect_cumt_rings(frame, max_rings=3)
            res['detections']['cumt_rings'] = rings
            if len(rings) == 3:
                circles = []
                for rg in rings:
                    circles.append(int(round(rg['cx'])))
                    circles.append(int(round(rg['cy'])))
        if circles is None and ring_mode in ('xaut_color', 'auto'):
            c_res = vision.analyze(frame, 'circles')
            circles = c_res.get('detections', {}).get('circles')
        res['detections']['circles'] = circles

    if mode_str in ('qr', 'all'):
        q_res = vision.analyze(frame, 'qr')
        res['detections']['qr'] = q_res.get('detections', {}).get('qr')

    if mode_str == 'tray_cal':
        depth_mm = float(cfg_state.get('tray_depth_mm', 190.7))
        r_out_mm = float(cfg_state.get('tray_r_outer_mm', 29.1))
        off_r_mm = float(cfg_state.get('cam_off_r_mm', 3.5))
        off_f_mm = float(cfg_state.get('cam_off_f_mm', 5.0))
        sgn = -1.0 if cfg_state.get('cam_flip', False) else 1.0
        f_px = 120.0 / math.tan(math.radians(29.0))
        u_roi = 159.5 - (off_r_mm / max(40.0, depth_mm)) * f_px * sgn
        v_roi = 119.5 + (off_f_mm / max(40.0, depth_mm)) * f_px * sgn
        exp_r_px = (r_out_mm / max(40.0, depth_mm)) * f_px
        wt = fit_white_tray_circle(
            frame,
            expected_r_outer_px=exp_r_px,
            roi_center_uv=(u_roi, v_roi),
            roi_half_wh=(68, 60),
        )
        if wt is not None and wt.get('valid'):
            # Strip numpy arrays so detections dict stays 100% JSON-serializable over Wi-Fi stream
            res['detections']['white_tray'] = {
                'valid': True,
                'mode': str(wt['mode']),
                'cx': round(float(wt['cx']), 2),
                'cy': round(float(wt['cy']), 2),
                'r_px': round(float(wt['r_px']), 2),
                'inliers': int(wt['inliers']),
                'coverage_deg': round(float(wt['coverage_deg']), 1),
                'rmse_px': round(float(wt['rmse_px']), 3),
                'concentric_diff_px': (
                    round(float(wt['concentric_diff_px']), 2)
                    if wt.get('concentric_diff_px') is not None else None
                ),
                'roi_box': [int(x) for x in wt['roi_box']],
            }
        else:
            res['detections']['white_tray'] = {'valid': False}
    return res


def main():
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument('--config', default=str(DEFAULT_CONFIG_PATH))
    pre_args, _ = pre.parse_known_args()
    cfg = _load_json_config(pre_args.config)

    parser = argparse.ArgumentParser(description='Jetson CUMT Vision + Wide-Angle QR + Wi-Fi Debug Bridge')
    parser.add_argument('--config', default=pre_args.config, help='Path to vision_config.json')
    parser.add_argument('--maixcam-host', default=cfg.get('maixcam_host', '10.184.132.1'), help='MaixCAM USB NCM IP')
    parser.add_argument('--maixcam-port', type=int, default=int(cfg.get('maixcam_port', 9100)))
    parser.add_argument('--wire-format', choices=['nv21', 'jpeg'], default=cfg.get('wire_format', 'nv21'))
    parser.add_argument('--arm-usb', type=int, default=None, help='Use local USB camera index instead of MaixCAM')
    parser.add_argument('--no-arm-cam', action='store_true', help='Disable arm camera (test side QR cam only)')
    parser.add_argument('--qr-cam', default=str(cfg.get('qr_device', '/dev/cam_qr')),
                        help='Side wide-angle USB camera device path or index (/dev/cam_qr or 0)')
    parser.add_argument('--qr-fallback', type=int, default=int(cfg.get('qr_fallback_index', 0)))
    parser.add_argument('--no-qr-cam', action='store_true', help='Disable side wide-angle QR camera')
    parser.add_argument('--qr-width', type=int, default=int(cfg.get('qr_width', 640)))
    parser.add_argument('--qr-height', type=int, default=int(cfg.get('qr_height', 480)))
    parser.add_argument('--stm32-uart', default=cfg.get('stm32_uart', None),
                        help='STM32 UART device, e.g. /dev/ttyTHS1 or /dev/ttyUSB0')
    parser.add_argument('--stm32-baud', type=int, default=int(cfg.get('stm32_baud', 115200)))
    parser.add_argument('--wire-cumt-ids', action='store_true', default=bool(cfg.get('wire_cumt_ids', False)),
                        help='Send native CUMT color IDs (1=R,2=B,3=G); match H7 vis_swap_bg=0')
    parser.add_argument('--unit', type=int, default=int(cfg.get('initial_unit', 0x03)),
                        help='Initial vision mode unit (default 3=rings)')
    parser.add_argument('--color', choices=['red', 'blue', 'green'], default=cfg.get('initial_color', 'red'))
    parser.add_argument('--target-u', type=int, default=int(cfg.get('target_u', 160)))
    parser.add_argument('--target-v', type=int, default=int(cfg.get('target_v', 120)))
    parser.add_argument('--threads', type=int, default=int(cfg.get('threads', 2)))
    parser.add_argument('--wifi-bind', default=cfg.get('wifi_bind', '0.0.0.0'), help='Wi-Fi stream bind IP')
    parser.add_argument('--wifi-port', type=int, default=int(cfg.get('wifi_port', 9200)), help='Wi-Fi stream TCP port')
    parser.add_argument('--wifi-fps', type=float, default=float(cfg.get('wifi_fps', 16.0)))
    parser.add_argument('--wifi-quality', type=int, default=int(cfg.get('wifi_quality', 72)))
    parser.add_argument('--no-wifi-stream', action='store_true', help='Disable Wi-Fi streamer (competition mode)')
    parser.add_argument('--wifi-auto-gate', action='store_true',
                        help='Automatically disable Wi-Fi streamer when NM Wi-Fi radio is off (codex-wifi-off)')
    args = parser.parse_args()

    cv2.setNumThreads(args.threads)
    cv2.ocl.setUseOpenCL(False)

    stop_flag = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop_flag.set())
    signal.signal(signal.SIGTERM, lambda *_: stop_flag.set())

    state_lock = threading.Lock()
    active_state = {
        'unit': args.unit,
        'color': args.color,
        'target_u': args.target_u,
        'target_v': args.target_v,
        'min_area': int(cfg.get('min_area', 2000)),
        'use_custom_hsv': bool(cfg.get('use_custom_hsv', False)),
        'ring_mode': str(cfg.get('ring_mode', 'cumt_black')),
        'hsv': dict(cfg.get('hsv') or {}),
        'cam_off_r_mm': float(cfg.get('cam_off_r_mm', 3.5)),
        'cam_off_f_mm': float(cfg.get('cam_off_f_mm', 5.0)),
        'tray_depth_mm': float(cfg.get('tray_depth_mm', 190.7)),
        'tray_r_outer_mm': float(cfg.get('tray_r_outer_mm', 29.1)),
        'cam_flip': bool(cfg.get('cam_flip', False)),
    }

    cfg_path = Path(args.config) if args.config else None
    cfg_mtime = cfg_path.stat().st_mtime if (cfg_path and cfg_path.is_file()) else 0.0
    last_cfg_check = time.monotonic()

    vision = Vision() if not args.no_arm_cam else None

    # 1. Start side wide-angle QR camera worker (keeps retrying on hot-plug)
    qr_worker = None
    if not args.no_qr_cam:
        qr_worker = SideQrCameraWorker(
            device=args.qr_cam,
            fallback_index=args.qr_fallback,
            width=args.qr_width,
            height=args.qr_height,
            buffers=int(cfg.get('qr_buffers', 2)),
            manual_exposure=cfg.get('qr_manual_exposure', None),
            gain=cfg.get('qr_gain', None),
        )
        if qr_worker.start():
            print('[QR] Side wide-angle camera %r started (%dx%d MJPG)' %
                  (qr_worker.active_device(), args.qr_width, args.qr_height), flush=True)
        else:
            print('[QR] Side camera %r not ready yet; background worker will keep retrying' %
                  (args.qr_cam,), flush=True)

    # 2. Open STM32 UART bridge (optional; fault-tolerant if device absent)
    uart = None
    if args.stm32_uart:
        try:
            uart = Stm32UartLink(args.stm32_uart, baud=args.stm32_baud, wire_cumt_ids=args.wire_cumt_ids)
            print('[UART] Connected to STM32 on %s @ %d' % (args.stm32_uart, args.stm32_baud), flush=True)
        except Exception as exc:
            print('[UART] WARNING: cannot open %s (%s); continuing without UART' %
                  (args.stm32_uart, exc), flush=True)
            uart = None

    # 3. Start Wi-Fi debug streamer (honors --no-wifi-stream and --wifi-auto-gate / codex-wifi-off)
    def on_wifi_cmd(cmd):
        cname = cmd.get('cmd')
        if cname == 'mode':
            with state_lock:
                if 'unit' in cmd:
                    active_state['unit'] = int(cmd['unit'])
                if cmd.get('color') in ('red', 'blue', 'green'):
                    active_state['color'] = cmd['color']
                if 'cam_off_r_mm' in cmd:
                    active_state['cam_off_r_mm'] = float(cmd['cam_off_r_mm'])
                if 'cam_off_f_mm' in cmd:
                    active_state['cam_off_f_mm'] = float(cmd['cam_off_f_mm'])
                if 'tray_depth_mm' in cmd:
                    active_state['tray_depth_mm'] = float(cmd['tray_depth_mm'])
                if 'cam_flip' in cmd:
                    active_state['cam_flip'] = bool(cmd['cam_flip'])
            print('[WIFI] Remote mode -> unit=0x%02X color=%s' %
                  (active_state['unit'], active_state['color']), flush=True)
        elif cname == 'reset_qr' and qr_worker is not None:
            qr_worker.reset_lock()
            print('[WIFI] QR lock reset', flush=True)
        elif cname == 'set_target':
            with state_lock:
                if 'target_u' in cmd:
                    active_state['target_u'] = int(cmd['target_u'])
                if 'target_v' in cmd:
                    active_state['target_v'] = int(cmd['target_v'])
                tu, tv = active_state['target_u'], active_state['target_v']
            print('[WIFI] Target updated -> (%d, %d)' % (tu, tv), flush=True)
            if cmd.get('save') and cfg_path is not None:
                cur_cfg = _load_json_config(cfg_path)
                cur_cfg['target_u'] = tu
                cur_cfg['target_v'] = tv
                _save_json_config(cfg_path, cur_cfg)

    enable_wifi_stream = not args.no_wifi_stream
    if enable_wifi_stream and args.wifi_auto_gate and not _is_wifi_radio_enabled():
        enable_wifi_stream = False
        print('[WIFI] Wi-Fi radio is disabled (codex-wifi-off); Wi-Fi debug stream disabled.', flush=True)

    wifi_srv = None
    if enable_wifi_stream:
        wifi_srv = WifiStreamServer(
            host=args.wifi_bind, port=args.wifi_port,
            max_fps=args.wifi_fps, jpeg_quality=args.wifi_quality,
            on_command=on_wifi_cmd,
        )
        wifi_srv.start()
        print('[WIFI] Debug stream listening on %s:%d (auto-disabled under codex-wifi-off)' %
              (args.wifi_bind, args.wifi_port), flush=True)

    # 4. Arm camera input (MaixCAM USB NCM with auto-reconnect, or local USB)
    maix = None
    arm_cap = None
    next_maix_retry = 0.0
    last_maix_err = ''
    if not args.no_arm_cam:
        if args.arm_usb is not None:
            arm_cap = cv2.VideoCapture(args.arm_usb)
            arm_cap.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
            arm_cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
            print('[ARM] Local USB camera %d opened' % args.arm_usb, flush=True)
        else:
            maix = MaixCamArmClient(args.maixcam_host, args.maixcam_port, wire_format=args.wire_format)
            print('[ARM] MaixCAM client ready (target %s:%d, auto-reconnect enabled)' %
                  (args.maixcam_host, args.maixcam_port), flush=True)

    prev_t = time.monotonic()
    fps_ema = 0.0
    last_qr_tx_t = 0.0

    try:
        while not stop_flag.is_set():
            now_mono = time.monotonic()

            # Hot-reload vision_config.json every 2s if modified on disk
            if cfg_path is not None and (now_mono - last_cfg_check) >= 2.0:
                last_cfg_check = now_mono
                try:
                    if cfg_path.is_file():
                        mt = cfg_path.stat().st_mtime
                        if mt != cfg_mtime:
                            cfg_mtime = mt
                            new_cfg = _load_json_config(cfg_path)
                            with state_lock:
                                if 'target_u' in new_cfg:
                                    active_state['target_u'] = int(new_cfg['target_u'])
                                if 'target_v' in new_cfg:
                                    active_state['target_v'] = int(new_cfg['target_v'])
                                if 'min_area' in new_cfg:
                                    active_state['min_area'] = int(new_cfg['min_area'])
                                if 'use_custom_hsv' in new_cfg:
                                    active_state['use_custom_hsv'] = bool(new_cfg['use_custom_hsv'])
                                if 'ring_mode' in new_cfg:
                                    active_state['ring_mode'] = str(new_cfg['ring_mode'])
                                if isinstance(new_cfg.get('hsv'), dict):
                                    active_state['hsv'] = dict(new_cfg['hsv'])
                                for fk in ('cam_off_r_mm', 'cam_off_f_mm', 'tray_depth_mm', 'tray_r_outer_mm'):
                                    if fk in new_cfg:
                                        active_state[fk] = float(new_cfg[fk])
                                if 'cam_flip' in new_cfg:
                                    active_state['cam_flip'] = bool(new_cfg['cam_flip'])
                            if qr_worker is not None and ('qr_manual_exposure' in new_cfg or 'qr_gain' in new_cfg):
                                qr_worker.update_exposure(
                                    new_cfg.get('qr_manual_exposure', None),
                                    new_cfg.get('qr_gain', None),
                                )
                            print('[CFG] Hot-reloaded %s' % cfg_path, flush=True)
                except Exception:
                    pass

            # Poll STM32 mode-switch commands
            if uart is not None:
                try:
                    cmd = uart.poll_mode_command()
                except Exception:
                    cmd = None
                if cmd is not None:
                    u, col = cmd
                    with state_lock:
                        active_state['unit'] = u
                        if col is not None:
                            active_state['color'] = col
                    if u == 0x09 and qr_worker is not None:
                        qr_worker.reset_lock()

            with state_lock:
                cur_unit = active_state['unit']
                cur_color = active_state['color']
                target_u = active_state['target_u']
                target_v = active_state['target_v']
                cfg_snap = {
                    'min_area': active_state['min_area'],
                    'use_custom_hsv': active_state['use_custom_hsv'],
                    'ring_mode': active_state['ring_mode'],
                    'hsv': dict(active_state['hsv']),
                    'cam_off_r_mm': active_state['cam_off_r_mm'],
                    'cam_off_f_mm': active_state['cam_off_f_mm'],
                    'tray_depth_mm': active_state['tray_depth_mm'],
                    'tray_r_outer_mm': active_state['tray_r_outer_mm'],
                    'cam_flip': active_state['cam_flip'],
                }

            # Only run heavy QR decoding when in QR mode or when PC views QR camera
            if qr_worker is not None:
                need_qr = (cur_unit == 0x09) or (
                    wifi_srv is not None and wifi_srv.has_clients() and wifi_srv.source in ('qr', 'dual')
                )
                qr_worker.set_decode_enabled(need_qr)

            arm_frame = None
            detections = {}
            alg_ms = 0.0
            arm_online = False

            if maix is not None:
                if not maix.is_connected():
                    if now_mono >= next_maix_retry:
                        try:
                            ready = maix.connect(timeout=2.0)
                            last_maix_err = ''
                            print('[ARM] Connected to MaixCAM %s:%d (%s)' %
                                  (args.maixcam_host, args.maixcam_port, ready.get('wire_format')), flush=True)
                        except Exception as exc:
                            err_msg = str(exc)
                            if err_msg != last_maix_err:
                                print('[ARM] Waiting for MaixCAM %s:%d (%s)' %
                                      (args.maixcam_host, args.maixcam_port, err_msg), flush=True)
                                last_maix_err = err_msg
                            next_maix_retry = time.monotonic() + 2.0
                if maix.is_connected():
                    try:
                        arm_frame = maix.read_frame()
                        arm_online = True
                        mode_str = _mode_for_unit(cur_unit, cur_color)
                        t0 = time.perf_counter()
                        res = _analyze_frame(vision, arm_frame, mode_str, cfg_snap)
                        alg_ms = (time.perf_counter() - t0) * 1000.0
                        detections = res.get('detections', {})
                        maix.finish_frame(res, stop=stop_flag.is_set())
                    except Exception as exc:
                        print('[ARM] MaixCAM disconnected (%s); will auto-reconnect' % exc, flush=True)
                        maix.close()
                        last_maix_err = ''
                        next_maix_retry = time.monotonic() + 1.5
                        arm_frame = None
                if arm_frame is None:
                    arm_frame = _make_waiting_frame(
                        'WAITING MAIXCAM %s:%d' % (args.maixcam_host, args.maixcam_port),
                        'Start PC-Vision App on MaixCAM Pro',
                    )
                    time.sleep(0.06)
            elif arm_cap is not None:
                ok, f = arm_cap.read()
                if ok and f is not None:
                    arm_frame = cv2.resize(f, (320, 240))
                    arm_online = True
                    mode_str = _mode_for_unit(cur_unit, cur_color)
                    t0 = time.perf_counter()
                    res = _analyze_frame(vision, arm_frame, mode_str, cfg_snap)
                    alg_ms = (time.perf_counter() - t0) * 1000.0
                    detections = res.get('detections', {})
                else:
                    time.sleep(0.03)
            else:
                time.sleep(0.04)

            qr_frame, qr_res, qr_fps, _ = (None, {}, 0.0, 0.0)
            if qr_worker is not None:
                qr_frame, qr_res, qr_fps, _ = qr_worker.snapshot()

            pkt, computed = _compute_and_pack(
                cur_unit, cur_color, detections, qr_res,
                args.wire_cumt_ids, target_u, target_v, cfg_state=cfg_snap,
            )

            # Transmit to STM32H7 (rate-limit QR repeat to 5 Hz once locked)
            if uart is not None and pkt is not None:
                if cur_unit != 0x09 or (time.monotonic() - last_qr_tx_t) >= 0.2:
                    try:
                        uart.send_packet(pkt)
                        if cur_unit == 0x09:
                            last_qr_tx_t = time.monotonic()
                    except Exception:
                        pass

            now = time.monotonic()
            dt = now - prev_t
            if dt > 1e-3:
                fps_ema = 0.85 * fps_ema + 0.15 * (1.0 / dt)
            prev_t = now

            if wifi_srv is not None:
                meta = {
                    'ts': time.time(),
                    'fps': round(fps_ema if arm_online else qr_fps, 1),
                    'qr_fps': round(qr_fps, 1),
                    'alg_ms': round(alg_ms, 2),
                    'unit': cur_unit,
                    'target_color': cur_color,
                    'target_u': target_u,
                    'target_v': target_v,
                    'arm_online': arm_online,
                    'qr_online': bool(qr_worker and qr_worker.is_opened()),
                }
                wifi_srv.publish(
                    arm_frame, qr_frame, meta, detections, computed, qr_res,
                    target_u=target_u, target_v=target_v,
                )
    finally:
        if maix is not None:
            maix.close()
        if arm_cap is not None:
            arm_cap.release()
        if qr_worker is not None:
            qr_worker.stop()
        if uart is not None:
            uart.close()
        if wifi_srv is not None:
            wifi_srv.stop()
        print('[BRIDGE] Stopped cleanly.', flush=True)


if __name__ == '__main__':
    main()
