"""Wi-Fi TCP live image + recognition overlay & telemetry server for PC debug_gui.py.

DEBUGGING ONLY! Disable with --no-wifi-stream (and turn off Jetson Wi-Fi) during
official CUMT competition runs per the no-wireless rule.

Wire protocol (both directions use 4-byte big-endian uint32 length prefix):
  Jetson -> PC: [len_json][JSON metadata] [len_jpeg][JPEG image bytes]
  PC -> Jetson: [len_json][JSON command]  (source / mode / quality / reset_qr)
"""
import json
import select
import socket
import struct
import threading
import time
import cv2
import numpy as np


COLOR_BGR = {
    'red': (60, 60, 240),
    'blue': (240, 150, 40),
    'green': (60, 220, 60),
}
CUMT_LABELS = {'red': 'R(1)', 'blue': 'B(2)', 'green': 'G(3)'}


def draw_arm_overlay(frame_bgr, detections, computed, target_u=160, target_v=120):
    img = frame_bgr.copy()
    h, w = img.shape[:2]

    # Target setpoint crosshair
    tu, tv = int(target_u), int(target_v)
    cv2.line(img, (tu - 14, tv), (tu + 14, tv), (0, 255, 128), 1)
    cv2.line(img, (tu, tv - 14), (tu, tv + 14), (0, 255, 128), 1)
    cv2.circle(img, (tu, tv), 8, (0, 255, 128), 1)

    # Color material centroids
    colors = (detections or {}).get('colors') or {}
    for cname, pt in colors.items():
        if pt is None or len(pt) != 2:
            continue
        x, y = int(pt[0]), int(pt[1])
        bgr = COLOR_BGR.get(cname, (0, 255, 255))
        cv2.circle(img, (x, y), 7, bgr, 2)
        cv2.circle(img, (x, y), 2, (255, 255, 255), -1)
        cv2.putText(img, '%s(%d,%d)' % (CUMT_LABELS.get(cname, cname), x, y),
                    (x + 8, max(14, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.42, bgr, 1)

    # 3 color rings + tilt line
    circles = (detections or {}).get('circles')
    if circles and len(circles) == 6:
        x1, y1, x2, y2, x3, y3 = [int(v) for v in circles]
        cv2.line(img, (x1, y1), (x3, y3), (0, 200, 255), 2)
        for idx, (cx, cy) in enumerate(((x1, y1), (x2, y2), (x3, y3)), 1):
            cv2.circle(img, (cx, cy), 14, (0, 220, 255), 2)
            cv2.circle(img, (cx, cy), 3, (0, 0, 255), -1)
            cv2.putText(img, 'Ring%d' % idx, (cx - 18, max(14, cy - 16)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 230, 255), 1)

    # White-tray RANSAC Yaw self-calibration overlay (unit 0x0A)
    wt = (detections or {}).get('white_tray')
    tcal = (computed or {}).get('tray_cal')
    if wt and wt.get('valid'):
        rb = wt.get('roi_box')
        if rb and len(rb) == 4:
            cv2.rectangle(img, (int(rb[0]), int(rb[1])), (int(rb[2]), int(rb[3])), (120, 120, 140), 1)
        wcx, wcy = int(round(float(wt['cx']))), int(round(float(wt['cy'])))
        wr = int(round(float(wt['r_px'])))
        cv2.circle(img, (wcx, wcy), wr, (0, 255, 0), 2)
        cv2.drawMarker(img, (wcx, wcy), (0, 255, 255), cv2.MARKER_CROSS, 10, 1)
        if tcal:
            ug, vg = int(round(float(tcal['u_grip']))), int(round(float(tcal['v_grip'])))
            cv2.drawMarker(img, (ug, vg), (255, 0, 255), cv2.MARKER_TILTED_CROSS, 10, 1)

    # Top HUD strip
    ex = (computed or {}).get('ex_px')
    ey = (computed or {}).get('ey_px')
    dy = (computed or {}).get('tilt_dy')
    if wt and wt.get('valid') and tcal:
        hud = 'TRAY dY=%+.2fdeg dR=%+.1fmm cov=%.0f' % (
            float(tcal['est_yaw_err_deg']), float(tcal['est_r_err_mm']), float(wt.get('coverage_deg', 0.0))
        )
    elif wt is not None and not wt.get('valid'):
        hud = 'TRAY_CAL: NO WHITE TRAY CIRCLE'
    else:
        hud = 'ARM'
        if ex is not None and ey is not None:
            hud += ' ex=%+d ey=%+d' % (int(ex), int(ey))
        if dy is not None:
            hud += ' dy=%+d' % int(dy)
    cv2.rectangle(img, (0, 0), (w, 20), (20, 20, 30), -1)
    cv2.putText(img, hud, (6, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 255, 230), 1)
    return img


def draw_qr_overlay(frame_bgr, qr_res):
    img = frame_bgr.copy()
    h, w = img.shape[:2]
    # Center ROI guide box (matches WideAngleQrDecoder Pass 2/3)
    cv2.rectangle(img, (int(w * 0.12), int(h * 0.10)),
                  (int(w * 0.88), int(h * 0.90)), (80, 140, 220), 1)

    qr_res = qr_res or {}
    bbox = qr_res.get('bbox')
    if bbox and len(bbox) >= 4:
        pts = np.array(bbox, dtype=np.int32).reshape((-1, 1, 2))
        col = (0, 255, 0) if qr_res.get('valid') else (0, 180, 255)
        cv2.polylines(img, [pts], True, col, 2)

    locked = qr_res.get('locked_code')
    raw = qr_res.get('raw') or ''
    cv2.rectangle(img, (0, 0), (w, 24), (20, 20, 30), -1)
    if locked:
        text = 'QR LOCKED: %s' % locked
        color = (80, 255, 120)
    elif raw:
        text = 'QR RAW: %s' % raw[:28]
        color = (0, 220, 255)
    else:
        text = 'SIDE WIDE-ANGLE QR: SCANNING...'
        color = (200, 200, 200)
    cv2.putText(img, text, (6, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.52, color, 1)
    return img


def compose_dual_frame(arm_img, qr_img):
    if arm_img is None and qr_img is None:
        return None
    if arm_img is None:
        return qr_img
    if qr_img is None:
        return arm_img
    target_h = 240
    a_w = int(round(arm_img.shape[1] * (float(target_h) / arm_img.shape[0])))
    q_w = int(round(qr_img.shape[1] * (float(target_h) / qr_img.shape[0])))
    a_r = cv2.resize(arm_img, (a_w, target_h))
    q_r = cv2.resize(qr_img, (q_w, target_h))
    return np.hstack([a_r, q_r])


class WifiStreamServer(object):
    """Non-blocking background TCP streamer sending latest JPEG + JSON to PC GUI."""

    def __init__(self, host='0.0.0.0', port=9200, max_fps=18.0, jpeg_quality=72, on_command=None):
        self.host = host
        self.port = int(port)
        self.min_interval = 1.0 / max(1.0, float(max_fps))
        self.jpeg_quality = max(30, min(95, int(jpeg_quality)))
        self.source = 'arm'  # 'arm' | 'qr' | 'dual'
        self.on_command = on_command

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._srv = None
        self._clients = []  # list of (sock, bytearray rx_buf)
        self._thread = None
        self._last_pub = 0.0
        self._pending_packet = None

    def start(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(4)
        srv.setblocking(False)
        self._srv = srv
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name='WifiStreamSrv', daemon=True)
        self._thread.start()

    def has_clients(self):
        with self._lock:
            return len(self._clients) > 0

    def publish(self, arm_frame, qr_frame, meta, detections, computed, qr_res, target_u=160, target_v=120):
        """Zero overhead when no PC viewer is connected."""
        if not self.has_clients():
            return
        now = time.monotonic()
        if (now - self._last_pub) < self.min_interval:
            return
        self._last_pub = now

        src = self.source
        if src == 'arm':
            canvas = draw_arm_overlay(arm_frame, detections, computed, target_u, target_v) if arm_frame is not None else None
        elif src == 'qr':
            canvas = draw_qr_overlay(qr_frame, qr_res) if qr_frame is not None else None
            if canvas is not None and canvas.shape[1] > 480:
                new_h = int(round(canvas.shape[0] * (480.0 / canvas.shape[1])))
                canvas = cv2.resize(canvas, (480, new_h), interpolation=cv2.INTER_AREA)
        else:
            a = draw_arm_overlay(arm_frame, detections, computed, target_u, target_v) if arm_frame is not None else None
            q = draw_qr_overlay(qr_frame, qr_res) if qr_frame is not None else None
            canvas = compose_dual_frame(a, q)

        if canvas is None:
            canvas = np.zeros((240, 320, 3), dtype=np.uint8)
            cv2.putText(canvas, 'NO CAMERA (%s)' % src.upper(), (40, 125),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (180, 180, 255), 2)

        ok, enc = cv2.imencode('.jpg', canvas, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
        if not ok:
            return
        jpeg_bytes = enc.tobytes()

        payload_meta = dict(meta)
        payload_meta['kind'] = 'stream_frame'
        payload_meta['source'] = src
        payload_meta['width'] = int(canvas.shape[1])
        payload_meta['height'] = int(canvas.shape[0])
        payload_meta['jpeg_bytes'] = len(jpeg_bytes)
        payload_meta['detections'] = detections
        payload_meta['computed'] = computed
        payload_meta['qr'] = qr_res

        json_bytes = json.dumps(payload_meta, ensure_ascii=True).encode('utf-8')
        wire = (struct.pack('!I', len(json_bytes)) + json_bytes +
                struct.pack('!I', len(jpeg_bytes)) + jpeg_bytes)
        with self._lock:
            self._pending_packet = wire

    def _handle_client_rx(self, sock, rx_buf):
        try:
            chunk = sock.recv(4096)
        except BlockingIOError:
            return True
        except OSError:
            return False
        if not chunk:
            return False
        rx_buf.extend(chunk)
        while len(rx_buf) >= 4:
            msg_len, = struct.unpack('!I', bytes(rx_buf[:4]))
            if msg_len == 0 or msg_len > 65536:
                return False
            if len(rx_buf) < 4 + msg_len:
                break
            raw = bytes(rx_buf[4:4 + msg_len])
            del rx_buf[:4 + msg_len]
            try:
                cmd = json.loads(raw.decode('utf-8'))
            except Exception:
                continue
            cname = cmd.get('cmd')
            if cname == 'source' and cmd.get('value') in ('arm', 'qr', 'dual'):
                self.source = cmd['value']
            elif cname == 'quality':
                try:
                    self.jpeg_quality = max(30, min(95, int(cmd['value'])))
                except Exception:
                    pass
            elif self.on_command is not None:
                self.on_command(cmd)
        return True

    def _loop(self):
        while not self._stop.is_set():
            rlist = [self._srv]
            with self._lock:
                clients_copy = list(self._clients)
            for sock, _ in clients_copy:
                rlist.append(sock)

            try:
                ready_r, _, _ = select.select(rlist, [], [], 0.005)
            except OSError:
                time.sleep(0.01)
                continue

            for sock in ready_r:
                if sock is self._srv:
                    try:
                        conn, _ = self._srv.accept()
                        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                        conn.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
                        conn.setblocking(False)
                        with self._lock:
                            self._clients.append((conn, bytearray()))
                    except OSError:
                        pass
                else:
                    alive = True
                    for item in clients_copy:
                        if item[0] is sock:
                            alive = self._handle_client_rx(item[0], item[1])
                            break
                    if not alive:
                        self._drop_client(sock)

            with self._lock:
                pkt = self._pending_packet
                self._pending_packet = None
                clients_copy = list(self._clients)

            if pkt is not None and clients_copy:
                for sock, _ in clients_copy:
                    try:
                        sock.setblocking(True)
                        # Tolerate 100-500ms Wi-Fi host jitter without dropping client
                        sock.settimeout(3.0)
                        sock.sendall(pkt)
                        sock.setblocking(False)
                    except OSError:
                        self._drop_client(sock)

    def _drop_client(self, sock):
        with self._lock:
            self._clients = [(s, b) for (s, b) in self._clients if s is not sock]
        try:
            sock.close()
        except OSError:
            pass

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
        with self._lock:
            for sock, _ in self._clients:
                try:
                    sock.close()
                except OSError:
                    pass
            self._clients = []
        if self._srv is not None:
            try:
                self._srv.close()
            except OSError:
                pass
            self._srv = None
