"""Side wide-angle USB camera QR scanner for CUMT 12-digit task codes (Python 3.6+).

Designed for a side-mounted wide-angle USB camera plugged directly into Jetson:
  - Uses MJPG 640x480 capture to keep USB bus bandwidth low alongside MaixCAM USB NCM.
  - Multi-pass decoding (raw gray -> CLAHE center ROI -> adaptive threshold + optional pyzbar)
    to handle wide-angle distortion, distance, and gym glare.
  - Validates CUMT 4x3 permutation format 'XXX+XXX+XXX+XXX' and locks after 2 consistent hits.
"""
import os
import struct
import threading
import time
import cv2
import numpy as np

try:
    import fcntl
except ImportError:
    fcntl = None

from uart_cumt import parse_cumt_qr, parse_legacy_qr

try:
    from pyzbar import pyzbar as _pyzbar
except ImportError:
    _pyzbar = None

_VIDIOC_S_CTRL = 0xC008561C
_CID_EXPOSURE_AUTO = 0x009A0901
_CID_EXPOSURE_ABS = 0x009A0902
_CID_GAIN = 0x00980913


def _apply_v4l2_exposure(target, manual_exposure=None, gain=None):
    """Apply optional V4L2 manual exposure/gain on Linux without needing v4l2-ctl."""
    if fcntl is None:
        return
    dev_path = '/dev/video%d' % target if isinstance(target, int) else str(target)
    if not dev_path.startswith('/dev/'):
        return
    try:
        fd = os.open(dev_path, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return
    try:
        def _set(cid, val):
            buf = bytearray(8)
            struct.pack_into('Ii', buf, 0, cid, int(val))
            try:
                fcntl.ioctl(fd, _VIDIOC_S_CTRL, buf)
            except OSError:
                pass

        if manual_exposure is not None and int(manual_exposure) > 0:
            _set(_CID_EXPOSURE_AUTO, 1)  # Manual mode
            _set(_CID_EXPOSURE_ABS, int(manual_exposure))
            if gain is not None and int(gain) > 0:
                _set(_CID_GAIN, int(gain))
        else:
            _set(_CID_EXPOSURE_AUTO, 3)  # Aperture priority / auto
    finally:
        try:
            os.close(fd)
        except OSError:
            pass


class WideAngleQrDecoder(object):
    """Multi-pass QR decoder robust to wide-angle distortion and glare."""

    def __init__(self, confirm_hits=2):
        self.detector = cv2.QRCodeDetector()
        self.clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
        self.confirm_hits = max(1, int(confirm_hits))
        self._last_candidate = None
        self._hits = 0
        self.locked_code = None
        self.locked_digits = None

    def reset_lock(self):
        self._last_candidate = None
        self._hits = 0
        self.locked_code = None
        self.locked_digits = None

    def _try_decode_image(self, gray):
        if _pyzbar is not None:
            symbols = _pyzbar.decode(gray)
            for sym in symbols:
                text = sym.data.decode('utf-8', errors='ignore').strip()
                if text:
                    pts = None
                    if sym.polygon:
                        pts = [[int(p.x), int(p.y)] for p in sym.polygon]
                    return text, pts
            # pyzbar is ~10x faster than OpenCV QRCodeDetector on ARM64; skip slow fallback
            return '', None
        data, bbox, _ = self.detector.detectAndDecode(gray)
        if data:
            pts = None
            if bbox is not None and len(bbox) > 0:
                pts = [[int(round(p[0])), int(round(p[1]))] for p in bbox[0]]
            return data.strip(), pts
        return '', None

    def decode_frame(self, frame_bgr):
        """Returns dict: {raw, valid, canonical, digits, locked_code, bbox, pass_used}."""
        h, w = frame_bgr.shape[:2]
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)

        # Pass 1: full grayscale frame (fast path)
        raw, bbox = self._try_decode_image(gray)
        pass_used = 1

        # Pass 2: center ROI (wide-angle edges have most distortion) + CLAHE contrast boost
        if not raw:
            x0, x1 = int(w * 0.12), int(w * 0.88)
            y0, y1 = int(h * 0.10), int(h * 0.90)
            roi = self.clahe.apply(gray[y0:y1, x0:x1])
            raw, roi_bbox = self._try_decode_image(roi)
            if raw:
                pass_used = 2
                if roi_bbox is not None:
                    bbox = [[p[0] + x0, p[1] + y0] for p in roi_bbox]

        # Pass 3: adaptive binary threshold on CLAHE ROI (handles harsh lighting / glare)
        if not raw:
            x0, x1 = int(w * 0.12), int(w * 0.88)
            y0, y1 = int(h * 0.10), int(h * 0.90)
            roi = self.clahe.apply(gray[y0:y1, x0:x1])
            bw = cv2.adaptiveThreshold(
                roi, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, 31, 8
            )
            raw, roi_bbox = self._try_decode_image(bw)
            if raw:
                pass_used = 3
                if roi_bbox is not None:
                    bbox = [[p[0] + x0, p[1] + y0] for p in roi_bbox]

        valid = False
        canonical = None
        digits = None
        if raw:
            parsed = parse_cumt_qr(raw)
            if parsed is None:
                parsed = parse_legacy_qr(raw)
            if parsed is not None:
                digits, canonical = parsed
                valid = True
                if canonical == self._last_candidate:
                    self._hits += 1
                else:
                    self._last_candidate = canonical
                    self._hits = 1
                if self._hits >= self.confirm_hits and self.locked_code is None:
                    self.locked_code = canonical
                    self.locked_digits = digits

        return {
            'raw': raw,
            'valid': valid,
            'canonical': canonical,
            'digits': digits,
            'locked_code': self.locked_code,
            'bbox': bbox,
            'pass_used': pass_used if raw else 0,
        }


class SideQrCameraWorker(object):
    """Background thread capturing from side wide-angle USB camera & running QR decode on demand.

    Supports string device paths (e.g. '/dev/cam_qr') with fallback index and automatic hot-plug
    reconnection so booting before the camera is ready never kills the vision service.
    """

    def __init__(self, device='/dev/cam_qr', fallback_index=0, width=640, height=480, fps=30,
                 confirm_hits=2, buffers=2, manual_exposure=None, gain=None):
        self.device = device
        self.fallback_index = fallback_index
        self.width = int(width)
        self.height = int(height)
        self.fps = int(fps)
        self.buffers = max(1, int(buffers))
        self.manual_exposure = manual_exposure
        self.gain = gain
        self.decoder = WideAngleQrDecoder(confirm_hits=confirm_hits)

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._decode_enabled = True
        self._latest_frame = None
        self._latest_result = {
            'raw': '', 'valid': False, 'canonical': None, 'digits': None,
            'locked_code': None, 'bbox': None, 'pass_used': 0,
        }
        self._latest_ts = 0.0
        self._fps = 0.0
        self._opened = False
        self._active_dev = None
        self._thread = None
        self._cap = None

    def set_decode_enabled(self, enabled):
        self._decode_enabled = bool(enabled)

    def update_exposure(self, manual_exposure=None, gain=None):
        self.manual_exposure = manual_exposure
        self.gain = gain
        if self._active_dev is not None:
            _apply_v4l2_exposure(self._active_dev, manual_exposure, gain)

    def reset_lock(self):
        with self._lock:
            self.decoder.reset_lock()
            self._latest_result['locked_code'] = None

    def _open_capture(self):
        candidates = []
        if isinstance(self.device, str):
            import os
            if self.device.isdigit():
                candidates.append(int(self.device))
            elif os.path.exists(self.device):
                candidates.append(self.device)
            if self.fallback_index is not None:
                candidates.append(int(self.fallback_index))
        else:
            candidates.append(self.device)

        for target in candidates:
            cap = cv2.VideoCapture(target)
            if cap is not None and cap.isOpened():
                # Request MJPG to minimize USB 2.0 bandwidth contention with MaixCAM NCM
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
                cap.set(cv2.CAP_PROP_FPS, self.fps)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, self.buffers)
                _apply_v4l2_exposure(target, self.manual_exposure, self.gain)
                self._cap = cap
                self._opened = True
                self._active_dev = target
                return True
            if cap is not None:
                cap.release()
        self._cap = None
        self._opened = False
        self._active_dev = None
        return False

    def start(self):
        opened = self._open_capture()
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name='SideQrCam', daemon=True)
        self._thread.start()
        return opened

    def _run(self):
        prev_t = time.monotonic()
        last_decode_t = 0.0
        fail_reads = 0
        while not self._stop.is_set():
            if self._cap is None:
                if not self._open_capture():
                    time.sleep(2.0)
                    continue
                fail_reads = 0
                prev_t = time.monotonic()

            ok, frame = self._cap.read()
            if not ok or frame is None:
                fail_reads += 1
                if fail_reads >= 25:
                    try:
                        self._cap.release()
                    except Exception:
                        pass
                    self._cap = None
                    self._opened = False
                    self._fps = 0.0
                    time.sleep(1.0)
                else:
                    time.sleep(0.03)
                continue

            fail_reads = 0
            now = time.monotonic()
            dt = now - prev_t
            if dt > 1e-3:
                self._fps = 0.8 * self._fps + 0.2 * (1.0 / dt)
            prev_t = now

            # Throttle heavy multi-pass QR decoding to ~6 Hz so preview & CPU stay smooth
            res = None
            if self._decode_enabled and (now - last_decode_t) >= 0.16:
                last_decode_t = now
                res = self.decoder.decode_frame(frame)

            with self._lock:
                self._latest_frame = frame
                self._latest_ts = time.time()
                if res is not None:
                    self._latest_result = res

    def snapshot(self):
        with self._lock:
            frame = None if self._latest_frame is None else self._latest_frame.copy()
            res = dict(self._latest_result)
            fps = self._fps
            ts = self._latest_ts
        return frame, res, fps, ts

    def is_opened(self):
        return self._opened

    def active_device(self):
        return self._active_dev

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._cap is not None:
            self._cap.release()
            self._cap = None
        self._opened = False
