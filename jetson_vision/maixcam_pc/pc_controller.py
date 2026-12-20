"""PC start/stop control. Idle controller has no socket and no OpenCV import."""
from collections import deque
from datetime import datetime, timedelta, timezone
import ipaddress
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import uuid
from preview_channel import PreviewChannel
from result_storage import prune_sessions
from compat import unlink_if_exists


class Controller:
    def __init__(self, output_root=None, history_limit=300, save_details=None, camera_port=9100, wire_format=None, opencv_threads=2):
        self.root = Path(__file__).resolve().parent
        self.output_root = Path(output_root) if output_root else self.root / 'results_pc_switch'
        # Explicit test output folders retain diagnostic evidence; daily UI defaults to summary only.
        self.save_details = (output_root is not None) if save_details is None else bool(save_details)
        self.retain_sessions = 3 if output_root is None else None
        if not 1 <= history_limit <= 10000:
            raise ValueError('Invalid history limit')
        self.history_limit = history_limit
        self.camera_port = camera_port
        self.wire_format = wire_format
        self.opencv_threads = opencv_threads
        self.process = None
        self.state, self.message = 'idle', '先在相机屏幕启动“电脑协同视觉”应用。'
        self.latest, self.summary, self.ready = None, None, None
        self.output = self.stop_file = None
        self._reader_done = threading.Event()
        self._reader_done.set()
        self.preview_enabled = True
        self._preview = None
        self._last_preview = None
        self._preview_lock = threading.Lock()

    @property
    def active(self):
        return self.process is not None and (self.process.poll() is None or not self._reader_done.is_set())

    def start(self, host, source='', mode='green', preview=None, save_details=None):
        if self.active:
            raise RuntimeError('识别已经运行，请先停止。')
        ipaddress.IPv4Address(host)
        if source:
            ipaddress.IPv4Address(source)
        if mode not in ('green', 'colors', 'circles', 'colors_circles', 'qr', 'all'):
            raise ValueError('Unsupported detection mode')
        if save_details is not None:
            self.save_details = bool(save_details)
        cleanup_pending = False
        if self.retain_sessions is not None:
            try:
                prune_sessions(self.output_root, self.retain_sessions)
            except OSError:
                cleanup_pending = True
        if preview is not None:
            self.preview_enabled = bool(preview)
        with self._preview_lock:
            if self._preview is not None:
                self._preview.close()
            self._preview = PreviewChannel(enabled=self.preview_enabled)
            self._last_preview = None
        stamp = datetime.now(timezone(timedelta(hours=8))).strftime('%Y%m%d_%H%M%S')
        self.output = self.output_root / (stamp + '_' + uuid.uuid4().hex[:6])
        self.output.mkdir(parents=True)
        self.stop_file = self.output / 'stop.request'
        wire_format = self.wire_format or ('nv21' if host in ('10.184.132.1','10.184.133.1') else 'jpeg')
        command = [sys.executable, '-u', str(self.root / 'pc_client.py'), '--host', host,
                   '--port', str(self.camera_port),
                   '--frames', '0', '--history-limit', str(self.history_limit), '--mode', mode,
                   '--threads', str(self.opencv_threads), '--wire-format', wire_format,
                   '--stop-file', str(self.stop_file), '--output', str(self.output)]
        command += ['--camera-fps', '60', '--camera-buffers', '1', '--capture-format', 'yuv',
                    '--quality', '80', '--coalesce-frames']
        command += ['--preview-memory', self._preview.name]
        command += ['--save-mode', 'full' if self.save_details else 'summary']
        if source:
            command += ['--bind', source]
        environment = dict(os.environ, PYTHONUTF8='1')
        self.state, self.message = 'connecting', '正在连接相机、启动采集……'
        if cleanup_pending:
            self.message += ' 部分历史记录暂无法清理，结束时重试。'
        self.latest = self.summary = self.ready = None
        self._reader_done.clear()
        try:
            self.process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                            universal_newlines=True, encoding='utf-8', errors='replace', env=environment,
                                            creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        except OSError:
            self._release_preview()
            self._reader_done.set()
            self.state = 'error'
            raise
        threading.Thread(target=self._read, args=(self.process, self.output, self.stop_file),
                         daemon=True).start()
        return self.output

    def _read(self, process, output, stop_file):
        try:
            self._read_process(process, output, stop_file)
        except Exception as exc:
            if self.process is process:
                self.state, self.message = 'error', str(exc)
        finally:
            try:
                self._release_preview()
                if self.retain_sessions is not None:
                    try:
                        prune_sessions(self.output_root, self.retain_sessions)
                    except OSError as exc:
                        self.message += ' 历史清理失败：' + str(exc)
            finally:
                self._reader_done.set()

    def set_preview_enabled(self, enabled):
        self.preview_enabled = bool(enabled)
        with self._preview_lock:
            if self._preview is not None:
                self._preview.enabled = self.preview_enabled

    def read_preview(self, after_generation=0):
        with self._preview_lock:
            if self._preview is not None:
                frame = self._preview.read(after_generation)
                if frame is not None:
                    self._last_preview = frame
                    return frame
            frame = self._last_preview
            return frame if frame and frame.generation != after_generation else None

    def _release_preview(self):
        with self._preview_lock:
            if self._preview is not None:
                frame = self._preview.read()
                if frame is not None:
                    self._last_preview = frame
                self._preview.close()
                self._preview = None

    def _read_process(self, process, output, stop_file):
        recent, times, cycles = deque(maxlen=100 if self.save_details else 20), deque(maxlen=60), deque(maxlen=60)
        for line in process.stdout:
            if self.save_details or not line.startswith('{'):
                recent.append(line)
            try:
                if line.startswith('PC_CONNECTED '):
                    self.ready = json.loads(line[len('PC_CONNECTED '):])
                    if self.state != 'stopping':
                        self.state, self.message = 'running', '识别运行中。'
                elif line.startswith('{'):
                    row = json.loads(line)
                    times.append(time.monotonic())
                    cycles.append(row.get('pc_wait_frame_ack_ms', row['device_cycle_ms']))
                    row['display_fps'] = ((len(times) - 1) / (times[-1] - times[0])
                                          if len(times) > 1 else 0)
                    row['display_latency_ms'] = sum(cycles) / len(cycles)
                    self.latest = row
                elif line.startswith('PC_TEST_DONE '):
                    self.summary = json.loads(line[len('PC_TEST_DONE '):])
                elif line.strip() and not line.startswith('PC_SESSION_STOPPED'):
                    self.message = line.strip()[-300:]
            except (ValueError, KeyError):
                self.message = line.strip()[-300:]
        process.stdout.close()
        code = process.wait()
        if self.save_details or code != 0:
            (output / 'pc.log').write_text(''.join(recent), encoding='utf-8')
        unlink_if_exists(stop_file)
        if self.process is process:
            if code == 0:
                self.state, self.message = 'idle', '已停止，相机回到等待状态；可再次开始。'
            else:
                self.state = 'error'
                self.message = '连接已结束：' + self.message[-220:]

    def stop(self):
        if not self.active or self.process.poll() is not None:
            return
        process, stop_file = self.process, self.stop_file
        self.state, self.message = 'stopping', '正在完成当前帧并释放摄像头……'
        stop_file.write_text('stop', encoding='ascii')

        def fallback():
            # Also lets Close work during connection/initialization failure.
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                if process.poll() is None:
                    process.terminate()  # This controller's own PC worker only.
        threading.Thread(target=fallback, daemon=True).start()
