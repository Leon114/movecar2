"""Installed MaixCAM app: wait for PC, stream, release camera, wait again."""
import fcntl
import gc
import json
from pathlib import Path
import signal
import socket
import struct
import time
from types import SimpleNamespace
from maix import app, display, image, touchscreen
from app_transport import AppExit, PollingSocket
from app_args import parse_app_args
from device_server import serve_connection


def wifi_ip():
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            return socket.inet_ntoa(fcntl.ioctl(sock, 0x8915,
                                   struct.pack('256s', b'wlan0'))[20:24])
    except OSError:
        return 'Connect Wi-Fi in Settings'


class Panel:
    def __init__(self, port, status_file=None, snapshots=None, uart_enabled=False):
        self.disp = display.Display()
        self.touch = touchscreen.TouchScreen()
        self.port, self.status_file, self.snapshots = port, status_file, snapshots
        self.uart_enabled = uart_enabled
        self.state, self.detail, self.frames = 'waiting', 'PC: press Start', 0
        self.sessions, self.last_render, self.last_ip = 0, 0, ''
        self.exit_requested = False
        self.saved_states = set()
        self.render(force=True)
        self.save_status()

    def set_state(self, state, detail=None):
        self.state = state
        if detail is not None:
            self.detail = detail
        elif state == 'waiting':
            self.detail = 'PC: press Start'
        if state == 'stopping':
            try:
                self.render(force=True)
            finally:
                # Release the display's MMF reference before the camera's.
                # Otherwise the SDK keeps sensor VI running while idle.
                self.release_display()
        else:
            self.render(force=True)
        self.save_status()

    def save_status(self):
        if self.status_file:
            self.status_file.write_text(json.dumps({'state': self.state, 'frames': self.frames,
                                        'sessions': self.sessions,
                                        'camera_active': self.state in ('starting', 'streaming'),
                                        'wifi_ip': wifi_ip()}))

    def render(self, force=False):
        now = time.monotonic()
        if not force and now - self.last_render < 0.5:
            return
        self.last_render = now
        if self.disp is None:
            self.disp = display.Display()
        w, h = self.disp.width(), self.disp.height()
        canvas = image.Image(w, h)
        canvas.draw_rect(0, 0, w, h, image.COLOR_BLACK, thickness=-1)
        canvas.draw_string(24, 24, 'PC VISION', image.COLOR_WHITE, scale=2.4)
        canvas.draw_string(24, 80, self.state.upper(), image.COLOR_GREEN, scale=2)
        canvas.draw_string(24, 128, wifi_ip(), image.COLOR_WHITE, scale=1.5)
        canvas.draw_string(24, 162, 'Port %d | UART %s' % (self.port, 'ON' if self.uart_enabled else 'OFF'),
                           image.COLOR_WHITE, scale=1)
        canvas.draw_string(24, 202, self.detail[:44], image.COLOR_WHITE, scale=1.3)
        canvas.draw_string(24, 240, 'Frames: %d   Sessions: %d' % (self.frames, self.sessions),
                           image.COLOR_WHITE, scale=1.3)
        canvas.draw_string(24, h - 64, 'PC Start / Stop', image.COLOR_WHITE, scale=1.2)
        canvas.draw_string(24, h - 36, 'FUNC key: exit', image.COLOR_WHITE, scale=1)
        canvas.draw_rect(w - 140, h - 66, 116, 50, image.COLOR_WHITE, thickness=2)
        canvas.draw_string(w - 115, h - 52, 'EXIT', image.COLOR_WHITE, scale=1.5)
        self.disp.show(canvas)
        if self.snapshots and self.state not in self.saved_states:
            self.snapshots.mkdir(parents=True, exist_ok=True)
            (self.snapshots / (self.state + '.jpg')).write_bytes(canvas.to_jpeg().to_bytes())
            self.saved_states.add(self.state)

    def tick(self, render=True):
        if app.need_exit() or self.exit_requested:
            return False
        if self.touch.available():
            x, y, pressed = self.touch.read()
            if pressed and x >= self.disp.width() - 140 and y >= self.disp.height() - 66:
                self.exit_requested = True
                return False
        if render:
            self.render()
        return True

    def frame_done(self, result, ack, frames):
        self.frames = frames
        center = result.get('detections', {}).get('colors', {}).get('green')
        self.detail = 'Green %s | %.1f ms' % (center, ack['device_cycle_ms'])
        if not self.tick():
            raise AppExit()

    def close(self):
        try:
            self.touch.close()
        finally:
            self.release_display()

    def release_display(self):
        if self.disp is not None:
            try:
                self.disp.close()
            finally:
                self.disp = None


def main():
    config = json.loads(Path(__file__).with_name('config.json').read_text())
    parsed = parse_app_args(config)
    print('APP_LAUNCH ignored_empty_parameters=%d' % parsed.launcher_empty_args, flush=True)
    args = SimpleNamespace(**dict(config, bind=parsed.bind, port=parsed.port))
    panel = Panel(args.port, parsed.status_file, parsed.snapshots, bool(args.uart_device))

    def request_exit(signum, frame):
        panel.exit_requested = True
    signal.signal(signal.SIGTERM, request_exit)
    signal.signal(signal.SIGHUP, request_exit)
    try:
        with open('/tmp/maixcam_pc_offload_app.lock', 'a') as lock, socket.socket() as server:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind((args.bind, args.port))
            server.listen(1)
            server.settimeout(0.2)
            print('APP_READY port=%d waiting_without_camera' % args.port, flush=True)
            while panel.tick():
                try:
                    conn, peer = server.accept()
                except socket.timeout:
                    continue
                panel.sessions += 1
                panel.frames = 0
                print('APP_SESSION_START peer=%s' % (peer,), flush=True)
                try:
                    with conn:
                        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                        # Poll exit controls during I/O, but redraw only after
                        # the result is acknowledged (frame_done), not while
                        # this frame's image/coordinates are in flight.
                        serve_connection(PollingSocket(conn, lambda: panel.tick(render=False)), args,
                                         on_state=panel.set_state, on_frame=panel.frame_done)
                except AppExit:
                    break
                except (OSError, EOFError, ValueError, RuntimeError, KeyError) as exc:
                    print('APP_SESSION_ERROR ' + repr(exc), flush=True)
                    panel.detail = 'Connection ended; ready again'
                finally:
                    gc.collect()
                    panel.set_state('waiting')
                    print('APP_WAITING camera_released', flush=True)
    finally:
        try:
            panel.set_state('exiting', 'Returning to menu')
        finally:
            panel.close()


if __name__ == '__main__':
    main()
