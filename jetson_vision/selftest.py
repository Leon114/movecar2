"""On-device compatibility checks. All input frames here are generated test data."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent / 'maixcam_pc'))
sys.path.insert(0, str(Path(__file__).resolve().parent / 'maixcam_pc' / '.packages'))
import os
os.environ.setdefault('OPENBLAS_CORETYPE', 'ARMV8')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import argparse
import json
import socket
import tempfile
import threading
import time
from unittest.mock import patch
import cv2
import numpy as np
from compat import perf_counter_ns
from pc_client import Vision, EXPECTED_HASH
from pc_controller import Controller
from preview_channel import PreviewChannel, detection_targets
from protocol import receive_json, send_json, send_json_and_bytes
from result_storage import SessionLease, prune_sessions


def color_frame():
    image = np.zeros((240, 320, 3), dtype=np.uint8)
    for x, color in ((15, (0, 0, 255)), (115, (0, 255, 0)), (215, (255, 0, 0))):
        cv2.rectangle(image, (x, 75), (x + 60, 165), color, -1)
    return image


def wait_for(predicate, timeout=15):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.02)
    raise AssertionError('Timed out waiting for test condition')


class SimulatedCamera:
    """Same framing and return ACK contract as MaixCAM; no camera is emulated optically."""
    def __init__(self, wire_format='jpeg'):
        self.wire_format = wire_format
        self.server = socket.socket()
        self.server.bind(('127.0.0.1', 0))
        self.port = self.server.getsockname()[1]
        self.server.listen(1)
        self.server.settimeout(15)
        self.error = None
        self.results = 0
        self.stopped = False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        try:
            jpeg = cv2.imencode('.jpg', color_frame(), [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()
            if self.wire_format == 'nv21':
                flat = cv2.cvtColor(color_frame(), cv2.COLOR_BGR2YUV_I420).reshape(-1)
                count = 320*240
                vu = np.column_stack((flat[count+count//4:],flat[count:count+count//4])).reshape(-1)
                jpeg = np.concatenate((flat[:count],vu)).tobytes()
            conn, _ = self.server.accept()
            with conn:
                conn.settimeout(10)
                config = receive_json(conn)
                assert config['width'] == 320 and config['height'] == 240
                assert config['frames'] == 0
                send_json(conn, {'kind': 'ready', 'supports_stop': True,
                                 'wire_format':self.wire_format,'uart': {'enabled': False}})
                for seq in range(300):
                    began = time.perf_counter()
                    send_json_and_bytes(conn, {'kind': 'frame', 'seq': seq, 'jpeg_bytes': len(jpeg),
                                             'wire_format': self.wire_format}, jpeg)
                    result = receive_json(conn)
                    assert result['kind'] == 'result' and result['seq'] == seq
                    for color, expected in (('red', [45, 120]), ('green', [145, 120]), ('blue', [245, 120])):
                        center = result['detections']['colors'][color]
                        assert center is not None and max(abs(a-b) for a,b in zip(center, expected)) <= 2
                    self.results += 1
                    self.stopped = result.get('stop') is True
                    send_json(conn, {'kind': 'ack', 'seq': seq, 'result_received': True,
                                     'device_cycle_ms': (time.perf_counter()-began)*1000,
                                     'session_stopped': self.stopped})
                    if self.stopped:
                        break
                    time.sleep(0.005)
                assert self.stopped, 'Worker did not request graceful stop'
        except BaseException as exc:
            self.error = repr(exc)
        finally:
            self.server.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--screenshot', type=Path)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    report = {'input': 'generated test data; no live-camera or wireless latency measurement',
              'python': sys.version.split()[0], 'opencv': cv2.__version__,
              'numpy': np.__version__, 'upstream_sha256': EXPECTED_HASH}
    vision = Vision()
    image = color_frame()
    found = vision.analyze(image, 'colors')['detections']['colors']
    assert found == {'red': [45,120], 'green': [145,120], 'blue': [245,120]}, found
    report['three_color_algorithm'] = found
    assert vision.analyze(np.zeros_like(image), 'green')['detections']['colors']['green'] is None
    candidates = np.array([[[240,100,25],[60,110,25],[150,120,25]]],dtype=np.float32)
    with patch.object(cv2, 'HoughCircles', return_value=candidates):
        assert vision.analyze(image, 'circles')['detections']['circles'] == [60,110,150,120,240,100]
    report['ring_order_contract'] = 'passed with injected candidates; physical rings not tested'
    assert vision.analyze(np.zeros_like(image), 'circles')['detections']['circles'] is None
    report['real_hough_gradient_alt_blank_frame'] = 'passed'
    report['qr_blank'] = vision.analyze(np.zeros_like(image), 'qr')['detections']['qr']['data']
    with tempfile.TemporaryDirectory(prefix='jetson-vision-check-') as folder:
        camera = SimulatedCamera()
        controller = Controller(output_root=Path(folder)/'runs', save_details=False, camera_port=camera.port)
        controller.start('127.0.0.1', mode='colors')
        try:
            wait_for(lambda: controller.latest is not None or controller.state == 'error')
            assert controller.state != 'error', controller.message
            wait_for(lambda: controller.latest['seq'] >= 15)
            packet = controller.read_preview()
            assert packet is not None and len(packet.targets) == 3
            assert len(packet.rgb) == packet.width * packet.height * 3
            controller.set_preview_enabled(False)
            controller.set_preview_enabled(True)
            controller.stop()
            wait_for(lambda: not controller.active)
            camera.thread.join(3)
            assert camera.error is None, camera.error
            assert controller.state == 'idle', controller.message
            assert controller.summary['result_acks'] == camera.results
            assert controller.summary['save_mode'] == 'summary'
            assert json.loads((controller.output/'results.json').read_text())['frames'] == []
            report['loopback_decode_detect_feedback_preview_stop'] = {'result_acks': camera.results, 'passed': True}
        finally:
            controller.stop()
        raw_camera = SimulatedCamera('nv21')
        raw_control = Controller(output_root=Path(folder)/'raw_runs',save_details=False,
                                 camera_port=raw_camera.port,wire_format='nv21')
        raw_control.start('127.0.0.1',mode='colors')
        try:
            wait_for(lambda: raw_control.latest is not None or raw_control.state=='error')
            assert raw_control.state != 'error', raw_control.message
            wait_for(lambda: raw_control.latest['seq'] >= 15)
            packet = raw_control.read_preview()
            assert packet is not None and len(packet.targets)==3
            raw_control.stop()
            wait_for(lambda: not raw_control.active)
            raw_camera.thread.join(3)
            assert raw_camera.error is None, raw_camera.error
            assert raw_control.state=='idle',raw_control.message
            report['nv21_decode_color_channels_feedback_preview_stop'] = {'passed':True,'acks':raw_camera.results}
        finally:
            raw_control.stop()
        records = Path(folder)/'prune'
        for index in range(5):
            run = records/('20261129_12000%d_abcdef' % index)
            run.mkdir(parents=True)
            (run/'results.json').write_text('{}')
        active = records/'20261129_110000_123456'
        active.mkdir()
        lease = SessionLease(active)
        try:
            removed = prune_sessions(records, 3)
            assert len(removed) == 2 and active.exists()
        finally:
            lease.close()
        report['summary_retention_and_active_lock'] = 'passed'
    if args.gui:
        import tkinter as tk
        from pc_switch import Switch
        from types import SimpleNamespace
        channel = PreviewChannel()
        root = tk.Tk()
        control = SimpleNamespace(save_details=False, active=True, state='running',
                                  message='测试图：红绿蓝目标（非相机画面）',
                                  latest={'result':{'detections':{'colors':found}},
                                          'display_fps':30, 'display_latency_ms':0},
                                  read_preview=lambda after: channel.read(after),
                                  stop=lambda: None)
        try:
            gui = Switch(root, control)
            root.title('Jetson 视觉识别 · 部署自检（测试图）')
            channel.publish(cv2.cvtColor(image,cv2.COLOR_BGR2RGB).tobytes(),320,240,0,
                            found['green'],perf_counter_ns(),targets=detection_targets({'colors':found}))
            root.update()
            gui.refresh_preview()
            gui.refresh()
            root.update()
            labels = [gui.canvas.itemcget(i,'text') for i in gui.canvas.find_withtag('marker')
                      if gui.canvas.type(i)=='text']
            assert len(labels) == 3, labels
            if args.screenshot:
                import gi
                gi.require_version('Gdk','3.0')
                gi.require_version('GdkX11','3.0')
                from gi.repository import Gdk, GdkX11
                window = GdkX11.X11Window.foreign_new_for_display(Gdk.Display.get_default(),root.winfo_id())
                pixbuf = Gdk.pixbuf_get_from_window(window,0,0,root.winfo_width(),root.winfo_height())
                assert pixbuf is not None
                pixbuf.savev(str(args.screenshot),'png',[],[])
            report['native_gui_with_live_coordinate_annotations'] = 'passed on generated test frame'
        finally:
            for callback in root.tk.call('after','info'):
                root.after_cancel(callback)
            root.destroy()
            channel.close()
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__ == '__main__':
    main()
