"""Receive JPEG, execute XAUT upstream vision functions on PC, return JSON results.
Upstream author: 西安理工大学工程训练中心开源团队; CC BY-NC-SA 4.0.
Source: https://gitee.com/pinksakura/Logistics_Vehicle_F407_V2
"""
import sys
import os
os.environ.setdefault('OPENBLAS_CORETYPE', 'ARMV8')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent / '.packages'))
import argparse
import ast
import contextlib
from collections import deque
import hashlib
import io
import json
import socket
import time
import cv2
import numpy as np
from compat import perf_counter_ns
from protocol import receive_json, receive_bytes, send_json
from uart_packet import encode_center

SOURCE = Path(__file__).resolve().parents[1] / 'maixcam_upstream_test' / 'TransportCAR_OSS_1.0.py'
EXPECTED_HASH = '5aacbed3906bd8e5ef455ea9f940ce85425fa2a3872f0fd8fbec9dd7d5499976'

class CvProxy:
    def __getattr__(self, name):
        return getattr(cv2, name)
    def imshow(self, *args):
        pass

def load_upstream():
    data = SOURCE.read_bytes()
    if hashlib.sha256(data).hexdigest() != EXPECTED_HASH:
        raise RuntimeError('Upstream source differs from recorded SHA256')
    tree = ast.parse(data.decode('utf-8-sig'), filename=str(SOURCE))
    selected = []
    for node in tree.body:
        # Kalman initialization assignments before UART variables.
        if isinstance(node, ast.Assign) and node.lineno < 100:
            selected.append(node)
        if isinstance(node, ast.FunctionDef) and node.name != 'uart_process':
            selected.append(node)
    if not hasattr(np, 'int0'):
        np.int0 = np.intp
    namespace = {'cv2': CvProxy(), 'np': np, '__name__': 'xaut_vision'}
    module = ast.Module(body=selected)
    if 'type_ignores' in ast.Module._fields:
        module.type_ignores = []
    exec(compile(module, str(SOURCE), 'exec'), namespace)
    return namespace

class Vision:
    def __init__(self):
        self.namespace = load_upstream()
        self.qr = cv2.QRCodeDetector()

    def analyze(self, frame, mode='all'):
        result = {'detections': {}, 'errors': {}}
        with contextlib.redirect_stdout(io.StringIO()):
            if mode in ('all', 'colors', 'green', 'colors_circles'):
                colors = {}
                for color in (('green',) if mode == 'green' else ('red', 'green', 'blue')):
                    # Upstream draws on global img0. Separate copies prevent colors interfering.
                    working = frame.copy()
                    self.namespace['img0'] = working
                    try:
                        value = self.namespace['color_blocks_position_WL'](working, color, 2000)
                        colors[color] = list(map(int, value)) if value is not None else None
                    except ValueError as exc:
                        colors[color] = None
                        result['errors'][color] = str(exc)
                result['detections']['colors'] = colors
            if mode in ('all', 'circles', 'colors_circles'):
                value = self.namespace['color_circle_position'](frame.copy())
                result['detections']['circles'] = list(map(int, value)) if value is not None else None
            if mode in ('all', 'qr'):
                data, bbox, _ = self.qr.detectAndDecode(frame)
                result['detections']['qr'] = {'data': data, 'bbox': bbox.tolist() if bbox is not None else None}
        return result

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', required=True)
    parser.add_argument('--bind', help='Use this local IPv4 address for the connection')
    parser.add_argument('--port', type=int, default=9100)
    parser.add_argument('--width', type=int, default=320)
    parser.add_argument('--height', type=int, default=240)
    parser.add_argument('--frames', type=int, default=30)
    parser.add_argument('--stop-file', type=Path, help='Gracefully stop after the current result')
    parser.add_argument('--history-limit', type=int, default=300,
                        help='Recorded latency window for continuous sessions')
    parser.add_argument('--quality', type=int, default=80)
    parser.add_argument('--camera-buffers', type=int, choices=[1, 2, 3], default=3)
    parser.add_argument('--camera-fps', type=int, choices=[30, 60], default=30)
    parser.add_argument('--capture-format', choices=['rgb', 'yuv'], default='rgb')
    parser.add_argument('--wire-format', choices=['jpeg', 'nv21'], default='jpeg')
    parser.add_argument('--coalesce-frames', action='store_true')
    parser.add_argument('--threads', type=int, default=1)
    parser.add_argument('--mode', choices=['all', 'colors', 'green', 'circles', 'colors_circles', 'qr', 'capture'], default='all')
    parser.add_argument('--show', action='store_true')
    parser.add_argument('--preview-memory', help='Local latest-frame shared memory, created by PC window')
    parser.add_argument('--save-mode', choices=['full', 'summary'], default='summary',
                        help='summary saves metrics only; full additionally saves samples and frame history')
    parser.add_argument('--output', type=Path, default=Path(__file__).parent / 'results')
    args = parser.parse_args()
    if args.show:
        parser.error('Use launch.sh for the real-time preview in this Jetson build')
    if args.wire_format == 'nv21' and args.capture_format != 'yuv':
        parser.error('NV21 wire format requires YUV capture')
    if not 0 <= args.frames <= 10000 or args.history_limit < 1:
        parser.error('frames must be 0..10000 and history-limit must be positive')
    cv2.setNumThreads(args.threads)
    cv2.ocl.setUseOpenCL(False)
    args.output.mkdir(parents=True, exist_ok=True)
    import atexit
    from result_storage import SessionLease
    lease = SessionLease(args.output)
    atexit.register(lease.close)
    vision = Vision()
    rows = deque(maxlen=args.history_limit) if args.frames == 0 else []
    total_frames = green_total = uart_total = uart_no_target = uart_echo_total = 0
    preview = None
    preview_frames = 0
    preview_total_ms = 0.0
    if args.preview_memory:
        import atexit
        from preview_channel import PreviewChannel, detection_targets
        preview = PreviewChannel(args.preview_memory)
        atexit.register(preview.close)
    source_address = (args.bind, 0) if args.bind else None
    with socket.create_connection((args.host, args.port), timeout=30, source_address=source_address) as conn:
        conn.settimeout(30)
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        send_json(conn, {'width': args.width, 'height': args.height, 'frames': args.frames,
                         'quality': args.quality, 'camera_buffers': args.camera_buffers,
                         'camera_fps': args.camera_fps, 'capture_format': args.capture_format,
                         'coalesce_frames': args.coalesce_frames, 'wire_format': args.wire_format})
        ready = receive_json(conn)
        if ready.get('kind') != 'ready':
            raise RuntimeError('Device did not initialize camera')
        if args.frames == 0 and not ready.get('supports_stop'):
            raise RuntimeError('Update the camera application before continuous mode')
        print('PC_CONNECTED', json.dumps(ready), flush=True)
        connection_info = {'pc_local_address': list(conn.getsockname()),
                           'pc_peer_address': list(conn.getpeername()),
                           'device_server_address': ready.get('server_address'),
                           'device_client_address': ready.get('client_address')}
        start = time.perf_counter()
        seq = 0
        while args.frames == 0 or seq < args.frames:
            cycle_wait_started_ns = perf_counter_ns()
            header = receive_json(conn)
            if header.get('seq') != seq or header.get('kind') != 'frame':
                raise RuntimeError('Frame sequence mismatch')
            jpeg = receive_bytes(conn)
            if len(jpeg) != header['jpeg_bytes']:
                raise RuntimeError('JPEG length mismatch')
            received_ns = perf_counter_ns()
            decode_start = time.perf_counter()
            wire_format = header.get('wire_format', 'jpeg')
            if wire_format == 'jpeg':
                frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
            elif wire_format == 'nv21':
                if len(jpeg) != args.width * args.height * 3 // 2:
                    raise RuntimeError('NV21 payload size mismatch')
                frame = cv2.cvtColor(np.frombuffer(jpeg, dtype=np.uint8).reshape(
                    args.height * 3 // 2, args.width), cv2.COLOR_YUV2BGR_NV21)
            else:
                raise RuntimeError('Unsupported wire format')
            if frame is None or frame.shape[:2] != (args.height, args.width):
                raise RuntimeError('Invalid decoded frame dimensions')
            decode_ms = (time.perf_counter() - decode_start) * 1000
            algorithm_start = time.perf_counter()
            result = vision.analyze(frame, args.mode)
            algorithm_ms = (time.perf_counter() - algorithm_start) * 1000
            stop_requested = bool(args.stop_file and args.stop_file.exists())
            feedback_started_ns = perf_counter_ns()
            send_json(conn, dict(result, kind='result', seq=seq, stop=stop_requested))
            ack = receive_json(conn)
            ack_received_ns = perf_counter_ns()
            if ack.get('seq') != seq or ack.get('result_received') is not True:
                raise RuntimeError('Result acknowledgement missing')
            row = dict(header, pc_decode_ms=decode_ms, pc_algorithm_ms=algorithm_ms,
                       device_cycle_ms=ack['device_cycle_ms'], result=result,
                       pc_ack_received_ns=ack_received_ns,
                       pc_wait_frame_ack_ms=(ack_received_ns-cycle_wait_started_ns)/1e6,
                       pc_feedback_ack_ms=(ack_received_ns-feedback_started_ns)/1e6)
            # Coordinate feedback is complete before optional local preview work.
            row['preview_enabled'] = bool(preview and preview.enabled)
            row['pc_preview_publish_ms'] = 0.0
            if row['preview_enabled']:
                preview_start = time.perf_counter()
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB).tobytes()
                center = result['detections'].get('colors', {}).get('green')
                if preview.publish(rgb, args.width, args.height, seq, center, received_ns,
                                   targets=detection_targets(result['detections'])):
                    row['pc_preview_publish_ms'] = (time.perf_counter() - preview_start) * 1000
                    preview_total_ms += row['pc_preview_publish_ms']
                    preview_frames += 1
            if ready.get('uart', {}).get('enabled'):
                uart = ack.get('uart', {})
                color = ready['uart']['color']
                center = result['detections'].get('colors', {}).get(color)
                if center is None:
                    if uart.get('status') != 'no_target' or uart.get('sent') is not False:
                        raise RuntimeError('No target must not forward stale coordinates')
                else:
                    expected = encode_center(color, center).hex()
                    if uart.get('sent') is not True or uart.get('packet_hex') != expected:
                        raise RuntimeError('UART packet does not match this frame coordinates')
                    if ready['uart']['echo_test'] and not uart.get('test_echo_verified'):
                        raise RuntimeError('Test receiver echo missing')
                row.update(uart=uart, device_uart_tx_cycle_ms=ack['device_uart_tx_cycle_ms'],
                           device_forward_cycle_ms=ack['device_forward_cycle_ms'])
                uart_total += bool(uart['sent'])
                uart_no_target += uart['status'] == 'no_target'
                uart_echo_total += bool(uart['test_echo_verified'])
            rows.append(row)
            total_frames += 1
            green_total += result['detections'].get('colors', {}).get('green') is not None
            print(json.dumps(row, ensure_ascii=False), flush=True)
            if args.save_mode == 'full' and (seq in (0, args.frames - 1) or ack.get('session_stopped')):
                ok, encoded = cv2.imencode('.jpg', frame)
                if not ok:
                    raise RuntimeError('Could not encode debug sample')
                # Python file I/O handles the project's Chinese Windows path.
                (args.output / ('frame_%03d.jpg' % seq)).write_bytes(encoded.tobytes())
            if args.show:
                cv2.imshow('MaixCAM -> PC', frame)
                cv2.waitKey(1)
            if ack.get('session_stopped'):
                print('PC_SESSION_STOPPED', flush=True)
                break
            seq += 1
        elapsed = time.perf_counter() - start
    if args.show:
        cv2.destroyAllWindows()
    if preview is not None:
        preview.close()
    cycles = np.asarray([r['device_cycle_ms'] for r in rows])
    stable_cycles = cycles[min(10, len(rows) - 1):]
    summary = {'frames': total_frames, 'result_acks': total_frames, 'elapsed_s': elapsed,
               'recorded_frames': len(rows), 'continuous': args.frames == 0,
               'stopped_by_request': ack.get('session_stopped') is True,
               'connection': connection_info,
               'camera_buffers': ready.get('camera_buffers'),
               'camera_fps_requested': ready.get('camera_fps_requested'),
               'capture_format': ready.get('capture_format'),
               'coalesce_frames': ready.get('coalesce_frames'),
               'wire_format': ready.get('wire_format', 'jpeg'),
               'jpeg_quality': args.quality,
               'pipeline_fps': total_frames / elapsed, 'resolution': [args.width, args.height],
               'mode': args.mode, 'opencv_threads': args.threads, 'opencv': cv2.__version__,
               'source_sha256': EXPECTED_HASH,
               'mean_decode_ms': float(np.mean([r['pc_decode_ms'] for r in rows])),
               'mean_algorithm_ms': float(np.mean([r['pc_algorithm_ms'] for r in rows])),
               'mean_device_cycle_ms': float(np.mean([r['device_cycle_ms'] for r in rows])),
               'median_device_cycle_ms': float(np.median(cycles)),
               'p95_device_cycle_ms': float(np.percentile(cycles, 95)),
               'max_device_cycle_ms': float(np.max(cycles)),
               'steady_mean_device_cycle_ms': float(np.mean(stable_cycles)),
               'steady_p95_device_cycle_ms': float(np.percentile(stable_cycles, 95)),
               'green_detected_frames': green_total,
               'preview_frames': preview_frames,
               'mean_preview_publish_ms': preview_total_ms / preview_frames if preview_frames else 0.0,
               'save_mode': args.save_mode, 'saved_frames': len(rows) if args.save_mode == 'full' else 0,
               'latency_note': 'device_cycle_ms: camera.read start to camera receiving the result. pc_wait_frame_ack_ms: Jetson starts waiting for frame to Jetson receiving camera ACK; includes coordinate feedback and ACK return, excludes preview rendering, sensor exposure and pre-existing queued-frame age.'}
    for metric in ('pc_wait_frame_ack_ms', 'pc_feedback_ack_ms'):
        values = [row[metric] for row in rows]
        summary['mean_' + metric] = float(np.mean(values))
        summary['p95_' + metric] = float(np.percentile(values, 95))
    for metric in ('capture_read_ms', 'jpeg_encode_ms', 'capture_encode_ms', 'jpeg_bytes', 'frame_pack_ms'):
        if all(metric in row for row in rows):
            summary['mean_' + metric] = float(np.mean([row[metric] for row in rows]))
    if ready.get('uart', {}).get('enabled'):
        summary['uart'] = ready['uart']
        summary['uart_forwarded_frames'] = uart_total
        summary['uart_no_target_frames'] = uart_no_target
        summary['uart_test_echo_verified_frames'] = uart_echo_total
        forwards = [r['device_forward_cycle_ms'] for r in rows]
        summary['mean_forward_cycle_ms'] = float(np.mean(forwards))
        summary['p95_forward_cycle_ms'] = float(np.percentile(forwards, 95))
        summary['max_forward_cycle_ms'] = float(np.max(forwards))
        tx_cycles = [r['device_uart_tx_cycle_ms'] for r in rows
                     if r['device_uart_tx_cycle_ms'] is not None]
        summary['mean_uart_tx_cycle_ms'] = float(np.mean(tx_cycles)) if tx_cycles else None
        summary['uart_latency_note'] = ('UART tx cycle ends after serial write/drain; forward cycle '
                                       'also includes optional test echo. PTY does not emulate physical '
                                       'wire timing or prove STM32 reception.')
    (args.output / 'results.json').write_text(json.dumps({'summary': summary,
        'frames': list(rows) if args.save_mode == 'full' else []}, ensure_ascii=False, indent=2), encoding='utf-8')
    print('PC_TEST_DONE', json.dumps(summary), flush=True)

if __name__ == '__main__':
    main()
