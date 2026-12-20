"""MaixCAM frame/result engine, shared by the CLI and installed application."""
import argparse
import ctypes
import json
import os
import socket
import time
import zlib
from protocol import receive_json, send_json, send_bytes, send_json_and_bytes


def serve_connection(conn, args, on_state=None, on_frame=None):
    """One session. frames=0 streams until the PC sends stop in a result packet."""
    from maix import camera, image
    camera_device = None
    serial_forwarder = None
    completed = 0
    state = on_state or (lambda value: None)
    try:
        config = receive_json(conn)
        width, height = config['width'], config['height']
        if (width, height) not in [(320, 240), (640, 480)]:
            raise ValueError('Unsupported resolution')
        frames = int(config['frames'])
        if not 0 <= frames <= 10000:
            raise ValueError('Invalid frame count')
        quality = int(config.get('quality', 80))
        if not 51 <= quality <= 100:
            raise ValueError('Invalid JPEG quality')
        camera_buffers = int(config.get('camera_buffers', 3))
        if camera_buffers not in (1, 2, 3):
            raise ValueError('Invalid camera buffer count')
        camera_fps = int(config.get('camera_fps', 30))
        if camera_fps not in (30, 60):
            raise ValueError('Unsupported camera frame rate')
        capture_format = config.get('capture_format', 'rgb')
        if capture_format not in ('rgb', 'yuv'):
            raise ValueError('Unsupported capture format')
        coalesce_frames = config.get('coalesce_frames', False) is True
        wire_format = config.get('wire_format', 'jpeg')
        if wire_format not in ('jpeg', 'nv21', 'nv21_zlib', 'nv21_lz4') or (wire_format.startswith('nv21') and capture_format != 'yuv'):
            raise ValueError('Unsupported wire/capture format combination')
        if wire_format == 'nv21_lz4':
            lz4_lib = ctypes.CDLL('liblz4.so.1')
            lz4_lib.LZ4_compressBound.argtypes = [ctypes.c_int]
            lz4_lib.LZ4_compressBound.restype = ctypes.c_int
            lz4_lib.LZ4_compress_default.argtypes = [ctypes.c_char_p, ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
            lz4_lib.LZ4_compress_default.restype = ctypes.c_int
            lz4_capacity = lz4_lib.LZ4_compressBound(width * height * 3 // 2)
            lz4_buffer = ctypes.create_string_buffer(lz4_capacity)
        if args.uart_device:
            from uart_forward import SerialForwarder
            serial_forwarder = SerialForwarder(args.uart_device, args.uart_baud,
                                               args.uart_color, args.uart_echo_test)
        state('starting')
        # This SDK caches the sensor FPS in process environment across sessions.
        os.environ['MAIX_SENSOR_FPS'] = str(camera_fps)
        pixel_format = image.Format.FMT_YVU420SP if capture_format == 'yuv' else image.Format.FMT_RGB888
        camera_device = camera.Camera(width, height, pixel_format,
                                      fps=camera_fps, buff_num=camera_buffers)
        for _ in range(15):
            camera_device.read()
        send_json(conn, {'kind': 'ready', 'width': width, 'height': height,
                         'camera_buffers': camera_buffers, 'supports_stop': True,
                         'camera_fps_requested': camera_fps,
                         'capture_format': capture_format, 'coalesce_frames': coalesce_frames,
                         'wire_format': wire_format,
                         'uart': {'enabled': serial_forwarder is not None,
                                  'device': args.uart_device, 'baud': args.uart_baud,
                                  'color': args.uart_color, 'echo_test': args.uart_echo_test,
                                  'format': 'xaut-unit2-15bytes'},
                         'server_address': list(conn.getsockname()),
                         'client_address': list(conn.getpeername())})
        state('streaming')
        seq = 0
        while frames == 0 or seq < frames:
            start = time.perf_counter()
            frame = camera_device.read()
            captured = time.perf_counter()
            if wire_format == 'nv21_lz4':
                raw = frame.to_bytes()
                size = lz4_lib.LZ4_compress_default(raw, lz4_buffer, len(raw), lz4_capacity)
                if size <= 0:
                    raise RuntimeError('LZ4 compression failed')
                jpeg = lz4_buffer.raw[:size]
            elif wire_format == 'nv21_zlib':
                jpeg = zlib.compress(frame.to_bytes(), level=1)
            elif wire_format == 'nv21':
                jpeg = frame.to_bytes()
            else:
                jpeg = frame.to_jpeg(quality=quality).to_bytes()
            encoded = time.perf_counter()
            encode_ms = (encoded - start) * 1000
            header = {'kind': 'frame', 'seq': seq, 'jpeg_bytes': len(jpeg),
                             'wire_format': wire_format,
                             'capture_encode_ms': encode_ms,
                             'capture_read_ms': (captured - start) * 1000,
                             'jpeg_encode_ms': (encoded - captured) * 1000}
            if coalesce_frames:
                send_json_and_bytes(conn, header, jpeg)
            else:
                send_json(conn, header)
                send_bytes(conn, jpeg)
            result = receive_json(conn)
            if result.get('seq') != seq or result.get('kind') != 'result':
                raise ValueError('Result sequence mismatch')
            ack = {'kind': 'ack', 'seq': seq,
                   'device_cycle_ms': (time.perf_counter() - start) * 1000,
                   'result_received': True, 'session_stopped': result.get('stop') is True}
            if serial_forwarder is not None:
                forwarded = serial_forwarder.forward(result, width, height)
                tx_done = forwarded.pop('_tx_done', None)
                ack['uart'] = forwarded
                ack['device_uart_tx_cycle_ms'] = ((tx_done - start) * 1000
                                                  if tx_done is not None else None)
                ack['device_forward_cycle_ms'] = (time.perf_counter() - start) * 1000
            send_json(conn, ack)
            completed += 1
            if on_frame:
                on_frame(result, ack, completed)
            if getattr(args, 'log_frames', True):
                print(json.dumps({'seq': seq, 'device_cycle_ms': ack['device_cycle_ms'],
                                  'result': result, 'ack': ack}), flush=True)
            if ack['session_stopped']:
                break
            seq += 1
        print('DEVICE_TEST_DONE frames=%d' % completed, flush=True)
        return completed
    finally:
        try:
            state('stopping')
        finally:
            try:
                if camera_device is not None:
                    # The app releases its display before this shared MMF
                    # cleanup, and reopens it only after the camera is gone.
                    camera_device.close()
                    camera_device = None
            finally:
                if serial_forwarder is not None:
                    serial_forwarder.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bind', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=9100)
    parser.add_argument('--uart-device', help='Disabled by default')
    parser.add_argument('--uart-baud', type=int, default=115200)
    parser.add_argument('--uart-color', choices=['red', 'green', 'blue'], default='green')
    parser.add_argument('--uart-echo-test', action='store_true')
    args = parser.parse_args()
    if args.uart_echo_test and not args.uart_device:
        parser.error('--uart-echo-test requires --uart-device')
    with socket.socket() as server:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((args.bind, args.port))
        server.listen(1)
        print('READY port=%d' % args.port, flush=True)
        conn, _ = server.accept()
        with conn:
            conn.settimeout(30)
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            serve_connection(conn, args)


if __name__ == '__main__':
    main()
