"""Camera-side PTY receiver for software-only coordinate forwarding validation.

Creates a virtual serial pair, runs camera_session, decodes each wire packet and
echoes it back for test verification. No physical UART or STM32 is used.
"""
import argparse
import json
import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import sys
import threading
import time
import tty
from uart_packet import PACKET_SIZE, decode_center


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bind', required=True)
    parser.add_argument('--port', type=int, default=9100)
    parser.add_argument('--output', type=Path, default=Path('/tmp/uart_pty_results.json'))
    args = parser.parse_args()
    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    records, errors = [], []
    stop = threading.Event()

    def receive():
        buffer = bytearray()
        try:
            while not stop.is_set():
                if not select.select([master], [], [], 0.1)[0]:
                    continue
                buffer.extend(os.read(master, 4096))
                while len(buffer) >= PACKET_SIZE:
                    packet = bytes(buffer[:PACKET_SIZE])
                    del buffer[:PACKET_SIZE]
                    decoded = decode_center(packet)
                    row = dict(decoded, index=len(records), packet_hex=packet.hex())
                    records.append(row)
                    # Deliberately split the echo to exercise partial serial reads.
                    for chunk in (packet[:4], packet[4:]):
                        offset = 0
                        while offset < len(chunk):
                            if not select.select([], [master], [], 1)[1]:
                                raise TimeoutError('Test echo write timeout')
                            offset += os.write(master, chunk[offset:])
            if buffer:
                raise ValueError('Partial packet remains in PTY receiver')
        except Exception as exc:
            errors.append(repr(exc))

    worker = threading.Thread(target=receive)
    worker.start()
    child = None
    try:
        device = os.ttyname(slave)
        print('PTY_SOFTWARE_ONLY device=%s baud_not_physically_emulated' % device, flush=True)
        child = subprocess.Popen(
            [sys.executable, '-u', str(Path(__file__).with_name('camera_session.py')),
             '--bind', args.bind, '--port', str(args.port), '--uart-device', device,
             '--uart-color', 'green', '--uart-echo-test'], start_new_session=True)
        returncode = child.wait()
    finally:
        if child is not None and child.poll() is None:
            child.send_signal(signal.SIGINT)
            child.wait(timeout=20)
        stop.set()
        worker.join(timeout=2)
        os.close(master)
        os.close(slave)
        args.output.write_text(json.dumps({'software_only': True, 'records': records,
                                          'errors': errors}, indent=2))
        print('PTY_RECEIVER_DONE packets=%d errors=%d' % (len(records), len(errors)), flush=True)
    return returncode if not errors else 1


if __name__ == '__main__':
    raise SystemExit(main())
