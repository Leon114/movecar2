"""Hardware regression: run separate camera processes, record ION before/after.

Run on MaixCAM only, after the launcher has exited. Does not stop any process.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

ION_SUMMARY = Path('/sys/kernel/debug/ion/cvi_carveout_heap_dump/summary')
CHILD = r'''
from maix import camera, image
cam = None
try:
    cam = camera.Camera(320, 240, image.Format.FMT_RGB888, fps=30, buff_num=3)
    for i in range(45):
        frame = cam.read()
        jpeg = frame.to_jpeg(quality=80).to_bytes()
        if not jpeg.startswith(b'\xff\xd8'):
            raise RuntimeError('Invalid JPEG')
    print('CAMERA_PROBE_OK frames=45', flush=True)
finally:
    if cam is not None:
        cam.close()
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cycles', type=int, default=10)
    parser.add_argument('--output', type=Path, default=Path('/tmp/camera_init_probe.json'))
    args = parser.parse_args()
    if not 1 <= args.cycles <= 30:
        parser.error('cycles must be 1..30')
    # Refuse to sample while the menu still owns multimedia devices.
    for proc in Path('/proc').iterdir():
        if proc.name.isdigit():
            try:
                if (proc / 'exe').resolve() == Path('/maixapp/apps/launcher/launcher'):
                    raise RuntimeError('Exit launcher before running the probe')
            except (OSError, RuntimeError) as exc:
                if isinstance(exc, RuntimeError):
                    raise
    records = []
    for cycle in range(args.cycles):
        before = ION_SUMMARY.read_text()
        started = time.monotonic()
        try:
            result = subprocess.run([sys.executable, '-u', '-c', CHILD],
                                    capture_output=True, text=True, timeout=45)
            row = {'cycle': cycle + 1, 'returncode': result.returncode,
                   'ok': result.returncode == 0 and 'CAMERA_PROBE_OK frames=45' in result.stdout,
                   'stdout': result.stdout, 'stderr': result.stderr}
        except subprocess.TimeoutExpired:
            row = {'cycle': cycle + 1, 'ok': False, 'error': 'child timeout'}
        row.update(elapsed_s=time.monotonic() - started, ion_before=before,
                   ion_after=ION_SUMMARY.read_text())
        records.append(row)
        args.output.write_text(json.dumps(records, indent=2))
        print(json.dumps({k: v for k, v in row.items()
                          if k not in ('stdout', 'stderr', 'ion_before', 'ion_after')}), flush=True)
        if not row['ok']:
            break
        time.sleep(0.3)
    if len(records) != args.cycles or not all(row['ok'] for row in records):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
