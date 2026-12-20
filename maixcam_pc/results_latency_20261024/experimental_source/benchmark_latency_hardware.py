"""Opt-in real-camera parameter comparisons; saves every run separately."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--label', default='screening')
    parser.add_argument('--frames', type=int, default=120)
    parser.add_argument('--capture-format', choices=['rgb', 'yuv'], default='rgb')
    parser.add_argument('--coalesce-frames', action='store_true')
    parser.add_argument('--wire-format', choices=['jpeg', 'nv21', 'nv21_zlib', 'nv21_lz4'], default='jpeg')
    parser.add_argument('--cases', nargs='+', default=[
        '30,3,80', '30,1,80', '60,1,80', '60,3,80', '60,1,65', '30,3,80', '60,1,80'])
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    output = root / 'results_latency_20261024' / args.label
    output.mkdir(parents=True, exist_ok=True)
    runs = []
    for index, case in enumerate(args.cases):
        fps, buffers, quality = map(int, case.split(','))
        folder = output / ('%02d_fps%d_buf%d_q%d' % (index, fps, buffers, quality))
        folder.mkdir(exist_ok=True)
        cmd = [sys.executable, '-u', str(root / 'pc_client.py'), '--host', '192.168.137.61',
               '--bind', '192.168.137.1', '--mode', 'green', '--threads', '1',
               '--frames', str(args.frames), '--camera-fps', str(fps),
               '--camera-buffers', str(buffers), '--quality', str(quality), '--output', str(folder)]
        cmd += ['--capture-format', args.capture_format]
        cmd += ['--wire-format', args.wire_format]
        if args.coalesce_frames:
            cmd.append('--coalesce-frames')
        with (folder / 'pc.log').open('w', encoding='utf-8') as log:
            proc = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, timeout=75)
        result = {'case': case, 'exit_code': proc.returncode, 'output': str(folder)}
        if proc.returncode == 0:
            data = json.loads((folder / 'results.json').read_text(encoding='utf-8'))
            result['summary'] = data['summary']
            print('BENCH_PASS', json.dumps(dict(case=case, **{k: data['summary'].get(k) for k in (
                'frames', 'result_acks', 'green_detected_frames', 'mean_capture_read_ms',
                'mean_jpeg_encode_ms', 'mean_device_cycle_ms', 'p95_device_cycle_ms',
                'pipeline_fps', 'mean_jpeg_bytes')})), flush=True)
        else:
            print('BENCH_FAIL', json.dumps(result), flush=True)
        runs.append(result)
        (output / 'comparison.json').write_text(json.dumps(runs, ensure_ascii=False, indent=2), encoding='utf-8')
        time.sleep(1.2)


if __name__ == '__main__':
    main()
