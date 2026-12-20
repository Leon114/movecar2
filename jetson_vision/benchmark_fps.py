"""Matched real-camera FPS trials; retain summaries and at most one sample pair."""
from pathlib import Path
import argparse
import json
import os
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parent
CASES = {
    'jpeg_t1': ('jpeg',1), 'jpeg_t2': ('jpeg',2), 'jpeg_t4': ('jpeg',4),
    'nv21_t1': ('nv21',1), 'nv21_t2': ('nv21',2), 'nv21_t4': ('nv21',4),
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cases', nargs='+', choices=sorted(CASES), required=True)
    parser.add_argument('--frames', type=int, default=180)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--mode', default='green')
    parser.add_argument('--sample', action='store_true')
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    results = []
    for name in args.cases:
        wire,threads = CASES[name]
        output = args.output/name
        command = [sys.executable,str(ROOT/'maixcam_pc/pc_client.py'),
                   '--host','10.184.132.1','--bind','10.184.132.100',
                   '--frames',str(args.frames),'--mode',args.mode,
                   '--camera-fps','60','--camera-buffers','1','--capture-format','yuv',
                   '--quality','80','--coalesce-frames','--threads',str(threads),
                   '--output',str(output),'--save-mode','full' if args.sample else 'summary']
        if wire != 'jpeg':
            command += ['--wire-format',wire]
        (args.output/'progress.json').write_text(json.dumps({'case':name,'state':'running'}))
        print('FPS_CASE_START '+name,flush=True)
        process = subprocess.run(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                 universal_newlines=True,timeout=100)
        if process.returncode:
            (args.output/(name+'.error.log')).write_text(process.stdout[-6000:],encoding='utf-8')
            raise RuntimeError('FPS trial failed: '+name)
        result = json.loads((output/'results.json').read_text())['summary']
        assert result['frames'] == result['result_acks'] == args.frames
        result['benchmark_case'] = name
        results.append(result)
        (args.output/'comparison.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
        print('FPS_CASE_DONE '+json.dumps({k:result[k] for k in
              ('benchmark_case','pipeline_fps','mean_pc_wait_frame_ack_ms','p95_pc_wait_frame_ack_ms',
               'mean_decode_ms','mean_algorithm_ms','green_detected_frames')}),flush=True)
        time.sleep(0.7)
    (args.output/'progress.json').write_text(json.dumps({'state':'complete','cases':args.cases}))


if __name__ == '__main__':
    main()
