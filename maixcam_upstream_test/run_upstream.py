"""Hardware-only harness for XAUT TransportCAR_OSS_1.0.py (CC BY-NC-SA 4.0).
Upstream: https://gitee.com/pinksakura/Logistics_Vehicle_F407_V2
The original file is executed unchanged. UART is a recording sink, not hardware.
"""
import sys, os, time, json, types, inspect, runpy, signal, hashlib
signal.alarm(180)
WIDTH, HEIGHT = map(int, sys.argv[1:3])
OUT = '/tmp/codex_upstream_test'
os.makedirs(OUT, exist_ok=True)
print('IMPORT_CV2', flush=True)
import cv2
import numpy as np
print('IMPORT_MAIX', flush=True)
from maix import camera, image
print('IMPORT_DONE', flush=True)
# Unused upstream dependencies: no algorithm calls these modules.
sys.modules['matplotlib'] = types.ModuleType('matplotlib')
pz = types.ModuleType('pyzbar'); pzz = types.ModuleType('pyzbar.pyzbar')
def unused_decode(*args, **kwargs):
    raise RuntimeError('Unexpected call to unused pyzbar dependency')
pzz.decode = unused_decode
sys.modules.update({'pyzbar': pz, 'pyzbar.pyzbar': pzz})
serial = types.ModuleType('serial'); serial.__path__ = []
serial.tools = types.ModuleType('serial.tools'); serial.tools.__path__ = []
serial.tools.list_ports = types.ModuleType('serial.tools.list_ports')
sys.modules.update({'serial': serial, 'serial.tools': serial.tools, 'serial.tools.list_ports': serial.tools.list_ports})
packets = []
class SerialSink:
    def __init__(self, *a, **kw): pass
    def read(self, n): time.sleep(0.05); return b''
    def write(self, data): packets.append(bytes(data).hex()); return len(data)
serial.Serial = SerialSink
cv2.imshow = lambda *a, **kw: None
cv2.destroyAllWindows = lambda: None
compat_int0 = not hasattr(np, 'int0')
if compat_int0: np.int0 = np.intp
plan = [(1, 1, 5), (2, 1, 5), (2, 2, 5), (2, 3, 5), (3, 1, 5), (4, 1, 5), (5, 1, 5), (8, 1, 5), (9, 1, 3)]
rows, calls, errors = [], [], []
cam = None
env = None
stage = 0
frame_count = 0
stage_start = None
last_frame = None
reads = 0

def observe(fn):
    def wrapped(*args, **kwargs):
        t = time.perf_counter()
        rec = {'name': fn.__name__, 'color': args[1] if len(args) > 1 and isinstance(args[1], str) else None}
        try:
            result = fn(*args, **kwargs)
            rec['returned_target'] = result is not None
            return result
        except Exception as e:
            rec['error'] = type(e).__name__ + ': ' + str(e)
            raise
        finally:
            rec['ms'] = (time.perf_counter() - t) * 1000
            calls.append(rec)
    return wrapped

class Capture:
    def __init__(self, index):
        global cam, env, stage_start
        if env is None:
            env = inspect.currentframe().f_back.f_globals
            for name in ('color_blocks_position_WL', 'color_circle_position'):
                env[name] = observe(env[name])
            env['unit'], env['unit_target'] = plan[0][:2]
        if cam is None:
            print('OPEN_CAMERA', WIDTH, HEIGHT, flush=True)
            cam = camera.Camera(WIDTH, HEIGHT, fps=30)
            for _ in range(15): cam.read()
            stage_start = time.perf_counter()
    def isOpened(self): return cam is not None
    def read(self):
        global last_frame, reads
        im = cam.read()
        last_frame = image.image2cv(im)
        reads += 1
        return True, last_frame
    def release(self): pass  # Both original camera indices map to one physical camera.
cv2.VideoCapture = Capture

def wait_key(delay):
    global stage, frame_count, stage_start, reads
    frame_count += 1
    if frame_count < plan[stage][2]: return -1
    elapsed = time.perf_counter() - stage_start
    row = {'unit': plan[stage][0], 'target': plan[stage][1], 'frames': frame_count,
           'camera_reads': reads, 'elapsed_s': elapsed, 'loop_fps': frame_count / elapsed,
           'packets': list(packets), 'calls': list(calls)}
    rows.append(row)
    print('STAGE_RESULT', json.dumps(row), flush=True)
    packets.clear(); calls.clear(); reads = 0; frame_count = 0
    stage += 1
    if stage >= len(plan): return ord('q')
    env['unit'], env['unit_target'] = plan[stage][:2]
    stage_start = time.perf_counter()
    return -1
cv2.waitKey = wait_key
source = '/tmp/TransportCAR_OSS_1.0.py'
try:
    runpy.run_path(source, run_name='__main__')
except Exception as e:
    import traceback
    errors.append(traceback.format_exc()); traceback.print_exc()
finally:
    if last_frame is not None: cv2.imwrite(OUT + '/capture_%dx%d.jpg' % (WIDTH, HEIGHT), last_frame)
    if cam is not None: cam.close()
    result = {'source_sha256': hashlib.sha256(open(source,'rb').read()).hexdigest(),
              'resolution': [WIDTH, HEIGHT], 'camera_fps_requested': 30,
              'opencv': cv2.__version__, 'numpy': np.__version__, 'int0_alias_added': compat_int0,
              'mode': 'unchanged upstream main with IO adapters; no real UART',
              'stages_completed': len(rows), 'rows': rows, 'errors': errors}
    with open(OUT + '/results_%dx%d.json' % (WIDTH, HEIGHT), 'w') as f: json.dump(result, f, indent=2)
    print('UPSTREAM_TEST_DONE', len(rows), flush=True)
