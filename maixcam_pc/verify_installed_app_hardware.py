import json
from pathlib import Path
import time
from pc_controller import Controller

output = Path(__file__).with_name('results_app_exit2_20261023')
output.mkdir(exist_ok=True)
control = Controller(output / 'sessions')
runs = []
try:
    for target in (90, 60, 60):
        control.start('192.168.137.61', '192.168.137.1')
        deadline = time.monotonic() + 35
        while not control.latest or control.latest['seq'] < target:
            if control.state == 'error':
                raise RuntimeError(control.message)
            if time.monotonic() > deadline:
                raise TimeoutError(control.message)
            time.sleep(0.02)
        control.stop()
        while control.active:
            if time.monotonic() > deadline:
                raise TimeoutError('Stop did not complete')
            time.sleep(0.02)
        assert control.state == 'idle', control.message
        assert control.summary['stopped_by_request']
        assert control.summary['frames'] == control.summary['result_acks']
        runs.append(dict(control.summary, output=str(control.output)))
        print('INSTALLED_APP_PASS', json.dumps({k: control.summary[k] for k in ('frames', 'result_acks', 'stopped_by_request', 'pipeline_fps', 'mean_device_cycle_ms', 'green_detected_frames')}), flush=True)
        time.sleep(1.2)
    (output / 'verification.json').write_text(json.dumps({'installed_version': '1.0.1', 'launcher': 'camera desktop daemon', 'runs': runs}, ensure_ascii=False, indent=2), encoding='utf-8')
finally:
    control.stop()
