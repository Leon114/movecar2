"""Optional real-device regression; not discovered by the offline unittest suite.

Uses the same Tk button handlers and PC workers as the user window. Run only
after the camera app is already waiting. Does not install or start that app.
"""
import argparse
import json
from pathlib import Path
import sys
import time
import tkinter as tk
from pc_controller import Controller
from pc_switch import Switch


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, default=Path(__file__).with_name('results_app_switch_20261023'))
    parser.add_argument('--long-frames', type=int, default=610)
    args = parser.parse_args()
    output = args.output
    output.mkdir(parents=True, exist_ok=True)
    assert 'cv2' not in sys.modules, 'Idle GUI must not import the vision runtime'
    root = tk.Tk()
    root.withdraw()
    control = Controller(output / 'sessions')
    gui = Switch(root, control)
    runs = []

    def wait_for(predicate, timeout=90):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            root.update()
            if predicate():
                return
            if control.state == 'error':
                raise RuntimeError(control.message)
            time.sleep(0.02)
        raise TimeoutError((control.state, control.message))

    def start_with_button():
        deadline = time.monotonic() + 3
        while str(gui.start_button.cget('state')) == 'disabled':
            root.update()
            time.sleep(0.02)
            if time.monotonic() > deadline:
                raise TimeoutError('Start button did not become enabled')
        gui.start_button.invoke()
        assert control.active

    try:
        for target in (args.long_frames, 90):
            start_with_button()
            wait_for(lambda: control.latest and control.latest['seq'] >= target)
            assert control.ready['supports_stop']
            started = time.monotonic()
            gui.stop_button.invoke()
            wait_for(lambda: not control.active and control.state == 'idle' and control.summary)
            summary = dict(control.summary, stop_button_to_worker_exit_ms=
                           (time.monotonic() - started) * 1000, output=str(control.output))
            assert summary['stopped_by_request'] and summary['frames'] == summary['result_acks']
            assert summary['recorded_frames'] <= 300
            runs.append(summary)
            print('SWITCH_TEST_PASS', json.dumps(summary), flush=True)
            root.update()
        # Simulate a closed/crashed PC worker, then verify Start works again.
        start_with_button()
        wait_for(lambda: control.latest and control.latest['seq'] >= 30)
        control.process.terminate()
        deadline = time.monotonic() + 8
        while control.state != 'error' and time.monotonic() < deadline:
            root.update()
            time.sleep(0.02)
        assert not control.active and control.state == 'error'
        time.sleep(0.5)
        root.update()
        start_with_button()
        wait_for(lambda: control.latest and control.latest['seq'] >= 60)
        gui.stop_button.invoke()
        wait_for(lambda: not control.active and control.state == 'idle' and control.summary)
        assert control.summary['stopped_by_request']
        runs.append(dict(control.summary, output=str(control.output), after_forced_disconnect=True))
        (output / 'gui_verification.json').write_text(
            json.dumps({'idle_no_vision_runtime': True, 'button_control_runs': runs,
                        'forced_disconnect_then_restart': True}, ensure_ascii=False, indent=2),
            encoding='utf-8')
        print('SWITCH_HARDWARE_TEST_DONE', flush=True)
    finally:
        control.stop()
        root.destroy()


if __name__ == '__main__':
    main()
