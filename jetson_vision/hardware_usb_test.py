"""Real USB camera and native GUI validation, then leave green preview running."""
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT/'maixcam_pc'))
import argparse
import json
import os
import time
import tkinter as tk
from pc_controller import Controller
from pc_switch import Switch


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='10.184.132.1')
    parser.add_argument('--bind', default='10.184.132.100')
    parser.add_argument('--output', type=Path, default=ROOT/'usb_validation_20261129')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    root = tk.Tk()
    control = Controller(output_root=args.output/'gui_sessions', save_details=False)
    gui = Switch(root, control)
    gui.host.set(args.host)
    gui.source.set(args.bind)
    stages = [('green_preview','绿色物料',600),
              ('colors_circles','红绿蓝物料＋色环',90),
              ('restart_preview_toggle','绿色物料',120)]
    state = {'phase':-1,'step':'start','deadline':time.monotonic()+100,
             'toggle_off_seq':None,'toggle_on':False,'error':None}
    report = {'state':'running','transport':'MaixCAM Pro USB NCM TCP',
              'camera_ip':args.host,'jetson_source_ip':args.bind,'runs':[],
              'latency_definition':'Jetson starts waiting for frame through receiving camera ACK; includes coordinate feedback and ACK return, excludes sensor exposure and queued-frame age'}

    def save():
        (args.output/'hardware_status.json').write_text(
            json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')

    def snapshot(name):
        packet = gui.preview_packet
        if packet is None:
            raise RuntimeError('Real preview did not arrive')
        import gi
        gi.require_version('Gdk','3.0')
        gi.require_version('GdkX11','3.0')
        from gi.repository import Gdk, GdkX11
        root.update_idletasks()
        window = GdkX11.X11Window.foreign_new_for_display(Gdk.Display.get_default(),root.winfo_id())
        pixbuf = Gdk.pixbuf_get_from_window(window,0,0,root.winfo_width(),root.winfo_height())
        if pixbuf is None:
            raise RuntimeError('Could not capture application window')
        pixbuf.savev(str(args.output/(name+'.png')),'png',[],[])
        (args.output/(name+'.json')).write_text(json.dumps({
            'seq':packet.seq,'width':packet.width,'height':packet.height,
            'targets':packet.targets,'preview_age_ms':gui.last_preview_age_ms,
            'metrics_text':gui.metrics.get()},ensure_ascii=False,indent=2),encoding='utf-8')
        print('USB_PREVIEW_SNAPSHOT '+name,flush=True)

    def tick():
        try:
            if gui.closing:
                report['state'] = 'closed'
                save()
                return
            if (args.output/'stop.request').exists():
                gui.close()
                report['state'] = 'stopped'
                save()
                return
            step = state['step']
            if step == 'done':
                return
            if step == 'live':
                if gui.controller.state == 'error':
                    raise RuntimeError(gui.controller.message)
                if gui.controller.latest and gui.controller.latest['seq'] >= 30:
                    snapshot('live_green')
                    report.update(state='passed',live_mode='green',app_pid=os.getpid(),
                                  live_latest_detections=gui.controller.latest['result']['detections'])
                    save()
                    print('USB_HARDWARE_VALIDATION_PASSED',flush=True)
                    state['step'] = 'done'
                root.after(150,tick)
                return
            if time.monotonic() > state['deadline']:
                raise TimeoutError('Hardware phase timed out: '+step)
            if step == 'start':
                state['phase'] += 1
                if state['phase'] == len(stages):
                    gui.controller = Controller()
                    gui.mode.set('绿色物料')
                    gui.start()
                    state['step'] = 'live'
                else:
                    name,label,count = stages[state['phase']]
                    gui.mode.set(label)
                    gui.start()
                    report['phase'] = name
                    state.update(step='running',deadline=time.monotonic()+100)
                    save()
                    print('USB_TEST_PHASE '+name,flush=True)
            elif step == 'running':
                if control.state == 'error':
                    raise RuntimeError(control.message)
                row = control.latest
                if row is not None:
                    name,label,count = stages[state['phase']]
                    if name == 'restart_preview_toggle':
                        if row['seq'] >= 20 and state['toggle_off_seq'] is None:
                            gui.preview_enabled.set(False)
                            gui.toggle_preview()
                            state['toggle_off_seq'] = row['seq']
                        if state['toggle_off_seq'] is not None and row['seq'] >= state['toggle_off_seq']+30 and not state['toggle_on']:
                            gui.preview_enabled.set(True)
                            gui.toggle_preview()
                            state['toggle_on'] = True
                    if row['seq'] >= count and gui.preview_packet is not None:
                        if name == 'restart_preview_toggle' and not state['toggle_on']:
                            raise AssertionError('Preview toggle did not complete')
                        snapshot(name)
                        state['last_result'] = row['result']
                        gui.stop()
                        state.update(step='stopping',deadline=time.monotonic()+15)
            elif step == 'stopping' and not control.active:
                if control.state != 'idle' or not control.summary or not control.summary['stopped_by_request']:
                    raise RuntimeError('Graceful USB stop failed: '+control.message)
                summary = dict(control.summary)
                assert summary['frames'] == summary['result_acks']
                assert summary['connection']['pc_local_address'][0] == args.bind
                assert summary['connection']['pc_peer_address'][0] == args.host
                summary.update(test_phase=stages[state['phase']][0],last_result=state['last_result'])
                report['runs'].append(summary)
                save()
                print('USB_TEST_PHASE_PASSED '+json.dumps({k:summary[k] for k in
                      ('test_phase','frames','pipeline_fps','mean_pc_wait_frame_ack_ms','p95_pc_wait_frame_ack_ms','green_detected_frames')}),flush=True)
                state.update(step='start',deadline=time.monotonic()+100)
        except BaseException as exc:
            state['error'] = repr(exc)
            report.update(state='error',error=state['error'])
            save()
            gui.close()
            print('USB_HARDWARE_VALIDATION_ERROR '+state['error'],flush=True)
            return
        root.after(150,tick)

    save()
    root.after(300,tick)
    root.mainloop()
    if state['error']:
        raise RuntimeError(state['error'])


if __name__ == '__main__':
    main()
