"""Opt-in verification of the actual daily UI storage policy."""
import json
from pathlib import Path
import time
import tkinter as tk
from pc_controller import Controller
from pc_switch import Switch


def main():
    root=tk.Tk()
    root.withdraw()
    control=Controller()
    gui=Switch(root,control)
    assert not gui.save_details.get() and control.retain_sessions==3
    verified=[]

    def wait_for(predicate, timeout=30):
        deadline=time.monotonic()+timeout
        while True:
            root.update()
            if predicate(): return
            if control.state=='error': raise RuntimeError(control.message)
            if time.monotonic()>deadline: raise TimeoutError(control.message)
            time.sleep(.01)

    try:
        for debug in (True,False,False,False,False):
            wait_for(lambda:str(gui.start_button.cget('state'))=='normal')
            gui.save_details.set(debug)
            gui.start_button.invoke()
            wait_for(lambda:control.latest and control.latest['seq']>=35)
            gui.stop_button.invoke()
            wait_for(lambda:not control.active and control.summary)
            folder=control.output
            data=json.loads((folder/'results.json').read_text(encoding='utf-8'))
            assert control.summary['frames']==control.summary['result_acks']
            assert data['summary']['save_mode']==('full' if debug else 'summary')
            if debug:
                assert data['frames'] and list(folder.glob('frame_*.jpg')) and (folder/'pc.log').exists()
            else:
                assert data['frames']==[] and not list(folder.glob('*.jpg'))
                assert not (folder/'pc.log').exists() and not (folder/'.active.lock').exists()
            verified.append({'mode':data['summary']['save_mode'],'frames':data['summary']['frames']})
            print('STORAGE_SESSION_PASS',json.dumps(verified[-1]),flush=True)
        files=[p for p in control.output_root.rglob('*') if p.is_file()]
        assert len(files)==3 and all(p.name=='results.json' for p in files)
        report={'sessions_tested':verified,'retained_files':len(files),
                'retained_bytes':sum(p.stat().st_size for p in files),
                'retained_paths':[str(p) for p in files],'debug_opt_in_pass':True,
                'summary_default_pass':True,'retention_three_pass':True}
        Path(__file__).with_name('storage_verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
        print('STORAGE_HARDWARE_PASS',json.dumps(report,ensure_ascii=False),flush=True)
    finally:
        control.stop()
        deadline=time.monotonic()+5
        while control.active and time.monotonic()<deadline:
            root.update(); time.sleep(.02)
        root.destroy()


if __name__=='__main__':
    main()
