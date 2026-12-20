"""Opt-in visible Tk preview A/B test, one continuous camera connection."""
import json
from pathlib import Path
import statistics
import time
import tkinter as tk
from pc_controller import Controller
from pc_switch import Switch


def main():
    output = Path(__file__).with_name('results_preview_20261024')
    output.mkdir(exist_ok=True)
    root = tk.Tk()
    control = Controller(output / 'sessions', history_limit=3000)
    gui = Switch(root, control)
    gui.preview_enabled.set(False)
    gui.toggle_preview()
    root.update()
    phases, paints, ages = [], [], []
    last_paint = 0
    screenshot_metadata = None

    def step():
        nonlocal last_paint, screenshot_metadata
        root.update()
        if control.state == 'error':
            raise RuntimeError(control.message)
        if gui.preview_paints != last_paint:
            last_paint = gui.preview_paints
            packet = gui.preview_packet
            paints.append(gui.last_preview_paint_ms)
            ages.append((time.perf_counter_ns()-packet.received_ns)/1e6)
            if screenshot_metadata is None and packet.center is not None:
                # Save the exact displayed source and the Canvas annotation geometry.
                gui._image.write(str(output / 'preview_source.png'), format='png')
                items = [{k: v for k,v in {'type': gui.canvas.type(i), 'coords': gui.canvas.coords(i),
                         'text': gui.canvas.itemcget(i,'text') if gui.canvas.type(i)=='text' else ''}.items()}
                         for i in gui.canvas.find_withtag('marker')]
                screenshot_metadata = {'seq':packet.seq, 'center':packet.center, 'annotations':items}
                (output/'preview_annotation.json').write_text(json.dumps(screenshot_metadata,indent=2),encoding='utf-8')
                assert any('(%d, %d)' % packet.center in i['text'] for i in items)
                assert gui._image.width()==640 and gui._image.height()==480
        time.sleep(0.003)

    def wait_seq(target, timeout=45):
        deadline=time.monotonic()+timeout
        while not control.latest or control.latest['seq']<target:
            if time.monotonic()>deadline:
                raise TimeoutError(control.message)
            step()

    try:
        gui.start_button.invoke()
        wait_seq(60)
        for index, enabled in enumerate((False,True,False,True,False,True)):
            gui.preview_enabled.set(enabled)
            gui.toggle_preview()
            begin=control.latest['seq']+1
            wait_seq(begin+239)
            end=control.latest['seq']
            phases.append({'phase':index,'enabled':enabled,'begin':begin,'end':end})
            print('PREVIEW_PHASE_DONE',json.dumps(phases[-1]),flush=True)
        gui.stop_button.invoke()
        deadline=time.monotonic()+10
        while control.active:
            if time.monotonic()>deadline:
                raise TimeoutError('Stop did not finish')
            step()
        root.update()
        assert control.state=='idle' and control.summary['stopped_by_request']
        assert gui.preview_paints>100 and screenshot_metadata
        data=json.loads((control.output/'results.json').read_text(encoding='utf-8'))
        rows=data['frames']
        assert len(rows)==data['summary']['frames']
        for phase in phases:
            selected=[r for r in rows if phase['begin']+10<=r['seq']<=phase['end']-3
                      and r['preview_enabled']==phase['enabled']]
            assert len(selected)>200
            values=[r['device_cycle_ms'] for r in selected]
            phase.update(samples=len(values),mean_ms=statistics.mean(values),
                         median_ms=statistics.median(values),p95_ms=sorted(values)[int(.95*(len(values)-1))],
                         pipeline_fps=(len(selected)-1)*1e9/(selected[-1]['pc_ack_received_ns']-selected[0]['pc_ack_received_ns']))
        report={'phases':phases,'summary':data['summary'],'session_output':str(control.output),
                'preview_paints':gui.preview_paints,'mean_tk_paint_ms':statistics.mean(paints),
                'p95_tk_paint_ms':sorted(paints)[int(.95*(len(paints)-1))],
                'mean_pc_receive_to_tk_update_ms':statistics.mean(ages),
                'p95_pc_receive_to_tk_update_ms':sorted(ages)[int(.95*(len(ages)-1))],
                'note':'Display age is PC receive to completed Tk event processing; excludes optical age and monitor scanout.'}
        (output/'comparison.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
        print('PREVIEW_HARDWARE_PASS',json.dumps(report,ensure_ascii=False),flush=True)
    finally:
        control.stop()
        deadline=time.monotonic()+5
        while control.active and time.monotonic()<deadline:
            root.update()
            time.sleep(.02)
        root.destroy()


if __name__=='__main__':
    main()
