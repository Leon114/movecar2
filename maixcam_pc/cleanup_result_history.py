"""One-time cleanup of known generated test outputs; dry-run unless --apply."""
import argparse
import json
from pathlib import Path
from result_storage import SessionLease

ROOT = Path(__file__).resolve().parent
HISTORY = (
    'results_app_exit2_20261023','results_app_switch_20261023','results_camera_init_fix_20261023',
    'results_green_20261023','results_latency_20261024','results_preview_20261024',
    'results_uart_forward_20261023','results_usb','results_wifi_campus_20261023',
    'results_wifi_green_20261023','results_wifi_hotspot_20261023','results_wifi_no_usb_20261023')


def files_below(root):
    for p in root.iterdir():
        if p.is_symlink() or p.is_junction() or not p.resolve().is_relative_to(root.resolve()):
            continue
        if p.is_dir():
            yield from files_below(p)
        elif p.is_file():
            yield p


def stats(paths):
    return {'files':len(paths),'bytes':sum(p.stat().st_size for p in paths)}


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--apply',action='store_true')
    args=parser.parse_args()
    roots=[ROOT/n for n in (*HISTORY,'results_pc_switch') if (ROOT/n).is_dir()]
    all_files=[p for d in roots for p in files_below(d)]
    before=stats(all_files)
    active=[]
    for p in all_files:
        if p.name=='.active.lock':
            try:
                lease=SessionLease(p.parent)
            except OSError:
                active.append(p.parent)
            else:
                lease.close(remove=False)
    index_path=ROOT/'historical_summary_20261024.json'
    existing=json.loads(index_path.read_text(encoding='utf-8')) if index_path.exists() else {'sessions':[]}
    summaries={r['source']:r for r in existing['sessions']}
    remove=[]
    compact=[]
    for p in all_files:
        if any(p.is_relative_to(d) for d in active):
            continue
        rel=p.relative_to(ROOT)
        daily=rel.parts[0]=='results_pc_switch'
        if p.name=='results.json':
            try:
                data=json.loads(p.read_text(encoding='utf-8'))
            except (ValueError,OSError):
                continue
            if not isinstance(data.get('summary'),dict) or not isinstance(data.get('frames'),list):
                continue
            if daily:
                data['frames']=[]
                data['summary'].update(save_mode='summary',saved_frames=0)
                compact.append((p,data))
            else:
                summaries[str(rel)]={'source':str(rel),'summary':data['summary']}
                remove.append(p)
        elif p.suffix.lower() in ('.jpg','.jpeg','.png','.log','.tar') or (
                p.suffix=='.zip' and p.name.startswith('maixcam_pc_offload_v')):
            remove.append(p)
    plan={'before':before,'delete_files':len(remove),'delete_bytes':sum(p.stat().st_size for p in remove),
          'compact_runtime_files':len(compact),'consolidated_sessions':len(summaries),
          'active_folders_skipped':[str(p) for p in active]}
    print(json.dumps(plan,ensure_ascii=False,indent=2))
    if not args.apply:
        return
    # Preserve the essential session evidence before removing any generated file.
    existing.update(note='2026-10-24 清理历史样张、日志和逐帧数据，仅保留原路径及汇总',
                    sessions=list(summaries.values()),cleanup_before=before)
    index_path.write_text(json.dumps(existing,ensure_ascii=False,indent=2),encoding='utf-8')
    for p,data in compact:
        p.write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8')
    for p in remove:
        resolved=p.resolve()
        # Every absolute deletion target must remain within an explicitly listed results root.
        if p.is_symlink() or p.is_junction() or not any(resolved.is_relative_to(d.resolve()) for d in roots):
            raise RuntimeError('Unsafe cleanup path: '+str(p))
        p.unlink()
    for root in roots:
        for d in sorted((p for p in root.rglob('*') if p.is_dir()),key=lambda p:len(p.parts),reverse=True):
            if d.is_symlink() or d.is_junction() or not d.resolve().is_relative_to(root.resolve()):
                continue
            try:
                d.rmdir()
            except OSError:
                pass
    after=stats([p for d in roots for p in files_below(d)])
    result={'before':before,'after_result_directories':after,'summary_index_bytes':index_path.stat().st_size,
            'bytes_freed':before['bytes']-after['bytes']-index_path.stat().st_size}
    existing['cleanup_result']=result
    index_path.write_text(json.dumps(existing,ensure_ascii=False,indent=2),encoding='utf-8')
    print('CLEANUP_DONE',json.dumps(result,ensure_ascii=False))


if __name__=='__main__':
    main()
