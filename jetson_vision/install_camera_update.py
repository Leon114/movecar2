"""Run on MaixCAM: validate, back up and atomically update app files only."""
from pathlib import Path
import hashlib
import json
import os
import shutil

HERE = Path(__file__).resolve().parent
APP = Path('/maixapp/apps/maixcam_pc_offload')
BACKUP = Path('/root/maixcam_vision_backup_20261129_fps')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    expected = json.loads((HERE/'camera_original_hashes.json').read_text())
    mapping = {'camera_device_server.py':'device_server.py','camera_app.yaml':'app.yaml'}
    for staged,name in mapping.items():
        source = HERE/staged
        current = APP/name
        if name.endswith('.py'):
            compile(source.read_text(),str(source),'exec')
        if digest(current) not in (expected[name],digest(source)):
            raise RuntimeError('App file changed unexpectedly; not overwritten: '+name)
    BACKUP.mkdir(exist_ok=True)
    for name in ('device_server.py','app.yaml','config.json'):
        target = BACKUP/name
        if not target.exists():
            shutil.copy2(str(APP/name),str(target))
    for staged,name in mapping.items():
        source = HERE/staged
        temporary = APP/(name+'.usb_update')
        shutil.copyfile(str(source),str(temporary))
        temporary.chmod(0o644)
        os.replace(str(temporary),str(APP/name))
        assert digest(APP/name)==digest(source)
    os.sync()
    print(json.dumps({'updated':sorted(mapping.values()),'backup':str(BACKUP),
                      'restart_required':True,'config_preserved':True}))


if __name__ == '__main__':
    main()
