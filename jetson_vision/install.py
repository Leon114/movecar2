"""User-local deployment; never replaces JetPack's system OpenCV or Python."""
from pathlib import Path
import argparse
import hashlib
import json
import os
import platform
import shutil
import subprocess
import zipfile


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--wheel-dir', type=Path, required=True)
    args = parser.parse_args()
    if platform.machine() != 'aarch64':
        raise SystemExit('This deployment is for Jetson ARM64')
    root = Path(__file__).resolve().parent
    packages = root/'maixcam_pc'/'.packages'
    packages.mkdir(exist_ok=True)
    manifest = json.loads((args.wheel_dir/'manifest.json').read_text())
    for name, expected in manifest.items():
        wheel = args.wheel_dir/name
        if wheel.parent.resolve() != args.wheel_dir.resolve() or not name.endswith('.whl'):
            raise ValueError('Unexpected wheel path')
        if hashlib.sha256(wheel.read_bytes()).hexdigest() != expected:
            raise ValueError('Wheel checksum mismatch: '+name)
        with zipfile.ZipFile(str(wheel)) as archive:
            for entry in archive.infolist():
                target = (packages/entry.filename).resolve()
                if packages.resolve() not in target.parents:
                    raise ValueError('Wheel entry escapes private package directory')
            archive.extractall(str(packages))
    launcher = root/'launch.sh'
    launcher.write_text(launcher.read_text(encoding='utf-8'),encoding='utf-8')
    launcher.chmod(0o755)
    desktop = ('[Desktop Entry]\nType=Application\nVersion=1.0\n'
               'Name=Jetson 视觉识别\nName[en]=Jetson Vision\n'
               'Comment=物料和色环识别，实时坐标预览\n'
               'Exec='+str(launcher)+'\nPath='+str(root)+'\n'
               'Terminal=false\nIcon=camera-photo\nCategories=Education;Science;\n')
    entries = [Path.home()/'.local/share/applications/jetson-vision.desktop',
               Path.home()/'Desktop/jetson-vision.desktop']
    for entry in entries:
        entry.parent.mkdir(parents=True,exist_ok=True)
        entry.write_text(desktop,encoding='utf-8')
        entry.chmod(0o755)
        # Desktop trust metadata is optional and may require the desktop session bus.
        if shutil.which('gio'):
            subprocess.call(['gio','set',str(entry),'metadata::trusted','true'],
                            stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    print(json.dumps({'installed':str(root),'private_packages':str(packages),
                      'desktop_entries':[str(x) for x in entries],
                      'wheels':sorted(manifest)},ensure_ascii=False))


if __name__ == '__main__':
    main()
