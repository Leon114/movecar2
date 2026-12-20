"""Prepare a self-contained MaixVision project and package using official maixtool."""
import hashlib
import json
from pathlib import Path
import shutil
import sys
import zipfile

ROOT = Path(__file__).resolve().parent
PROJECT = ROOT / 'maixcam_app'
SHARED = ('device_server.py', 'protocol.py', 'uart_packet.py', 'uart_forward.py', 'app_transport.py', 'app_args.py')


def main():
    sys.path.insert(0, str(ROOT / '.packaging_tools'))
    try:
        from maixtool.app_release import pack
        from maixtool.version import __version__
    except ImportError as exc:
        raise SystemExit('Install maixtool into maixcam_pc/.packaging_tools first') from exc
    for name in SHARED:
        shutil.copyfile(ROOT / name, PROJECT / name)
    package = Path(pack(str(PROJECT)))
    expected = {'maixcam_pc_offload/' + name for name in
                (*SHARED, 'main.py', 'config.json', 'app.yaml', 'README.md')}
    with zipfile.ZipFile(package) as archive:
        assert set(archive.namelist()) == expected, archive.namelist()
        assert archive.testzip() is None
        files = {name: hashlib.sha256(archive.read(name)).hexdigest() for name in archive.namelist()}
    manifest = {'maixtool_version': __version__, 'package': package.name,
                'sha256': hashlib.sha256(package.read_bytes()).hexdigest(),
                'bytes': package.stat().st_size, 'files': files}
    package.with_suffix('.manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    print(json.dumps(manifest, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
