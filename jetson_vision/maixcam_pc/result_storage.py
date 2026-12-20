"""Small, bounded runtime records; only prune this application's session folders."""
from pathlib import Path
import os
import re
from compat import unlink_if_exists, is_junction

SESSION_NAME = re.compile(r'^\d{8}_\d{6}_[0-9a-f]{6}$')
SAMPLE_NAME = re.compile(r'^frame_\d+\.jpg$')
KNOWN_NAMES = {'results.json', 'pc.log', 'stop.request', '.active.lock'}


class SessionLease:
    """A worker-held lock also survives GUI termination until the worker exits."""
    def __init__(self, folder):
        self.path = Path(folder) / '.active.lock'
        self.file = self.path.open('a+b')
        if self.file.seek(0, 2) == 0:
            self.file.write(b'0')
            self.file.flush()
        self.file.seek(0)
        try:
            if os.name == 'nt':
                import msvcrt
                msvcrt.locking(self.file.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(self.file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self.file.close()
            raise

    def close(self, remove=True):
        if self.file.closed:
            return
        self.file.close()
        if remove:
            unlink_if_exists(self.path)


def prune_sessions(root, keep=3):
    """Keep recent completed sessions; skip active, linked or unfamiliar content."""
    if keep < 1:
        raise ValueError('keep must be positive')
    root = Path(root).resolve()
    if not root.is_dir():
        return []
    completed = []
    for folder in root.iterdir():
        if not SESSION_NAME.fullmatch(folder.name) or not folder.is_dir():
            continue
        if folder.is_symlink() or is_junction(folder) or folder.resolve().parent != root:
            continue
        entries = list(folder.iterdir())
        if not any(p.name in {'results.json','pc.log','.active.lock'} for p in entries):
            continue
        if any(p.is_symlink() or is_junction(p) or not p.is_file() or
               (p.name not in KNOWN_NAMES and not SAMPLE_NAME.fullmatch(p.name)) for p in entries):
            continue
        if (folder / '.active.lock').exists():
            try:
                lease = SessionLease(folder)
            except OSError:
                continue
            lease.close(remove=False)
        completed.append(folder)
    removed = []
    for folder in sorted(completed, key=lambda p:(p.stat().st_mtime_ns,p.name), reverse=True)[keep:]:
        # Recheck absolute targets and active ownership immediately before deletion.
        if folder.resolve().parent != root or folder.is_symlink() or is_junction(folder):
            continue
        if (folder / '.active.lock').exists():
            try:
                lease = SessionLease(folder)
            except OSError:
                continue
            lease.close()
        for file in folder.iterdir():
            if file.is_symlink() or not file.is_file() or (file.name not in KNOWN_NAMES and not SAMPLE_NAME.fullmatch(file.name)):
                break
            file.unlink()
        else:
            folder.rmdir()
            removed.append(folder.name)
    return removed
