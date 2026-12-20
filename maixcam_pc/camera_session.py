"""Run the camera server with exclusive use of the launcher's media resources.

The launcher daemon is paused only for this session. Its menu exits gracefully;
the daemon resumes after the child process (including SDK exit cleanup) exits.
No boot, Wi-Fi, firmware or kernel module settings are changed.
"""
import argparse
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

LAUNCHER = '/maixapp/apps/launcher/launcher'
DAEMON = LAUNCHER + '_daemon'
ION = Path('/sys/kernel/debug/ion/cvi_carveout_heap_dump/summary')


def process_identity(pid):
    try:
        proc = Path('/proc') / str(pid)
        fields = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
        if fields[0] == 'Z':
            return None
        return (str((proc / 'exe').resolve(strict=True)), fields[19])
    except (FileNotFoundError, ProcessLookupError):
        return None


def find_processes(executable):
    result = {}
    for proc in Path('/proc').iterdir():
        if proc.name.isdigit():
            identity = process_identity(int(proc.name))
            if identity and identity[0] == executable:
                result[int(proc.name)] = identity
    return result


def log_memory(stage):
    try:
        print('CAMERA_SESSION_ION ' + stage + '\n' + ION.read_text(), flush=True)
    except OSError as exc:
        print('CAMERA_SESSION_ION unavailable: ' + str(exc), flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bind', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=9100)
    parser.add_argument('--program', type=Path, default=Path(__file__).with_name('device_server.py'),
                        help='Alternate device entry point for application verification')
    parser.add_argument('--uart-device')
    parser.add_argument('--uart-baud', type=int, default=115200)
    parser.add_argument('--uart-color', choices=['red', 'green', 'blue'], default='green')
    parser.add_argument('--uart-echo-test', action='store_true')
    parser.add_argument('--program-args', nargs=argparse.REMAINDER, default=[])
    args = parser.parse_args()
    if args.uart_echo_test and not args.uart_device:
        parser.error('--uart-echo-test requires --uart-device')
    child = None
    paused = {}

    def stop_requested(signum, frame):
        if child is not None and child.poll() is None:
            # MaixPy handles SIGINT with its normal Python exit/cleanup path.
            child.send_signal(signal.SIGINT)
        else:
            raise KeyboardInterrupt

    signal.signal(signal.SIGINT, stop_requested)
    signal.signal(signal.SIGTERM, stop_requested)
    with open('/tmp/maixcam_pc_camera_session.lock', 'a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            menus = find_processes(LAUNCHER)
            daemons = find_processes(DAEMON)
            if len(daemons) > 1 or len(menus) > 1:
                raise RuntimeError('Unexpected launcher process count; no processes changed')
            for pid, identity in daemons.items():
                state = (Path('/proc') / str(pid) / 'status').read_text()
                if any(line.startswith('State:') and line.split()[1] in ('T', 't')
                       for line in state.splitlines()):
                    raise RuntimeError('Launcher daemon already paused by another session')
                if process_identity(pid) != identity:
                    raise RuntimeError('Launcher daemon changed during preparation')
                os.kill(pid, signal.SIGSTOP)
                paused[pid] = identity
            # Rescan after pausing the supervisor so it cannot respawn a menu.
            menus = find_processes(LAUNCHER)
            for pid, identity in menus.items():
                if process_identity(pid) == identity:
                    os.kill(pid, signal.SIGINT)
            deadline = time.monotonic() + 8
            while find_processes(LAUNCHER):
                if time.monotonic() >= deadline:
                    raise RuntimeError('Menu did not exit gracefully; camera not started')
                time.sleep(0.1)
            print('CAMERA_SESSION_MENU_RELEASED', flush=True)
            log_memory('before_camera')
            command = [sys.executable, '-u', str(args.program),
                       '--bind', args.bind, '--port', str(args.port)]
            if args.uart_device:
                command += ['--uart-device', args.uart_device, '--uart-baud', str(args.uart_baud),
                            '--uart-color', args.uart_color]
                if args.uart_echo_test:
                    command.append('--uart-echo-test')
            command += args.program_args
            child = subprocess.Popen(command, start_new_session=True)
            returncode = child.wait()
            log_memory('after_camera')
            return returncode
        finally:
            if child is not None and child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    # Do not restart the menu on top of a stuck capture process.
                    print('CAMERA_SESSION_CHILD_STUCK: menu remains paused; inspect child PID %d'
                          % child.pid, flush=True)
                    paused.clear()
            for pid, identity in paused.items():
                if process_identity(pid) == identity:
                    os.kill(pid, signal.SIGCONT)
                    print('CAMERA_SESSION_DAEMON_RESUMED pid=%d' % pid, flush=True)
            if paused:
                deadline = time.monotonic() + 5
                while not find_processes(LAUNCHER) and time.monotonic() < deadline:
                    time.sleep(0.1)
                print('CAMERA_SESSION_MENU_RESTORED=%s' % bool(find_processes(LAUNCHER)),
                      flush=True)


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
