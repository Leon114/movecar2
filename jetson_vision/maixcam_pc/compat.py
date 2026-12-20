"""Small compatibility helpers for the JetPack 4 Python 3.6 runtime."""
import time

perf_counter_ns = getattr(time, 'perf_counter_ns', lambda: int(time.perf_counter() * 1000000000))


def unlink_if_exists(path):
    try:
        path.unlink()
    except FileNotFoundError:
        pass


def is_junction(path):
    return getattr(path, 'is_junction', lambda: False)()
