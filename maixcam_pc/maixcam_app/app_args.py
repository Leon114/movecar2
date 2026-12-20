"""Command-line options shared by desktop launcher and SSH app startup."""
import argparse
from pathlib import Path
import sys


def parse_app_args(config, argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    # MaixCAM's launcher passes an empty start_param as a positional argument.
    # Keep strict validation for actual options, while accepting that placeholder.
    options = [value for value in argv if value.strip()]
    parser = argparse.ArgumentParser()
    parser.add_argument('--bind', default=config['bind'])
    parser.add_argument('--port', type=int, default=config['port'])
    parser.add_argument('--status-file', type=Path)
    parser.add_argument('--snapshots', type=Path)
    parsed = parser.parse_args(options)
    parsed.launcher_empty_args = len(argv) - len(options)
    return parsed
