#!/bin/sh
set -eu
cd "$(dirname "$(readlink -f "$0")")"
export PYTHONIOENCODING=UTF-8
export PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_CORETYPE=ARMV8
export OPENBLAS_NUM_THREADS=1
exec /usr/bin/python3 maixcam_pc/pc_switch.py "$@"
