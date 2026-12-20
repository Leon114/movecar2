#!/bin/sh
set -eu
cd "$(dirname "$(readlink -f "$0")")"
export PYTHONIOENCODING=UTF-8
export PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_CORETYPE=ARMV8
export OPENBLAS_NUM_THREADS=1
exec 9>"/dev/shm/jetson-usb-vision-$(id -u).lock"
if ! flock -n 9; then
    echo 'USB vision is already running' >&2
    exit 1
fi
mkdir -p maixcam_pc/results_usb_live
rm -f -- maixcam_pc/results_usb_live/stop.request
# The worker's stdout contains per-frame telemetry; discard it in daily use.
# Only one bounded (300-row in-memory window) summary is saved on graceful stop.
exec /usr/bin/python3 maixcam_pc/pc_client.py \
    --host 10.184.132.1 --frames 0 --history-limit 300 --mode green \
    --camera-fps 60 --camera-buffers 1 --capture-format yuv \
    --wire-format nv21 --threads 2 \
    --quality 80 --coalesce-frames --save-mode summary \
    --stop-file maixcam_pc/results_usb_live/stop.request \
    --output maixcam_pc/results_usb_live "$@" >/dev/null
