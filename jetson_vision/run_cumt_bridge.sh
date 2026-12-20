#!/bin/sh
# Jetson CUMT Unified Vision + Side Wide-Angle QR + Wi-Fi Debug Stream launcher
# - Automatically reads ./vision_config.json (hot-reloads target_u/v and optional custom HSV)
# - With --wifi-auto-gate, automatically disables TCP:9200 debug stream when codex-wifi-off is active
# - Extra CLI args override vision_config.json, e.g.:
#     ./run_cumt_bridge.sh --stm32-uart /dev/ttyTHS1
#     ./run_cumt_bridge.sh --no-wifi-stream
set -eu
DIR="$(dirname "$(readlink -f "$0")")"
cd "$DIR"
export PYTHONIOENCODING=UTF-8
export PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_CORETYPE=ARMV8
export OPENBLAS_NUM_THREADS=1
exec /usr/bin/python3 maixcam_pc/jetson_cumt_bridge.py \
    --config "$DIR/vision_config.json" \
    --wifi-auto-gate \
    "$@"
