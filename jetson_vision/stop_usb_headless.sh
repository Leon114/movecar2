#!/bin/sh
set -eu
cd "$(dirname "$(readlink -f "$0")")"
mkdir -p maixcam_pc/results_usb_live
printf 'stop\n' > maixcam_pc/results_usb_live/stop.request
echo 'Stop requested; the current result will be acknowledged before exit.'
