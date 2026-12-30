#!/usr/bin/env bash
# Compile and flash over USB:  ./flash.sh [/dev/ttyUSB0]
# Compile and flash over LAN:  ./flash.sh <IP>
set -euo pipefail
cd "$(dirname "$0")"
T="${1:-/dev/ttyUSB0}"
CORE="$HOME/.arduino15/packages/esp32"
OUT="${BUILD_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}/rs485-test-build}"
arduino-cli compile -j 0 --fqbn esp32:esp32:esp32-poe --output-dir "$OUT" . | grep -E 'Sketch|Global'
B="$OUT/rs485-test.ino"
if [[ "$T" == /dev/* ]]; then
  python3 "$CORE"/tools/esptool_py/*/esptool.py --chip esp32 --port "$T" --baud 921600 write_flash -z \
    0x1000 "$B.bootloader.bin" 0x8000 "$B.partitions.bin" \
    0xe000 "$CORE"/hardware/esp32/*/tools/partitions/boot_app0.bin 0x10000 "$B.bin" | grep -vE '%\)'
else
  curl -sS --fail-with-body -m 60 -F "fw=@$B.bin" "http://$T/update"
fi
