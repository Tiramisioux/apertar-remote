#!/bin/bash
# Compile the M5StickC remote; with a port, also upload: scripts/build.sh [/dev/cu.usbserial-XXXX]
set -euo pipefail
cd "$(dirname "$0")/.."
CLI="${ARDUINO_CLI:-$(command -v arduino-cli || echo '/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli')}"
FQBN=m5stack:esp32:m5stack_stickc
"$CLI" compile --fqbn "$FQBN" --build-path build/m5stickc_remote m5stickc_remote
if [ $# -ge 1 ]; then
  "$CLI" upload --fqbn "$FQBN" --input-dir build/m5stickc_remote -p "$1" m5stickc_remote
fi
