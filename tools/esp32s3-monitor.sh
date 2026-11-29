#!/usr/bin/env bash
# Serial monitor for ESP32-S3 via USB-Serial-JTAG with auto-reset
# Uses pyserial — cat doesn't reliably read USB-Serial-JTAG CDC devices on macOS.
# Lines typed at a terminal are sent to the board (tools/serial-monitor.py).
# Usage: esp32s3-monitor.sh <port> [baud]

set -euo pipefail

port="${1:?Usage: esp32s3-monitor.sh <port> [baud]}"
baud="${2:-115200}"

# --s3-reset resets the board so the boot messages show.
exec uvx --from pyserial python3 "$(dirname "$0")/serial-monitor.py" "$port" "$baud" --s3-reset
