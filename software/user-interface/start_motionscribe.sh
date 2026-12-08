#!/usr/bin/env bash
# Starts the MotionScribe UI inside the Raspberry Pi OS labwc desktop session.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
STATE="$HOME/raspberry_test"
LOGS="$STATE/ui_logs"
mkdir -p "$LOGS"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
export WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}"
export SDL_VIDEODRIVER=wayland
export SDL_AUDIODRIVER=dummy
cd "$ROOT"
PY="$STATE/.venv_sys/bin/python"
if [[ ! -x "$PY" ]]; then PY=/usr/bin/python3; fi
# Only one copy of the updated UI should run. Avoid competing I2C commands.
exec /usr/bin/flock -n "$STATE/.auto_points_ui.lock" \
  "$PY" -u "$ROOT/motionscribe_auto_points_ui.py" \
  --device "${MOTIONSCRIBE_TOUCH_DEVICE:-/dev/input/event4}" \
  --i2c \
  --i2c-bus 1 \
  --i2c-address 0x42 >> "$LOGS/motionscribe_autostart.log" 2>&1
