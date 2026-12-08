#!/usr/bin/env bash
# Safe installation: backs up existing UI/autostart, never changes STM32 firmware.
set -euo pipefail
SOURCE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET="$HOME/raspberry_test"
DEST="$HOME/.config/labwc/autostart"
BACKUP="$TARGET/backups/auto_points_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$TARGET" "$BACKUP" "$(dirname "$DEST")"
for file in motionscribe_auto_points_ui.py motionscribe_point_transport.py start_motionscribe.sh; do
    [[ -f "$SOURCE/$file" ]] || { echo "Missing $SOURCE/$file" >&2; exit 1; }
    if [[ -f "$TARGET/$file" ]]; then cp -p "$TARGET/$file" "$BACKUP/$file"; fi
    cp -p "$SOURCE/$file" "$TARGET/$file"
done
chmod +x "$TARGET/start_motionscribe.sh"
if [[ -f "$DEST" ]]; then
    cp -p "$DEST" "$BACKUP/labwc_autostart.before"
fi
MARKER='# MotionScribe AUTO_POINTS boot launcher'
if ! grep -Fq "$MARKER" "$DEST" 2>/dev/null; then
    printf '\n%s\n%s &\n' "$MARKER" "$TARGET/start_motionscribe.sh" >> "$DEST"
fi
printf '\n[OK] Installed updated UI and point transport into %s\n' "$TARGET"
printf '[OK] labwc autostart entry: %s\n' "$DEST"
printf '[OK] Backups: %s\n' "$BACKUP"
printf '[NEXT] Ensure Raspberry Pi OS desktop auto-login is enabled: sudo raspi-config nonint do_boot_behaviour B4\n'
printf '[NEXT] Reboot when ready; GPIO wiring + STM32 PWM safety must be checked first.\n'
