# User Interface and Input System

Maintainer: Haoyu Shi. The Pi turns touch events into ordered canvas pixels and sends handwriting records or a preset ID over I²C. Firmware determines physical scale and motion.

Use Raspberry Pi OS with a desktop session (labwc/Wayland on the reference build) and Python 3. The UI needs `pygame` and `evdev`. The production client uses Linux `fcntl` and `/dev/i2c-1`. Install and enable I²C:

```sh
sudo apt update
sudo apt install python3-pygame python3-evdev i2c-tools
sudo raspi-config nonint do_i2c 0
```

Give the desktop user access to the I²C and touch event devices. On Raspberry Pi OS, the usual groups are `i2c` and `input`; log out and back in after changing group membership. Verify wiring and permissions before opening the UI.

```sh
cd software/user-interface
python3 motionscribe_auto_points_ui.py --list-devices
MOTIONSCRIBE_TOUCH_DEVICE=/dev/input/event4 bash start_motionscribe.sh
```

Replace `/dev/input/event4` with the touchscreen reported by the first command. The launcher uses bus 1, address `0x42`, one UI instance and logs under `~/raspberry_test/`. For desktop autostart, run `bash install_autostart.sh` from this directory. The installer copies the scripts to `~/raspberry_test` and backs up the existing files. Set `MOTIONSCRIBE_TOUCH_DEVICE` in the desktop environment if the installation uses a different input node.

Choose a preset, then press **Start** to send its ID. Handwriting **Start** uploads ordered strokes. **Reset** clears the local canvas. B1 controls Home and cancellation on the STM32. If a job is busy, wait for the terminal result and the return to Home before submitting again.

The UI log is `~/raspberry_test/ui_logs/motionscribe_autostart.log`; protocol transactions are under `~/raspberry_test/point_transfer_logs/`. Run `python3 motionscribe_auto_points_ui.py --self-test` and `python3 motionscribe_point_transport.py --self-test` for offline geometry and mock transport checks. Read the [wire contract](../../docs/protocol.md) and [system bring-up guide](../../docs/engineering.md) for integration details.
