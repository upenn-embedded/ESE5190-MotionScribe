# User Interface & Input System

[Project home](../../README.md) · [Path processing](../path-processing/README.md) · [Motion control](../motion-control/README.md)

Haoyu Shi developed the Raspberry Pi touchscreen interface, stroke capture, input preprocessing, presets and I²C client. The Pi sends ordered canvas pixels or a preset ID. STM32 motion control sets the physical scale and motion.

## Important files

| File | Responsibility |
| --- | --- |
| [Touchscreen application](motionscribe_auto_points_ui.py) | Input events, stroke capture, preview and task submission |
| [I²C client](motionscribe_point_transport.py) | Packet assembly, upload, status polling and logs |
| [Launcher](start_motionscribe.sh) and [autostart installer](install_autostart.sh) | Desktop startup and deployment |

## Build and run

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

## Operation and diagnostics

Choose a preset, then press **Start** to send its ID. Handwriting **Start** uploads ordered strokes. **Reset** clears the local canvas. B1 controls Home and cancellation on the STM32. The Pi checks the 384-point and 64-stroke budgets before transmission. Use the I²C options shown by `--help`. The disabled serial transport and unused sequence flags have been removed. Preview pause and reset are local only. A successful plan ACK can arrive while replay still owns the buffer. If a job is busy, wait for the terminal result and the return to Home before submitting again.

The UI log is `~/raspberry_test/ui_logs/motionscribe_autostart.log`; protocol transactions are under `~/raspberry_test/point_transfer_logs/`. Run `python3 motionscribe_auto_points_ui.py --self-test` and `python3 motionscribe_point_transport.py --self-test` for offline geometry and mock transport checks. The [post-release loopback](../../docs/verification.md) runs both sides of the wire protocol with a simulated clock. Read the [wire contract](../../docs/protocol.md) and [system bring-up guide](../../docs/engineering.md) for integration details.
