# MotionScribe · STM32 controller

The Raspberry Pi sends handwriting or a preset ID over I²C. The STM32 NUCLEO-F411RE plans the pen path, checks the trajectory and B1 returns, then replays four servo targets on a 20 ms frame clock.

The current integration preset is `motionscribe-v4-mechanical-roll`. It uses four-axis IK, active wrist roll, mechanical Home, and the same 3× scale for presets and handwriting. Its PWM pins are held low while physical calibration is pending. The compatibility Roll PWM-on preset is also compile-gated until the S4 slope and safe travel are confirmed. The `motionscribe-v4-mechanical-fixed` preset uses the same geometry with zero commanded roll for comparison.

| Start here | What you will find |
|---|---|
| [中文开发指南](STM32F411RE_BareMetal/Note.md) | Workflow, API examples, parameter tuning, build commands, and bench procedures |
| [Arm model and calibration](STM32F411RE_BareMetal/ARM_MODEL.md) | Geometry, Home, legacy calibration references, and preset verification |
| [Build presets](STM32F411RE_BareMetal/CMakePresets.json) | Integration, fixed-wrist, and independent PWM bench targets |
| [Firmware entry point](STM32F411RE_BareMetal/app/main.c) | Board startup, replay, communication service, and planning |
| [Host regressions](STM32F411RE_BareMetal/tests/host/CMakeLists.txt) | Kinematics, trajectory and return checks, protocol, and B1 state machine |

Open `FangDong/` as a workspace folder to use the checked-in VS Code CMake and ST-LINK settings. The default debug configuration points to the PWM-off four-axis ELF. For STM32CubeIDE, follow the [developer guide](STM32F411RE_BareMetal/Note.md#e-构建测试与运行).
