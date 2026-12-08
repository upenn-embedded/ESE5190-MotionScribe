# MotionScribe

**Creativity in motion.**

Interactive creative robotics · Team 08 — Infinity · University of Pennsylvania
ESE 5190 Smart Devices · Fall 2026

[Project website](https://upenn-embedded.github.io/ESE5190-MotionScribe/) · [Final demo video](https://drive.google.com/file/d/1pr331Fegfl4WxxYpgO53VG3bhnjaFLOQ/view) · [Reproduce the system](docs/engineering.md)

![MotionScribe prototype with Raspberry Pi touchscreen and the tabletop pen arm](docs/assets/prototype.jpg)

## Touchscreen to ink

Draw on the touchscreen or choose one of nine presets. Tap **Start** and the arm reproduces the strokes on paper, lifting between disconnected paths. The Raspberry Pi and STM32 handle operation without a development PC. Press the Nucleo's B1 button to issue the initial Home command, or to cancel a drawing and request a return from the last commanded pose.

## System architecture

```mermaid
flowchart LR
  UI["Raspberry Pi · touchscreen"] -->|"I²C · 0x42"| Task["STM32F411RE · task parser"]
  Task --> Path["Ray · stroke boundaries and adaptive sampling"]
  Path --> Motion["STM32 · Cartesian lookahead and four-axis IK"]
  Motion --> Replay["20 ms PWM replay"]
  Replay --> Arm["V4.0 arm · compliant pen holder"]
  B1["B1"] --> Task
```

- **Interface.** The Pi previews selections, submits a preset ID or a handwriting point list in capture order, and polls STM32 task status.
- **Motion.** Ray's path library preserves stroke boundaries and sampled corners. FangDong's planner scales and places the strokes, adds lift and transit, applies Cartesian speed lookahead, then solves analytical IK and quantizes coordinated yaw, shoulder, elbow, and wrist-roll commands.
- **Execution.** Bare-metal TIM2/TIM3 drive four servo channels. The foreground replay advances every 20 ms. A cancelled job keeps its last commanded pose as the starting point for one return plan.
- **Hardware.** A Raspberry Pi 4B with a 7-inch touchscreen and a NUCLEO-F411RE control an Adeept ADA031 V4.0 arm. A passive compliant pen holder accommodates small contact-height variations. See the [wiring and build guide](docs/engineering.md#hardware-and-bring-up).

## Validation

The team demonstrated physical drawing at Demo Day. The final firmware's production-rule Host regression passed all nine presets and 19,725 abort-return starting frames. These are software results for nominal kinematics and commanded PWM. Measured ink accuracy, long-run physical repeatability, and clearance across other installations remain unverified. The six text presets use the integrated typography revision.

[Final engineering report](coursework/MotionScribe_README_Final_Demo.md) · [Course evidence and reports](coursework/README.md)

## Quick start

Clone this repository, install CMake, Ninja, Arm GNU Toolchain and the STM32F4 Device Family Pack, then run:

```sh
cd FangDong/STM32F411RE_BareMetal
cmake --preset motionscribe-v4-mechanical-roll
cmake --build --preset motionscribe-v4-mechanical-roll
```

The ELF and HEX are in `build/motionscribe-v4-mechanical-roll/`. For the Pi, install the packages and identify the touch device in the [interface guide](interface/raspberry-pi/README.md), then run `bash interface/raspberry-pi/start_motionscribe.sh` from the repository root. The [engineering guide](docs/engineering.md) covers CubeIDE download, host tests, and startup order.

## Repository map

| Directory | Responsibility |
| --- | --- |
| [FangDong/STM32F411RE_BareMetal](FangDong/STM32F411RE_BareMetal) | Production STM32 app, planner, coordination, configuration, peripheral drivers, Host and PWM bench tests |
| [Ray/Adaptive_Resampling](Ray/Adaptive_Resampling) | Pinned path and protocol library, presets, and an independent CubeIDE pre-IK capture fixture |
| [interface/raspberry-pi](interface/raspberry-pi) | Touchscreen app, I²C client and desktop launcher |
| [docs](docs) | GitHub Pages site, engineering guide and protocol contract |
| [coursework](coursework) | Proposal, sprints, final report, and original evidence |

FangDong and Ray retain their stable firmware and library paths for existing CubeIDE launches and the pinned integration. Product hardware and calibration are documented in the [arm model](FangDong/STM32F411RE_BareMetal/ARM_MODEL.md), [bring-up guide](docs/engineering.md), and coursework evidence.

[Development and troubleshooting](docs/engineering.md) · [I²C contract](docs/protocol.md) · [中文维护指南](FangDong/STM32F411RE_BareMetal/Note.md)

**Authors** Fangdong Yuan · Haoyu Shi · Ray Lin. [Contributions](CONTRIBUTORS.md)
