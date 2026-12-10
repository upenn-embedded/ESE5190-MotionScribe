# MotionScribe

**Creativity in motion.**

Interactive Creative Robotics · Team 08 — Infinity

University of Pennsylvania · ESE 5190 Smart Devices · Fall 2026

Fangdong Yuan · Haoyu Shi · Ray Lin

## Product overview

MotionScribe turns touchscreen sketches and nine built-in patterns into ink drawings. The Raspberry Pi captures and previews the input, then sends a job to the STM32. The arm draws each stroke and lifts the pen between strokes. The system runs without a development PC. On the Nucleo, B1 commands Home at startup and cancels active drawing with an on-demand return.

## Final demonstration

![The assembled MotionScribe prototype with its touchscreen and four-axis pen arm](docs/assets/prototype-mobile.jpg)

The team demonstrated drawing on paper at Demo Day. [Watch the final demo (3:03)](https://drive.google.com/file/d/1pr331Fegfl4WxxYpgO53VG3bhnjaFLOQ/view) · [Project website](https://upenn-embedded.github.io/ESE5190-MotionScribe/) · [Final report](coursework/MotionScribe_README_Final_Demo.md)

## System architecture

```mermaid
flowchart TD
  Touch["7-inch touchscreen"] --> UI["User interface<br/>Haoyu Shi · Raspberry Pi"]
  UI -->|"I²C · 0x42"| RX
  subgraph MCU["NUCLEO-F411RE"]
    RX["Task reception and validation"] --> Path["Path processing<br/>Ray Lin"]
    Path --> Motion["Lookahead, four-axis IK and PWM<br/>Fangdong Yuan"]
    Motion --> Replay["20 ms replay"]
  end
  B1["B1"] --> Replay
  Replay --> Arm["Adeept V4.0 · four servos and compliant pen holder"]
```

## Engineering modules

### User Interface & Input System (Haoyu Shi)

The Pi handles touch events, collects ordered handwriting strokes, previews patterns, and sends preset IDs or point records through the I²C client. [Interface module](software/user-interface/)

### Path Processing & Adaptive Resampling (Ray Lin)

On the STM32, the path layer validates wire commands, preserves stroke boundaries, loads packed preset points, and adaptively samples curves while retaining corners. [Path-processing module](software/path-processing/)

### Embedded Firmware & Robotic Arm Control (Fangdong Yuan)

The bare-metal application maps the sampled path to the workspace and schedules pen clearance and Cartesian speed. Analytical inverse kinematics coordinates base yaw and wrist roll while shoulder and elbow pitch keep the pen tip on its target path. Replay sends four quantized servo commands to the timers every 20 ms. [Motion-control module](software/motion-control/)

### Hardware and Mechanical Design

The drawing setup uses an Adeept ADA031 V4.0 arm and a passive compliant pen holder. [Wiring, geometry and fabrication records](hardware/)

## Validation

The v1.0.0 production-rule host record covers nine presets, multi-stroke handwriting and 19,725 B1 abort-return starting frames. It checks commanded PWM against nominal kinematics. The final demo and archived STM32 pre-IK captures document physical operation and on-board path processing. [Verification record](docs/engineering.md#verification-record) · [Course archive](coursework/README.md)

## Quick start

Follow the [STM32 build and CubeIDE instructions](docs/engineering.md#stm32-build-and-verification) to build `motionscribe_hover.elf` with the `motionscribe-v4-mechanical-roll` preset. For the Raspberry Pi, use the [touchscreen setup and launch instructions](software/user-interface/README.md#build-and-run). Check the [wiring and first-Home sequence](docs/engineering.md#hardware-and-bring-up) before powering the servos.

## Repository structure

```text
software/
  user-interface/     Pi application and I²C client · Haoyu Shi
  path-processing/    protocol, sampler, presets and capture project · Ray Lin
  motion-control/     production firmware and Host/bench tests · Fangdong Yuan
hardware/             wiring, arm model, BOM and fabrication references
docs/                 integration guide, protocol contract and GitHub Pages
coursework/           proposals, reports and original verification evidence
```

## Where to start

| Problem | First files to check |
| --- | --- |
| Touch input, GUI or startup | [Pi application](software/user-interface/motionscribe_auto_points_ui.py) and [launcher](software/user-interface/start_motionscribe.sh) |
| I²C transport or input limits | [Pi client](software/user-interface/motionscribe_point_transport.py), [wire contract](docs/protocol.md) and [STM32 target](software/motion-control/drivers/i2c_target.c) |
| Preset lettering or sampling | [Preset points](software/path-processing/Core/Src/preset_data.inc) and [adaptive planner](software/path-processing/Core/Src/path_planner.c) |
| Orientation, drawing height or B1 | [Cartesian planner](software/motion-control/app/hover_plan.c), [calibration](software/motion-control/app/v4_calibration_config.h) and [replay](software/motion-control/app/replay.c) |
| Build, flash, fabrication or deeper debugging | [Engineering guide](docs/engineering.md), [hardware index](hardware/README.md) and [中文维护指南](software/motion-control/developer-notes.zh.md) |

## Team and contributions

Haoyu Shi and Ray Lin designed the compliant pen holder. Fangdong Yuan and Ray Lin led system bring-up. All three tested and demonstrated the system. [Individual and shared contributions](CONTRIBUTORS.md) · [Demo firmware tag v1.0.0](https://github.com/upenn-embedded/ESE5190-MotionScribe/tree/v1.0.0)
