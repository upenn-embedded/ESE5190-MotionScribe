# MotionScribe

**Creativity in motion.**

Interactive Creative Robotics · Team 08 — Infinity

University of Pennsylvania · ESE 5190 Smart Devices · Fall 2026

Fangdong Yuan · Haoyu Shi · Ray Lin

[Project website](https://upenn-embedded.github.io/ESE5190-MotionScribe/) · [Final demo video](https://drive.google.com/file/d/1pr331Fegfl4WxxYpgO53VG3bhnjaFLOQ/view) · [Build and bring-up guide](docs/engineering.md)

![The MotionScribe prototype with a touchscreen and tabletop pen arm](docs/assets/prototype.jpg)

## Product overview

Draw on the touchscreen or choose one of nine presets. Tap **Start** to send the job to the arm. It draws each stroke and lifts the pen for transfers. The Raspberry Pi and STM32 run the system without a development PC. The Nucleo's B1 button commands the initial Home pose and cancels active writing with an on-demand return.

## System architecture

```mermaid
flowchart LR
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

### User Interface and Input System (Haoyu Shi)

The Pi handles touch events, collects ordered handwriting strokes, previews patterns, and sends preset IDs or point records through the I²C client. [Interface module](software/user-interface/)

### Path Processing and Adaptive Resampling (Ray Lin)

On the STM32, the path layer validates wire commands, preserves stroke boundaries, loads packed preset points, and adaptively samples curves while retaining corners. [Path-processing module](software/path-processing/)

### Embedded Firmware and Robotic Arm Control (Fangdong Yuan)

The bare-metal application maps the path into the writing workspace, plans Cartesian speeds and pen clearance, and solves analytical four-axis IK for quantized servo commands. Hardware timers generate PWM while replay applies successive frames every 20 ms. [Motion-control module](software/motion-control/)

### Hardware and Mechanical Design

The team adapted an Adeept ADA031 V4.0 arm to draw using a passive compliant pen holder designed by Haoyu Shi and Ray Lin. Fangdong Yuan and Ray Lin led system bring-up. [Wiring, geometry and fabrication records](hardware/) · [Contributions](CONTRIBUTORS.md)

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

## Quick start

Install the toolchain and device pack listed in the [engineering guide](docs/engineering.md#stm32-build-and-verification). From the repository root:

```sh
cd software/motion-control
cmake --preset motionscribe-v4-mechanical-roll
cmake --build --preset motionscribe-v4-mechanical-roll
```

The ELF and HEX are in `software/motion-control/build/motionscribe-v4-mechanical-roll/`. On the Pi, install the [interface dependencies](software/user-interface/README.md) and run `bash software/user-interface/start_motionscribe.sh` from the repository root.

## Validation

The team demonstrated drawing on paper at Demo Day. The production Host suite covers all nine presets, multi-stroke handwriting, and 19,725 B1 abort-return starting frames. The Host checks use nominal kinematics and commanded PWM. The physical demo and archived pre-IK captures provide separate hardware evidence. [Reports and datasets](coursework/README.md)

## Where to start

| Problem | First files to check |
| --- | --- |
| Touch input, GUI or startup | [Pi application](software/user-interface/motionscribe_auto_points_ui.py) and [launcher](software/user-interface/start_motionscribe.sh) |
| I²C transport or input limits | [Pi client](software/user-interface/motionscribe_point_transport.py), [wire contract](docs/protocol.md) and [STM32 target](software/motion-control/drivers/i2c_target.c) |
| Preset lettering or sampling | [Preset points](software/path-processing/Core/Src/preset_data.inc) and [adaptive planner](software/path-processing/Core/Src/path_planner.c) |
| Orientation, drawing height or B1 | [Cartesian planner](software/motion-control/app/hover_plan.c), [calibration](software/motion-control/app/v4_calibration_config.h) and [replay](software/motion-control/app/replay.c) |
| Build, flash, fabrication or deeper debugging | [Engineering guide](docs/engineering.md), [hardware index](hardware/README.md) and [中文维护指南](software/motion-control/developer-notes.zh.md) |
