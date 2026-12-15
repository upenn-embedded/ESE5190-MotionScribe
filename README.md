# MotionScribe

**Creativity in motion.** A standalone drawing robot built with a Raspberry Pi touchscreen, bare-metal C on an STM32F411 and a four-axis pen arm.

[Watch the physical demo · 3:03](https://drive.google.com/file/d/1pr331Fegfl4WxxYpgO53VG3bhnjaFLOQ/view) · [Website](https://upenn-embedded.github.io/ESE5190-MotionScribe/) · [Interactive command replay](https://upenn-embedded.github.io/ESE5190-MotionScribe/#execution) · [Run without hardware](docs/engineering.md#host-tests)

[![Touchscreen sketch and the pen drawing on paper](docs/assets/touch-to-ink.webp)](https://upenn-embedded.github.io/ESE5190-MotionScribe/#experience)

**Team 08 — Infinity** · University of Pennsylvania · ESE 5190 Smart Devices · Fall 2026<br>
Fangdong Yuan · Haoyu Shi · Ray Lin

## From touch to ink

Draw a sketch or choose one of nine patterns. The Pi sends strokes over I²C. The STM32 plans the entire job, then updates four servo commands every 20 ms and lifts the pen between strokes. The [final report](coursework/MotionScribe_README_Final_Demo.md) documents the physical demo.

**Inside the motion controller** · Fangdong Yuan implemented four-axis inverse kinematics, Cartesian timing and timer-driven replay. A single 40 KB buffer holds the drawing or its abort return. [See why that matters, how mirrored lettering was diagnosed and what the tests prove](docs/verification.md).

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

The released host tests checked 9/9 presets and 19,725 abort-return starting frames. For MIT the peak modeled drawing error was 0.287 mm, comparing the target with forward kinematics from quantized PWM. Physical accuracy and repeatability remain unmeasured. [Bench and course evidence](docs/engineering.md#verification-record) · [STM32 pre-IK captures](coursework/MVP_Demo/)

**Post-release work with AI assistance** added Pi input validation, cross-language regression, clearer clearance diagnostics, CI and the browser replay. [Before and after](docs/verification.md#post-release-review) · [Original v1.0.0](https://github.com/upenn-embedded/ESE5190-MotionScribe/tree/v1.0.0) · [Preservation](docs/preservation.md)

## Quick start

Start with the [three-command host check](docs/engineering.md#host-tests) to exercise the Pi client, planner and replay on a computer. The [CI workflow](.github/workflows/host.yml) also exports the trace and test log.

Follow the [STM32 build and CubeIDE instructions](docs/engineering.md#stm32-build-and-verification) to build `motionscribe_hover.elf` with the `motionscribe-v4-mechanical-roll` preset. For the Raspberry Pi, use the [touchscreen setup and launch instructions](software/user-interface/README.md#build-and-run). Check the [wiring and first-Home sequence](docs/engineering.md#hardware-and-bring-up) before powering the servos.

## Repository structure

```text
software/
  user-interface/     Pi application and I²C client · Haoyu Shi
  path-processing/    protocol, sampler, presets and capture project · Ray Lin
  motion-control/     production firmware and host/bench tests · Fangdong Yuan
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
