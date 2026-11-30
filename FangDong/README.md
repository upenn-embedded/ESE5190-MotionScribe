# MotionScribe | STM32 arm controller

MotionScribe is an ESE 5190 project that turns touchscreen sketches and preset designs into robot arm motion. The Raspberry Pi sends each job over I²C. The STM32 NUCLEO-F411RE plans the path and drives an Adeept V4 arm with four PWM outputs.

## What the demo shows

- **Handwriting and presets.** Both inputs use the same planner and replay controller.
- **Single-button operation.** Press the blue B1 button once to command the initial pose, called Home. A prepared job runs automatically after the arm has been given time to settle.
- **Pen lifts and return.** The arm lifts the pen between strokes and returns to Home at the end. Press B1 during writing to cancel the remaining strokes and return to Home.

The reference demo replays paths with the pen above the work surface. Paper contact and drawing accuracy depend on physical calibration.

## Firmware at a glance

| Stage | What the STM32 does |
|---|---|
| Receive | Validates the job and assembles the input from I²C packets. |
| Plan | Resamples strokes, maps them to the arm workspace, and converts pen-tip positions into bounded PWM frames. |
| Replay | Handles B1 and sends frames to the servo timers on a 20 ms cadence. The wrist holds a fixed 1472 µs command. |

## Repository layout

~~~mermaid
flowchart TD
    Root["FangDong/"] --> Overview["README.md · English overview"]
    Root --> Firmware["STM32F411RE_BareMetal/"]
    Firmware --> Guide["README.md · Chinese firmware guide"]
    Firmware --> Model["ARM_MODEL.md and docs/ · arm model"]
    Firmware --> App["app/ · controller source"]
    Firmware --> Build["cmake/ and platform/ · build and startup"]
    Firmware --> Tests["tests/ · verification"]
    Tests --> Bench["bench/ · PWM scope firmware"]
    Tests --> Host["host/ · software regression tests"]
~~~

## Arm geometry

![Adeept V4 arm geometry from the base and shoulder to the pen tip](STM32F411RE_BareMetal/docs/arm-geometry.svg)

The figure shows measured link distances and the joint names used in firmware. The [arm model](STM32F411RE_BareMetal/ARM_MODEL.md) explains the coordinate assumptions, inverse kinematics and physical calibration.

## Explore the code

| Start here | What you will find |
|---|---|
| [Firmware entry point](STM32F411RE_BareMetal/app/main.c) | Board setup and the main loop |
| [Host tests](STM32F411RE_BareMetal/tests/host/) | Regression tests for the wire protocol, kinematics, trajectory and replay state machine |
| [工程手册 · 中文](STM32F411RE_BareMetal/README.md) | STM32CubeIDE build, wiring, bench tests and troubleshooting |
