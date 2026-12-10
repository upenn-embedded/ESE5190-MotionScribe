# Embedded Firmware & Robotic Arm Control

[Project home](../../README.md) · [Path processing](../path-processing/README.md) · [Pi interface](../user-interface/README.md)

Fangdong Yuan developed the arm model, four-axis coordination, Cartesian timing, servo mapping and PWM replay. The bare-metal application takes sampled jobs, plans motion and updates four servo commands through TIM2 and TIM3.

## Important files

| Entry | Responsibility |
| --- | --- |
| [app/main.c](app/main.c), [motion_task.c](app/motion_task.c) | Startup, service loop, task ownership and frame publication |
| [app/hover_plan.c](app/hover_plan.c) | Coordinate mapping, lift/travel/lower, velocity lookahead, sampled IK and return planning |
| [app/v4_kinematics.h](app/v4_kinematics.h), [v4_coordination.h](app/v4_coordination.h) | Analytical FK/IK, joint coordination and PWM quantization |
| [app/replay.c](app/replay.c), [drivers](drivers/) | Home, B1 cancellation, 20 ms replay and peripheral I/O |
| [protocol](protocol/), [motion/sources.cmake](motion/sources.cmake) | Wire adapter and shared ARM/Host source list |

## Library use

Initialize the path model with `v4_path_model_init()`. Pose APIs work in millimetres and radians. A `ServoFrame` holds four microsecond commands. `hover_plan()` accepts a preset or ordered handwriting and produces a complete frame buffer. Check `MotionStatus` before using the output. The planner and return planner share temporary storage. Call them serially and keep callbacks non-reentrant.

## Build, configuration and tests

Use the `motionscribe-v4-mechanical-roll` CMake preset with the [toolchain and CubeIDE instructions](../../docs/engineering.md#stm32-build-and-verification). The [path-processing Core](../path-processing/Core/) is shared directly with Host. The modules link into one production image.

- [Mechanical calibration](app/v4_calibration_config.h) and [motion profile](app/v4_motion_profile_config.h) hold the runtime values. [Physical references and wiring](../../hardware/README.md) explain their origins.
- [Host tests](tests/host/) cover FK/IK, paths, packet handling, replay and cancellation. [PWM bench tools](tests/bench/) provide separate scope and travel targets.
- [中文维护笔记](developer-notes.zh.md) covers physical bring-up, diagnostics and API examples.
