# Path Processing & Adaptive Resampling

[Project home](../../README.md) · [Pi interface](../user-interface/README.md) · [Motion control](../motion-control/README.md)

Ray Lin developed the stroke representation, protocol parser, preset library, adaptive resampling and on-board pre-IK capture. The library accepts ordered handwriting or a preset ID and emits sampled points and phase markers for motion control.

## Important files

| File | Responsibility |
| --- | --- |
| [Core/Inc/motion.h](Core/Inc/motion.h) | Stroke records, phases, plan status and path interface |
| [Core/Src/path_planner.c](Core/Src/path_planner.c) | Stroke boundaries, centripetal Catmull–Rom sampling, corners and pre-IK points |
| [Core/Src/preset_library.c](Core/Src/preset_library.c) and [preset_data.inc](Core/Src/preset_data.inc) | Preset IDs, packed 1/64-pixel coordinates, and stroke offsets, including the validated typography revision |
| [Core/Src/i2c_protocol.c](Core/Src/i2c_protocol.c) | 64-byte request dispatch, checksum, sequencing, upload and captured-data reads |

## Interfaces and configuration

The Pi sends ordered signed pixel coordinates and stroke IDs or one preset ID. `plan_stroke` and `plan_preset_stroke` supply sampled path points and phase markers for the [motion-control planner](../motion-control/). That planner maps them to the physical workspace and applies its own Cartesian timing and four-axis servo model. See the [I²C contract](../../docs/protocol.md).

## Build, capture and test

ARM and host builds use the production subset directly from this directory. For build commands, see the [engineering guide](../../docs/engineering.md#stm32-build-and-verification). The standalone project retains its original CubeMX structure, HAL configuration, linker files and [vendor drivers and licenses](Drivers/). Open this directory as the existing `Adaptive_Resampling_Test` project to use the capture fixture. The standalone target is separate from the product launch. Exercise the shared library via the [production Host tests](../motion-control/tests/host/) and inspect [archived pre-IK captures](../../coursework/MVP_Demo/) when debugging sampling.
