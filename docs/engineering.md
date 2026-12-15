# Build, integration and troubleshooting

[Project home](../README.md) · [Protocol](protocol.md) · [Hardware](../hardware/README.md) · [Team ownership](../CONTRIBUTORS.md)

## STM32 build and verification

Use `main` for maintenance or `v1.0.0` to reproduce the course release. [Host tests](#host-tests) run without the embedded toolchain. Install CMake 3.25 or later, Ninja, and Arm GNU Toolchain (reproduced with STM32 GNU 14.3.1). Install `STMicroelectronics.stm32f4xx_dfp` 1.2.0 via the STM32Cube pack manager. CMake fetches CMSIS Core 5.9.0 and ST CMSIS Device F4 2.6.11 and checks their release archive SHA-256 hashes. Set `CMSIS_PACK_ROOT` for a nondefault pack location and `CUBE_BUNDLE_PATH` to the installed ST tool bundle if its compiler is outside PATH.

```sh
cd software/motion-control
cmake --preset motionscribe-v4-mechanical-roll
cmake --build --preset motionscribe-v4-mechanical-roll
```

### Host tests

From the repository root use CMake 3.25+, a native C11 compiler and Python 3.9+ for the loopback. This path uses the Python standard library and local C sources. No STM32 packs, Pi packages, device or servo connection are required.

```sh
cmake -S software/motion-control/tests/host -B build/host -DCMAKE_BUILD_TYPE=Release -DMOTIONSCRIBE_PHASE2_MODE=3 -DMOTIONSCRIBE_TEST_PRODUCTION_LIMITS=ON -DMOTIONSCRIBE_TEST_PI=ON
cmake --build build/host --config Release
ctest --test-dir build/host -C Release --no-tests=error --output-on-failure
```

Expect 8 passing tests including `pi_to_replay`. Omit the Python option in a fresh build directory for the seven C-only cases. The tagged release predates the loopback. For the independent Pi self-tests run [these two commands](../software/user-interface/README.md#operation-and-diagnostics). See [results, caveats and trace reproduction](verification.md). To build the firmware or bench targets, return to `software/motion-control`.

### CubeIDE download and bench targets

The ARM build emits `motionscribe_hover.elf` and `motionscribe_hover.hex` under `build/motionscribe-v4-mechanical-roll`. In STM32CubeIDE, configure an STM32 C/C++ debug launch for the NUCLEO-F411RE using ST-LINK/SWD. Set the built ELF in **Main** and the **Startup** download list and enable verification. The firmware project is now `software/motion-control`. Update any previous workspace link and source lookup to this directory. From a supported posture with servo power isolated, download and verify before resuming the MCU. The **pwm-scope** and **pwm-travel** CMake build presets provide separate four-channel and single-axis bench tools. See the [firmware guide](../software/motion-control/README.md) and [中文 Note](../software/motion-control/developer-notes.zh.md).

### Diagnostics and shared sources

From the repository root, the host test build links the same motion sources with I/O mocks. Run the built `trajectory_test --production-audit` for the compact preset acceptance report, `--transition-trace` for all-phase PWM/FK output, or `--fidelity` for raw, sampled and command draw coordinates. The optional `plot_fidelity.py` helper needs NumPy and Matplotlib. Keep its CSV output in `build/` or a scratch directory. A multi-config generator places executables under `build/host/Release/`. A single-config generator places them directly under `build/host/`.

The [CMake dependency](../software/motion-control/cmake/ray-core.cmake) uses the path-processing Core beside motion-control. The ARM and host targets compile the same protocol, sampling and preset sources from the same checkout. The separate [capture project](../software/path-processing/README.md#build-capture-and-test) uses its own HAL and licenses. The [course archive](../coursework/README.md) holds the early simulation.

## Verification record

[Post-release regression and evidence limits](verification.md) · [Preservation checklist](preservation.md)

| Evidence | v1.0.0 result |
| --- | --- |
| Production-rule host regression | 7/7 CTest cases, 9/9 presets, multi-stroke handwriting, 9/9 representative zero-preload contact points and 19,725 abort-return starting frames. [Detailed record](../software/motion-control/developer-notes.zh.md#f-当前验证结果与联调配置) |
| ARM image | 38,008 bytes in Flash and 89,872 bytes in static SRAM (`.data` + `.bss`), plus a 1,536-byte linker heap/stack reservation. Actual peak stack use was not measured. |
| Hardware evidence | Demo Day drawing and [on-board pre-IK captures](../coursework/MVP_Demo/). Host TCP metrics describe nominal geometry and commanded PWM. Physical TCP accuracy, clearance and repeatability require assembly-specific checks. |

## Runtime and library boundaries

| Stage | Source and contract |
| --- | --- |
| Touchscreen and transport · Haoyu Shi · Raspberry Pi | [Pi interface](../software/user-interface). Preset IDs select committed STM32 paths. Handwriting uses pixel coordinates and ordered stroke IDs. |
| Board and tasks · Fangdong Yuan · STM32 | [main.c](../software/motion-control/app/main.c), [I²C driver](../software/motion-control/drivers/i2c_target.c), [wire adapter](../software/motion-control/protocol/wire_task_data.c) and [motion_task.c](../software/motion-control/app/motion_task.c). The foreground owns task planning and frames, while the I²C target receives transactions. |
| Path sampling · Ray Lin · STM32 | [Ray planner](../software/path-processing/Core/Src/path_planner.c), [preset data](../software/path-processing/Core/Src/preset_data.inc) and [hover_plan.c](../software/motion-control/app/hover_plan.c). The resampler retains corners. Motion control maps and centres the sampled points and plans clearance between strokes. |
| Pose and PWM · Fangdong Yuan · STM32 | [Kinematics](../software/motion-control/app/v4_kinematics.h) and [coordination](../software/motion-control/app/v4_coordination.h). Use `v4_path_model_init` before path-level calls. `v4_joint_fk` and `v4_joint_ik` use millimetres and radians. `v4_path_solve` maps a TCP target, a previous PWM frame and a motion phase to a candidate PWM frame in microseconds. Check `MotionStatus` before using outputs. |
| Trajectory and replay · Fangdong Yuan · STM32 | [hover_plan.h](../software/motion-control/app/hover_plan.h), [replay.c](../software/motion-control/app/replay.c), [servo_pwm.c](../software/motion-control/drivers/servo_pwm.c). `hover_plan` takes a preset or ordered hand strokes and fills caller-owned frame storage after validation. Planning and return planning share temporary storage. Call them serially and never re-enter them from a callback. B1 requests one return from the last issued pose. |

## Hardware and bring-up

Use the [hardware index](../hardware/README.md) for wiring, fabrication evidence and the calibration reference. The [configuration header](../software/motion-control/app/v4_calibration_config.h) is authoritative for runtime dimensions and heights.

First verify firmware and Pi communication with servo power isolated. Start the Pi UI and check transport logs. Support the arm, confirm the safe starting pose and paper placement, then enable the servo supply. Press B1 once for Home, submit a short two-stroke handwriting job, and check its completed return. Try MIT and test B1 during active motion. Wait for the return and submit another job. MCU planning success and motion completion have separate signals in the [wire contract](protocol.md).

## Troubleshooting

| Symptom | First check |
| --- | --- |
| Touch input or unexpected GUI behavior | `--list-devices`, then the [Pi event loop and stroke capture](../software/user-interface/motionscribe_auto_points_ui.py). |
| Pi does not start after login | Check the selected evdev node, desktop autostart and [launcher](../software/user-interface/start_motionscribe.sh). |
| Pi cannot submit | Check [wiring](../hardware/README.md#wiring), then [Pi transport](../software/user-interface/motionscribe_point_transport.py), [packet parser](../software/path-processing/Core/Src/i2c_protocol.c) and [STM32 I²C target](../software/motion-control/drivers/i2c_target.c). Compare the logs with `protocol_test`. |
| Preview works but a preset fails or the lettering is uneven | Verify the preset ID and [packed points and offsets](../software/path-processing/Core/Src/preset_data.inc). Read `g_motion.status` and run `trajectory_test --production-audit`. |
| Excess sampling, missed corner or unwanted curve | Inspect `plan_stroke` or `plan_preset_stroke` in the [adaptive planner](../software/path-processing/Core/Src/path_planner.c) and compare the archived pre-IK traces. |
| Mirrored output or unexpected stroke order | Compare input ordering with `map_replay_points()` in [hover_plan.c](../software/motion-control/app/hover_plan.c) and export a Host fidelity trace. |
| TCP is offset or pen height is wrong | Compare the [arm model](../hardware/arm-model.md), [calibration header](../software/motion-control/app/v4_calibration_config.h), [FK/IK](../software/motion-control/app/v4_kinematics.c) and the `raise_for_transit` / `prepare_lowering` paths in [hover_plan.c](../software/motion-control/app/hover_plan.c). |
| Jerky motion or missing servo output | Compare the profile and `append_draw_run` in [Cartesian planning](../software/motion-control/app/hover_plan.c), [coordination](../software/motion-control/app/v4_coordination.c) and [replay](../software/motion-control/app/replay.c). Verify pulse timing with [servo_pwm.c](../software/motion-control/drivers/servo_pwm.c), the [pin map](../hardware/README.md#wiring) and [bench targets](../software/motion-control/tests/bench/). |
| B1 return or the next task fails | Read task and replay state separately. Check [motion_task.c](../software/motion-control/app/motion_task.c), [replay.c](../software/motion-control/app/replay.c), and `hover_return_plan()` in [hover_plan.c](../software/motion-control/app/hover_plan.c). |
| Mechanical fabrication | Use the [assembly and fabrication index](../hardware/README.md#geometry-calibration-and-fabrication) for original figures and print evidence. |
| Build or flash fails | Confirm [CMake, toolchain and CubeIDE setup](#stm32-build-and-verification), target power, SWD, and the active ELF path in both Main and Startup. |

On Windows, if a deeply nested build repeatedly regenerates the Ninja manifest, configure with `cmake --preset motionscribe-v4-mechanical-roll -B <short-build-directory>` and build with `cmake --build <short-build-directory> --target motionscribe_hover`.

See the [old-to-new path map](path-migration.md) when updating an existing checkout or IDE workspace.
