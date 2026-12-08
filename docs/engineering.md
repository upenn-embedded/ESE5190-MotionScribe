# Build, integration and troubleshooting

## STM32 build and verification

Open a full clone of the integrated `main` in Git. Install CMake 3.25 or later, Ninja, and Arm GNU Toolchain. Install `STMicroelectronics.stm32f4xx_dfp` 1.2.0 via the STM32Cube pack manager. CMake fetches CMSIS Core 5.9.0 and ST CMSIS Device F4 2.6.11 and checks their release archive SHA-256 hashes. Set `CMSIS_PACK_ROOT` for a nondefault pack location and `CUBE_BUNDLE_PATH` to the installed ST tool bundle if its compiler is outside PATH.

```sh
cd FangDong/STM32F411RE_BareMetal
cmake --preset motionscribe-v4-mechanical-roll
cmake --build --preset motionscribe-v4-mechanical-roll
cmake -S tests/host -B build/host -DMOTIONSCRIBE_PHASE2_MODE=3 -DMOTIONSCRIBE_TEST_PRODUCTION_LIMITS=ON
cmake --build build/host --config Debug
ctest --test-dir build/host -C Debug --output-on-failure
```

The ARM build emits `motionscribe_hover.elf` and `motionscribe_hover.hex` under `build/motionscribe-v4-mechanical-roll`. In STM32CubeIDE, configure an STM32 C/C++ debug launch for the NUCLEO-F411RE using ST-LINK/SWD. Set the built ELF in **Main** and the **Startup** download list and enable verification. From a supported posture with servo power isolated, download and verify before resuming the MCU. The **pwm-scope** and **pwm-travel** CMake build presets provide separate four-channel and single-axis bench tools. See the [firmware guide](../FangDong/README.md) and [中文 Note](../FangDong/STM32F411RE_BareMetal/Note.md).

The Host preset links the same motion sources with I/O mocks. Run the built `trajectory_test --production-audit` for the compact preset acceptance report, `--transition-trace` for all-phase PWM/FK output, or `--fidelity` for raw, sampled and command draw coordinates. The optional `plot_fidelity.py` helper needs NumPy and Matplotlib. Keep its CSV output in `build/` or a scratch directory. A multi-config generator places the executables under `build/host/Debug/`; single-config generators place them directly under `build/host/`.

The [Ray CMake integration](../FangDong/STM32F411RE_BareMetal/cmake/ray-core.cmake) extracts the exact Ray Core revision from the repository's Git history. The pin couples protocol, path sampling, and preset data to the tested firmware. Advance it only after cross-system validation. The separate Ray CubeIDE fixture has its own HAL files and licenses. Those files support capture experiments and are outside the bare-metal target. The historical simulation in coursework is outside every production build.

## Runtime and library boundaries

| Stage | Source and contract |
| --- | --- |
| Touchscreen and transport | [Pi interface](../interface/raspberry-pi). Preset IDs select committed STM32 paths. Handwriting uses pixel coordinates and ordered stroke IDs. |
| Board and task ownership | [main.c](../FangDong/STM32F411RE_BareMetal/app/main.c), [I²C driver](../FangDong/STM32F411RE_BareMetal/drivers/i2c_target.c), [wire adapter](../FangDong/STM32F411RE_BareMetal/protocol/wire_task_data.c) and [motion_task.c](../FangDong/STM32F411RE_BareMetal/app/motion_task.c). The foreground owns task planning and frames, while the I²C target receives transactions. |
| Geometry and sampling | [Ray planner](../Ray/Adaptive_Resampling/Core/Src/path_planner.c), [preset data](../Ray/Adaptive_Resampling/Core/Src/preset_data.inc) and [hover_plan.c](../FangDong/STM32F411RE_BareMetal/app/hover_plan.c). Adaptive sampling retains corners. The planner maps points once, centres the job and adds clearance between strokes. |
| Pose and PWM | [Kinematics](../FangDong/STM32F411RE_BareMetal/app/v4_kinematics.h) and [coordination](../FangDong/STM32F411RE_BareMetal/app/v4_coordination.h). Use `v4_path_model_init` before path-level calls. `v4_joint_fk` and `v4_joint_ik` use millimetres and radians. `v4_path_solve` maps a TCP target, a previous PWM frame and a motion phase to a candidate PWM frame in microseconds. Check `MotionStatus` before using outputs. |
| Trajectory and replay | [hover_plan.h](../FangDong/STM32F411RE_BareMetal/app/hover_plan.h), [replay.c](../FangDong/STM32F411RE_BareMetal/app/replay.c), [servo_pwm.c](../FangDong/STM32F411RE_BareMetal/drivers/servo_pwm.c). `hover_plan` takes a preset or ordered hand strokes and fills caller-owned frame storage after validation. Planning and return planning share temporary storage. Call them serially and never re-enter them from a callback. B1 requests one return from the last issued pose. |

## Hardware and bring-up

The reference build uses the Adeept ADA031 V4.0 arm, Raspberry Pi 4B with a 7-inch touchscreen, NUCLEO-F411RE, four PWM servos, separate servo power, and a passive compliant pen holder.

| Signal | Connection |
| --- | --- |
| I²C1 | Pi bus 1 to Nucleo D14/PB9 SDA and D15/PB8 SCL. Use 3.3 V pull-ups and a common logic ground. Address `0x42` is seven-bit. |
| S1 yaw / S2 shoulder | D9 PC7 TIM3_CH2 / D6 PB10 TIM2_CH3 |
| S3 elbow / S4 wrist roll | D5 PB4 TIM3_CH1 / D3 PB3 TIM2_CH2 |
| Physical command | Nucleo B1 on PC13 |
| Power | Servo supply sized for the installed servos, with ground joined to Pi and Nucleo. Connect servo power independently from Nucleo. |

Use the [arm model and calibration reference](../FangDong/STM32F411RE_BareMetal/ARM_MODEL.md), [calibration header](../FangDong/STM32F411RE_BareMetal/app/v4_calibration_config.h), and [motion profile](../FangDong/STM32F411RE_BareMetal/app/v4_motion_profile_config.h) for geometry, reference pulses, surface heights and speeds. The deployed geometry assumes a 75 mm paper surface, a 156 mm writing centre along X and a 73 mm pen length. Confirm actual assembly and pen clearance before using those values. The [course proposal](../coursework/Proposal.md#7-bill-of-materials-bom) preserves the planned BOM. Its proposed V5.0 kit differs from the delivered V4.0. The repository preserves mounting drawings, photos and 3D-print evidence. It currently has no editable CAD or printable mesh for the final pen holder.

First verify firmware and Pi communication with servo power isolated. Start the Pi UI and check transport logs. Support the arm, confirm the safe starting pose and paper placement, then enable the servo supply. Press B1 once for Home, submit a short two-stroke handwriting job, and check its completed return. Try MIT and test B1 during active motion. Wait for the return and submit another job. MCU planning success and motion completion have separate signals in the [wire contract](protocol.md).

## Troubleshooting

| Symptom | First check |
| --- | --- |
| MCU fails to boot or attach | Check the ELF in Main and Startup, target power, SWD and `platform/system_stm32f4xx.c`. Use the IDE console to separate a download failure from MCU execution. |
| Pi cannot submit | Check common ground, 3.3 V pull-ups, bus and address, then Pi transfer logs and `protocol_test`. |
| Previews work but presets fail | Check actual preset ID, pinned Ray table and `g_motion.status`. Use `trajectory_test --production-audit`. |
| Mirror or unexpected stroke order | Compare point order in the preset or uploaded file with `map_replay_points` and the Host fidelity trace. |
| Uneven word spacing | Inspect the preset's packed points and offsets in `preset_data.inc`. Typography is input geometry. |
| Bad pen position or servo jitter | Compare command PWM in the trace, measured PWM at the servo and observed motion. Check calibration, supply and mechanics before adjusting IK. |
| Pen drags between strokes | Check the 75/80/85 mm draw, hover and transit configuration, the actual paper height and `--transition-trace`. |
| B1 or next job fails | Observe task state and replay state separately. Check `replay.c`, `hover_return_plan`, terminal acknowledgement and Host protocol/replay tests. |
| Configure cannot find a package | Confirm the installed DFP, Arm compiler and Ninja. Use an empty build directory when diagnosing stale cache or a missing Git pin. |
