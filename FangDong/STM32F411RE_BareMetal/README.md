# MotionScribe V4 firmware

## Build and run

In STM32CubeIDE, open the existing CMake project in this directory. Use preset `motionscribe-v4-1472` and build target `motionscribe_hover`. The ELF is `build/motionscribe-v4-1472/motionscribe_hover.elf`. Use the STM32 C/C++ Application launch with ST-LINK/SWD and flash verification. Resume execution if the debugger stops at `main()`.

The build needs ST ARM GCC, Ninja, the STM32F4 Device Family Pack and CMSIS headers. On a fresh clone, fetch the Ray branch if the pinned commit `7760674` is absent. For another installation, `CUBE_BUNDLE_PATH` and `CMSIS_PACK_ROOT` can point at the local STM32Cube bundles and packs.

### Connections

| Function | Nucleo pin |
|---|---|
| S1 base PWM | D9 / PC7 / TIM3_CH2 |
| S2 shoulder PWM | D6 / PB10 / TIM2_CH3 |
| S3 elbow PWM | D5 / PB4 / TIM3_CH1 |
| S4 wrist PWM | D3 / PB3 / TIM2_CH2 |
| Former S5 gripper | D10 / PB6, held low |
| Raspberry Pi I²C SDA, SCL | D14 / PB9, D15 / PB8 |
| I²C address | `0x42` (7-bit) |

The external servo supply powers the servos. Raspberry Pi, STM32 and servo supply share signal ground. The four PWM outputs use a 20 ms period, and S4 is held at 1472 µs during replay.

### Demonstration

1. Press the blue B1 button once to send the arm to Park. Slow-blinking LD2 indicates Park or waiting for a task.
2. Send a preset or a short handwritten stroke from the touchscreen. Replay starts automatically when the trajectory is ready and the Park dwell is complete. LD2 is solid during motion.
3. Let the path finish and return to Park. On the next run, press B1 mid-stroke to test abort, pen lift and return to Park. Send another task to confirm the arm can continue.
4. For paper contact, measure the actual Park, drawing height and pen clearance. The firmware uses a nominal model and a 600 ms dwell for Park. There is no position feedback. A fast blink indicates a replay fault.

## Find the code

| File | Responsibility |
|---|---|
| [main.c](app/main.c) | Startup and service loop |
| [i2c_target.c](app/i2c_target.c), [motion_task.c](app/motion_task.c) | Receive Raspberry Pi tasks, report planning status and publish complete trajectories |
| [hover_plan.c](app/hover_plan.c), [v4_kinematics.c](app/v4_kinematics.c) | Convert Ray's paths into V4 pen lifts, joint targets and bounded PWM frames |
| [replay.c](app/replay.c), [servo_pwm.c](app/servo_pwm.c) | B1 state machine, frame playback and timer outputs |

## Verification

| Run in this order | Stimulus and pass result | If it fails, start here |
|---|---|---|
| 1. STM32 startup and PWM bench | Flash the scope image in CubeIDE. LD2 responds to B1. Check 20 ms and the known pulse on each S1–S4 output. D10 stays low | IDE/ELF and debugger Resume, board clock and B1, timer/channel mapping |
| 2. I²C wire protocol and real bus | On a PC, run `wire_protocol`. On the Pi, use the existing **PING**, then read status with the normal client and the production image running. A valid protocol reply confirms the bidirectional data path | If host passes and Pi fails, check address `0x42`, SDA/SCL, shared ground, pull-ups, STM32 `g_i2c_report` and whether the debugger is halted |
| 3. Kinematics and joint calibration | Run `v4_kinematics`. On the bench, match each signal to its physical joint, record the direction and angle for two or more known pulses, and compare measured TCP to the nominal points in the [arm model](ARM_MODEL.md) | For a numeric failure, check units, signs, offsets and pulse limits. For a physical-only error, check the axis convention, mounting, reference pose and actual link offsets |
| 4. Mapping, trajectory and replay | Run `v4_trajectory` and `replay_state_machine`. Check the 9 presets, two-stroke sample, lift and return, buffer rejection, B1 Park with or without a queued job, abort and acceptance of a new job | Check the planner if frames or heights are wrong. Check replay if correct frames are queued but the button, timer or state is wrong |
| 5. System acceptance | Check Park without data, then run one short two-stroke job in air. Check finish and Park. Repeat with B1 mid-job, then send a new task. Verify lateral orientation and measure a short line in each plane direction and a small square before drawing larger | Identify whether failure first appears in the Pi reply, planned frames, measured PWM, joint motion or physical pen trace |

### Host regression

From this directory:

~~~powershell
cmake -S tests/host -B build/host-tests
cmake --build build/host-tests --config Release
ctest --test-dir build/host-tests -C Release --output-on-failure
~~~

Use `-R v4_kinematics`, `-R wire_protocol`, `-R v4_trajectory` or `-R replay_state_machine` with CTest to isolate a failure. The wire test exercises the production protocol parser, motion-task code and planner with an in-memory replay buffer. The replay test supplies mock time, button and PWM callbacks. In the production protocol, `COMPLETED` reports that planning finished. Observe LD2 or the arm to confirm execution, and let the Pi client acknowledge the result before sending the next job.

### PWM scope bench

In CubeIDE, build preset `pwm-scope`, target `motionscribe_pwm_scope`, and load `build/pwm-scope/motionscribe_pwm_scope.elf`. Disconnect the servo signal harness for the scope checks. At startup all outputs stay low. Hold B1 for at least one second and release to enable all four outputs. Probe the Nucleo pins against board GND.

| Pin | On pulse width | Period |
|---|---:|---:|
| D9 / S1 | 1460 µs | 20 ms |
| D6 / S2 | 1486 µs | 20 ms |
| D5 / S3 | 1164 µs | 20 ms |
| D3 / S4 | 1472 µs | 20 ms |
| D10 / former S5 | Steady low | No pulses |

Short presses cycle through S1 only → S2 only → S3 only → S4 only → outputs off. A long press from any active mode turns the signals off. The distinct pulse widths identify swapped lines. D10/PB6 is also held low in production because the pen holder replaced the gripper. Reload the application image for I²C and full-system checks.
