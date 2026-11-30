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

**Host regression.** From this directory run:

~~~powershell
cmake -S tests/host -B build/host-tests
cmake --build build/host-tests --config Release
ctest --test-dir build/host-tests -C Release --output-on-failure
~~~

The tests exercise the real V4 planner and replay code. They cover Park, invalid targets, handwriting, buffer limits, preset traces, abort returns and acceptance of the next task. The replay test supplies mock time, button and PWM callbacks. Actual I²C wiring, PWM output and paper accuracy are checked on the bench.

**PWM bench.** Build preset `pwm-scope`, target `motionscribe_pwm_scope`. In CubeIDE, load `build/pwm-scope/motionscribe_pwm_scope.elf`. With the servo signal harness disconnected, hold B1 for one second and release it. Probe D9, D6, D5 and D3 against Nucleo GND. Expect a 20 ms period and test pulses of 1472, 1486, 1166 and 1472 µs in that order. Press and release B1 again to turn off the test outputs.

**System check.** With the application loaded, first check Raspberry Pi communication, then send one short stroke. Verify pen lift, return to the same Park pose and a successful next job after abort. For position calibration, measure a short horizontal line, a vertical line and a square before increasing the drawing area.
