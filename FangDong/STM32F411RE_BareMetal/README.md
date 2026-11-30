# MotionScribe V4 firmware guide

## Build and wire

Use STM32CubeIDE with the existing CMake project at this directory. The firmware build uses ST GNU Arm GCC, Ninja, the STM32F4 Device Family Pack and CMSIS headers.

| Use | CubeIDE configure preset | Build target | ELF relative to this directory |
|---|---|---|---|
| Run MotionScribe | `motionscribe-v4-1472` | `motionscribe_hover` | `build/motionscribe-v4-1472/motionscribe_hover.elf` |
| Measure servo signals | `pwm-scope` | `motionscribe_pwm_scope` | `build/pwm-scope/motionscribe_pwm_scope.elf` |

Select the matching ELF in an STM32 C/C++ Application launch with ST-LINK/SWD and flash verification. Resume execution if the debugger stops at `main()`. `CUBE_BUNDLE_PATH` and `CMSIS_PACK_ROOT` can point to local STM32Cube installations with different paths.

The application and host tests use Ray’s protocol, planner and preset sources pinned to `7760674fc3a4ceb524f68e0ce46f33820c9fb640`. The build extracts these sources from the local Git object database. Use a Git checkout. If the object is missing, run `git fetch origin ray`.

| Signal | Nucleo pin | GPIO / timer | Pi physical pin |
|---|---|---|---|
| S1 base | D9 | PC7 / TIM3_CH2 | |
| S2 shoulder | D6 | PB10 / TIM2_CH3 | |
| S3 elbow | D5 | PB4 / TIM3_CH1 | |
| S4 wrist | D3 | PB3 / TIM2_CH2 | |
| Former S5 gripper | D10 | PB6, output held low | |
| I²C1 SDA | D14 | PB9 | 3 / GPIO2 |
| I²C1 SCL | D15 | PB8 | 5 / GPIO3 |
| Ground | GND | Common signal reference | 6 / GND |

Use the external servo supply and connect its ground, Nucleo ground and Pi ground. I²C uses 3.3 V pull-ups and 7-bit address `0x42`. The servo frame period is 20 ms. See [arm model and calibration](ARM_MODEL.md) for the fixed wrist, Home pose and physical measurements.

## Module map

| Where to read | Public interface and responsibility |
|---|---|
| [app/main.c](app/main.c) | Initializes board, PWM, replay and I²C. Each loop services replay, I²C maintenance and task planning in that order. |
| [board](app/board.h) | Initializes clocks, SysTick, B1 and LD2. Provides board time and GPIO access. |
| [i2c_target](app/i2c_target.h) | Moves request and response bytes on I²C1. Interrupt handlers hand complete writes to Ray’s `wire_request()`. The service function handles bus recovery and protocol timeout. |
| [motion_task](app/motion_task.c) | Accepts protocol commands through Ray’s `motion_board.h` interface. Reserves the replay buffer, prepares a complete path in the foreground and publishes it or reports the error. |
| [hover_plan](app/hover_plan.h) | Turns hand-drawn or preset points into bounded PWM frames, including Home, pen lift and abort return. Uses Ray’s stroke planner and the V4 inverse kinematics. |
| [v4_kinematics](app/v4_kinematics.h) | Converts between base-frame XYZ, joint angles and PWM. Initialize the calibration before converting pulses. |
| [replay](app/replay.h) and [servo_pwm](app/servo_pwm.h) | Replay owns the frame buffer and B1 state machine. The PWM driver routes each frame to the STM32 timers. The scope bench reuses the real PWM driver. |

`app/` contains the product code. `platform/` contains the CMSIS startup hooks, `cmake/` contains the toolchain and dependency rules, and `tests/` separates PC tests from the on-board scope image.

### Follow one handwriting task

1. A Pi request declares the point count. Later packets carry `x`, `y` and `stroke_id`. Committing a complete upload moves the task from receiving to planning. A preset ID enters the same planner through a different input.
2. `motion_task_service()` calls the planner with the reserved replay buffer. The planner finishes the full path and checks limits before publishing. `GET_STATUS` with `COMPLETED` means the path is prepared. The Pi acknowledges the result over I²C. Motor execution progresses independently.
3. On the first B1 press, replay commands Home and waits 600 ms before using a queued path. LD2 blinks slowly while settling or waiting at Home, stays on during writing and return, and blinks fast on a replay fault. B1 during writing replaces the remaining frames with a planned lift and return. At the end the trajectory is consumed.

The planner uses shared scratch memory and runs from a single foreground caller. Publish to replay only after a successful plan. The PWM driver requires board initialization and receives pulse widths from its caller. There is no position feedback. At power-up, place the arm in a verified startup pose with a clear route to Home. Home is the fixed starting and ending pose for each job. B1 sends that target directly, then waits 600 ms. It also reissues Home while settling or idle. A press is accepted after 25 ms of debouncing and requires no long hold.

### Integration edge cases

| What happens | Expected behavior and where to look |
|---|---|
| A task arrives before the first B1 | The complete path may queue. PWM stays off until B1, then Home and the dwell precede playback. |
| B1 is pressed while settling or idle | The firmware reissues the Home pose and restarts the 600 ms dwell. A queued task remains queued and starts automatically after the dwell. |
| B1 is pressed during writing or abort return | During writing, the press cancels the job and plans a pen lift and return to Home. A press during that return lets the current return finish. |
| Handwriting upload stalls | A partial upload expires after 5 seconds without a valid chunk. Start a new upload. A frame with the wrong CRC or offset is rejected. |
| Planning returns `OUTSIDE`, `FULL` or a pulse limit error | The STM32 releases the reserved replay buffer and reports `TASK_ERROR`. The Pi reads the result and sends `ACK_RESULT` before submitting another task. |
| `PING` works but a new job returns `BUSY` | Use a fresh `GET_STATUS` request. If the previous plan is `COMPLETED` or `ERROR`, acknowledge it. If replay or the return is still active, wait for it to finish. The protocol result and replay buffer have separate lifetimes. |
| Return planning fails after B1 | LD2 blinks fast. The output holds the last commanded frame and refuses new paths. Inspect the active trajectory, model and limits. |
| B1 response is delayed while planning | The foreground planner runs to completion before the next B1 poll. Check the longest intended input on the board. Background I²C interrupts may still handle protocol traffic. |

## Verification

| Test | What it verifies | Follow-up on hardware |
|---|---|---|
| `v4_kinematics` | Actual FK/IK and pulse conversion checked against hand-computed geometric poses, expected PWM values and rejection cases | Measure link offsets, wrist pose, joint signs and pen-tip position |
| `v4_trajectory` | Actual planner on the two-stroke sample and available presets. Checks pen-lift heights on the sample, frame step bounds, buffer rejection, and return to Home from every sampled preset frame | Check travel clearance and paper marks |
| `wire_protocol` | Actual Ray parser, task dispatcher and planner through PING, CRC, sequence, duplicate chunks, commit, ACK and timeout. A test buffer stands in for replay | Load the application and use Pi PING to exercise the I²C peripheral and wiring |
| `replay_state_machine*` | Actual replay state machine with simulated button, clock, timer ticks and known trajectories. Checks first B1 with and without pending data, finish, abort and the next job | Watch B1 and LD2 on the board and confirm actual arm motion |
| `pwm-scope` | Independent board image exercises the same clock and PWM drivers as the application. The expected outputs are listed below | Measure timing, pins and D10 on an oscilloscope |

### Run the PC tests

From this directory with CMake 3.25+, Git and a native C compiler available, run:

~~~powershell
cmake -S tests/host -B build/host-tests
cmake --build build/host-tests --config Release
ctest --test-dir build/host-tests -C Release --output-on-failure
~~~

To isolate a failure, add a filter such as `-R v4_kinematics` or `-R replay_state_machine` to the CTest command. The replay filter runs the standard, prequeued, repeated B1 and return-fault cases.

### Measure the PWM signals

Use the `pwm-scope` image with the servo signal harness disconnected. Outputs start low. Hold B1 for at least one second and release to enable all four channels. Probe the pins against Nucleo ground.

| Pin | Enabled pulse width | Period |
|---|---:|---:|
| D9 / S1 | 1460 µs | 20 ms |
| D6 / S2 | 1486 µs | 20 ms |
| D5 / S3 | 1164 µs | 20 ms |
| D3 / S4 | 1472 µs | 20 ms |
| D10 / former S5 | Steady low | No pulses |

Short presses cycle through S1 only → S2 only → S3 only → S4 only → outputs off. A long press from an active mode turns the signals off. The pulse widths distinguish swapped channels. Reload the application before testing I²C or replay.

### Isolate a system failure

1. Verify the board is running and the scope image responds to B1. Establish the pin mapping and waveform measurements.
2. Load the application and use the Pi’s `PING` and status commands with servo signals disconnected. If the PC protocol test passes and PING fails on the board, inspect SDA/SCL, ground, address and `g_i2c_report` in CubeIDE.
3. With the arm connected, check Home without data. Then send a short two-stroke task and confirm the motion and lift. Repeat with B1 mid-job and send a new task. If the task is prepared but the arm does not move, check the replay state, PWM and servo power in that order.
4. If the arm moves but results differ from the plan, measure the actual tip at Home and at several commanded points. Use a short line in each planar direction and a small square to check axis orientation and scale. Record the measured values with the firmware revision in the [arm model and calibration notes](ARM_MODEL.md).
