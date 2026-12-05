# MotionScribe Final Report

**ESE 5190 Smart Devices · University of Pennsylvania · Fall 2026**\
**Team 8 · Fangdong Yuan, Haoyu Shi, and Ray Lin**

## Final System Overview

MotionScribe turns touchscreen sketches and saved patterns into pen drawings. At the December 4, 2026 final demonstration, the integrated system successfully drew on paper. The standalone setup uses a Raspberry Pi 4B and a 7-inch touchscreen for interaction, a NUCLEO-F411RE for motion control, and an Adeept ADA031 V4.0 arm with a passive compliant pen holder. Users can create a freehand sketch or select one of nine presets, then tap **Start** to send a drawing job.

<img src="motionscribe_final_prototype.png" alt="Final MotionScribe setup with touchscreen, Nucleo controller, arm, and pen holder" width="660">

*Figure 1. The final MotionScribe drawing system.*

<img src="motionscribe_team_photo.jpg" alt="The MotionScribe team with the drawing arm after Demo Day" width="700">

*Figure 2. The MotionScribe team with the drawing arm following the final demonstration.*

## System Architecture and Core Algorithm Pipeline

![Core algorithm pipeline from touchscreen input and preset selection through on-device planning to physical drawings](assets/figures/motionscribe_core_architecture.svg)

*Figure 3. Handwriting and preset jobs converge on the STM32. Verification activities are shown below the runtime pipeline.*

## Technical Implementation

### Touchscreen Interface and Input Processing

The Raspberry Pi reads Linux `evdev` events and collects coordinate pairs at `SYN_REPORT`. Contact events assign a new ID on touch-down and end the stroke on release. The UI maps the device's raw axis ranges to screen pixels, accepts points inside the drawing canvas, and previews each stroke separately. The upload contains canvas X/Y coordinates and a stroke ID for each point. Jobs within the 384-point budget retain the captured points. Above that budget, the Pi removes consecutive duplicates, densifies each stroke with centripetal Catmull–Rom, and resamples by arc length. The point budget is apportioned by stroke length while preserving stroke boundaries.

Preset authoring and preview also use stroke-wise interpolation, including 1,000-point exports for preview and development. At runtime, choosing a preset sends its ID, which selects the corresponding stroke data stored in STM32 Flash. [Pi UI and input processing](../HaoYu/11_25_MVP_DEMO/MotionScribe_Auto_UI_Points/motionscribe_auto_points_ui.py) · [Preset authoring records](../HaoYu/11_25_MVP_DEMO/MotionScribe_9_Preset_Packets/README.txt)

### Embedded Communication and Task Management

The Pi sends 64-byte packets over I²C. The STM32 checks each CRC-16, sequence number, and handwriting chunk offset, reassembles uploaded strokes in SRAM, and looks up preset IDs in Flash. The task manager hands a complete input to the planner, then publishes a valid trajectory to the bounded replay buffer. The protocol reports planning completion. The replay state tracks actuator execution. [Pi transport](../HaoYu/11_25_MVP_DEMO/MotionScribe_Auto_UI_Points/motionscribe_point_transport.py) · [STM32 task manager](../FangDong/STM32F411RE_BareMetal/app/motion_task.c)

### Geometric Path Generation and Adaptive Resampling

Ray's firmware planner constructs a centripetal Catmull–Rom spline for each stroke. It splits cubic segments until waypoint spacing and chord error meet their bounds. At sharp turns, it preserves input knots and marks stops. A straight segment is used where smoothing would distort the path or interfere with a nearby segment. The integration planner then centers and scales the sampled geometry into the arm's writing area, while keeping the stroke boundaries and pen states. [Pinned Ray planner](https://github.com/upenn-embedded/ESE5190-MotionScribe/blob/7760674fc3a4ceb524f68e0ce46f33820c9fb640/Ray/Adaptive_Resampling/Core/Src/path_planner.c) · [Paper mapping](../FangDong/STM32F411RE_BareMetal/app/hover_plan.c)

### Cartesian Trajectory and Velocity Planning

The STM32 schedules travel, lowering, drawing, and lifting. It uses forward and backward lookahead along the drawing path to respect acceleration and deceleration limits, decelerating to zero at marked stops. The release configuration caps drawing speed at 8 mm/s and acceleration at 16 mm/s². It samples the timed Cartesian path every 20 ms and checks joint speed and pulse changes between frames. [Trajectory planner and limits](../FangDong/STM32F411RE_BareMetal/app/hover_plan.c)

### Four-axis Kinematics and Joint Coordination

The solver tries wrist-roll candidates and uses analytical inverse kinematics to solve the corresponding base yaw, shoulder pitch, and elbow pitch. It selects a continuous solution within configured travel and pen-tilt limits. Forward kinematics checks the modeled pen-tip position reconstructed from the quantized servo commands. [Arm geometry and kinematics](../FangDong/STM32F411RE_BareMetal/ARM_MODEL.md)

### Embedded Motion Execution

Signed angle-to-pulse maps encode the four joint commands. TIM2 and TIM3 produce synchronized nominal 50 Hz PWM, and the replay module advances on the 20 ms frame clock. The first press of B1 after startup commands Home. During drawing it cancels the rest of the job and plans a lift and return from the last commanded pose. [PWM driver](../FangDong/STM32F411RE_BareMetal/drivers/servo_pwm.c) · [Replay](../FangDong/STM32F411RE_BareMetal/app/replay.c)

### Mechanical Design and Physical Integration

The team adapted the design to the delivered Adeept V4.0 arm. The passive spring-loaded pen holder accommodates small changes in paper height, while the arm controls pen-down contact and the clearance between strokes. The final setup integrated the touchscreen, controller, servo power, arm, and pen holder and drew on paper at Demo Day. [Bring-up and integration record](MotionScribe_README_MVP_Final.md#mvp-demo)

## Final Validation Results

The tables trace all eleven Proposal requirements. Each result identifies the evidence and the scope of the validation. Original quantitative acceptance tests are listed under [Future Work](#future-work). [Original requirements](Proposal.md#5-software-requirements-specification-srs)

### Software Requirements Specification (SRS) Results

| ID | Requirement & Final Implementation | Validation Outcome |
| --- | --- | --- |
| SRS-01 | Run touchscreen and preset jobs through one standalone pipeline. | **Core workflow demonstrated.** The connected Pi and STM32 processed one handwriting job and six preset jobs during integration. The robot drew on paper at Demo Day. |
| SRS-02 | Preserve stroke boundaries and plan pen-up travel. | **PASS (host and MCU capture).** A two-stroke host case checked the lift sequence. An STM32 RAM capture retained five handwriting strokes. |
| SRS-03 | Respond to drawing controls and discard unexecuted motion on cancel. | **PASS — Revised Implementation (host).** Touchscreen Start submits the job, preview Pause stays local, and B1 cancels and returns Home. Protocol and replay tests cover cancellation and the next job. |
| SRS-04 | Reject invalid paths before motion and report the reason. | **Host checks passed for tested cases.** An out-of-bounds job returned `OUTSIDE`, and a capacity-limited job returned `FULL` with zero output frames. |
| SRS-05 | Complete repeated jobs without buffer overrun or task failure. | **Host checks completed.** Host regression accepted all nine presets and multi-stroke handwriting. Protocol tests checked bounded buffers and job reuse. |
| SRS-06 | Provide motion timing independent of the PWM frame period. | **Completed — Revised Implementation.** Configured velocity limits and Cartesian lookahead set drawing speed. The timer period stays at 20 ms. |

[Trajectory tests](../FangDong/STM32F411RE_BareMetal/tests/host/trajectory_test.c) · [Protocol tests](../FangDong/STM32F411RE_BareMetal/tests/host/protocol_test.c) · [Replay tests](../FangDong/STM32F411RE_BareMetal/tests/host/replay_test.c)

### Hardware Requirements Specification (HRS) Results

| ID | Requirement & Final Implementation | Validation Outcome |
| --- | --- | --- |
| HRS-01 | Generate correctly timed servo PWM on four installed channels. | **Actuation demonstrated.** A bench SG92R responded to TIM3 pulse changes. The final timer-driven arm drew on paper. |
| HRS-02 | Accept physical drawing and control inputs through the touchscreen and B1. | **Completed — Revised Implementation.** Both touchscreen modes were exercised on the 7-inch display. B1 Home and cancellation are covered by the firmware and host tests. |
| HRS-03 | Sustain repeated drawing without a servo-power-induced MCU reset. | **Live drawing completed.** The integrated electronics and servo supply supported the demonstrated drawing. |
| HRS-04 | Lift the pen between strokes without leaving connecting marks. | **PASS (planned motion).** The host trajectory test checked distinct draw, lift, and transfer phases. Paper marks require physical inspection. |
| HRS-05 | Draw the intended strokes inside the working area with repeatable geometry. | **Core drawing demonstrated.** The integrated arm produced a physical drawing during the final demo. |

[Hardware integration and bring-up](MotionScribe_README_MVP_Final.md#mvp-demo) · [Paper setup and lift settings](../FangDong/STM32F411RE_BareMetal/app/v4_calibration_config.h)

## Engineering Challenges and Solutions

| Problem | Solution and result |
| --- | --- |
| Touch samples arrive at uneven spacing and must fit MCU memory. | The Pi groups samples by contact and resamples long jobs within a fixed budget. The STM32 applies geometric error checks and preserves sharp corners. A [five-stroke capture](MVP_Demo/preik_handwriting_result/statistics.json) confirmed that the stroke boundaries survived geometric processing. |
| Communication and actuator execution finish at different times. | Packet validation and task states separate upload, planning, and replay. Host cases checked bad packets, interrupted jobs, and buffer reuse. Pi–STM32 logs confirmed the link on hardware. |
| The switch from V5.0 to V4.0 changed the geometry and how the pen meets the paper. | The team rebuilt the model around four active axes, coordinated wrist roll with the other joints, and tuned approach and lift motions. Bench tests checked actuation, and the compliant pen holder supported physical drawing at Demo Day. |

## Conclusion and Future Work

MotionScribe turned digital input into physical drawing at its final demonstration. The team built the full chain from touchscreen sampling and embedded communication through adaptive path generation, timed trajectories, coordinated four-axis kinematics, and timer-driven motion. Testing those interfaces separately made it easier to locate problems during integration.

### Future Work

Refine servo and workspace calibration, measure and compensate for backlash, and use the results to improve motion smoothness, execution efficiency, and usable drawing area. Scan repeated line-and-square drawings to measure physical path error and repeatability.

Outstanding acceptance checks include a PC-disconnected recording for each mode, the original 100 ms controls target, broader invalid-path and UI error checks, and repeated physical input trials. Hardware characterization includes loaded PWM tolerances (±0.2 ms period and ±10 µs pulse width), five consecutive trials per drawing mode with fault and reset monitoring, and five pen-up transfers checked on paper.

## Team Contributions

- **Fangdong Yuan** developed the V4.0 arm model, coordinated four-axis inverse kinematics, Cartesian speed planning, servo mapping, timer PWM, and motion replay. He led arm bring-up and developed simulation and software-in-the-loop checks.
- **Haoyu Shi** built the Pi touchscreen interface, the touch-event and stroke capture pipeline, the point-budget preprocessing and preview, and the preset authoring workflow. He also contributed to communication integration and pen-holder design.
- **Ray Lin** developed the STM32 packet handling and geometric planning algorithms, including adaptive resampling, corner preservation, and trajectory processing. He contributed to Pi–STM32 integration and captured pre-IK paths for verification.
- **Joint work.** Fangdong Yuan and Ray Lin were responsible for end-to-end hardware–software integration and system bring-up. Haoyu Shi and Ray Lin designed the compliant pen holder. All three contributed to system testing and the final demonstration.
