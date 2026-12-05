# MotionScribe Final Report

**ESE 5190 Smart Devices · University of Pennsylvania · Fall 2026**\
**Team 8 · Fangdong Yuan, Haoyu Shi, and Ray Lin**

## Final System Overview

MotionScribe turns touchscreen sketches and saved patterns into ink on paper. At the December 4, 2026 final demonstration, the standalone system successfully drew on paper. Users sketch or choose one of nine presets on a Raspberry Pi touchscreen, then tap **Start**. A NUCLEO-F411RE plans and executes the job on an Adeept ADA031 V4.0 arm with a passive compliant pen holder.

<img src="motionscribe_final_prototype.png" alt="Final MotionScribe setup with touchscreen, Nucleo controller, arm, and pen holder" width="660">

*Figure 1. The final MotionScribe drawing system.*

<img src="motionscribe_handwriting_demo.png" alt="Handwriting interface next to the MotionScribe arm drawing on paper" width="660">

*Figure 2. The touchscreen handwriting interface and the arm drawing on paper.*

<img src="motionscribe_team_photo.jpg" alt="The MotionScribe team with the drawing arm after Demo Day" width="700">

*Figure 3. The MotionScribe team with the drawing arm following the final demonstration.*

## System Architecture and Core Algorithm Pipeline

![Core algorithm pipeline from touchscreen input and preset selection through on-device planning to physical drawings](assets/figures/motionscribe_core_architecture.svg)

*Figure 4. The Pi prepares input for the shared STM32 pipeline. The stages refine stroke geometry, timed motion, and joint commands before replay.*

### Software Architecture Highlights

The Pi handles interaction and fits handwriting to the upload budget. The STM32 validates the job, then sends handwriting and presets through the same stroke planner, Cartesian timing, and joint solver. Each layer works on a defined representation: stroke records, geometric waypoints, timed pen-tip targets, or servo frames. This separation let the team check packet handling, path shape, and command replay independently. It also provides clear places to change a resampling rule, tune a motion limit, or update calibration without redesigning the full pipeline.

## Technical Implementation

### Touchscreen Interface and Input Processing

Haoyu's Pi front end reads Linux `evdev` touch events, maps device coordinates into canvas pixels, and uses contact changes to separate strokes. Jobs within the 384-point upload budget retain the captured samples. For longer jobs, the Pi removes consecutive duplicates, densifies each stroke with centripetal Catmull–Rom, and allocates evenly spaced arc-length samples in proportion to stroke length. The preset editing and preview tools also interpolate strokes. During a preset job, the Pi sends only an ID, and the STM32 loads the stored strokes. [Pi input processing](../HaoYu/11_25_MVP_DEMO/MotionScribe_Auto_UI_Points/motionscribe_auto_points_ui.py) · [Preset authoring records](../HaoYu/11_25_MVP_DEMO/MotionScribe_9_Preset_Packets/README.txt)

### Embedded Communication and Task Management

The STM32 checks CRC-16, packet sequence, and chunk offsets before reassembling handwriting in SRAM or retrieving a preset from Flash. Explicit task states distinguish upload, planning, and replay, so an accepted plan and a finished drawing have separate status. The planner publishes a valid job to a bounded replay buffer. [Pi transport](../HaoYu/11_25_MVP_DEMO/MotionScribe_Auto_UI_Points/motionscribe_point_transport.py) · [STM32 task manager](../FangDong/STM32F411RE_BareMetal/app/motion_task.c)

### Geometric Path Generation and Adaptive Resampling

Ray's STM32 planner fits centripetal Catmull–Rom segments stroke by stroke and subdivides them until spacing and chord-error bounds are met. It retains input knots and stop markers at sharp corners and falls back to straight segments where smoothing would distort the intended geometry. The sampled path is then centered and scaled into the arm's writing area. [Pinned Ray planner](https://github.com/upenn-embedded/ESE5190-MotionScribe/blob/7760674fc3a4ceb524f68e0ce46f33820c9fb640/Ray/Adaptive_Resampling/Core/Src/path_planner.c) · [Paper mapping](../FangDong/STM32F411RE_BareMetal/app/hover_plan.c)

### Cartesian Trajectory and Velocity Planning

The motion planner separates travel, lowering, drawing, and lifting. Forward and backward velocity lookahead enforce speed and acceleration limits and bring drawing motion to zero at marked stops. The resulting Cartesian trajectory is sampled on the servo frame clock. [Trajectory planner](../FangDong/STM32F411RE_BareMetal/app/hover_plan.c)

### Four-axis Kinematics and Joint Coordination

For drawing targets, Fangdong's solver searches wrist-roll candidates, solves the other three joints analytically, and favors small changes between successive commands. Travel and pen-tilt limits constrain the choice. Forward kinematics checks the modeled pen-tip position after PWM quantization. [Arm geometry and kinematics](../FangDong/STM32F411RE_BareMetal/ARM_MODEL.md)

### Embedded Motion Execution

Calibrated angle-to-pulse maps convert joint targets to PWM. TIM2 and TIM3 drive four synchronized channels, and replay advances at a fixed period. The first B1 press commands Home. During drawing, B1 cancels the rest of the job and plans a lift and return from the last commanded pose. [PWM driver](../FangDong/STM32F411RE_BareMetal/drivers/servo_pwm.c) · [Replay](../FangDong/STM32F411RE_BareMetal/app/replay.c)

### Mechanical Design and Physical Integration

The team adapted the design to the delivered V4.0 arm and integrated the controller, servo power, and pen assembly. The arm controls lift and descent, while the spring-loaded pen holder accommodates small variations in paper height. [Bring-up and integration record](MotionScribe_README_MVP_Final.md#mvp-demo)

## Final Validation Results

The tables trace the eleven Proposal requirements and identify the evidence for each outcome. Outstanding acceptance checks are grouped under [Future Work](#future-work). [Original requirements](Proposal.md#5-software-requirements-specification-srs)

### Software Requirements Specification (SRS) Results

| ID | Requirement & Final Implementation | Validation Outcome |
| --- | --- | --- |
| SRS-01 | Run touchscreen and preset jobs through one standalone pipeline. | **Core workflow demonstrated.** The connected Pi and STM32 processed one handwriting job and six presets during integration. The arm drew on paper at Demo Day. |
| SRS-02 | Preserve stroke boundaries and plan pen-up travel. | **PASS (host and STM32 capture).** A two-stroke host case checked the lift sequence, and an on-board pre-IK capture retained five handwriting strokes. |
| SRS-03 | Respond to drawing controls and discard unexecuted motion on cancel. | **Completed — Revised Implementation.** Start submits the job and B1 handles physical cancellation. Host protocol and replay tests covered cancellation, return, and the next job. |
| SRS-04 | Reject invalid paths before motion and report the reason. | **Host checks passed for tested cases.** An out-of-bounds job returned `OUTSIDE`, and a capacity-limited job returned `FULL` with zero output frames. |
| SRS-05 | Complete repeated jobs without buffer overrun or task failure. | **Host regression passed.** All nine presets and multi-stroke handwriting planned successfully. Protocol tests checked buffer limits and job reuse. |
| SRS-06 | Provide motion timing independent of the PWM frame period. | **Completed — Revised Implementation.** Configured velocity limits and Cartesian lookahead set drawing speed. The timer period stays at 20 ms. |

[Trajectory tests](../FangDong/STM32F411RE_BareMetal/tests/host/trajectory_test.c) · [Protocol tests](../FangDong/STM32F411RE_BareMetal/tests/host/protocol_test.c) · [Replay tests](../FangDong/STM32F411RE_BareMetal/tests/host/replay_test.c)

### Hardware Requirements Specification (HRS) Results

| ID | Requirement & Final Implementation | Validation Outcome |
| --- | --- | --- |
| HRS-01 | Generate correctly timed servo PWM on four installed channels. | **Actuation demonstrated.** A bench SG92R responded to TIM3 pulse changes. The final timer-driven arm drew on paper. |
| HRS-02 | Accept physical drawing and control inputs through the touchscreen and B1. | **Completed — Revised Implementation.** Both touchscreen modes were exercised on the 7-inch display. B1 Home and cancellation are covered by the firmware and host tests. |
| HRS-03 | Sustain repeated drawing without a servo-power-induced MCU reset. | **Live drawing completed.** The integrated electronics and servo supply supported the demonstrated drawing. |
| HRS-04 | Lift the pen between strokes without leaving connecting marks. | **PASS (host trajectory).** Verified distinct draw, lift, and transfer phases in the planned motion. |
| HRS-05 | Draw the intended strokes inside the working area with repeatable geometry. | **Core drawing demonstrated.** The integrated arm produced a physical drawing during the final demo. |

[Hardware integration and bring-up](MotionScribe_README_MVP_Final.md#mvp-demo) · [Paper setup and lift settings](../FangDong/STM32F411RE_BareMetal/app/v4_calibration_config.h)

![Overlay of original handwriting and STM32 pre-IK drawing geometry](MVP_Demo/preik_handwriting_result/overlay.png)

*Figure 5. An archived STM32 pre-IK capture overlaid with the original handwriting in paper coordinates. The overlay shows planned geometry for a five-stroke sample.*

## Engineering Challenges and Solutions

| Problem | Solution and result |
| --- | --- |
| Touch samples arrive at uneven spacing and must fit MCU memory. | The Pi groups samples by contact and resamples long jobs within a fixed budget. The STM32 applies geometric error checks and preserves sharp corners. A [five-stroke capture](MVP_Demo/preik_handwriting_result/statistics.json) confirmed that the stroke boundaries survived geometric processing. |
| Communication and actuator execution finish at different times. | Packet validation and task states separate upload, planning, and replay. Host cases checked bad packets, interrupted jobs, and buffer reuse. Pi–STM32 logs confirmed the link on hardware. |
| The switch from V5.0 to V4.0 changed the geometry and how the pen meets the paper. | The team rebuilt the model around four active axes, coordinated wrist roll with the other joints, and tuned approach and lift motions. Bench tests checked actuation, and the compliant pen holder supported physical drawing at Demo Day. |

## Conclusion and Future Work

MotionScribe successfully drew on paper at its final demonstration, completing the path from touchscreen input through embedded planning and control to physical motion. The project gave the three team members hands-on experience developing algorithms across the Pi and STM32, modeling and controlling a robot arm, designing a compliant mechanism, and debugging interfaces through staged tests.

### Future Work

The time available for development limited physical characterization. Mechanical play and servo tolerances make repeatable pen placement difficult, and the system has no external position feedback to measure or correct the arm's actual pose. With more time, we would refine trajectory timing and joint coordination, improve servo and workspace calibration, evaluate higher-precision mechanical components and actuators, and add feedback at the system level. These changes would target better accuracy, repeatability, and smoother motion.

The original quantitative acceptance checks remain open, including the 100 ms control response, repeated input and drawing trials, loaded PWM tolerances, and paper inspection after pen-up transfers. The team also has to record each mode with the development PC disconnected and extend invalid-path and UI error coverage.

## Team Contributions

- **Fangdong Yuan** developed the V4.0 arm model, coordinated four-axis inverse kinematics, Cartesian speed planning, servo mapping, timer PWM, and motion replay. He led arm bring-up and developed simulation and software-in-the-loop checks.
- **Haoyu Shi** built the Pi touchscreen interface, the touch-event and stroke capture pipeline, the point-budget preprocessing and preview, and the preset authoring workflow. He also contributed to communication integration and pen-holder design.
- **Ray Lin** developed the STM32 packet handling and geometric planning algorithms, including adaptive resampling, corner preservation, and trajectory processing. He contributed to Pi–STM32 integration and captured pre-IK paths for verification.
- **Joint work.** Fangdong Yuan and Ray Lin were responsible for end-to-end hardware–software integration and system bring-up. Haoyu Shi and Ray Lin designed the compliant pen holder. All three contributed to system testing and the final demonstration.
