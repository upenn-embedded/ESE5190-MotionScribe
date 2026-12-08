# MotionScribe — Final Project

**An Interactive Robotic Art System**

Turn your sketches, ideas, and interactions into real artwork.

ESE 5190 — Smart Devices · University of Pennsylvania

Fangdong Yuan · Haoyu Shi · Ray Lin · October 25, 2026

**Team Number:** 8

**Team Name:** MotionScribe

| Team Member Name | Email Address                  |
| ---------------- | ------------------------------ |
| Fangdong Yuan    | fangdong@engineering.upenn.edu |
| Haoyu Shi        | haoy26@engineering.upenn.edu   |
| Ray Lin          | linray@engineering.upenn.edu   |

**GitHub Repository URL:** [https://github.com/upenn-embedded/ESE5190-MotionScribe](https://github.com/upenn-embedded/ESE5190-MotionScribe)

**GitHub Pages Website URL:** To be added for final submission

> The proposal sections describe planned features and acceptance targets; sprint sections report progress and measured test results. Physical robot performance and untested requirements remain subject to verification.

**Quick navigation:** [Project Proposal](#final-project-proposal) · [Sprint Review #1](#sprint-review-1) · [Sprint Review #2](#sprint-review-2) · [MVP Demo](#mvp-demo) · [Final Report](#final-report) · [References](#references)

## Final Project Proposal

### 1. Abstract

MotionScribe is an interactive tabletop system that turns touchscreen sketches and predefined patterns into drawings on paper. An STM32F411RE (NUCLEO-F411RE) running FreeRTOS will process user input, convert drawing paths into joint commands, and drive a modified Adeept ADA031-V5.0 robotic arm through hardware-timer PWM. Both drawing modes will share one firmware build and motion pipeline, with no PC required during operation. Our target is recognizable, repeatable drawings with clean separation between strokes, rather than precision-plotter accuracy.

### 2. Motivation

Drawing on a touchscreen is intuitive; reproducing that drawing with a robotic arm is not. Screen coordinates must be mapped to a calibrated physical workspace, converted into reachable joint positions, and executed with appropriate timing and pen contact. Touch input, display updates, motion planning, and servo control must also work together on a resource-constrained microcontroller.

MotionScribe turns these challenges into an interactive demonstration of register-level C programming, FreeRTOS, peripheral drivers, robot kinematics, mechanical design, and hardware–software integration. Rather than relying on the arm manufacturer’s control application, our team will develop and understand the STM32-based drawing and control firmware.

#### 2.1 Feature priorities

We group features as **Must** (required for the final system), **Should** (improvements after the baseline works), and **May** (optional extensions). Only Must features are committed to the final demonstration; Sections 5 and 6 define their measurable requirements.

| Priority | Feature                                   | Expected behavior                                                                                                                              |
| -------- | ----------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------- |
| Must     | Draw What You Draw                        | Sketch a simple shape on the touchscreen, preview it, and have the arm reproduce it on paper.                                                  |
| Must     | Choose & Draw                             | Select a predefined pattern, such as a flower or smiley face, and have the arm draw it.                                                        |
| Must     | Standalone operation                      | Run both modes on the STM32 without a connected PC.                                                                                            |
| Must     | Physical controls                         | Use Start/Pause and Cancel buttons, plus an analog knob to select Slow/Normal/Fast drawing speeds. Park is a separate, validated motion state. |
| Must     | Stroke separation                         | Lift the pen during non-drawing moves so distinct strokes are not connected.                                                                   |
| Must     | Bounded motion                            | Reject invalid paths and keep commanded joint motion within calibrated limits.                                                                 |
| Should   | Drawing-quality refinement                | Improve smoothness and repeatability through better calibration and path sampling.                                                             |
| Should   | Adjustable patterns                       | Change parameters such as flower size or petal count.                                                                                          |
| May      | Pen-contact sensing                       | Add an FSR to measure pen contact after the passive mount has been validated.                                                                  |
| May      | More drawing inputs                       | Add text drawing or SVG import.                                                                                                                |
| May      | AI-assisted input                         | Explore natural-language or AI-generated drawing paths as an additional input source.                                                          |
| May      | ROS 2 integration                         | Explore an interface to an external ROS 2 system without making the baseline device PC-dependent.                                              |
| May      | Further hardware and interaction upgrades | Explore a custom PCB, external joint-position sensing, or sound/distance inputs.                                                               |

May features are potential future extensions, not dependencies of the standalone STM32 drawing system or requirements for the course demo.

#### 2.2 Core engineering challenges

The main challenges are embedded control (timers, interrupts, ADC, SPI/I2C, and FreeRTOS scheduling), robot motion (coordinate mapping, inverse kinematics, and path timing), and physical integration (servo power, calibration, pen contact, and repeatability).

### 3. System Block Diagram

**Figure 1. Proposed hardware architecture.** The STM32 is the sole controller of the servos during normal operation. A PC may be connected for programming or diagnostics but is not part of the runtime system. Exact pin assignments, touch/display interfaces, servo channels, and supply ratings are subject to component verification.

![MotionScribe system block diagram showing bidirectional user I/O, three STM32F411RE FreeRTOS tasks and a motion queue, PWM-controlled robotic arm with a passive compliant pen mount, and separate MCU and servo power supplies](assets/figures/figure-1-system-block-diagram.png)

**Connection notes:** Both supplies, the MCU, and the servos share a common ground. The NUCLEO does not supply servo power. The PC connection is for development only. Touch/display interfaces, MCU pin assignments, servo channel mapping, and supply sources/ratings remain subject to verification.

The design includes at least two inputs (touchscreen, buttons, and a potentiometer), two outputs (display and robotic arm), an analog input connected to the ADC, and an SPI/I2C peripheral through the selected display/touch hardware. It also covers at least three course topics: timers/PWM, interrupts, RTOS, and advanced motion planning.

**Shared software pipeline.** Both drawing modes use one path representation and motion-control flow.

```mermaid

flowchart TB

    A["Touchscreen strokes / stored patterns"]

    B["Stroke processing<br/>Preserve pen-up boundaries"]

    C["Paper calibration, path checks<br/>IK + pen-up/down trajectories"]

    D["Validated timed joint targets<br/>Bounded motion queue"]

    E["FreeRTOS Motion Task<br/>Timer registers → PWM → servos"]

    A --> B --> C --> D --> E

```

We plan three FreeRTOS tasks: Input/UI, Drawing/Planner, and Motion. Only the Motion Task updates servo commands; hardware timers generate PWM independently of display refresh or path computation. We will evaluate an initial motion-target update interval of approximately 20 ms. The speed knob will adjust trajectory timing, not the PWM frame frequency. The arm’s supplied controller may help with initial assembly checks, but it will not drive the same servos simultaneously with the STM32.

The firmware will enforce joint/workspace limits, bounded stroke and queue storage, and explicit Start/Pause/Cancel states. Cancel will invalidate unexecuted targets. Pause is not an emergency stop, and Park is a programmed posture rather than encoder-based homing. Without external position feedback, commanded joint targets must not be presented as measured joint or pen-tip positions.

### 4. Design Sketches

**Figure 2. Conceptual tabletop setup (not to scale).** The robotic arm, paper fixture, touchscreen, physical controls, STM32 board, and separate power supplies are arranged for standalone drawing. The arm base and paper will be securely mounted. Exact positions and electrical ratings will be confirmed during prototyping.

![MotionScribe tabletop setup showing the arm, paper fixture, touchscreen, STM32 board, physical controls, and separate power supplies](assets/figures/figure-2-tabletop-setup.png)

**Figure 3. Passive compliant pen mount (conceptual cross-section, not to scale).** A guided pen carriage and elastic element are intended to absorb small height variations and reduce excessive contact force. The guide may require 3D printing; its travel, preload, friction, and lateral play will be tested.

![Passive compliant pen mount with fixed guide frame, elastic element, sliding pen carriage, and arm Z-motion for pen lift](assets/figures/figure-3-compliant-pen-mount.png)

Our initial pen-up/down design combines the passive mount with arm Z-motion. A separate lift actuator is a fallback if early tests show inadequate clearance, contact consistency, or repeatability; it is not included in the current budget. We will test mount travel, friction, preload, return behavior, and lateral play, and confirm active joints and pen-tip orientation on the V5.0 hardware.

### 5. Software Requirements Specification (SRS)

These are proposed acceptance targets, not measured results. Any revisions will be based on documented prototype tests.

| ID     | Software requirement                                                                                                                                                                                                            | Verification method                                                                                                                            |
| ------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------- |
| SRS-01 | The system shall execute touchscreen-sketch drawing and stored-pattern drawing using one firmware build and one shared drawing pipeline, without a runtime PC connection.                                                       | Disconnect the PC and complete both drawing workflows from onboard input to physical output.                                                   |
| SRS-02 | The software shall preserve separate strokes and generate pen-up travel between them.                                                                                                                                           | Use single- and multi-stroke test paths; inspect generated targets and pen-state transitions.                                                  |
| SRS-03 | During drawing, Start/Pause/Cancel events shall reach the command/state handler within 100 ms. Cancel shall invalidate unexecuted targets from the canceled job; 100 ms refers to event handling, not mechanical stopping time. | Timestamp events and state changes under display/planning load; cancel at different queue stages and verify that old targets are not executed. |
| SRS-04 | The software shall reject all cases in a defined invalid-path test set before drawing starts and display an error reason.                                                                                                       | Test out-of-workspace paths, unreachable points, and joint-limit violations; confirm rejection before actuator execution.                      |
| SRS-05 | Both drawing modes shall complete five consecutive trials without detected motion-queue corruption, buffer overrun, or unhandled task failure.                                                                                  | Record repeated trials and run boundary, queue-saturation, and memory/stack checks; drawing trials alone do not prove memory safety.           |
| SRS-06 | The Slow, Normal, and Fast settings shall produce three distinct motion-timing profiles without changing the servo PWM frame period.                                                                                            | Compare commanded target intervals or trajectory duration for the same pattern at each setting; capture PWM timing.                            |

### 6. Hardware Requirements Specification (HRS)

| ID     | Hardware requirement                                                                                                                                                                                                                                                                                                   | Verification method                                                                                                                                                                |
| ------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| HRS-01 | Each active servo channel shall meet the installed servo’s validated control-signal timing specification. The provisional 50 Hz target is a 20.0 ms ± 0.2 ms PWM period with commanded pulse widths accurate to ±10 µs. The initial plan uses three channels; the final channel count depends on joint/lift tests. | Capture all active channels with an oscilloscope or logic analyzer under simultaneous UI and planning activity. Confirm the servo timing specification before freezing the target. |
| HRS-02 | The system shall accept touchscreen input, two physical buttons, and an ADC-connected speed potentiometer. Each function shall pass 10 repeated trials; the knob shall distinguish Slow/Normal/Fast in 10 selection cycles.                                                                                            | Log touch/button events and ADC values; test every input function and speed setting.                                                                                               |
| HRS-03 | The system shall complete five consecutive drawings without an MCU reset caused by servo-power disturbances.                                                                                                                                                                                                           | Monitor logic/servo rails during multi-joint movements and record reset status.                                                                                                    |
| HRS-04 | The mechanism shall complete five consecutive pen-up transfers without an unintended connecting line on the calibrated paper setup.                                                                                                                                                                                    | Inspect paper output and record workspace, lift clearance, and settling time.                                                                                                      |
| HRS-05 | The arm/pen assembly shall complete a fixed line-and-square test pattern five consecutive times, with all intended strokes visibly present and contained within the calibrated drawing area.                                                                                                                           | Use a fixed drawing checklist and archived photos; separately measure geometric deviations and repeatability.                                                                      |

Drawing quality and workspace: We will compare lines, squares, circles, and hearts for recognizable shape, repeatability, and geometric deviation. 50 × 50 mm is the initial calibration area; 75 × 75 mm and 100 × 100 mm are candidate test regions where reachable. We will not claim millimeter-level drawing accuracy before measurement. Electrical PWM timing accuracy does not establish pen-tip positioning accuracy.

### 7. Bill of Materials (BOM)

**Required course BOM Google Sheet:** [MotionScribe_ESE5190_BOM](https://docs.google.com/spreadsheets/d/1VCsiXJAPiMa-_WpnE3LkOA2LIJMcT4hNMTmCHhwTUSQ/edit?gid=2084183882#gid=2084183882)

The course budget is approximately $150 per team. The following costs match `MotionScribe_ESE5190_BOM`. These figures are planning estimates, not confirmed quotations; zero-cost items rely on course/lab loans, equipment, or materials stock.

| Component                     |  Qty. | Purpose                                     | Estimated cost | Status / dependency                                                                                                 |
| ----------------------------- | ----: | ------------------------------------------- | -------------: | ------------------------------------------------------------------------------------------------------------------- |
| STM32 NUCLEO-F411RE           |     1 | Main microcontroller                        |             $0 | School loan planned; the budget manager has been contacted.                                                         |
| Adeept ADA031-V5.0 arm kit    |     1 | Arm and servos                              |            $70 | Confirm vendor approval, kit contents, and installed servo specifications.                                          |
| Touch LCD                     |     1 | Sketch input, preview, menus, and status    |             $0 | Course/lab loan preferred; SPI planned. Confirm controller, interface, 3.3 V compatibility, availability, and pins. |
| Potentiometer                 |     1 | Analog speed input via ADC                  |             $0 | Lab stock planned; select resistance and wiring.                                                                    |
| Physical buttons              |     2 | Start/Pause and Cancel via GPIO             |             $0 | One pair/set from lab stock planned; debounce in firmware.                                                          |
| Regulated servo supply        |     1 | Separate actuator power                     |             $0 | Lab equipment; confirm voltage and peak current margin.                                                             |
| Wiring and connectors         | 1 set | Signal/power distribution and common ground |             $0 | Lab stock planned, including headers and power-distribution materials.                                              |
| Base and paper fixture        | 1 set | Secure drawing setup                        |             $0 | Lab/fabrication materials; finalize geometry and mounting hardware.                                                 |
| Compliant pen-mount materials | 1 set | Guided carriage and elastic element         |             $8 | 3D-printed guide/sliding carriage plus spring or elastic element.                                                   |
| Fasteners                     | 1 set | Mechanical assembly                         |             $5 | Screws, nuts, washers, and spacers; sizes/quantities depend on final layout.                                        |
| Lightweight pen               |     1 | Drawing tool                                |             $2 | Check fit and contact force.                                                                                        |
| Components subtotal           |       |                                             |            $85 | Based on the listed course/lab sourcing assumptions.                                                                |
| Shipping and tax reserve      |       |                                             |            $20 | Planning allowance; replace with actual checkout amounts.                                                           |
| **Planned total**       |       |                                             | **$105** | **$45 below the $150 planning target.**                                                                       |

Parts will be sourced through approved purchasing channels after checking lab inventory. The arm kit is listed as Adeept ADA031-V5.0 and includes the arm and servos; the BOM provides the [Adeept product link](https://www.adeept.com/robotic-arm_p0453.html). MCU pin assignments are not yet specified. If any zero-cost item requires purchase or a separate lift actuator is required, the BOM and budget will be revised.

The supplied BOM does not separately list a standalone MCU/logic power supply. Its source and rating still need confirmation for PC-free operation; any additional purchase must be added to the budget.

The STM32 and servos will use separate power rails with a common ground; the NUCLEO will not power the servos. We will verify supply ratings, 3.3 V control-signal compatibility, startup transients, and an accessible servo-power disconnect. Software Pause is not an emergency stop; removing servo power may release holding torque.

### 8. Final Demo

The demo will take place on a secured tabletop with fixed paper, a touchscreen, physical controls, and standalone power. It does not require special facilities or a runtime PC.

1. **Start safely.** Check a known safe arm posture, enable servos using a validated startup procedure, and display READY. No external position feedback or automatic homing is assumed.
2. **Demo A — Draw What You Draw.** Draw a heart, smiley face, or simple multi-stroke sketch on the screen; preview it; then have the arm reproduce it on paper. Real-time imitation is not required.
3. **Show physical interaction.** Use Start/Pause/Cancel and the Slow/Normal/Fast knob. Demonstrate controlled handling of canceled motion.
4. **Demo B — Choose & Draw.** Select Flower or Happy Face and draw it using the same firmware and motion engine. The initial library is planned to contain approximately 3–5 simple patterns; a fixed Flower is the baseline, and Rainy Day is a possible addition.
5. **Confirm standalone operation.** Repeat both drawing modes with the PC disconnected and show representative drawing/test evidence.

Project deliverables will include firmware source code, wiring/pin documentation, the BOM, calibration notes, pen-mount design files, operating instructions, measurement records, photos, and demonstration media. Recorded commanded joint angles will not be described as measured arm positions.

### 9. Sprint Planning

Our critical path is power/PWM → joint calibration → reliable pen contact → stored-pattern drawing → touchscreen integration → repeated validation. Physical drawing feasibility takes priority over advanced UI features or optional pattern processing.

| Milestone                                | Planned work                                                                                                                                                       | Completion criterion                                               |
| ---------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ------------------------------------------------------------------ |
| Oct 26–Nov 1: Feasibility & interfaces  | Confirm arm, touch LCD, power, lab inventory, and documentation. Define key pins, interfaces, and memory limits; begin peripheral bring-up and FreeRTOS structure. | Main hardware dependencies identified and initial drivers running. |
| Nov 2–8: Power & mechanism              | Test independent power and PWM; measure joint geometry and safe limits; evaluate passive pen contact and basic IK. Meet with the Account Manager by Nov 6.         | Repeatable safe joint commands and documented pen-contact results. |
| Nov 9–15: First physical drawing        | Calibrate paper coordinates, generate line/square paths, implement pen-up/down, and validate rejected paths.                                                       | Draw a basic pattern using the STM32-controlled arm.               |
| Nov 16–20: MVP integration              | Integrate touch/display, both drawing modes, and preliminary SRS/HRS tests. No Detkin parts orders after Nov 16.                                                   | MVP Demo: November 20, 2026, during lab hours.                     |
| After MVP: Reliability & polish          | Improve drawing fidelity, interaction, queue behavior, and repeated-trial performance; prioritize measured issues.                                                 | All Must features work together on one firmware build.             |
| Before final demo: Validation & delivery | Freeze the system, run acceptance tests, document limitations, rehearse, and finalize report/video.                                                                | Final demonstration and supporting engineering evidence are ready. |

#### 9.1 Team responsibilities

| Workstream                       | Primary ownership                                                                                                                                                 | Main deliverable                                                                     |
| -------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------ |
| A — Embedded Platform & UI      | Register-level touch/display, button, ADC, and communication drivers; UI/preview; FreeRTOS coordination, queues, and command state machine.                       | Reliable user input, display feedback, and task/control interfaces.                  |
| B — Robotics & Drawing Engine   | Stroke processing, paper-coordinate mapping, joint geometry and calibration, FK/IK, path validation, trajectory timing, and pattern library.                      | Validated, timed joint targets for both drawing modes.                               |
| C — Hardware & Motion Execution | Sourcing; power and wiring; fixtures and compliant pen mount; servo bring-up; register-level timer/PWM driver and Motion Task; electrical and mechanical testing. | Reliable servo actuation, physical drawing setup, and measured hardware performance. |

Interfaces are separated at user commands, validated joint targets, and actuator execution. End-to-end integration and SRS/HRS validation span all three workstreams.

#### 9.2 Major risks and response plans

| Risk                                         | Early test / mitigation                                                                                                                         |
| -------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------- |
| Drawing reachability, pen angle, and contact | Measure the V5.0 linkage and servo limits; start with a 50 × 50 mm area; test passive compliance and pen-up clearance before complex patterns. |
| Touch hardware, memory, and drivers          | Confirm SPI/I2C controller chips and pin compatibility early; use partial display updates if a full framebuffer exceeds available SRAM.         |
| Power integrity and schedule                 | Check supply transients and signal levels; complete simple stored-pattern motion first; defer Should/May features if needed.                    |

#### 9.3 Development and validation approach

We will write register-level C peripheral drivers and develop the final application logic ourselves; FreeRTOS provides task scheduling. Adeept examples, geometry references, and manufacturer documentation may inform the design but will not replace our original firmware. Any proposed external library will follow the course's documentation/approval requirements. AI tools will not be used to write the final-project firmware, in accordance with the course manual.

During implementation, we will record test evidence for key requirements and investigate failures in PWM timing, task/queue operation, memory bounds, joint calibration, stroke separation, power integrity, and drawing repeatability. Touch sampling limits and drawing quality will be measured rather than assumed; path resampling cannot recover touch points that were never captured.

## Sprint Review #1

*November 13, 2026*

### Last week's progress

**Technical approach update:** We moved the touchscreen interface to a **Raspberry Pi 4B** while keeping path processing and robot control on the **STM32F411RE**. This separates the UI from time-sensitive embedded work. It also introduces a Pi–STM32 communication interface that still needs integration; the proposal above reflects our earlier design.

We divided development into three parallel modules:

| Member             | Responsibility                          | Progress                                                                                                                                 |
| ------------------ | --------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------- |
| **Haoyu**    | **Raspberry Pi & touchscreen UI** | Configured the Pi 4B and 7-inch touchscreen, established Ethernet/SSH access, and built the Pygame interface.                            |
| **Ray**      | **STM32 path processing**         | Implemented memory-bounded iterative RDP path simplification in embedded C and validated its output on the STM32 against reference data. |
| **FangDong** | **Robot kinematics**              | Developed an idealized 2-DOF FK/IK simulation and exported joint-angle commands for future integration.                                  |

### Current state of project

**Status: Core modules tested independently; end-to-end integration is pending.** The following results are *partial verification* of the original requirements, not full-system acceptance.

**SRS — Verified portions** (see Section 5):

| ID               | Test result                                                                                                                                                                     | Status  |
| ---------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------- |
| **SRS-01** | Handwriting and content-selection modes run on the Pi; the shared robot-drawing workflow remains pending.                                                                       | Partial |
| **SRS-02** | STM32 RDP reduced **118 points to 28 (76.27%)**, matched the reference output, and preserved **all 4 stroke boundaries**; physical pen-up behavior remains pending. | Partial |
| **SRS-04** | The Python IK model rejected an unreachable target; full invalid-path handling has not yet been integrated.                                                                     | Partial |

**HRS — Verified portions** (see Section 6):

| ID               | Test result                                                                                                        | Status  |
| ---------------- | ------------------------------------------------------------------------------------------------------------------ | ------- |
| **HRS-02** | Finger input produces drawing coordinates on the touchscreen; button/ADC and repeated-trial checks remain pending. | Partial |

**Additional software validation:** The idealized Python FK/IK model passed a square-path consistency check. This is a numerical simulation result, not a measurement of physical drawing accuracy.

**Main blocker:** The robotic arm has not arrived, so joint calibration, servo movement, and physical drawing cannot yet be tested. With the **November 20 MVP demo** approaching, the priority is to connect the existing modules and validate a basic preset drawing before adding refinements.

### Next week's plan

| Task                                              | Owner                    | Est. time                  | Definition of done                                                                     |
| ------------------------------------------------- | ------------------------ | -------------------------- | -------------------------------------------------------------------------------------- |
| Pi–STM32 communication                           | **Haoyu + Ray**    | 3–5 h                     | STM32 receives and decodes a sample drawing path.                                      |
| Path processing and motion queue                  | **Ray**            | 3–5 h                     | Input paths are simplified and motion commands are queued in order.                    |
| Arm-specific IK and command interface             | **FangDong**       | 3–5 h                     | Geometry and limits are documented; sample paths produce valid joint commands.         |
| PWM measurement and servo bring-up                | **FangDong + Ray** | 3–5 h                     | PWM timing is measured; initial safe servo motion is checked if hardware is available. |
| Basic preset drawing and initial acceptance tests | **All**            | 3–5 h, hardware-dependent | A simple pattern is drawn and documented, or the hardware blocker is recorded.         |

**Support requested:** Backup arm or servo options if delivery is delayed further.

## Sprint Review #2

*November 13–20, 2026*

### 1. Progress Over the Past Week

**Touchscreen UI and Drawing-Path Processing — Haoyu Shi & Ray Lin**

- Refined the Raspberry Pi 4B / 7-inch touchscreen interface in Python/Pygame for **Draw What You Draw** and **Choose & Draw**, including navigation, pattern previews, simplified drawable patterns, and an on-screen **Pause** control.
- Captured and exported touchscreen handwriting coordinates for Ray's offline sampling tests, establishing a preliminary input-to-path-processing workflow. The earlier Sprint #1 RDP benchmark (118 points → 28; **76.27% reduction**, four stroke boundaries preserved) remains the reference baseline, not a new Sprint #2 result.
- **Remaining:** Live Raspberry Pi–STM32 transfer, pen-state handling, and the Pause-to-motion-control interface.

**STM32 Motion Control and Kinematics Verification — Fangdong Yuan**

- Set up the NUCLEO-F411RE development/debug toolchain (VS Code, Arm GCC, CMake, ST-LINK) and organized separate **LED**, **SG92R PWM**, and **Coordinate IK** bench targets. All three passed clean builds; the original LED/servo HEX outputs remained unchanged after restructuring.
- Successfully flashed and drove an **SG92R servo** using **register-level TIM3_CH2 PWM on PC7/D9**. Changing the commanded pulse width produced repeatable small position changes, confirming the basic STM32-to-actuator control path.
- Retained the Python IK/FK numerical regression tests and built the C Coordinate IK bench successfully. **C Coordinate IK execution on the STM32 and comparison against the Python reference remain pending.**

**Compliant Pen-Holder Design — Haoyu Shi & Ray Lin**

- Completed the spring-loaded, passive-compliance pen-holder CAD, including a telescoping sleeve, a **13 mm pen opening**, and clearance/travel refinements. Submitted parts for 3D printing.
- **Remaining:** Printed-part fit, spring return, pen lift, and writing-contact tests.

### 2. Overall Status of the Project

The revised system architecture separates **touchscreen interaction on the Raspberry Pi** from **motion control and servo actuation on the STM32**. This sprint produced independently testable results in UI/data capture, offline path processing, register-level servo control, and mechanical CAD. **Full robotic drawing has not yet been demonstrated.**

**Sprint-level verification (scope limited to the test actually performed):**

| Check                                           | Result                                       | Evidence and limitation                                                                                                 |
| ----------------------------------------------- | -------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------- |
| Touchscreen interaction and handwriting capture | **PASS — UI/data level**              | Two modes refined; handwriting coordinates captured/exported. Neither mode has completed physical drawing.              |
| Offline path-processing feasibility             | **PASS — offline level**              | Ray processed transferred touchscreen data. The 118→28 RDP result was from Sprint #1; no live MCU pipeline is claimed. |
| IK/FK numerical verification and C build        | **PASS — numerical/build level**      | Python round-trip tests passed; C Coordinate IK target compiles. C IK hardware execution is not yet confirmed.          |
| STM32 servo actuation                           | **PASS — basic hardware function**    | SG92R moved under STM32 TIM3 PWM commands. Pulse-width accuracy and multi-servo operation have not been measured.       |
| Compliant pen-holder design                     | **PASS — CAD/fabrication submission** | CAD completed and submitted for printing. Mechanical performance is untested.                                           |
| Integrated robot drawing                        | **NOT YET TESTED**                     | Adeept arm delivery delay prevents assembly, calibration, and physical drawing tests.                                   |

These are **component-level sprint checks**, not a claim that the original end-to-end SRS/HRS acceptance tests have passed. The team will update the formal SRS/HRS and system diagram to reflect the Raspberry Pi–STM32 architecture, including confirmation with the teaching team of the course's analog-input and SPI/I²C requirements.

**Main blocker and mitigation:** The Adeept robotic arm has not arrived. For the November 20 MVP review, the team will present available UI, algorithm, CAD, and SG92R hardware evidence, state the integration limitation explicitly, and discuss an adjusted hardware-dependent validation plan with the teaching team.

### 3. Plans for Next Week

| Task                                                                  | Owner                  | Est. time | Definition of done                                                                                         |
| --------------------------------------------------------------------- | ---------------------- | --------: | ---------------------------------------------------------------------------------------------------------- |
| Run and compare the STM32 C Coordinate IK bench                       | Fangdong               |    1–2 h | Test coordinates produce bounded single-servo commands; numerical outputs checked against reference values |
| Establish the Pi → STM32 drawing-data interface                      | Haoyu + Ray + Fangdong |    4–6 h | MCU receives a test stroke with coordinates and stroke boundaries; invalid data is rejected                |
| Validate multi-axis PWM and safe joint commands                       | Fangdong + Ray         |    4–6 h | Required channels respond independently within documented provisional limits                               |
| Assemble/calibrate the arm and pen holder **when parts arrive** | Whole team             |    5–8 h | Fit, joint directions/ranges, and pen-up/contact behavior documented                                       |
| Attempt first simple stored-pattern drawing and update evidence       | Whole team             |    3–5 h | A basic line or shape is demonstrated and results/limitations are recorded                                 |

**If the arm remains delayed:** Continue interface, coordinate-to-servo, and multi-channel bench testing; do not report physical drawing or full SRS/HRS completion until measured.

## MVP Demo

*November 25, 2026*

### 1. Current System and Progress

MotionScribe now uses a **Raspberry Pi 4B with a 7-inch touchscreen** for handwriting and preset selection. Drawing commands are sent over **I²C** to an **STM32F411RE**, which manages the input data and generates drawing trajectories. **Both input modes have been tested through the STM32 trajectory-processing stage.** Robot-motion components have also been tested separately, but a complete pen-on-paper drawing has not yet been verified.

We changed the planned robotic arm from the **Adeept ADA031 V5.0 to V4.0** to avoid further delivery delays. The V4.0 arrived on **November 22** and was assembled for initial testing.

```mermaid
flowchart TD
    A["7-inch Touchscreen<br/>Handwriting / Preset Selection"]
    B["Raspberry Pi 4B<br/>UI and Touch Capture"]
    C["I²C<br/>Commands and Status"]
    D["STM32F411RE<br/>Input and Task Management"]
    E["Flash Presets / Handwriting Buffer"]
    F["Trajectory Planning<br/>Stroke Handling and Resampling"]
    G["Pre-IK Trajectory<br/>Captured and Plotted"]
    H["IK and Joint Commands"]
    I["Five-servo PWM Control"]
    J["ADA031 V4.0<br/>Drawing on Paper"]
    A --> B --> C --> D --> E --> F --> G
    G -.-> H -.-> I -.-> J
```

**Solid arrows:** verified input-to-trajectory processing. **Dashed arrows:** remaining end-to-end robot-motion integration. Separate IK simulations and servo bench tests are described below.

### 2. Engineering Work and Integration

| Area / owner | What we built | How we checked it |
| --- | --- | --- |
| **Touchscreen and UI — Haoyu, with Ray** | Implemented handwriting and content-selection modes in Pygame, captured touch points and stroke IDs through Linux `evdev`, and added **Start** and **Reset** controls. Prepared **nine** selectable drawing patterns. | Operated both modes on the actual 7-inch touchscreen and submitted handwriting and preset commands to the STM32. |
| **Communication and trajectory planning — Ray, with Haoyu** | Implemented a **64-byte I²C command/response protocol** with CRC16 and sequence fields, Flash preset selection, multi-packet handwriting upload, and a shared stroke-aware trajectory planner using curve interpolation and adaptive resampling. | Checked real command/status logs and used **ST-LINK/SWD** to extract STM32 RAM snapshots for Pre-IK plotting. |
| **Kinematics and motor control — Fangdong** | Developed a Python FK/IK reference, built a separate STM32 C IK bench target, and implemented register-level timer PWM using **TIM3_CH2 on PC7/D9**. | Ran numerical FK/IK checks and observed an **SG92R test servo** respond to changed PWM commands. These were separate tests, not coordinated V4.0 arm motion. |
| **Compliant pen-holder design — Haoyu and Ray** | Designed a spring-loaded telescoping holder with a **13 mm pen opening**, refined its clearances, and submitted the CAD parts for 3D printing. | CAD design and fabrication submission completed; physical fit and pen-contact performance still require testing. |
| **Arm procurement and assembly — Fangdong and team** | Replaced the delayed V5.0 order with **ADA031 V4.0**, then assembled the delivered kit. | Ran the manufacturer's **five-step self-test** using the supplied controller. This does not verify independent STM32 control. |
| **Development and debugging — Fangdong and Ray** | Set up Arm GCC/CMake builds, ST-LINK flashing, separate LED/PWM/IK bench programs, and RAM-export/plotting scripts. | Used successful builds, firmware flashing, bench observations, and decoded Pre-IK snapshots to isolate subsystem issues. |

**Physical interfaces tested or prepared**

| Interface | Connection / scope |
| --- | --- |
| **Touchscreen → Raspberry Pi** | The 7-inch touchscreen provides input to the Pi; it is **not connected directly to the STM32**. |
| **Raspberry Pi → STM32** | Pi **GPIO2 / physical pin 3 (SDA)** → STM32 **PB9 / D14**; Pi **GPIO3 / pin 5 (SCL)** → STM32 **PB8 / D15**; common ground and 3.3 V logic. The STM32 target address is **`0x42`**. The I²C clock rate has not been measured. |
| **STM32 → bench servo** | STM32 **PC7 / D9** provided PWM to one externally powered SG92R test servo. The **five-servo V4.0 signal harness** is not yet verified. |

### 3. MVP Verification — SRS / HRS

The following are **MVP-stage test checkpoints** for the revised system, not confirmation that all original Proposal requirements are complete. The results describe the tested scope only.

**Software Requirements (SRS)**

| ID | Verified checkpoint | Evidence |
| --- | --- | --- |
| **SRS-01** | Touchscreen handwriting and preset selection reach the STM32. | **PASS:** seven successful hardware task-processing logs: **one handwriting sample and six presets** (details below). |
| **SRS-02** | Commands and task states are processed for the tested inputs. | **PASS:** the STM32 accepted tasks, reported completion/acknowledgment, and returned to `IDLE`. A **48-point, one-stroke** handwriting sample reported **243 firmware motion frames**. |
| **SRS-03** | The STM32 generates inspectable multi-stroke trajectories before IK. | **PASS:** RAM capture and plotting produced **230 Pre-IK nodes** from a Yale preset (**53 points, 7 strokes**) and **254 nodes** from a handwriting sample (**115 points, 5 strokes**). |

**Hardware Requirements (HRS)**

| ID | Verified checkpoint | Evidence |
| --- | --- | --- |
| **HRS-01** | Physical touchscreen input. | **PASS:** both UI modes were operated on the 7-inch display. |
| **HRS-02** | Raspberry Pi–STM32 data exchange. | **PASS:** hardware command/status exchange over I²C at **`0x42`**. Bus timing and long-run reliability were not measured. |
| **HRS-03** | Basic register-level servo actuation. | **PASS:** one SG92R moved in response to STM32 TIM3 PWM changes; this is not a five-servo test. |
| **HRS-04** | V4.0 assembly and supplied-controller function. | **PASS:** the assembled arm completed the manufacturer's five self-test steps, independently of the STM32 firmware. |

**Representative Pi–STM32 task-processing logs**

| Input | Firmware-reported motion frames | Result |
| --- | ---: | --- |
| Handwriting — 48 points / 1 stroke | 243 | PASS |
| Angry (`0x02`) | 327 | PASS |
| Thinking (`0x03`) | 309 | PASS |
| ESE 5360 (`0x04`) | 672 | PASS |
| ESE 5190 (`0x05`) | 665 | PASS |
| MEAM 6200 (`0x07`) | 2,440 | PASS |
| UPenn (`0x08`) | 651 | PASS |

These **motion-frame counts are firmware outputs**, not measured joint movements. The **Pre-IK RAM captures** are separate tests performed before IK and PWM execution.

### 4. Next Steps and Team Handoff

| Priority / owner | Next task | Definition of done |
| --- | --- | --- |
| **1. Robot-motion integration — Fangdong + Ray** | Verify V4.0 servo signal assignments, external servo power and common ground; connect STM32 PWM **signal wires only**, avoiding simultaneous control by two boards. Calibrate joint centers/limits and integrate C IK with multi-servo PWM. | Each joint responds safely to its assigned STM32 channel; PWM timing and commanded motion are checked. |
| **2. First physical drawing — All** | Fit and test the printed pen holder, calibrate the drawing area, and begin with a short line or square before attempting both input modes. | A documented pen-on-paper drawing demonstrates pen-up/pen-down behavior and repeatable basic motion. |
| **3. Communication and planner reliability — Haoyu + Ray** | Investigate intermittent I²C PING errors (`Errno 5/110`) and the `FULL` planner error seen with a **176-point** handwriting input. Check repeated transactions and the remaining presets. | Repeated tests run without unexplained communication or buffer failures; supported input limits are documented. |
| **4. Remaining acceptance evidence — All** | Verify repeated-drawing behavior, power stability, full-system operation without a PC, and the original course requirements for physical buttons, an **ADC analog input**, and RTOS functionality or agree on changes with the teaching team. Collect hardware photos, PWM waveforms, and drawing results. | Remaining SRS/HRS and course requirements have measured evidence or an explicitly approved revision. |

**Integration handoff:** Haoyu provides the touchscreen inputs, Ray provides the STM32 trajectory output, and Fangdong integrates kinematics and motor control. All three will validate the complete drawing workflow.

**Main remaining risk:** converting the verified input-to-trajectory pipeline into safe, repeatable **pen-on-paper motion**.

## Final Report

<!-- To be completed for the final submission. -->

## References

<!-- Add final technical references and supporting materials here. -->
