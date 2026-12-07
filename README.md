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

**GitHub Pages Website URL:** [MotionScribe](https://upenn-embedded.github.io/ESE5190-MotionScribe/).

> The proposal sections describe planned features and acceptance targets; sprint sections report progress and measured test results. Physical robot performance and untested requirements remain subject to verification.

**Quick navigation:** [Project Proposal](#final-project-proposal) · [Sprint Review #1](#sprint-review-1) · [Sprint Review #2](#sprint-review-2) · [MVP Demo](#mvp-demo) · [Final Demonstration](#final-demonstration) · [Final Report](#final-report) · [References](#references)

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

![MotionScribe system block diagram showing bidirectional user I/O, three STM32F411RE FreeRTOS tasks and a motion queue, PWM-controlled robotic arm with a passive compliant pen mount, and separate MCU and servo power supplies](Public/assets/figures/figure-1-system-block-diagram.png)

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

![MotionScribe tabletop setup showing the arm, paper fixture, touchscreen, STM32 board, physical controls, and separate power supplies](Public/assets/figures/figure-2-tabletop-setup.png)

**Figure 3. Passive compliant pen mount (conceptual cross-section, not to scale).** A guided pen carriage and elastic element are intended to absorb small height variations and reduce excessive contact force. The guide may require 3D printing; its travel, preload, friction, and lateral play will be tested.

![Passive compliant pen mount with fixed guide frame, elastic element, sliding pen carriage, and arm Z-motion for pen lift](Public/assets/figures/figure-3-compliant-pen-mount.png)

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

## Final Demonstration

**December 4, 2026 · ESE 5190 Demo Day**

MotionScribe successfully drew on paper during the live demonstration. The demo completed the touchscreen-to-paper workflow that we had tested only in stages at the MVP review. The final system supports both freehand sketches and saved patterns.

The Raspberry Pi 4B handles touchscreen input and sends stroke coordinates or a preset ID to the STM32F411RE over I²C. Both inputs use the same stroke-aware planner. The STM32 maps the path onto the paper, plans pen lifts and drawing speed, and uses inverse kinematics to generate commands for four axes of the Adeept ADA031 V4.0 arm. Hardware timers output servo PWM on a nominal 20 ms cycle. The board's B1 button can request a lift and return to Home during drawing. [Demo firmware and operating guide](FangDong/STM32F411RE_BareMetal/Note.md)

## Final Report

### Final product video

**Final demonstration video — Coming soon.** The recording will be linked here and on the [project website](https://upenn-embedded.github.io/ESE5190-MotionScribe/#final-video).

### Project documentation

[Project Proposal](Public/Proposal.md) · [Sprint Review 1](Public/Sprint1_Final.pdf) · [Sprint Review 2](Public/Sprint2_Final.pdf) · [MVP Report](Public/MotionScribe_README_MVP_Final.pdf) · [Final Report PDF](Public/MotionScribe_Final_Demo.pdf) · [Firmware and demo operating guide](FangDong/STM32F411RE_BareMetal/Note.md)

### Final System Overview

MotionScribe turns touchscreen sketches and saved patterns into ink on paper. At the December 4, 2026 final demonstration, the standalone system successfully drew on paper. Users sketch or choose one of nine presets on a Raspberry Pi touchscreen, then tap **Start**. A NUCLEO-F411RE plans and executes the job on an Adeept ADA031 V4.0 arm with a passive compliant pen holder.

<img src="Public/motionscribe_final_prototype.png" alt="Final MotionScribe setup with touchscreen, Nucleo controller, arm, and pen holder" width="660">

*Figure 1. The final MotionScribe drawing system.*

<img src="Public/motionscribe_handwriting_demo.png" alt="Handwriting interface next to the MotionScribe arm drawing on paper" width="660">

*Figure 2. The touchscreen handwriting interface and the arm drawing on paper.*

<img src="Public/motionscribe_team_photo.jpg" alt="The MotionScribe team with the drawing arm after Demo Day" width="700">

*Figure 3. The MotionScribe team with the drawing arm following the final demonstration.*

### System Architecture and Core Algorithm Pipeline

![Core algorithm pipeline from touchscreen input and preset selection through on-device planning to physical drawings](Public/assets/figures/motionscribe_core_architecture.svg)

*Figure 4. The Pi prepares input for the shared STM32 pipeline. The stages refine stroke geometry, timed motion, and joint commands before replay.*

#### Software Architecture Highlights

The Pi handles interaction and fits handwriting to the upload budget. The STM32 validates the job, then sends handwriting and presets through the same stroke planner, Cartesian timing, and joint solver. Each layer works on a defined representation: stroke records, geometric waypoints, timed pen-tip targets, or servo frames. This separation let the team check packet handling, path shape, and command replay independently. It also provides clear places to change a resampling rule, tune a motion limit, or update calibration without redesigning the full pipeline.

### Technical Implementation

#### Touchscreen Interface and Input Processing

Haoyu's Pi front end reads Linux `evdev` touch events, maps device coordinates into canvas pixels, and uses contact changes to separate strokes. Jobs within the 384-point upload budget retain the captured samples. For longer jobs, the Pi removes consecutive duplicates, densifies each stroke with centripetal Catmull–Rom, and allocates evenly spaced arc-length samples in proportion to stroke length. The preset editing and preview tools also interpolate strokes. During a preset job, the Pi sends only an ID, and the STM32 loads the stored strokes. [Pi input processing](HaoYu/11_25_MVP_DEMO/MotionScribe_Auto_UI_Points/motionscribe_auto_points_ui.py) · [Preset authoring records](HaoYu/11_25_MVP_DEMO/MotionScribe_9_Preset_Packets/README.txt)

#### Embedded Communication and Task Management

The STM32 checks CRC-16, packet sequence, and chunk offsets before reassembling handwriting in SRAM or retrieving a preset from Flash. Explicit task states distinguish upload, planning, and replay, so an accepted plan and a finished drawing have separate status. The planner publishes a valid job to a bounded replay buffer. [Pi transport](HaoYu/11_25_MVP_DEMO/MotionScribe_Auto_UI_Points/motionscribe_point_transport.py) · [STM32 task manager](FangDong/STM32F411RE_BareMetal/app/motion_task.c)

#### Geometric Path Generation and Adaptive Resampling

Ray's STM32 planner fits centripetal Catmull–Rom segments stroke by stroke and subdivides them until spacing and chord-error bounds are met. It retains input knots and stop markers at sharp corners and falls back to straight segments where smoothing would distort the intended geometry. The sampled path is then centered and scaled into the arm's writing area. [Pinned Ray planner](https://github.com/upenn-embedded/ESE5190-MotionScribe/blob/7760674fc3a4ceb524f68e0ce46f33820c9fb640/Ray/Adaptive_Resampling/Core/Src/path_planner.c) · [Paper mapping](FangDong/STM32F411RE_BareMetal/app/hover_plan.c)

#### Cartesian Trajectory and Velocity Planning

The motion planner separates travel, lowering, drawing, and lifting. Forward and backward velocity lookahead enforce speed and acceleration limits and bring drawing motion to zero at marked stops. The resulting Cartesian trajectory is sampled on the servo frame clock. [Trajectory planner](FangDong/STM32F411RE_BareMetal/app/hover_plan.c)

#### Four-axis Kinematics and Joint Coordination

For drawing targets, Fangdong's solver searches wrist-roll candidates, solves the other three joints analytically, and favors small changes between successive commands. Travel and pen-tilt limits constrain the choice. Forward kinematics checks the modeled pen-tip position after PWM quantization. [Arm geometry and kinematics](FangDong/STM32F411RE_BareMetal/ARM_MODEL.md)

#### Embedded Motion Execution

Calibrated angle-to-pulse maps convert joint targets to PWM. TIM2 and TIM3 drive four synchronized channels, and replay advances at a fixed period. The first B1 press commands Home. During drawing, B1 cancels the rest of the job and plans a lift and return from the last commanded pose. [PWM driver](FangDong/STM32F411RE_BareMetal/drivers/servo_pwm.c) · [Replay](FangDong/STM32F411RE_BareMetal/app/replay.c)

#### Mechanical Design and Physical Integration

The team adapted the design to the delivered V4.0 arm and integrated the controller, servo power, and pen assembly. The arm controls lift and descent, while the spring-loaded pen holder accommodates small variations in paper height. [Bring-up and integration record](Public/MotionScribe_README_MVP_Final.md#mvp-demo)

### Final Validation Results

The tables trace the eleven Proposal requirements and identify the evidence for each outcome. Outstanding acceptance checks are grouped under [Future Work](#future-work). [Original requirements](Public/Proposal.md#5-software-requirements-specification-srs)

#### Software Requirements Specification (SRS) Results

| ID | Requirement & Final Implementation | Validation Outcome |
| --- | --- | --- |
| SRS-01 | Run touchscreen and preset jobs through one standalone pipeline. | **Core workflow demonstrated.** The connected Pi and STM32 processed one handwriting job and six presets during integration. The arm drew on paper at Demo Day. |
| SRS-02 | Preserve stroke boundaries and plan pen-up travel. | **PASS (host and STM32 capture).** A two-stroke host case checked the lift sequence, and an on-board pre-IK capture retained five handwriting strokes. |
| SRS-03 | Respond to drawing controls and discard unexecuted motion on cancel. | **Completed — Revised Implementation.** Start submits the job and B1 handles physical cancellation. Host protocol and replay tests covered cancellation, return, and the next job. |
| SRS-04 | Reject invalid paths before motion and report the reason. | **Host checks passed for tested cases.** An out-of-bounds job returned `OUTSIDE`, and a capacity-limited job returned `FULL` with zero output frames. |
| SRS-05 | Complete repeated jobs without buffer overrun or task failure. | **Host regression passed.** All nine presets and multi-stroke handwriting planned successfully. Protocol tests checked buffer limits and job reuse. |
| SRS-06 | Provide motion timing independent of the PWM frame period. | **Completed — Revised Implementation.** Configured velocity limits and Cartesian lookahead set drawing speed. The timer period stays at 20 ms. |

[Trajectory tests](FangDong/STM32F411RE_BareMetal/tests/host/trajectory_test.c) · [Protocol tests](FangDong/STM32F411RE_BareMetal/tests/host/protocol_test.c) · [Replay tests](FangDong/STM32F411RE_BareMetal/tests/host/replay_test.c)

#### Hardware Requirements Specification (HRS) Results

| ID | Requirement & Final Implementation | Validation Outcome |
| --- | --- | --- |
| HRS-01 | Generate correctly timed servo PWM on four installed channels. | **Actuation demonstrated.** A bench SG92R responded to TIM3 pulse changes. The final timer-driven arm drew on paper. |
| HRS-02 | Accept physical drawing and control inputs through the touchscreen and B1. | **Completed — Revised Implementation.** Both touchscreen modes were exercised on the 7-inch display. B1 Home and cancellation are covered by the firmware and host tests. |
| HRS-03 | Sustain repeated drawing without a servo-power-induced MCU reset. | **Live drawing completed.** The integrated electronics and servo supply supported the demonstrated drawing. |
| HRS-04 | Lift the pen between strokes without leaving connecting marks. | **PASS (host trajectory).** Verified distinct draw, lift, and transfer phases in the planned motion. |
| HRS-05 | Draw the intended strokes inside the working area with repeatable geometry. | **Core drawing demonstrated.** The integrated arm produced a physical drawing during the final demo. |

[Hardware integration and bring-up](Public/MotionScribe_README_MVP_Final.md#mvp-demo) · [Paper setup and lift settings](FangDong/STM32F411RE_BareMetal/app/v4_calibration_config.h)

![Overlay of original handwriting and STM32 pre-IK drawing geometry](Public/MVP_Demo/preik_handwriting_result/overlay.png)

*Figure 5. An archived STM32 pre-IK capture overlaid with the original handwriting in paper coordinates. The overlay shows planned geometry for a five-stroke sample.*

### Engineering Challenges and Solutions

| Problem | Solution and result |
| --- | --- |
| Touch samples arrive at uneven spacing and must fit MCU memory. | The Pi groups samples by contact and resamples long jobs within a fixed budget. The STM32 applies geometric error checks and preserves sharp corners. A [five-stroke capture](Public/MVP_Demo/preik_handwriting_result/statistics.json) confirmed that the stroke boundaries survived geometric processing. |
| Communication and actuator execution finish at different times. | Packet validation and task states separate upload, planning, and replay. Host cases checked bad packets, interrupted jobs, and buffer reuse. Pi–STM32 logs confirmed the link on hardware. |
| The switch from V5.0 to V4.0 changed the geometry and how the pen meets the paper. | The team rebuilt the model around four active axes, coordinated wrist roll with the other joints, and tuned approach and lift motions. Bench tests checked actuation, and the compliant pen holder supported physical drawing at Demo Day. |

### Conclusion and Future Work

MotionScribe successfully drew on paper at its final demonstration, completing the path from touchscreen input through embedded planning and control to physical motion. The project gave the three team members hands-on experience developing algorithms across the Pi and STM32, modeling and controlling a robot arm, designing a compliant mechanism, and debugging interfaces through staged tests.

#### Future Work

The time available for development limited physical characterization. Mechanical play and servo tolerances make repeatable pen placement difficult, and the system has no external position feedback to measure or correct the arm's actual pose. With more time, we would refine trajectory timing and joint coordination, improve servo and workspace calibration, evaluate higher-precision mechanical components and actuators, and add feedback at the system level. These changes would target better accuracy, repeatability, and smoother motion.

The original quantitative acceptance checks remain open, including the 100 ms control response, repeated input and drawing trials, loaded PWM tolerances, and paper inspection after pen-up transfers. The team also has to record each mode with the development PC disconnected and extend invalid-path and UI error coverage.

### Team Contributions

- **Fangdong Yuan** developed the V4.0 arm model, coordinated four-axis inverse kinematics, Cartesian speed planning, servo mapping, timer PWM, and motion replay. He led arm bring-up and developed simulation and software-in-the-loop checks.
- **Haoyu Shi** built the Pi touchscreen interface, the touch-event and stroke capture pipeline, the point-budget preprocessing and preview, and the preset authoring workflow. He also contributed to communication integration and pen-holder design.
- **Ray Lin** developed the STM32 packet handling and geometric planning algorithms, including adaptive resampling, corner preservation, and trajectory processing. He contributed to Pi–STM32 integration and captured pre-IK paths for verification.
- **Joint work.** Fangdong Yuan and Ray Lin were responsible for end-to-end hardware–software integration and system bring-up. Haoyu Shi and Ray Lin designed the compliant pen holder. All three contributed to system testing and the final demonstration.
### Quantitative evidence and limits

- The [archived STM32 handwriting capture](Public/MVP_Demo/preik_handwriting_result/statistics.json) records 101 touchscreen points, 293 pre-IK nodes and five strokes. It documents planned geometry.
- For MIT, the [firmware host regression record](FangDong/STM32F411RE_BareMetal/Note.md) reports 1,830 frames and a maximum modeled pen-tip error of 0.280 mm. This derives from PWM commands and the arm model. Physical drawing error and repeatability remain open.
- The [annotated S3 PWM bench record](docs/assets/pwm-s3-annotated.png) gives a 19.73 ms period, below the provisional 19.80–20.20 ms range. The pulse width shown is expected. Loaded timing and pulse-width tolerances on all four channels remain open.
- For the final report submission, a shareable video of up to five minutes and its access for the teaching team remain to be confirmed.

## References

- [ESE 5190 Fall 2026 Final Project Manual](https://docs.google.com/document/d/17jUNs98_-TAvaIJuj3ORlqEL54Mr2z-0nuQrpoW8yvw/edit)
- [Demo firmware revision](https://github.com/upenn-embedded/ESE5190-MotionScribe/commit/5f9b9e6764266816e6f3e7a5516cbb11c305f4e4)
- [Arm geometry and calibration](FangDong/STM32F411RE_BareMetal/ARM_MODEL.md)


