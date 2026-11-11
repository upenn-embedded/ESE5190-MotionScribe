# MotionScribe — Final Project

*An Interactive Robotic Art System*<br>
Turn your sketches, ideas, and interactions into real artwork.

ESE 5190 — Smart Devices · University of Pennsylvania<br>
Fangdong Yuan · Haoyu Shi · Ray Lin · October 25, 2026

**Team Number:** 8<br>
**Team Name:** MotionScribe

| Team Member Name | Email Address |
| --- | --- |
| Fangdong Yuan | fangdong@engineering.upenn.edu |
| Haoyu Shi | haoy26@engineering.upenn.edu |
| Ray Lin | linray@engineering.upenn.edu |

**GitHub Repository URL:** [https://github.com/upenn-embedded/ESE5190-MotionScribe](https://github.com/upenn-embedded/ESE5190-MotionScribe)<br>
**GitHub Pages Website URL:** To be added for final submission

> This document describes the proposal and planned acceptance targets, not measured results. Hardware specifications, calibration parameters, and drawing performance will be verified during prototyping.

**Quick navigation:** [Project Proposal](#final-project-proposal) · [Sprint Review #1](#sprint-review-1) · [Sprint Review #2](#sprint-review-2) · [MVP Demo](#mvp-demo) · [Final Report](#final-report) · [References](#references)

## Final Project Proposal

### 1. Abstract

MotionScribe is an interactive tabletop system that turns touchscreen sketches and predefined patterns into drawings on paper. An STM32F411RE on a NUCLEO-F411RE board, running FreeRTOS, will process user input, convert drawing paths into joint commands, and drive a modified Adeept ADA031-V5.0 robotic arm using hardware-timer PWM. Both drawing modes will use one firmware build and a shared motion pipeline, with no PC required during operation. The goal is recognizable, repeatable drawings with clean separation between strokes—not precision-plotter accuracy.

### 2. Motivation

Drawing on a touchscreen is intuitive, but reproducing a sketch with a robotic arm requires mapping screen coordinates to a calibrated physical workspace, checking reachability, converting paths into joint targets, and controlling pen contact and timing. Touch input, display updates, motion planning, and servo control must work together on a resource-constrained microcontroller.

The project applies register-level C, FreeRTOS, peripheral drivers, robot kinematics, mechanical design, and hardware–software integration. Rather than relying on the arm manufacturer's control application, the team will develop and understand the STM32-based drawing and control firmware.

#### 2.1 Feature priorities

Only **Must** features are committed to the final demonstration. **Should** features are pursued after the baseline works; **May** features are optional extensions, not dependencies.

| Priority | Feature | Expected behavior |
| --- | --- | --- |
| Must | Draw What You Draw | Sketch a simple shape on the touchscreen, preview it, and have the arm reproduce it on paper. |
| Must | Choose & Draw | Select a predefined pattern, such as a flower or smiley face, and have the arm draw it. |
| Must | Standalone operation | Run both modes on the STM32 without a connected PC. |
| Must | Physical controls | Use Start/Pause and Cancel buttons, plus an analog knob for Slow/Normal/Fast drawing speeds. Park is a separate, validated motion state. |
| Must | Stroke separation | Lift the pen during non-drawing moves so distinct strokes are not connected. |
| Must | Bounded motion | Reject invalid paths and keep commanded joint motion within calibrated limits. |
| Should | Drawing-quality refinement | Improve smoothness and repeatability through calibration and path sampling. |
| Should | Adjustable patterns | Change parameters such as flower size or petal count. |
| May | Pen-contact sensing | Add an FSR after the passive pen mount has been validated. |
| May | More drawing inputs | Add text drawing or SVG import. |
| May | AI-assisted input | Explore natural-language or AI-generated drawing paths as an additional input source. |
| May | ROS 2 integration | Explore an external ROS 2 interface without making the baseline device PC-dependent. |
| May | Further hardware and interaction upgrades | Explore a custom PCB, external joint-position sensing, or sound/distance inputs. |

The core engineering challenges are embedded control (timers, interrupts, ADC, SPI/I2C, and FreeRTOS scheduling), robot motion (coordinate mapping, inverse kinematics, and path timing), and physical integration (servo power, calibration, pen contact, and repeatability).

### 3. System Block Diagram

**Figure 1. Proposed hardware architecture.** The STM32 is the sole servo controller during normal operation. A PC may be used for programming or diagnostics, but is not part of the runtime system. Exact pin assignments, touch/display interfaces, servo channels, and supply ratings remain subject to component verification.

```mermaid
flowchart TB
    TOUCH["Touchscreen + display<br/>Sketch / preview / status<br/>SPI or I2C: confirm controller"]
    BTN["Two buttons<br/>Start/Pause; Cancel"]
    POT["Speed potentiometer<br/>Analog voltage"]
    MCU["NUCLEO-F411RE / STM32F411RE<br/>Register-level C + FreeRTOS<br/>GPIO / EXTI / ADC / SPI or I2C / Timers"]
    SERVO["Servo channels<br/>Joint mapping: to be verified"]
    ARM["Adeept V5.0 robotic arm<br/>Compliant pen holder → paper"]
    MCUPOWER["Standalone MCU/logic supply<br/>Source and rating: to be verified"]
    SERVOPWR["Regulated servo supply<br/>Voltage/current: to be verified"]
    GND["Common ground reference"]
    PC["Optional PC<br/>Programming / UART logs only"]

    TOUCH <-->|"SPI / I2C"| MCU
    BTN -->|"GPIO / EXTI"| MCU
    POT -->|"ADC"| MCU
    MCU -->|"Hardware-timer PWM"| SERVO
    SERVO --> ARM
    MCUPOWER --> MCU
    SERVOPWR --> SERVO
    MCU --- GND
    SERVO --- GND
    MCUPOWER --- GND
    SERVOPWR --- GND
    PC -.->|"Development only"| MCU
```

The design includes multiple inputs (touchscreen, buttons, and potentiometer), two outputs (display and robotic arm), an ADC input, and an SPI/I2C peripheral through the selected touch/display hardware. Planned course topics include timers/PWM, interrupts, RTOS, and advanced motion planning.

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

The planned FreeRTOS tasks are Input/UI, Drawing/Planner, and Motion. Only the Motion Task updates servo commands; hardware timers generate PWM independently of display refresh and path computation. The initial motion-target update interval will be evaluated at approximately 20 ms. The speed knob changes trajectory timing, not the PWM frame frequency. The arm's supplied controller may be used for initial assembly checks, but will not drive the same servos simultaneously with the STM32.

Firmware will enforce joint/workspace limits, bounded stroke and queue storage, and explicit Start/Pause/Cancel states. Cancel invalidates unexecuted targets. Pause is not an emergency stop; Park is a programmed posture, not encoder-based homing. Without external position feedback, commanded targets will not be represented as measured joint or pen-tip positions.

### 4. Design Sketches

**Figure 2. Conceptual tabletop setup (not to scale).** The arm, paper fixture, touchscreen, physical controls, STM32 board, and separate power supplies are arranged for standalone drawing. The arm base and paper will be secured; exact positions and electrical ratings will be confirmed during prototyping.

![Conceptual MotionScribe tabletop setup showing the arm, paper fixture, touchscreen, STM32 board, physical controls, and separate power supplies](assets/figures/figure-2-tabletop-setup.png)

**Figure 3. Passive compliant pen mount (conceptual cross-section, not to scale).** A guided pen carriage and elastic element are intended to absorb small height variations and reduce excessive contact force. The guide may require 3D printing; its travel, preload, friction, and lateral play will be tested.

![Conceptual passive compliant pen mount with fixed guide frame, elastic element, sliding pen carriage, and arm Z-motion for pen lift](assets/figures/figure-3-compliant-pen-mount.png)

The initial pen-up/down design combines the passive mount with arm Z-motion. A separate lift actuator is a fallback if early tests show inadequate clearance, contact consistency, or repeatability; it is not included in the current budget. Testing will cover mount travel, friction, preload, return behavior, lateral play, active arm joints, and pen-tip orientation.

### 5. Software Requirements Specification (SRS)

#### 5.1 Definitions, Abbreviations

| Term | Definition |
| --- | --- |
| ADC | Analog-to-digital converter; reads the analog speed potentiometer. |
| FreeRTOS / RTOS | Real-time operating system used to schedule the embedded tasks. |
| IK / FK | Inverse / forward kinematics; mapping between arm joint values and workspace coordinates. |
| MCU | Microcontroller unit; the STM32F411RE controls input processing and arm motion. |
| PWM | Pulse-width modulation; timer-generated signals command the servos. |
| UI | User interface, including touchscreen drawing, preview, and status display. |
| Workspace | Calibrated region of paper that the arm is allowed to draw within. |

#### 5.2 Functionality

These are proposed acceptance targets, not measured results. Revisions will be based on documented prototype tests.

| ID | Description | Verification method |
| --- | --- | --- |
| SRS-01 | The system shall support drawing a user-created touchscreen sketch and a stored pattern using one firmware build and shared drawing pipeline, without a runtime PC connection. | Disconnect the PC and complete both drawing workflows from onboard input to physical output. |
| SRS-02 | The software shall preserve separate strokes and generate pen-up travel between them. | Use single- and multi-stroke test paths; inspect generated targets and pen-state transitions. |
| SRS-03 | During drawing, Start/Pause/Cancel events shall reach the command/state handler within 100 ms. Cancel shall invalidate unexecuted targets from the canceled job; 100 ms is event-handling latency, not mechanical stopping time. | Timestamp events and state changes under display/planning load; cancel at different queue stages and verify old targets are not executed. |
| SRS-04 | The software shall reject all paths in the defined invalid-path test set before motion starts and display an error reason. | Test out-of-workspace paths, unreachable points, and joint-limit violations; confirm rejection before actuator execution. |
| SRS-05 | Each drawing mode shall complete five consecutive trials without detected motion-queue corruption, buffer overrun, or unhandled task failure. | Record repeated trials and run boundary, queue-saturation, and memory/stack checks; drawing trials alone do not prove memory safety. |
| SRS-06 | Slow, Normal, and Fast settings shall produce three distinct motion-timing profiles without changing the servo PWM frame period. | Compare commanded target intervals or trajectory duration for the same pattern at each setting; capture PWM timing. |

### 6. Hardware Requirements Specification (HRS)

#### 6.1 Definitions, Abbreviations

| Term | Definition |
| --- | --- |
| Common ground | Shared electrical reference between the MCU and servo power rails. |
| Logic rail | Supply for the MCU and logic-level peripherals; its source and rating are still to be confirmed. |
| Servo rail | Separate regulated supply for arm servos; voltage and peak-current requirements must be verified. |
| Servo channel | Timer/PWM output assigned to an active arm servo; final channel count depends on joint and lift tests. |
| Touch/display controller | The touchscreen/display interface device; exact controller, bus, pins, and logic levels are not yet confirmed. |

#### 6.2 Functionality

| ID | Description | Verification method |
| --- | --- | --- |
| HRS-01 | Each active servo channel shall meet the installed servo's validated control-signal timing specification. The provisional target is a 50 Hz (20.0 ms ± 0.2 ms) PWM period, with generated pulse widths within ±10 µs of their commanded values. The initial plan uses three channels; final count depends on joint/lift tests. | Capture all active channels with an oscilloscope or logic analyzer during simultaneous UI and planning activity. Confirm the installed servo timing specification before freezing the target. |
| HRS-02 | The system shall accept touchscreen input, two physical buttons, and an ADC-connected speed potentiometer. Each function shall pass 10 repeated trials; the knob shall distinguish Slow/Normal/Fast in 10 selection cycles. | Log touch/button events and ADC values; test every input function and speed setting. |
| HRS-03 | The system shall complete five consecutive drawings without an MCU reset caused by servo-power disturbances. | Monitor logic/servo rails during multi-joint movements and record reset status. |
| HRS-04 | The mechanism shall complete five consecutive pen-up transfers without an unintended connecting line on the calibrated paper setup. | Inspect paper output and record workspace, lift clearance, and settling time. |
| HRS-05 | The arm/pen assembly shall complete a fixed line-and-square test pattern five consecutive times, with all intended strokes visibly present and contained within the calibrated drawing area. | Use a fixed drawing checklist and archived photos; separately measure geometric deviations and repeatability. |

**Drawing quality and workspace.** Lines, squares, circles, and hearts will be compared for recognizable shape, repeatability, and geometric deviation. The initial calibration area is 50 × 50 mm; 75 × 75 mm and 100 × 100 mm are candidate test regions where reachable. Millimeter-level drawing accuracy will not be claimed before measurement. Electrical PWM timing accuracy does not establish pen-tip positioning accuracy.

### 7. Bill of Materials (BOM)

**Required course BOM Google Sheet:** [MotionScribe Team BOM](https://docs.google.com/spreadsheets/d/1oGcbcZs6X4E95i8KPaif6jIvDnsdnPWG/edit?gid=2084183882#gid=2084183882)<br>

The course budget is approximately $150 per team. The current BOM totals $105, including a $20 shipping and tax reserve. Several $0 items depend on lab or course inventory and must be confirmed before purchasing.

| Component | Qty. | Purpose | Estimated cost | Status / dependency |
| --- | ---: | --- | ---: | --- |
| STM32 NUCLEO-F411RE | 1 | Main microcontroller development board | $0 | Course/lab loan preferred; rental availability was requested from the budget manager. |
| Adeept ADA031-V5.0 arm kit | 1 | Robotic arm and servos | $70 | Includes arm and servos; confirm approved purchasing channel and installed servo specifications. |
| Touch LCD | 1 | Sketch input, preview, menu, and status | $0 | Course/lab loan preferred; controller, bus interface, 3.3 V compatibility, availability, and pins to be confirmed. |
| Rotary potentiometer | 1 | Analog input for Slow/Normal/Fast speed selection | $0 | Lab stock or electronics supplier; select resistance and wiring. |
| Momentary push buttons | 2 | Start/Pause and Cancel | $0 | Lab stock or electronics supplier; debounce in firmware. |
| Independent regulated servo power supply | 1 | Separate power for the arm servos | $0 | Lab equipment; verify voltage, peak-current capacity, and compatibility. |
| Wiring, connectors, headers, and power-distribution materials | 1 set | Signal and power connections | $0 | Lab stock or supplier; final requirements depend on the wiring plan. |
| Base and paper fixture materials | 1 set | Secure arm base and calibrated paper workspace | $0 | Lab/fabrication materials; finalize geometry and mounting hardware. |
| Passive compliant pen-mount materials | 1 set | 3D-printed guide, sliding carriage, and spring/elastic element | $8 | Fabrication/materials stock; validate travel, friction, and contact. |
| Fasteners and mounting hardware | 1 set | Mechanical assembly | $5 | Lab stock; determine sizes and quantities after mechanical layout is finalized. |
| Lightweight drawing pen | 1 | Paper drawing tool | $2 | Existing item or stationery supplier; confirm fit. |
| **Components subtotal** |  |  | **$85** | Excludes shipping and tax reserve. |
| Shipping and tax reserve | 1 | Planning allowance for delivery and tax | $20 | Replace with actual checkout, shipping, and tax amounts before final submission. |
| **Planned total** |  |  | **$105** | $45 below the approximately $150 team budget; depends on $0-cost lab/course items. |

Parts will be sourced through approved purchasing channels after checking lab inventory. If the MCU, display, power supply, or other $0-cost items are unavailable—or a separate lift actuator is required—the BOM and budget will be revised.

The STM32 and servos will use separate power rails with a common ground; the NUCLEO will not power the servos. The team will verify supply ratings, 3.3 V control-signal compatibility, startup transients, and an accessible servo-power disconnect. Software Pause is not an emergency stop; removing servo power may release holding torque.

### 8. Final Demo Goals

The demo will take place on a secured tabletop with fixed paper, touchscreen, physical controls, and standalone power. It does not require special facilities or a runtime PC.

1. **Start safely:** Check a known safe arm posture, enable servos using a validated startup procedure, and display READY. No external position feedback or automatic homing is assumed.
2. **Draw What You Draw:** Draw a heart, smiley face, or simple multi-stroke sketch on the screen; preview it; then have the arm reproduce it on paper. Real-time imitation is not required.
3. **Show physical interaction:** Use Start/Pause/Cancel and the Slow/Normal/Fast knob. Demonstrate controlled handling of canceled motion.
4. **Choose & Draw:** Select Flower or Happy Face and draw it using the same firmware and motion engine. The initial library is planned to contain approximately 3–5 simple patterns; a fixed Flower is the baseline, and Rainy Day is a possible addition.
5. **Confirm standalone operation:** Repeat both drawing modes with the PC disconnected and show representative drawing/test evidence.

Deliverables will include firmware source code, wiring/pin documentation, the BOM, calibration notes, pen-mount design files, operating instructions, measurement records, photos, and demonstration media. Commanded joint angles will not be described as measured arm positions.

### 9. Sprint Planning

The critical path is power/PWM → joint calibration → reliable pen contact → stored-pattern drawing → touchscreen integration → repeated validation. Physical drawing feasibility takes priority over advanced UI features or optional pattern processing.

| Milestone | Functionality achieved / planned work | Distribution of work |
| --- | --- | --- |
| Oct 26–Nov 1: Feasibility & interfaces | Confirm arm, touch LCD, power, lab inventory, and documentation. Define key pins, interfaces, and memory limits; begin peripheral bring-up and FreeRTOS structure. **Exit:** identify main hardware dependencies and run initial drivers. | A: UI/peripherals and task structure; B: interfaces/path representation; C: sourcing, power, and arm bring-up. |
| Nov 2–8: Power & mechanism | Test independent power and PWM; measure joint geometry and safe limits; evaluate passive pen contact and basic IK. Meet with the Account Manager by Nov 6. **Exit:** repeatable safe joint commands and documented pen-contact results. | A: peripheral/RTOS integration; B: geometry, calibration, and IK; C: power, PWM, and pen-mount testing. |
| Nov 9–15: First physical drawing | Calibrate paper coordinates, generate line/square paths, implement pen-up/down, and validate rejected paths. **Exit:** draw a basic pattern using the STM32-controlled arm. | Integrate all workstreams; B owns drawing-path validation, C owns actuation/setup, A supports controls and integration. |
| Nov 16–20: MVP integration | Integrate touch/display, both drawing modes, and preliminary SRS/HRS tests. No Detkin parts orders after Nov 16. **MVP Demo:** November 20, 2026, during lab hours. | All workstreams integrate and validate the MVP. |
| After MVP: Reliability & polish | Improve drawing fidelity, interaction, queue behavior, and repeated-trial performance; prioritize measured issues. **Exit:** all Must features work together on one firmware build. | Shared integration; owners follow workstreams A, B, and C below. |
| Before final demo: Validation & delivery | Freeze the system, run acceptance tests, document limitations, rehearse, and finalize report/video. **Exit:** demonstration and supporting engineering evidence are ready. | All team members contribute to validation, documentation, and rehearsal. |

#### 9.1 Team responsibilities

| Workstream | Primary ownership | Main deliverable |
| --- | --- | --- |
| A — Embedded Platform & UI | Register-level touch/display, button, ADC, and communication drivers; UI/preview; FreeRTOS coordination, queues, and command state machine. | Reliable user input, display feedback, and task/control interfaces. |
| B — Robotics & Drawing Engine | Stroke processing, paper-coordinate mapping, joint geometry and calibration, FK/IK, path validation, trajectory timing, and pattern library. | Validated, timed joint targets for both drawing modes. |
| C — Hardware & Motion Execution | Sourcing; power and wiring; fixtures and compliant pen mount; servo bring-up; register-level timer/PWM driver and Motion Task; electrical and mechanical testing. | Reliable servo actuation, physical drawing setup, and measured hardware performance. |

Interfaces are separated at user commands, validated joint targets, and actuator execution. End-to-end integration and SRS/HRS validation span all three workstreams.

#### 9.2 Major risks and response plans

| Risk | Early test / mitigation |
| --- | --- |
| Drawing reachability, pen angle, and contact | Measure the V5.0 linkage and servo limits; start with a 50 × 50 mm area; test passive compliance and pen-up clearance before complex patterns. |
| Touch hardware, memory, and drivers | Confirm SPI/I2C controller chips and pin compatibility early; use partial display updates if a full framebuffer exceeds available SRAM. |
| Power integrity and schedule | Check supply transients and signal levels; complete simple stored-pattern motion first; defer Should/May features if needed. |

#### 9.3 Development and validation approach

The team will write register-level C peripheral drivers and develop the final application logic; FreeRTOS provides task scheduling. Adeept examples, geometry references, and manufacturer documentation may inform the design but will not replace original firmware. Proposed external libraries will follow course documentation/approval requirements. Per the course manual, AI tools will not be used to write the final-project firmware.

Test evidence will be recorded for key requirements. Validation will investigate PWM timing, task/queue operation, memory bounds, joint calibration, stroke separation, power integrity, and drawing repeatability. Touch sampling limits and drawing quality will be measured rather than assumed; path resampling cannot recover touch points that were never captured.

#### 9.4 Information to complete or verify

- Add the assigned team number if it is not already recorded in the course BOM sheet.
- Assign workstreams A, B, and C to the named team members.
- Add the public GitHub Pages URL before final submission.
- Confirm BOM lab-loan availability, vendor approval, purchasing, shipping, and tax; replace the shipping/tax reserve with actual costs before final submission.
- Confirm touch/display controller, interface, pin mapping, and logic levels; installed servo models, timing specifications, active joints/channel count, safe limits, and arm geometry.
- Confirm MCU and servo supply sources/ratings, servo peak-current margin, wiring/connectors, 3.3 V signal compatibility, and the final pen-lift mechanism.
- Measure workspace calibration, touch sampling, PWM performance, pen clearance/contact, repeatability, and drawing quality; replace planned targets with actual validation evidence in the final report.

**This is the end of the Project Proposal section. The remaining sections will be filled out based on the milestone schedule.**

## Sprint Review #1

### Last week's progress

To be completed after the sprint.

### Current state of project

To be completed after the sprint.

### Next week's plan

To be completed after the sprint.

## Sprint Review #2

### Last week's progress

To be completed after the sprint.

### Current state of project

To be completed after the sprint.

### Next week's plan

To be completed after the sprint.

## MVP Demo

To be completed after the November 20, 2026 MVP demonstration.

## Final Report

Publish the final project website with GitHub Pages. See the [GitHub Pages quickstart](https://docs.github.com/en/pages/quickstart).

### 1. Video

To be added.

### 2. Images

To be added.

### 3. Results

#### 3.1 Software Requirements Specification (SRS) Results

Add each SRS requirement and its measured validation outcome after testing.

| ID | Description | Validation Outcome |
| --- | --- | --- |
| To be completed | Add measured results after testing. | To be completed |

#### 3.2 Hardware Requirements Specification (HRS) Results

Add each HRS requirement and its measured validation outcome after testing.

| ID | Description | Validation Outcome |
| --- | --- | --- |
| To be completed | Add measured results after testing. | To be completed |

### 4. Conclusion

To be completed after final validation.

## References

- [ESE 5190 Fall 2026 Final Project Manual](https://docs.google.com/document/d/17jUNs98_-TAvaIJuj3ORlqEL54Mr2z-0nuQrpoW8yvw/edit)
- [Adeept ADA031-V5.0 product page](https://www.adeept.com/robotic-arm_p0453.html)
- [Adeept V5.0 resources](https://www.adeept.com/learn/detail-103.html)
- [ST NUCLEO-F411RE board information](https://www.st.com/en/evaluation-tools/nucleo-f411re.html)
- [ST STM32F411RE microcontroller information](https://www.st.com/en/microcontrollers-microprocessors/stm32f411re.html)
