## Weekly Sprint #2 — November 13–20, 2026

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

| Check | Result | Evidence and limitation |
| --- | --- | --- |
| Touchscreen interaction and handwriting capture | **PASS — UI/data level** | Two modes refined; handwriting coordinates captured/exported. Neither mode has completed physical drawing. |
| Offline path-processing feasibility | **PASS — offline level** | Ray processed transferred touchscreen data. The 118→28 RDP result was from Sprint #1; no live MCU pipeline is claimed. |
| IK/FK numerical verification and C build | **PASS — numerical/build level** | Python round-trip tests passed; C Coordinate IK target compiles. C IK hardware execution is not yet confirmed. |
| STM32 servo actuation | **PASS — basic hardware function** | SG92R moved under STM32 TIM3 PWM commands. Pulse-width accuracy and multi-servo operation have not been measured. |
| Compliant pen-holder design | **PASS — CAD/fabrication submission** | CAD completed and submitted for printing. Mechanical performance is untested. |
| Integrated robot drawing | **NOT YET TESTED** | Adeept arm delivery delay prevents assembly, calibration, and physical drawing tests. |

These are **component-level sprint checks**, not a claim that the original end-to-end SRS/HRS acceptance tests have passed. The team will update the formal SRS/HRS and system diagram to reflect the Raspberry Pi–STM32 architecture, including confirmation with the teaching team of the course's analog-input and SPI/I²C requirements.

**Main blocker and mitigation:** The Adeept robotic arm has not arrived. For the November 20 MVP review, the team will present available UI, algorithm, CAD, and SG92R hardware evidence, state the integration limitation explicitly, and discuss an adjusted hardware-dependent validation plan with the teaching team.

### 3. Plans for Next Week

| Task | Owner | Est. time | Definition of done |
| --- | --- | ---: | --- |
| Run and compare the STM32 C Coordinate IK bench | Fangdong | 1–2 h | Test coordinates produce bounded single-servo commands; numerical outputs checked against reference values |
| Establish the Pi → STM32 drawing-data interface | Haoyu + Ray + Fangdong | 4–6 h | MCU receives a test stroke with coordinates and stroke boundaries; invalid data is rejected |
| Validate multi-axis PWM and safe joint commands | Fangdong + Ray | 4–6 h | Required channels respond independently within documented provisional limits |
| Assemble/calibrate the arm and pen holder **when parts arrive** | Whole team | 5–8 h | Fit, joint directions/ranges, and pen-up/contact behavior documented |
| Attempt first simple stored-pattern drawing and update evidence | Whole team | 3–5 h | A basic line or shape is demonstrated and results/limitations are recorded |

**If the arm remains delayed:** Continue interface, coordinate-to-servo, and multi-channel bench testing; do not report physical drawing or full SRS/HRS completion until measured.
