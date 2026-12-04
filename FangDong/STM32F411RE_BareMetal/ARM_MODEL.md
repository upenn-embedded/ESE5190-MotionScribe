# Adeept V4 geometry and calibration

The mechanical profiles use a table-based frame and a four-axis model. `motionscribe-v4-mechanical-roll` selects wrist roll during drawing. `motionscribe-v4-mechanical-fixed` uses zero roll with the same geometry, Home, and paper settings. Both profiles build with PWM disabled by default. The [developer guide](Note.md) covers APIs, commands, and the conditions for enabling PWM.

## Coordinates and Home

![Side view of the Adeept V4 arm and its measured link distances](docs/arm-geometry.svg)

The origin is the intersection of the S1 yaw axis and the tabletop. At zero yaw, +X points forward, +Y follows positive yaw, and +Z points upward. The firmware uses millimeters for positions and radians for joint angles.

| Nominal measurement | mm |
|---|---:|
| Table to base top | 10 |
| Base top to S1 center | 38 |
| S1 to S2 center | 40 |
| S2 to S3 center | 65 |
| S3 to S4 center | 60 |
| S4 to pen-clamp center | 58 |
| Clamp center to uncompressed pen tip | 73 |

The nominal shoulder height is 88 mm. Measure directly from the table to the S2 axis and confirm the forward and lateral offsets. Both offsets are zero in the current model.

S1 is yaw. S2 pitches from vertical toward the front, and S3 is the relative elbow angle toward the front. S4 rolls about the forearm axis from S3 to S4. Mechanical Home is **(0°, 0°, 90°, 0°)**, with the upper arm vertical, the forearm horizontal, and the pen vertical. Its nominal tip position is **(118, 0, 80) mm**.

For the nominal zero-offset shoulder, let `φ = π/2 − q2 − q3`, `H` be shoulder height, and `ρ = q4`. In the frame before S1 yaw:

~~~text
r = 65 sin(q2) + 118 cos(φ) + 73 sin(φ) cos(ρ)
s = 73 sin(ρ)
z = H + 65 cos(q2) + 118 sin(φ) - 73 cos(φ) cos(ρ)
X = r cos(q1) - s sin(q1)
Y = r sin(q1) + s cos(q1)
Z = z
~~~

S4 changes tip position and tool tilt. For a horizontal forearm, 10° of roll adds about 12.7 mm along the local lateral axis and raises the uncompressed tip about 1.1 mm. The solver compensates with S1–S3 and checks the resulting pen tilt. [FK and IK implementation](app/v4_kinematics.c) · [Pose selection and contact compensation](app/v4_coordination.c)

Both profiles apply **0.124959 mm per input pixel** about the input bounds and center the path at **X = 149 mm**. Paper Z is independent of Home. The current nominal settings are paper **0 mm**, uncompressed drawing target **−1 mm**, pen-up **5 mm**, and transit **10 mm**. Drawing below the paper in the uncompressed model represents spring preload. For a tilted pen, spring compression is axial and the planner compensates the corresponding XY displacement. Confirm actual stroke and contact force before drawing.

## PWM references and physical calibration

For each joint, the firmware encodes `PWM = round(reference_us + slope × (q − reference_angle))`. The slope is signed and expressed in µs/rad.

| Reference | S1 | S2 | S3 | S4 |
|---|---:|---:|---:|---:|
| Legacy map reference at (150, 0, 110) mm | 1472 | 1492 | 1162 | 1472 |
| Legacy commanded Home at (150, 0, 112) mm | 1472 | 1486 | 1164 | 1472 |
| Mechanical Home with legacy map extrapolation | 1472 | 1309 | 860 | 1472 |
| Four-axis preset path and return demand in the nominal model | 1329–1592 | 1309–2101 | 860–1473 | 1390–1595 |
| Legacy wide software window | 1265–1680 | 1375–1585 | 990–1315 | Fixed at 1472 |

Values are in µs. The old mapping used signs −, −, + for S1–S3 in its horizontal-pitch convention. Changing to the mechanical angles gives −, +, − with the same nominal magnitude of 10.31 µs/°. The current integration uses a measured S4 mechanical zero of 1450 µs. The table records earlier firmware values. S2 and S3 demands fall outside the legacy wide software window. Treat these numbers as model outputs and measure the joint limits independently.

1. With the assembly supported, record each joint's direction, mechanical Home PWM, and several angle/pulse pairs within a usable range. Measure S3 relative to the upper arm and S4 relative to its forearm reference.
2. Record each joint's safe travel, then select writing and transit windows within it. The transit window must cover the writing window and Home. Measure link and holder clearances with final assembly and cable routing.
3. Measure paper height, free pen length, usable axial spring stroke, and contact force. Record the setup, firmware revision, commanded pulses, and measured tip at Home and several non-collinear positions.
4. Enter the values in [v4_calibration_config.h](app/v4_calibration_config.h). Run trajectory and return checks with the measured parameters, then follow the [PWM enable procedure](Note.md#e-构建测试与运行). Confirm a safe starting pose before the first B1 press, because the STM32 has no joint position feedback.

## Preset verification

The following frame counts come from the current host trajectory regression for coordinated roll with a 25° contact limit and the nominal paper setup. The regression checked a return from every replay frame. Handwriting and a custom square also passed. These are numerical checks with PWM disabled.

| Preset | ID | Replay frames and checked return starts |
|---|---:|---:|
| HAPPY | 1 | 1,746 |
| ANGRY | 2 | 2,110 |
| THINKING | 3 | 1,944 |
| NANO | 4 | 4,524 |
| HARDWARE | 5 | 4,407 |
| ROBOT | 7 | 4,409 |
| UPENN | 8 | 3,751 |
| YALE | 9 | 3,131 |
| MIT | 10 | 2,740 |
| **Total** | | **28,762** |

MIT uses six strokes and 29 source points. Its modeled trace measured about 44.99 × 12.21 mm in the host regression. NANO uses 4,524 of the 5,000 available frames. These are numerical results, not physical writing validation; see the [verification summary](Note.md#f-当前验证结果) for build status and remaining hardware checks.
