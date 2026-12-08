# Adeept V4 geometry and calibration

The formal four-axis preset uses the tabletop reference frame and enables PWM. See [the internal guide](../software/motion-control/developer-notes.zh.md) for build, calibration and deployment details.

## Coordinates and Home

![Side view of the Adeept V4 arm and its measured link distances](arm-geometry.svg)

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

S1 is yaw. S2 pitches from vertical toward the front, and S3 is the relative elbow angle toward the front. S4 rolls about the forearm axis from S3 to S4. The right-angle reference is **(0°, 0°, 90°, 0°)**, with the upper arm vertical, the forearm horizontal, and the pen vertical. Its nominal tip position is **(118, 0, 80) mm**. The configured Home uses the historical commanded posture expressed in the mechanical model, **(0°, 17.12°, 60.55°, 0°)**, with nominal TCP **(150, 0, 104) mm**. Current path ranges are in [../software/motion-control/developer-notes.zh.md](../software/motion-control/developer-notes.zh.md).

For the nominal zero-offset shoulder, let `φ = π/2 − q2 − q3`, `H` be shoulder height, and `ρ = q4`. In the frame before S1 yaw:

~~~text
r = 65 sin(q2) + 118 cos(φ) + 73 sin(φ) cos(ρ)
s = 73 sin(ρ)
z = H + 65 cos(q2) + 118 sin(φ) - 73 cos(φ) cos(ρ)
X = r cos(q1) - s sin(q1)
Y = r sin(q1) + s cos(q1)
Z = z
~~~

S4 changes tip position and tool tilt. For a horizontal forearm, 10° of roll adds about 12.7 mm along the local lateral axis and raises the uncompressed tip about 1.1 mm. The solver compensates with S1–S3 and checks the resulting pen tilt. [FK and IK implementation](../software/motion-control/app/v4_kinematics.c) · [Pose selection and contact compensation](../software/motion-control/app/v4_coordination.c)

The formal four-axis build applies **0.124959 mm per input pixel** and centers the path at **(156, 0, 75) mm**. Paper, draw, hover, and transit heights are **75, 75, 80, and 85 mm**, with zero commanded preload. Confirm physical contact and clearance on the assembled arm.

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
4. Enter the values in [v4_calibration_config.h](../software/motion-control/app/v4_calibration_config.h). Run trajectory and return checks with the measured parameters, then follow the [PWM enable procedure](../software/motion-control/developer-notes.zh.md#e-构建测试与运行). Confirm a safe starting pose before the first B1 press, because the STM32 has no joint position feedback.

## Preset verification

The production-rule host regression passed nine preset paths, multi-stroke handwriting, and 19,725 abort-return starts. The MIT preset is ID 10 and uses 1,767 replay frames. See the [current verification summary](../software/motion-control/developer-notes.zh.md#f-当前验证结果与联调配置) for configuration and hardware checks.
