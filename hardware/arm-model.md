# Adeept V4 geometry and calibration

[Project home](../README.md) · [Hardware and wiring](README.md) · [Engineering guide](../docs/engineering.md)

The production four-axis preset uses a tabletop reference frame and enables PWM. [Calibration and motion parameters](../software/motion-control/developer-notes.zh.md#d-参数怎么改)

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

S1 is yaw. S2 pitches from vertical toward the front, and S3 is the relative elbow angle toward the front. S4 rolls about the forearm axis from S3 to S4. The right-angle reference is **(0°, 0°, 90°, 0°)**, with the upper arm vertical, the forearm horizontal, and the pen vertical. Its nominal tip position is **(118, 0, 80) mm**. The configured Home uses the historical commanded posture expressed in the mechanical model, **(0°, 17.12°, 60.55°, 0°)**, with nominal TCP **(150, 0, 104) mm**. The commanded Home pulses are **1472 / 1486 / 1164 / 1450 µs**.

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

The configured drawing surface and motion profiles are documented in the [maintenance parameter table](../software/motion-control/developer-notes.zh.md#d-参数怎么改). Confirm physical contact and clearance on the assembled arm.

## PWM references and physical calibration

For each joint, the firmware encodes `PWM = round(reference_us + slope × (q − reference_angle))`. The slope is signed and expressed in µs/rad.

The default S1–S4 slopes in the mechanical convention are approximately −10.31, +10.31, −10.31 and +11.111 µs/°. S4 uses the reported mechanical zero of 1450 µs. The production nominal PWM windows are 1294–1683, 1309–2134, 1137–1533 and 1317–1583 µs. The firmware derives these windows from installed travel reported by the team and the nominal map. Measure joint calibration and clearances on the actual assembly.

1. With the assembly supported, record each joint's direction, mechanical Home PWM, and several angle/pulse pairs within a usable range. Measure S3 relative to the upper arm and S4 relative to its forearm reference.
2. Record each joint's safe travel, then select writing and transit windows within it. The transit window must cover the writing window and Home. Measure link and holder clearances with final assembly and cable routing.
3. Measure paper height, free pen length, usable axial spring stroke, and contact force. Record the setup, firmware revision, commanded pulses, and measured tip at Home and several non-collinear positions.
4. Enter the values in [v4_calibration_config.h](../software/motion-control/app/v4_calibration_config.h). Run trajectory and return checks with the measured parameters, then follow the [first-Home procedure](../docs/engineering.md#hardware-and-bring-up). Confirm a safe starting pose before the first B1 press, because the STM32 has no joint position feedback.

## Preset verification

See the [release verification record](../docs/engineering.md#verification-record) for host and hardware evidence.
