# Adeept V4 arm model and calibration

This page records the pen-holder configuration. The current controller is a **fixed-wrist hover model**. It plans S1–S3, commands S4 to 1472 µs, and holds the old S5 signal low. The STM32 has no joint position feedback.

## Mechanical dimensions and coordinate frames

Measure the links between the centers indicated below. The dimensions came from the assembled arm. The direction of each offset is a separate item to confirm.

| Measurement | Value | How the current model uses it |
|---|---:|---|
| Table to base upper surface | 10 mm | Stack measurement |
| Base upper surface to S1 center | 38 mm | Stack measurement |
| S1 center to S2 center | 40 mm | Fixed structure. Confirm the vertical component using the same datum |
| S2 center to S3 center | 65 mm | Upper-arm length |
| S3 center to S4 center | 60 mm | Forearm length |
| S4 center to pen-clamp center C | 58 mm | Assumed along the forearm at the S4 reference |
| C to pen tip (TCP) | 73 mm | Assumed perpendicular to the forearm in the pitch plane at the S4 reference |

S1 rotates the base left/right about a vertical axis. S1 and S2 are mounted on the same rigid upright structure, and S2 travels with the base. Verify the output shaft orientation and motion of S2 on the actual assembly. The firmware models S2 and S3 as shoulder and elbow pitch, respectively. S4 rotates left/right about its shaft, so its rotation changes tool orientation. The firmware fixes this joint at the reported 1472 µs reference. Its axis vector and direction as PWM changes still need to be measured for a moving-wrist model.

~~~mermaid
flowchart TD
    S1["S1 · vertical base axis"] -->|"40 mm · fixed upright"| S2["S2 · modeled shoulder center"]
    S2 -->|"65 mm"| S3["S3 · elbow center"]
    S3 -->|"60 mm"| S4["S4 · wrist axis"]
    S4 -->|"58 mm"| C["C · pen clamp"]
    C -->|"73 mm"| TCP["TCP · pen tip"]
~~~

The firmware uses the intersection of the S1 axis and the nominal table plane as the origin. +X points to the arm's front at model yaw zero, +Y points toward positive yaw, and +Z points upward. The nominal shoulder center is (0, 0, 96) mm. The software value of 96 mm predates the latest stack measurements. If the three stack values share a datum and are all vertical, they sum to 88 mm. Re-measure **table to S2 output-shaft center directly** and check for a radial offset before changing the calculation.

## From screen coordinates to pulses

~~~mermaid
flowchart TD
    A["Touch points and stroke IDs"] --> B["Ray · split and resample strokes"]
    B --> C["V4 · center and fit XY, assign hover Z"]
    C --> D["IK · base, shoulder, elbow angles"]
    D --> E["Calibrated pulse map and limits"]
    E --> F["20 ms PWM frames"]
~~~

- In [hover_plan.c](app/hover_plan.c), for a Ray XY point (u,v) with path center (u₀,v₀), X = X₀ − s(v − v₀) and Y = s(u − u₀). Ordinary paths fit within a nominal 18 mm × 4 mm envelope before this axis rotation. Robot / MEAM 6200 has a separate 100 mm width setting. Nominal drawing Z is 112 mm and travel Z is 115 mm. Measure paper contact and pen clearance on the actual arm.
- In [v4_kinematics.c](app/v4_kinematics.c), the fixed-wrist distal vector is (60 + 58, −73) mm in the forearm pitch plane. For yaw q₁, shoulder pitch q₂, and relative elbow pitch q₃, let θ = q₂ + q₃. Then r = 65 cos(q₂) + 118 cos(θ) + 73 sin(θ), and Z = 96 + 65 sin(q₂) + 118 sin(θ) − 73 cos(θ). X = r cos(q₁) and Y = r sin(q₁).
- IK takes yaw from atan2(Y,X), then solves the two-link pitch plane using r, Z − 96 and the effective distal length hypot(118,73) ≈ 138.8 mm. It uses the negative branch for the effective elbow angle and compensates for the distal vector's tilt atan2(−73,118). Geometric reach and allowed pulses are both checked.
- For S1–S3, PWM = round(reference PWM + sign × (1856/π) × (q − reference q)), in µs with angles in radians. Signs are (−,−,+). The shared slope is a software assumption of about 10.31 µs/degree. Confirm each joint independently. S4 receives 1472 µs throughout replay.

| Example | Desired TCP (X,Y,Z) in mm | Nominal S1, S2, S3, S4 pulses in µs |
|---|---|---|
| Calibration reference used by the code | (150,0,110) | 1472 / 1492 / 1162 / 1472 |
| Home pose (trajectory start and finish) | (150,0,112) | 1472 / 1486 / 1164 / 1472 |
| Positive-Y check point | (149,6,111) | 1448 / 1481 / 1154 / 1472 |
| Negative-Y check point | (152,−6,113) | 1495 / 1501 / 1186 / 1472 |

The IK regression independently checks simple geometric poses and these reference outputs. It checks the math and implementation against the **nominal model**. Physical calibration needs a direct S2 height and offset, measured S2/S3/S4 shaft directions, the actual 1472 µs wrist and mounted-pen orientation, per-axis angle/pulse pairs and usable limits, and paper height and tool clearance. Record the measured tip positions for Home and at least three non-collinear reachable commands. Save the setup, firmware revision, commanded pulses and measured XYZ together so the comparison can be repeated after a change.
