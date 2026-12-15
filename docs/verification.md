# From a sketch to four timer channels

[Project](../README.md) · [Run the tests](engineering.md#host-tests) · [Inspect MIT in the browser](https://upenn-embedded.github.io/ESE5190-MotionScribe/#execution) · [Protocol](protocol.md) · [Preservation](preservation.md)

## Motion control case study

**Fangdong Yuan · Embedded firmware and robotic arm control**

[Team responsibilities](../CONTRIBUTORS.md) · [Arm geometry](../hardware/arm-model.md) · [Original final report](../coursework/MotionScribe_README_Final_Demo.md)

### How can a robot follow a line when the wrist changes the tip position?

The team switched from the proposed V5 arm to a V4 with four active axes. A pen mounted off the wrist axis moves sideways when the wrist rolls. Holding roll fixed makes the base do more of that work. Increasing roll changes the pen angle against the paper.

Fangdong's [solver](../software/motion-control/app/v4_coordination.c) tries bounded roll candidates near the previous pose. For each candidate it solves the other three joints analytically, rejects infeasible commands and scores changes in yaw, pitch, roll and tilt. [Forward kinematics](../software/motion-control/app/v4_kinematics.c) maps the rounded pulse widths back to the modeled tip. On MIT the largest distance from a sampled drawing target was 0.287 mm. Gear play, mounting offsets and paper compliance can still move the ink.

### Why plan before replay?

Haoyu Shi's Pi client sends stroke records or a preset ID. Ray Lin's parser and sampler turn them into ordered geometric points. Fangdong's [Cartesian planner](../software/motion-control/app/hover_plan.c) maps those points to the work surface, schedules lifts and uses lookahead to slow down near stops. Doing that work before publication leaves the [foreground loop](../software/motion-control/app/main.c) free to service B1 and timer updates during normal drawing.

| Decision | Payoff | Cost or failure mode |
| --- | --- | --- |
| Plan the entire job before publication | Reject an invalid path before replay. The foreground feeds prepared commands to [TIM2 and TIM3](../software/motion-control/drivers/servo_pwm.c). | Four uint16 pulses × 5,000 frames occupy 40,000 bytes. A job can fit the 384-point input limit and still exhaust the motion budget. |
| One buffer for planning, writing and abort return | [B1](../software/motion-control/app/replay.c) discards the unused suffix and plans from the last issued command. | The previous plan cannot be resumed. A failed return holds the last output. There is no encoder feedback to confirm the actual pose. |
| Separate protocol and replay state | The Pi can acknowledge a plan without blocking on the whole drawing. | An IDLE reply can coexist with an occupied buffer. A new submission can receive BUSY. |

### How do you catch a mirrored drawing?

An IK round trip can pass even when screen-right maps to the wrong side of the arm. Distances remain unchanged. [Fangdong's fix](https://github.com/upenn-embedded/ESE5190-MotionScribe/commit/1d5d51e2093a108f0478c84cd3c52afe91802fa0) changed the lateral mapping to +Y. The same change increased the cost of base yaw from 7 to 9 to discourage unnecessary rotation.

The [MIT regression](../software/motion-control/tests/host/trajectory_test.c) checks the positions of six stroke starts. In the reproduced trace M began at −21.98 mm along Y, the three I strokes clustered near zero, and T began at +10.16 and +16.23 mm. This checks left-to-right orientation independently of the IK round trip. The commit changed two parameters, so these results alone cannot quantify a reduction in yaw travel.

### Where did hardware verification stop?

Fangdong first exercised one SG92R with register-level TIM3 PWM on PC7/D9. The [Sprint 2 record](../coursework/Sprint2_Final.md#sprint-review-2) documents visible response to pulse changes. The [MVP captures](../coursework/MVP_Demo/) isolated the on-board path before IK. Fangdong and Ray then led integration, and all three teammates demonstrated the assembled robot.

[Host tests](../software/motion-control/tests/host/) let the team exercise returns from every preset frame without moving the arm. That checks the planner's response to commanded poses. The [S3 bench record](assets/pwm-s3-annotated.png) reports a 19.73 ms period on D5, outside the proposed 19.80–20.20 ms band. It cannot establish the period or pulse width on all four installed channels. Measuring the loaded arm on repeated drawings is still necessary to characterize tracking and clearance.

## Post-release review

These changes used AI assistance after course delivery. The [team record](../CONTRIBUTORS.md) describes the original engineering work. The STM32 runtime, calibration, active preset data and release tag are unchanged. The submitted PDFs are preserved byte for byte. The archive index now points to the copies served by Pages.

### P1 · Failed uploads could reserve the receiver

The original UI allowed 255 strokes and the encoder accepted any uint8 ID. The [C receiver](../software/path-processing/Core/Src/i2c_protocol.c) requires IDs 0–63 in order. It checks a whole chunk before copying records. On the 65-stroke example, six ten-point chunks succeed and the seventh fails. No COMMIT occurs. The first 60 records remain in RECEIVING until cancellation or a 5,000 ms inactivity timeout.

[The loopback test](../software/motion-control/tests/host/test_loopback.py) reproduces that transaction with raw frames, then tests the corrected [Pi encoder](../software/user-interface/motionscribe_point_transport.py). The UI checks stroke count before resampling. The encoder checks the entire sequence before opening a port. No stroke is silently truncated or renumbered.

### P1 · Missing geometry looked like positive clearance

The released [calibration](../software/motion-control/app/v4_calibration_config.h) leaves rigid radii and extension unmeasured. In production mode the [model](../software/motion-control/app/v4_coordination.c) skips the rigid envelope check and returns NaN for its clearance. The old minimum started at infinity. `fminf(infinity, NaN)` kept infinity, which passed the positive-gap assertion. The same reduction pattern could hide a nonfinite spring sample.

The host now checks samples before reduction, requires positive finite values for available gaps and reports unavailable clearance for the unmeasured envelope. This improves the evidence. Physical clearance remains open. Measure the envelope and loaded spring travel before relying on a clearance prediction.

### Baseline and repeatability

The [baseline run](https://github.com/upenn-embedded/ESE5190-MotionScribe/actions/runs/49425310267) added only CI to `cdc577f`. That commit and [v1.0.0](https://github.com/upenn-embedded/ESE5190-MotionScribe/tree/v1.0.0) have the same runtime and tests. The baseline and [expanded regression](https://github.com/upenn-embedded/ESE5190-MotionScribe/actions/runs/49430992158) use Ubuntu 24.04, GCC 13.3, Python 3.12, CMake 3.31, Release, mode 3 and production limits enabled. [Current workflow](../.github/workflows/host.yml) · [Runs](https://github.com/upenn-embedded/ESE5190-MotionScribe/actions/workflows/host.yml)

| Evidence | Release baseline | Post-release |
| --- | --- | --- |
| CTest | 7/7 with separate protocol and replay doubles | 8/8 including Python → real C protocol → planner → replay |
| 65 one-point strokes | 10 requests through the rejected chunk in the raw reproduction | 0 port opens for the invalid job |
| Planner ACK | Handwriting UI said completed | UI identifies plan acceptance. The integration test sees BUSY until replay drains. |
| Rigid clearance report | `gap=inf/inf` | `gap=unavailable` |
| Presets / zero-preload samples / abort starts | 9/9 · 9/9 · 19,725 | Same coverage and limits |
| MIT / peak modeled draw error | 1,767 frames · 0.287 mm | Same commands and modeled error |
| Windows transport self-test | Failed importing Linux-only fcntl | Passes with a mock port. Linux is still required for hardware. |

The [C bridge](../software/motion-control/tests/host/wire_loopback.c) simulates B1 at startup. It services planning synchronously and advances a synthetic 20 ms clock on demand. The tests check the write count and compare all four pulse widths at each job tick against the indexed plan. This tests the handoff to replay. It cannot independently validate the underlying geometry. It does not model interrupt races, the electrical bus, loaded servos or real-time scheduling. In the 13-point case the C planner published 400 frames. Replay issued 399 writes because frame zero is the already commanded Home. The test then reuses the buffer. A lost COMMIT reply stops the client even though the job can still execute. Never automatically resend an ambiguous job.

### Inspect the data

Run the [host commands](engineering.md#host-tests) from the repository root. On Linux, extract the tagged website example from the CSV and compare it with the checked-in copy.

```sh
build/host/trajectory_test --transition-trace > build/host/trace.csv
awk -F, 'NR == 1 || $1 == "MIT"' build/host/trace.csv > build/host/mit.csv
cmp build/host/mit.csv docs/assets/mit-v1.csv
sha256sum build/host/trace.csv
```

The [baseline](https://github.com/upenn-embedded/ESE5190-MotionScribe/actions/runs/49425310267) and [loopback run](https://github.com/upenn-embedded/ESE5190-MotionScribe/actions/runs/49425853070) produced identical full trace SHA-256 `bc247f0d99fd7df9b1db395cbe77946685e698efc8c3e87c630c53e38e1affd1`. This covers two-stroke handwriting, one B1 return and MIT. Use the same toolchain for byte comparison. Different floating-point implementations can change the text. CI compares all MIT rows against the site CSV. If a future firmware revision intentionally changes the plan, keep this v1.0.0 example versioned and review the new trace separately.

The [MIT trace](assets/mit-v1.csv) has frames 0–1766. The display plots +Y to the right and +X toward the top. Height is modeled Z minus 75 mm. The first lift starts at frame 492 and the next draw starts at 679. Their 187 intervals account for 3.74 s of a nominal 35.32 s plan. Across MIT, 839 of 1,766 intervals are DRAW. Transitions account for more than half the plan, so a faster IK solver alone cannot shorten this replay. The next experiment should measure clearance and loaded tracking before changing lift heights or rates.

The [early Python model](../coursework/early-motion-simulation/kinematics.py) uses two hypothetical 100 mm links. Use the production C trace for V4 comparisons. The [STM32 capture](../coursework/MVP_Demo/preik_handwriting_result/) stops before IK. The [demo and photographs](../coursework/MotionScribe_README_Final_Demo.md) show the integrated physical result.
