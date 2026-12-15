# MotionScribe

**Creativity in motion.** Draw on a touchscreen or pick one of nine patterns. A four-axis robot puts the strokes on paper with a real pen, without a development PC.

[Watch the demo · 3:03](https://drive.google.com/file/d/1pr331Fegfl4WxxYpgO53VG3bhnjaFLOQ/view) · [Website](https://upenn-embedded.github.io/ESE5190-MotionScribe/) · [Interactive replay](https://upenn-embedded.github.io/ESE5190-MotionScribe/#execution) · [Run without hardware](docs/engineering.md#host-tests)

[![MotionScribe — Creativity in motion. Concept Visualization of the arm tracing a fern.](docs/assets/motionscribe-social.jpg)](https://upenn-embedded.github.io/ESE5190-MotionScribe/#demo)

*Concept Visualization.* The [working prototype and drawings](coursework/MotionScribe_README_Final_Demo.md) were demonstrated at the University of Pennsylvania for **ESE 5190 · Smart Devices**.

## From touch to ink

| Stage | Engineering responsibility |
| --- | --- |
| [Raspberry Pi 4B](software/user-interface/) → I²C | **Haoyu Shi** built the Python touchscreen UI, stroke capture, input budgeting, preset previews and client. |
| [STM32F411 path processing](software/path-processing/) | **Ray Lin** implemented packet validation, adaptive resampling, corner preservation and on-board pre-IK capture. |
| [Bare-metal C motion control](software/motion-control/) → four servos | **Fangdong Yuan** modeled the arm, coordinated wrist roll with analytical IK, planned Cartesian speed and implemented TIM2/TIM3 PWM replay. |

Fangdong and Ray led system integration. Haoyu and Ray designed the compliant pen holder. All three tested and demonstrated the robot. [Team 08 — Infinity](CONTRIBUTORS.md) · [Hardware and wiring](hardware/) · [System diagram](https://upenn-embedded.github.io/ESE5190-MotionScribe/#design)

## How do you cancel a drawing mid-stroke?

The STM32 validates a whole job before replay. One 40,000-byte buffer holds up to 5,000 four-channel commands at a nominal 20 ms cadence. Pressing B1 during drawing discards the unused commands and reuses that buffer for a return from the last commanded pose.

**What the tests establish** · The C planner accepted all nine presets and generated returns from 19,725 preset frames. The [MIT replay](https://upenn-embedded.github.io/ESE5190-MotionScribe/#execution) shows the planned lift between letters. The [physical demo](https://upenn-embedded.github.io/ESE5190-MotionScribe/#demo) shows ink on paper. Physical accuracy and repeatability remain unmeasured.

[Motion control case study](docs/verification.md#motion-control-case-study) · [I²C contract](docs/protocol.md) · [Test evidence](docs/verification.md#baseline-and-repeatability)

## Quick start

- **On a computer** · [Build and run eight host tests](docs/engineering.md#host-tests) with CMake, a C compiler and Python. [CI runs and command traces](https://github.com/upenn-embedded/ESE5190-MotionScribe/actions/workflows/host.yml)
- **On the prototype** · [STM32 build and bring-up](docs/engineering.md#stm32-build-and-verification) · [Pi setup](software/user-interface/README.md#build-and-run) · [中文维护指南](software/motion-control/developer-notes.zh.md)

The [v1.0.0 tag](https://github.com/upenn-embedded/ESE5190-MotionScribe/tree/v1.0.0) preserves the course delivery. [AI-assisted post-release work](docs/verification.md#post-release-review) covers Pi validation, test diagnostics, CI, cleanup and the browser viewer. The original STM32 motion code and limits are unchanged.

[Course archive](coursework/) · [Maintenance and recovery](docs/preservation.md)
