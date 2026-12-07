# MotionScribe STM32 Controller

MotionScribe renders touchscreen handwriting and nine presets with a four-axis pen arm. The Raspberry Pi sends a task over I²C. The NUCLEO-F411RE plans the complete trajectory and replays four calibrated servo commands every 20 ms.

## Hardware and coordinates

| Interface | Board pin | Peripheral |
|---|---|---|
| S1 base yaw | D9 / PC7 | TIM3 CH2 |
| S2 shoulder pitch | D6 / PB10 | TIM2 CH3 |
| S3 elbow pitch | D5 / PB4 | TIM3 CH1 |
| S4 forearm roll | D3 / PB3 | TIM2 CH2 |
| Pi I²C, address 0x42 | PB8 / PB9 | I2C1 |
| B1 user button | PC13 | GPIO |

The tabletop is Z=0. Center the drawing at **(156, 0, 75) mm**, measured from the base yaw axis. Paper, draw, hover and transit heights are 75, 75, 80 and 85 mm. The 73 mm pen model uses zero commanded preload. [Geometry and calibration](STM32F411RE_BareMetal/ARM_MODEL.md)

## Architecture and APIs

Pi → I²C ISR → protocol/task parser → Ray path planning → Cartesian Lookahead → four-axis IK and PWM quantization → 20 ms replay → servos.

- The driver implementation resides in [drivers](STM32F411RE_BareMetal/drivers). [protocol](STM32F411RE_BareMetal/protocol) wraps the pinned Ray wire implementation. The main loop and task ownership live in [app](STM32F411RE_BareMetal/app).
- [motion/sources.cmake](STM32F411RE_BareMetal/motion/sources.cmake) selects the same model and planner sources for ARM and Host. Existing source and public header paths under `app/` support the optional analysis tools and existing team links.
- Initialize `V4PathModel` with `v4_path_model_init()`. Use `v4_joint_fk()` or `v4_joint_ik()` with TCP in millimeters and angles in radians. `v4_path_solve()` accepts the prior PWM frame and a motion phase, and produces four pulse widths in microseconds.
- `hover_plan()` accepts handwriting or a preset plus a caller-owned frame buffer. It returns status, frame count and stroke count. Serialize all trajectory and return-planning calls, including calls made from callbacks. The planner shares scratch storage and is not reentrant. Use the output only after `MOTION_OK`. [API examples and state model](STM32F411RE_BareMetal/Note.md#c-使用现有模块)

## Repository structure

~~~text
FangDong/
├── README.md
└── STM32F411RE_BareMetal/
    ├── app/         Entry, task and replay, public headers, motion and calibration
    ├── drivers/     STM32 clock, GPIO, I²C and PWM
    ├── protocol/    Wire task adapter
    ├── motion/      Shared ARM and Host source manifest
    ├── platform/    MCU platform startup support
    ├── cmake/       Toolchain, pinned Ray extraction and Host options
    ├── tests/       Host regressions and independent PWM diagnostics
    ├── docs/        Mechanical diagrams
    ├── Note.md     Internal guide in Chinese
    └── ARM_MODEL.md   Geometry and calibration reference
~~~


## Build from a clone

Use a normal Git clone of the integrated main history. CMake extracts Ray Core and the six revised text presets from the pinned commit `d9d30e6c3b3fac70a84262879bf2aee89cf09831`. Git contains the required preset data, including the MIT spacing and proportion update. Install CMake 3.25+, Ninja, ARM GNU Toolchain, and the ST STM32F4 Device Family Pack with the STM32Cube pack manager. The release was built with ST STM32F4 DFP 1.2.0. Add Ninja and `arm-none-eabi-gcc` to PATH, or set `CUBE_BUNDLE_PATH` for the ST compiler bundle. Set `CMSIS_PACK_ROOT` for a nondefault pack location. CMake downloads hash-checked CMSIS Core 5.9.0 and ST CMSIS Device F4 2.6.11.

~~~powershell
git clone https://github.com/upenn-embedded/ESE5190-MotionScribe.git
Set-Location ESE5190-MotionScribe
Set-Location FangDong/STM32F411RE_BareMetal
cmake --preset motionscribe-v4-mechanical-roll
cmake --build --preset motionscribe-v4-mechanical-roll
~~~

Output is `build/motionscribe-v4-mechanical-roll/motionscribe_hover.elf`. In STM32CubeIDE, use an STM32 C/C++ debug launch with ST-LINK/SWD and select this ELF in both Main and Startup. Verify the download and resume the MCU. See the [internal guide](STM32F411RE_BareMetal/Note.md) for bench procedures and assembly checks.

## Host verification and extension

Use a native C compiler. The Host defaults exercise the formal four-axis rules. Multi-config generators such as Visual Studio use the Release option below.

~~~powershell
cmake -S tests/host -B build/host
cmake --build build/host --config Release
ctest --test-dir build/host -C Release --output-on-failure
~~~

The suite covers FK/IK, direction, presets, handwriting, PWM limits, Home, protocol boundaries, B1 and abort returns. Host tests establish software behavior. Installed servo motion, pen contact and clearance require hardware confirmation.

For operation, start from the verified safe posture and press B1 to command Home. Submit a preset or handwriting from the Pi. During replay, B1 cancels the pending path and plans one return from the last commanded frame. Start the next task after Home. Adjust geometry and motion limits through the [calibration](STM32F411RE_BareMetal/app/v4_calibration_config.h) and [motion profile](STM32F411RE_BareMetal/app/v4_motion_profile_config.h) headers, and rerun the full Host suite before flashing.
