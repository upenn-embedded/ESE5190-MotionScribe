# MotionScribe · FangDong

MotionScribe lets a touchscreen user select a preset or sketch a path. The Raspberry Pi sends the task over I²C. The NUCLEO-F411RE validates and converts it into timed PWM commands for the Adeept V4 arm. The STM32 also handles the button, pen lifts, abort and return to Park.

| What you want to do | Where to start |
|---|---|
| Build, wire or demonstrate the arm | [Firmware setup and bench checklist](STM32F411RE_BareMetal/README.md) |
| Read the firmware | [Application entry point](STM32F411RE_BareMetal/app/main.c) |
| Isolate a PWM, I²C, model or replay failure | [Verification and fault isolation](STM32F411RE_BareMetal/README.md#verification) |
| Check the link lengths, coordinate mapping or calibration | [Arm model and calibration](STM32F411RE_BareMetal/ARM_MODEL.md) |

The application lives in `app/`. The device startup hook is in `platform/`, and tests are in `tests/`. Ray's I²C and planning sources are pinned and linked from the existing team repository. The first MVP and earlier bring-up experiments are available in Git history at `44024cc`.
