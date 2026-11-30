# MotionScribe | STM32 arm controller

MotionScribe is an ESE 5190 drawing system. A user sketches on the touchscreen or selects a preset. The Raspberry Pi sends the task over I²C, and the NUCLEO-F411RE plans and plays the motion on an Adeept V4 arm.

This directory contains the STM32 firmware, the bench and PC tests, and the geometry and calibration notes. The current firmware uses the pen holder with S4 held at 1472 µs. The documented baseline is hover replay. Paper contact and drawing accuracy depend on physical calibration.

## Try the demo

1. Open the firmware project in STM32CubeIDE and build and flash `motionscribe-v4-1472`. The [firmware guide](STM32F411RE_BareMetal/README.md#build-and-wire) has the target, ELF path and pin table.
2. Press the blue B1 button. The arm is commanded to its fixed initial pose, called Home, even with an empty queue. LD2 blinks slowly while settling or waiting at Home.
3. Send a short two-stroke drawing from the touchscreen. The arm starts once the task is ready and the Home dwell has elapsed. It lifts the pen between strokes and returns to Home on completion. Press B1 while replaying to abort and return to Home.

## Read the code

Start with [app/main.c](STM32F411RE_BareMetal/app/main.c). It initializes the board and runs the three service functions for replay, I²C and motion tasks. Follow the [module map](STM32F411RE_BareMetal/README.md#module-map) to see how a task becomes a sequence of PWM frames. The [arm model](STM32F411RE_BareMetal/ARM_MODEL.md) gives the measured link lengths, coordinate frames, equations and example pulses.

## Test and troubleshoot

Start with the [verification checklist](STM32F411RE_BareMetal/README.md#verification). Run the host tests for protocol, IK, trajectory and B1 behavior. Use the independent PWM scope image to check the four signal pins and D10. Then send `PING` from the Pi and run the two-stroke demo on the assembled system.
