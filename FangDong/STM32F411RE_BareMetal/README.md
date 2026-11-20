# NUCLEO-F411RE bare-metal setup check

This is a minimal, standalone CMake project for validating the Windows STM32
toolchain. It is an environment smoke test, not course firmware.

The test configures PA5 (the NUCLEO-F411RE user LED) and toggles it using direct
register writes. It does not use STM32 HAL or CubeMX-generated peripheral code.
The ST STM32F4 device pack supplies the startup assembly, linker script, and
debug SVD file.

## Build in VS Code

1. Open `FangDong/STM32F411RE_BareMetal` from the repository in VS Code.
2. Select the `nucleo-f411re` CMake configure preset.
3. Run **CMake: Build**. The ELF, Intel HEX, and map files are written to `build/`.

The project expects ST's `gnu-tools-for-stm32`, CMake, Ninja, and
`STMicroelectronics.stm32f4xx_dfp` bundles/packs in the standard STM32Cube
user-local directories. The toolchain file honors `CUBE_BUNDLE_PATH` and
`CMSIS_PACK_ROOT` if those locations are customized.

## Debug

The `Debug NUCLEO-F411RE with ST-LINK` launch configuration uses the ST
STM32CubeIDE for VS Code debug adapter and SWD. Starting a debug session can
program the test image onto the board; this setup task has only checked
ST-LINK detection and has not flashed the board.

## Optional SG92R PWM bench test

Select `nucleo-f411re-servo-pwm` as the configure and build preset in VS Code,
or run these commands from `FangDong/STM32F411RE_BareMetal` in PowerShell.

```powershell
$cmake = "$env:LOCALAPPDATA/stm32cube/bundles/cmake/4.4.0+st.1/bin/cmake.exe"
& $cmake --preset nucleo-f411re-servo-pwm
& $cmake --build --preset nucleo-f411re-servo-pwm
```

The build preset selects `nucleo_f411re_servo_pwm` and writes its ELF, HEX,
and map to `build/servo-pwm/`. The default `nucleo-f411re` preset builds the
original LED test under `build/` and needs no additional CMSIS downloads.

The Servo preset fetches checksum-verified releases of the ST CMSIS Device F4
headers (v2.6.11) and Arm CMSIS Core headers (5.9.0). For offline configuration,
set `FETCHCONTENT_SOURCE_DIR_ST_CMSIS_DEVICE_F4` and
`FETCHCONTENT_SOURCE_DIR_ARM_CMSIS_CORE` with `-D` to the matching extracted
repository roots. The Servo test uses the same startup, system file, and linker
script as the LED build.

When ready to program the bench image, select **Debug SG92R PWM bench test with
ST-LINK** and continue past `main`. Leave the SG92R disconnected for the first
measurement. With a 10× probe, connect the ground clip to board GND (CN5 pin 7)
and the tip to D9 (CN5 pin 2, PC7/TIM3_CH2). Start with DC coupling, 1 V/div,
5 ms/div, and a rising-edge trigger near 1.5 V. Check for a period near 20 ms.
Then use about 500 µs/div and measure positive pulse width. The nominal widths
are 1.50, 1.55, and 1.45 ms, each held for about one second. HSI oscillator
tolerance affects the measured timings.
