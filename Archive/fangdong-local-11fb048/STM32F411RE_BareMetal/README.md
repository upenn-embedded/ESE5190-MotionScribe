# NUCLEO-F411RE bare-metal setup check

当前触屏联调版的接线、B1、LED 状态、烧录和排查步骤见
[MotionScribe 联调交接](../MotionScribe_Integration_Handoff.md)。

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

## S2 Home 独立台架测试

仅用于台架诊断。ESE 5190 最终提交的 register-level C firmware 由团队自行编写。
五路扫描与方形轨迹使用独立的 `nucleo-f411re-five-servo-pwm` 镜像。

1. 断电后沿实物线束确认肩关节 S2 的信号线接到 **D6 / PB10 / AF1 / TIM2_CH3**。
   **D5 / PB4 / AF2 / TIM3_CH1** 在这份五路映射中是肘关节 S3。
   若原 Adeept 板仍为舵机供电，将其舵机 GND 与 Nucleo GND 相连。
   物理 S2 的信号端只接 STM32 PWM，原板 PWM 输出应与该信号端断开。
2. 用原厂控制器和能支撑上臂的台架，把 S2 移到有余量的机械 Home。
   在 S2 接头处相对舵机 GND 测量脉宽和周期，记录该脉宽、装配姿态、
   可安全回 Home 的起始范围及所用供电。扫描点、舵机中位和方形起点分别是测试数据。
3. 在 PowerShell 中用实测的整数微秒配置，再编译该 preset。这里的 `0` 表示未标定，
   可用于先验证空配置不输出脉冲。要启用输出，将 `0` 替换为已确认的实测值。

   ```powershell
   $cmake = "$env:LOCALAPPDATA/stm32cube/bundles/cmake/4.4.0+st.1/bin/cmake.exe"
   & $cmake --preset nucleo-f411re-s2-home-bench -DS2_HOME_US=0
   & $cmake --build --preset nucleo-f411re-s2-home-bench
   ```

4. 独立镜像为 `build/s2-home-bench/nucleo_f411re_s2_home_bench.elf`。
   经确认烧录后，先断开舵机信号，示波器在 D6 测量上电后的第一个完整高脉冲。
   已标定镜像应以同一脉宽持续输出约 20 ms 周期的波形。重复按 B1 时脉宽和周期应连续，
   D5 及其余通道应无位置脉冲。ST-LINK VCP（115200 8N1）在启动时报告配置。
   断电重启后应观察到同样的脉宽。标定值随镜像保存在 MCU Flash，
   更新标定需重新配置、构建并烧录。
5. 托住上臂，在已确认的安全范围内从两个低于 Home 的起点分别冷启动，
   检查是否抬到同一个 Home、保持至少 10 秒并在两次 B1 后无新动作。
   同时在舵机端相对当地 GND 记录 PWM 和供电电压，注意启动时的最低电压。
   若 D6 有脉冲但接头处没有，追踪接线和共地。若两处脉冲稳定而供电下陷，先查供电。
   若脉冲和供电均稳定，比较托举减载与正常负载，再用原厂控制器复测舵机和负载。

此镜像启动后直接命令 Home。未知实际轴角时，首个有效目标仍可能产生明显运动。
测试时应避开机械硬限位，确认整段回程有净空。持续 PWM 提供目标位置，
可用保持扭矩取决于舵机、供电与负载。断电前应支撑上臂。

## 圆轨迹 dry run

此独立诊断目标通过 ST-LINK VCP 接收 17 个坐标（含闭环终点），
检查 CRC32 后以 20 ms 周期插值并回放悬空接近、落笔、描圆、抬笔和返回。
坐标只传给板内的虚拟执行端。D9、D6、D5、D3、D10 始终为低，台架无舵机 PWM。
该目标用于验证坐标与时序，课程提交代码由团队自行编写。

用 `nucleo-f411re-circle-dry-run` 配置和构建镜像。运行
`python tests/circle_dry_run.py build/circle-dry-run` 生成上传包、
逐帧坐标、主机预期摘要和圆轨迹图（绘图需要 matplotlib）。
镜像烧录后，用 PowerShell 运行
`./tests/send_circle_dry_run.ps1 -Port COM12 -Directory build/circle-dry-run`。
如有不同，使用 STM32CubeProgrammer 列出的 ST-LINK 串口。
板端回复 `OK <帧数> <坐标摘要> <最大调度延迟ms>`，字段使用十六进制，
帧数和摘要应与 `expected.json` 一致。回放时 LD2 亮，结束后熄灭。

### 直径 100 mm 的坐标与 S1 实机点动

选用独立的 `nucleo-f411re-circle-s1-motion` 目标并烧录。
用 `python tests/circle_dry_run.py build/circle-s1-motion --diameter-mm 100 --center-x-mm 120`
生成直径 100 mm 的包，再运行
`./tests/send_circle_dry_run.ps1 -Port COM12 -Directory build/circle-s1-motion -ExpectS1Armed`。

收到 `ARMED S1` 后 LD2 保持点亮。支撑好上臂并清空底座周围，按下再松开蓝色 B1。
S1 在 D9 根据模拟圆周的 Y 相位小幅往返，命令范围 1432–1512 µs。
回放结束关闭 S1 PWM。过程中再按 B1 可提前停止。其余舵机信号保持低电平。
100 mm 是模拟坐标的直径。S1 点动用于验证执行链，实际笔尖轨迹需要多轴标定。
