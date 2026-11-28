# NUCLEO-F411RE 裸机开发环境验证

这是一个使用寄存器级 C 的独立 CMake 工程，包含正式的 MotionScribe V4 应用固件，以及
NUCLEO-F411RE 板级冒烟和多个独立台架验证镜像。五舵机镜像仍是测试固件，不是正式应用固件。

当前触屏联调版的接线、B1、LED 状态、烧录和排查步骤见
[MotionScribe 联调交接](../MotionScribe_Integration_Handoff.md)。

所有镜像直接配置 STM32 外设寄存器，不依赖 STM32 HAL 或 CubeMX 生成的外设代码。
ST STM32F4 设备包提供启动汇编、链接脚本和调试用 SVD 文件。

## 在 VS Code 中构建

1. 在 VS Code 中打开仓库内的 `FangDong` 目录；工作区设置会将 CMake source 指向本子项目。
2. 修改/构建正式应用时，选择 `motionscribe-v4-1472`；构建某个独立测试时，选择下表对应的测试预设。
3. 运行 **CMake: Build**；产物写入各自的 `build/<preset>/` 目录，不同固件目标互不覆盖。

项目需要 ST `gnu-tools-for-stm32`、CMake、Ninja，以及位于 STM32Cube 用户目录中的
`STMicroelectronics.stm32f4xx_dfp` 工具包。若安装位置不同，工具链文件支持通过
`CUBE_BUNDLE_PATH` 和 `CMSIS_PACK_ROOT` 指定路径。

## 目录与固件目标

- `platform/`：最小 CMSIS 系统钩子。
- `app/`：正式 MotionScribe V4 应用；入口为 `main.c`，功能按板级、通信、运动任务、轨迹规划、V4 运动学、重放和 PWM 模块组织。
- `tests/firmware/board/`、`drivers/`、`kinematics/`、`motion_control/`、
  `communication/`：按职责组织的独立 STM32 测试固件。
- `cmake/ray-core.cmake`：从仓库固定提交提取 Ray 协议和路径规划源码到当前构建目录。
- `..\host_tools\`：PC 仿真、轨迹生成/准备和 VCP UART 数据上传工具；不含烧录工具。
- `..\archive\firmware\`：不参与构建的历史固件备份。

| 用途 | CMake preset / target | ELF |
|---|---|---|
| **正式 MotionScribe V4 应用** | `motionscribe-v4-1472` / `motionscribe_hover` | `build/motionscribe-v4-1472/motionscribe_hover.elf` |
| PA5 板载 LED 冒烟测试 | `nucleo-f411re-led-smoke` / `nucleo_f411re_led_smoke` | `build/led-smoke/nucleo_f411re_led_smoke.elf` |
| D9 单舵机 PWM 台架测试 | `nucleo-f411re-servo-pwm-bench` / `nucleo_f411re_servo_pwm_bench` | `build/servo-pwm-bench/nucleo_f411re_servo_pwm_bench.elf` |
| 坐标 IK/FK 台架测试 | `nucleo-f411re-coordinate-ik-bench` / `nucleo_f411re_coordinate_ik_bench` | `build/coordinate-ik-bench/nucleo_f411re_coordinate_ik_bench.elf` |
| 五舵机轨迹联调台架 | `nucleo-f411re-five-servo-bench` / `nucleo_f411re_five_servo_bench` | `build/five-servo-bench/nucleo_f411re_five_servo_bench.elf` |
| I2C 书写轨迹联调台架 | `nucleo-f411re-writing-i2c-bench` / `nucleo_f411re_writing_i2c_bench` | `build/writing-i2c-bench/nucleo_f411re_writing_i2c_bench.elf` |
| S2 Home 独立台架测试 | `nucleo-f411re-s2-home-bench` / `nucleo_f411re_s2_home_bench` | `build/s2-home-bench/nucleo_f411re_s2_home_bench.elf` |
| UART 圆轨迹空跑 | `nucleo-f411re-circle-uart-replay` / `nucleo_f411re_circle_uart_replay` | `build/circle-uart-replay/nucleo_f411re_circle_uart_replay.elf` |
| B1 门控 S1 圆轨迹点动 | `nucleo-f411re-circle-s1-jog` / `nucleo_f411re_circle_s1_jog` | `build/circle-s1-jog/nucleo_f411re_circle_s1_jog.elf` |

## IDE 调试与烧录

在 VS Code 的 CMake Tools 中选择并构建所需预设，再在 **Run and Debug** 中选择对应的
**Debug ... with ST-LINK** 配置。调试启动会通过 ST-LINK/SWD 将所选 ELF 写入开发板。
所有固件烧录都必须使用该 IDE 流程，不使用命令行烧录工具或其他独立烧录软件。
仅执行构建不会烧录；本次应用迁移与编译验证没有启动调试或写入开发板。

正式应用的烧录入口是 **Debug MotionScribe V4 application with ST-LINK**；它只加载
`build/motionscribe-v4-1472/motionscribe_hover.elf`。测试镜像使用各自名称对应的调试入口，
不要用测试目标替代正式应用。

## 正式应用执行链

`app/main.c` 是唯一正式应用入口。`i2c_target.c` 接收 Raspberry Pi 的 I²C 数据，
`motion_task.c` 调用 Ray 的协议/轨迹规划并发布完整轨迹，`hover_plan.c` 做 V4 轨迹采样，
`v4_kinematics.c` 负责 IK/FK 与脉宽约束，`replay.c` 管理 B1、Park、执行/中止/回位状态，
`servo_pwm.c` 输出定时器 PWM。Ray 源码固定于
`7760674fc3a4ceb524f68e0ce46f33820c9fb640`，构建时解包到独立 build 目录。

当前 V4 配置按 1472 µs 腕姿几何运行，S4 固定在 1472 µs。S1–S4 使用 D9、D6、D5、D3；
S5/PB6 保持低电平。书写帧上限为 0.20 mm 和 1 µs/关节，空移帧上限为 0.40 mm 和
2 µs/关节。实体机械臂没有位置反馈，Park/纸面高度仍应以已确认的台架标定为准。

## 可选：SG92R PWM 台架测试

在 VS Code 中选择 `nucleo-f411re-servo-pwm-bench` 配置和构建预设；也可在
`FangDong/STM32F411RE_BareMetal` 目录的 PowerShell 中运行以下命令进行构建。

```powershell
$cmake = "$env:LOCALAPPDATA/stm32cube/bundles/cmake/4.4.0+st.1/bin/cmake.exe"
& $cmake --preset nucleo-f411re-servo-pwm-bench
& $cmake --build --preset nucleo-f411re-servo-pwm-bench
```

构建预设会选择 `nucleo_f411re_servo_pwm_bench` 目标，并将 ELF、HEX 和 map 文件输出到
`build/servo-pwm-bench/`。默认的 `nucleo-f411re-led-smoke` 预设只构建 LED 冒烟镜像，
产物位于 `build/led-smoke/`，不需要额外下载 CMSIS 文件。

舵机预设会下载经过校验的 ST CMSIS Device F4 头文件（v2.6.11）和 Arm CMSIS Core
头文件（5.9.0）。离线配置时，可通过 `-D` 将
`FETCHCONTENT_SOURCE_DIR_ST_CMSIS_DEVICE_F4` 和
`FETCHCONTENT_SOURCE_DIR_ARM_CMSIS_CORE` 设置为对应的本地源码目录。舵机测试与 LED
构建共用启动文件、系统文件和链接脚本。

准备测试台架镜像时，在 IDE 中选择 **Debug SG92R PWM bench test with ST-LINK** 并继续
运行到 `main` 之后。首次测量时先不要连接 SG92R。使用 10× 探头，地夹接板上 GND
（CN5 第 7 脚），探头接 D9（CN5 第 2 脚，PC7/TIM3_CH2）。示波器先设为直流耦合、
1 V/div、5 ms/div，并将上升沿触发设在约 1.5 V；确认周期约为 20 ms。之后切换到
约 500 µs/div，测量正脉冲宽度。标称脉宽依次为 1.50、1.55、1.45 ms，每个状态约
保持 1 秒。HSI 振荡器误差会影响实测时序。

## S2 Home 独立台架测试

仅用于台架诊断，不属于正式应用。五路扫描与方形轨迹使用独立的
`nucleo-f411re-five-servo-bench` 镜像。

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
   在 VS Code 的 **Run and Debug** 中选择 **Debug S2 Home bench test with ST-LINK**
   通过 IDE 烧录。先断开舵机信号，示波器在 D6 测量上电后的第一个完整高脉冲。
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

## 圆轨迹空跑（dry run）

此独立诊断目标通过 ST-LINK VCP 接收 17 个坐标（含闭环终点），
检查 CRC32 后以 20 ms 周期插值并回放悬空接近、落笔、描圆、抬笔和返回。
坐标只传给板内的虚拟执行端。D9、D6、D5、D3、D10 始终为低，台架无舵机 PWM。
该目标用于验证坐标与时序；课程提交代码由团队自行编写。

选择 `nucleo-f411re-circle-uart-replay` 预设并构建镜像。运行
`python ..\host_tools\trajectory\prepare_circle_dry_run.py build/circle-uart-replay` 生成上传包、
逐帧坐标、主机预期摘要和圆轨迹图（绘图需要 matplotlib）。
先在 VS Code 中选择对应的圆轨迹预设并构建，然后在 **Run and Debug** 中选择
**Debug circle UART replay bench test with ST-LINK** 通过 IDE 烧录。之后用 PowerShell 运行
`..\host_tools\serial\upload_circle_dry_run.ps1 -Port COM12 -Directory build/circle-uart-replay`。
该脚本只通过 VCP 发送圆轨迹测试数据，不会烧录固件；固件烧录始终使用 IDE。
如有不同，在 Windows 设备管理器中确认 ST-LINK VCP 对应的 COM 端口。
板端回复 `OK <帧数> <坐标摘要> <最大调度延迟ms>`，字段使用十六进制，
帧数和摘要应与 `expected.json` 一致。回放时 LD2 亮，结束后熄灭。

### 直径 100 mm 圆轨迹与 S1 实机点动

选用独立的 `nucleo-f411re-circle-s1-jog` 目标。
用 `python ..\host_tools\trajectory\prepare_circle_dry_run.py build/circle-s1-jog --diameter-mm 100 --center-x-mm 120`
生成直径 100 mm 的包。先在 VS Code 中选择并构建 `nucleo-f411re-circle-s1-jog`
preset，再用 **Debug circle S1 jog bench test with ST-LINK** 通过 IDE 烧录，然后运行
`..\host_tools\serial\upload_circle_dry_run.ps1 -Port COM12 -Directory build/circle-s1-jog -ExpectS1Armed`。

收到 `ARMED S1` 后 LD2 保持点亮。支撑好上臂并清空底座周围，按下再松开蓝色 B1。
S1 在 D9 根据模拟圆周的 Y 相位小幅往返，命令范围 1432–1512 µs。
回放结束关闭 S1 PWM。过程中再按 B1 可提前停止。其余舵机信号保持低电平。
100 mm 是模拟坐标的直径。S1 点动用于验证执行链，实际笔尖轨迹需要多轴标定。
