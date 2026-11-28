# FangDong 工程导航

## 审计结论

- 正式 Application Firmware 位于 `STM32F411RE_BareMetal/app/`，入口为 `main.c`，目标为 `motionscribe_hover`。五舵机镜像仍是独立台架测试，不是正式应用固件。
- 工程使用 CMake、ARM GCC、Ninja 和 VS Code 的 ST-LINK 调试配置；未发现 CubeIDE 的 `.ioc`、`.project` 或 `.cproject`，因此没有第二份可对照的 CubeIDE 固件工程。
- `platform/system_stm32f4xx.c` 只提供启动所需的系统钩子。STM32 设备包提供启动汇编和链接脚本；没有独立烧录脚本。主机端 PowerShell 脚本只经 ST-LINK VCP 发送 UART 测试数据。
- 正式应用按板级初始化、I²C 通信、轨迹规划、V4 运动学、重放状态机和 PWM 输出分模块组织；测试镜像仍保持独立入口和独立构建目标。

## 目录结构

```text
FangDong/
├── README.md
├── STM32F411RE_BareMetal/
│   ├── app/                      # 正式 MotionScribe V4 应用固件
│   ├── platform/                 # CMSIS 启动所需的最小系统钩子
│   ├── cmake/                    # ARM GCC 工具链配置
│   ├── tests/firmware/
│   │   ├── board/                # LED 板级冒烟测试
│   │   ├── drivers/              # 单舵机 PWM 台架测试
│   │   ├── kinematics/           # 几何 IK/FK 台架验证
│   │   ├── motion_control/       # 五舵机轨迹/状态机及轨迹数据
│   │   └── communication/        # UART 圆轨迹回放及 I2C 书写联调
│   ├── CMakeLists.txt
│   └── CMakePresets.json
├── .vscode/
│   ├── launch.json               # 每个镜像各自的 ST-LINK 调试入口
│   └── settings.json             # CMake source 指向 STM32 子工程
├── host_tools/
│   ├── simulation/               # PC 运动学演示和数值测试
│   ├── trajectory/               # 轨迹生成、校验和 UART 回放数据准备
│   └── serial/                   # VCP 测试数据上传（不烧录）
└── archive/firmware/             # 不参与构建的历史固件备份
```

`STM32F411RE_BareMetal/build/` 是被 Git 忽略的 CMake 生成目录，不是源码归档；其缓存绑定本机绝对路径，因此保留原位，不要将其作为源文件或已烧录版本的凭据。

## 按功能找代码

| 要了解的功能 | 打开文件 | 实际职责 |
|---|---|---|
| 正式应用入口与主循环 | [main.c](STM32F411RE_BareMetal/app/main.c) | 初始化板级外设、重放、I²C，并轮询运动任务 |
| B1、Park、轨迹启动/中止/回位状态机 | [replay.c](STM32F411RE_BareMetal/app/replay.c) | 正式应用重放状态机；B1 回 Park、自动开始、完成清帧和中止回 Park |
| 轨迹采样、速度限制与帧规划 | [hover_plan.c](STM32F411RE_BareMetal/app/hover_plan.c) | 把 Ray 轨迹映射为有界、平滑的 V4 舵机帧 |
| V4 运动学与脉宽约束 | [v4_kinematics.c](STM32F411RE_BareMetal/app/v4_kinematics.c) | 负责 V4 IK/FK、标定、脉宽窗口和 Park 坐标 |
| PWM 引脚与定时器 | [servo_pwm.c](STM32F411RE_BareMetal/app/servo_pwm.c) | S1–S4 定时器输出；S4 固定 1472 µs，S5 保持低电平 |
| I²C 与运动任务 | [i2c_target.c](STM32F411RE_BareMetal/app/i2c_target.c)、[motion_task.c](STM32F411RE_BareMetal/app/motion_task.c) | I²C target 接收、协议服务、规划任务发布和错误状态 |
| 五路 PWM、测试轨迹执行、UART 控制 | [five_servo_bench.c](STM32F411RE_BareMetal/tests/firmware/motion_control/five_servo_bench.c) | 独立五舵机联调台架；不是正式应用固件 |
| Raspberry Pi I2C 书写联调 | [writing_i2c_bench.c](STM32F411RE_BareMetal/tests/firmware/communication/writing_i2c_bench.c)、[five_servo_bench.c](STM32F411RE_BareMetal/tests/firmware/motion_control/five_servo_bench.c) | 独立硬件联调镜像；不替代正式应用固件 |
| PWM 输出最小示例 | [servo_pwm_bench.c](STM32F411RE_BareMetal/tests/firmware/drivers/servo_pwm_bench.c) | D9/TIM3_CH2 单路 PWM 测量，不代表舵机标定 |
| 坐标 IK/FK | [coordinate_ik_bench.c](STM32F411RE_BareMetal/tests/firmware/kinematics/coordinate_ik_bench.c) | 理想几何预检，只计算其他关节并驱动 D9 单舵机测试 |
| UART、CRC32 与圆轨迹回放 | [circle_uart_replay_bench.c](STM32F411RE_BareMetal/tests/firmware/communication/circle_uart_replay_bench.c) | 默认所有舵机引脚保持低电平；另有独立的 B1 门控 S1 点动目标 |
| PC 平面两连杆模拟 | [motionscribe simulation](host_tools/simulation/motionscribe/) | 只做主机数学测试，不连接 MCU |
| 圆轨迹数据生成 | [trajectory tools](host_tools/trajectory/) | 生成/校验主机数据，不控制舵机 |

## 正式 MotionScribe V4 应用固件

日常修改正式应用时，从 [app/main.c](STM32F411RE_BareMetal/app/main.c) 进入；其职责模块位于同一 `app/` 目录。核心逻辑由 `replay.c`、`hover_plan.c`、`v4_kinematics.c`、`servo_pwm.c`、`i2c_target.c` 和 `motion_task.c` 实现。Ray 协议和路径规划使用固定提交，由 `cmake/ray-core.cmake` 在构建目录中提取，不会混入测试入口。

在 VS Code 打开 `FangDong` 后选择：

- CMake preset：`motionscribe-v4-1472`
- CMake target：`motionscribe_hover`
- ELF：`STM32F411RE_BareMetal/build/motionscribe-v4-1472/motionscribe_hover.elf`
- Run and Debug：`Debug MotionScribe V4 application with ST-LINK`

应用使用 V4 1472 µs 几何配置和已启用的舵机 PWM。只有 VS Code IDE 中匹配的 ST-LINK 调试入口会写入开发板；单独构建不会烧录。未经确认不要启动调试/烧录。

## 独立五舵机测试固件

以后修改当前五舵机测试行为，先打开 [five_servo_bench.c](STM32F411RE_BareMetal/tests/firmware/motion_control/five_servo_bench.c)。在 VS Code 打开 `FangDong`，选择并构建：

- CMake preset：`nucleo-f411re-five-servo-bench`
- CMake target：`nucleo_f411re_five_servo_bench`
- ELF：`STM32F411RE_BareMetal/build/five-servo-bench/nucleo_f411re_five_servo_bench.elf`
- VS Code Run and Debug：`Debug five-servo PWM bench test with ST-LINK`

构建不会烧录。若要烧录，只能使用工程内匹配的 VS Code ST-LINK 调试入口；不要使用 CubeProgrammer CLI 或其他独立烧录方式。本次迁移与构建验证没有启动调试或写入开发板。

## I2C 书写联调测试固件

I2C 联调测试入口复用独立台架控制器，并由 [writing_i2c_bench.c](STM32F411RE_BareMetal/tests/firmware/communication/writing_i2c_bench.c) 处理 Raspberry Pi 协议和轨迹规划。构建预设为 `nucleo-f411re-writing-i2c-bench`，目标为 `nucleo_f411re_writing_i2c_bench`；ELF 位于 `STM32F411RE_BareMetal/build/writing-i2c-bench/`。VS Code 对应入口为 **Debug MotionScribe I2C handwriting integration bench with ST-LINK**。接线、按键流程和排查说明见 [MotionScribe 联调交接](MotionScribe_Integration_Handoff.md)。

## 烧录记录边界

历史会话在 2026-11-24 记录了一次成功的五舵机镜像烧录：ELF 为 `nucleo_f411re_five_servo_pwm.elf`，位于当时 `C:/Github+/ESE5190-MotionScribe/FangDong/STM32F411RE_BareMetal/build/five-servo-pwm/`；对应源码记录为 `tests/five_servo_bench.c`（以及编译进固件的 `tests/square_air_frames.h`）、CMake target `nucleo_f411re_five_servo_pwm`、preset `nucleo-f411re-five-servo-pwm`，由 STM32F411RE 裸机 CMake 工程构建。历史记录没有附源码提交哈希、ELF 哈希或当时编译器版本，因此无法进一步证明确切二进制和源代码快照。

该记录明确提到使用 CubeProgrammer CLI，与当前“只使用 IDE 烧录”的要求不一致；本次不会重复该流程。

当前 worktree 中的 ELF 是之后生成的构建产物，不代表已烧录固件；没有可核验的 Flash 读取、哈希或板端日志能证明它与历史写入内容相同。后续构建请选择上面的新 preset，并且只通过 VS Code IDE 操作。
