# MotionScribe V4 固件工程手册

## 1. 构建与接线

在 STM32CubeIDE 中打开本目录的 CMake 工程。构建需要 ST GNU Arm GCC、Ninja、STM32F4 Device Family Pack 和 CMSIS 头文件。

| 用途 | Configure preset | Build target | ELF 路径（相对本目录） |
|---|---|---|---|
| 正式联调 | `motionscribe-v4-1472` | `motionscribe_hover` | `build/motionscribe-v4-1472/motionscribe_hover.elf` |
| 示波器测 PWM | `pwm-scope` | `motionscribe_pwm_scope` | `build/pwm-scope/motionscribe_pwm_scope.elf` |
| 20 mm 基坐标方框 | `cartesian-square` | `motionscribe_cartesian_square` | `build/cartesian-square/motionscribe_cartesian_square.elf` |

在 CubeIDE 的 **STM32 C/C++ Application** 调试配置中选对应 ELF，经 ST-LINK/SWD 烧录并校验。如果停在 `main()`，按 **Resume** 继续运行。安装路径不同时，可指定 `CUBE_BUNDLE_PATH` 和 `CMSIS_PACK_ROOT`。

正式固件和主机测试从本地 Git 对象中提取 Ray 的协议、规划和预设源码，固定在提交 `7760674fc3a4ceb524f68e0ce46f33820c9fb640`。缺少该提交时执行 `git fetch origin ray`。

| 信号 | Nucleo 引脚 | STM32 GPIO / 定时器 | Pi 物理脚 |
|---|---|---|---|
| S1 底座 | D9 | PC7 / TIM3_CH2 | |
| S2 肩 | D6 | PB10 / TIM2_CH3 | |
| S3 肘 | D5 | PB4 / TIM3_CH1 | |
| S4 腕 | D3 | PB3 / TIM2_CH2 | |
| 原 S5 夹爪 | D10 | PB6 / 保持低电平 | |
| I²C1 SDA | D14 | PB9 | 3 / GPIO2 |
| I²C1 SCL | D15 | PB8 | 5 / GPIO3 |
| 共地 | GND | 舵机电源、Nucleo 和 Pi 共地 | 6 / GND |

舵机使用独立电源。I²C 使用 3.3 V 上拉，7 位地址为 `0x42`，空闲时 SDA 和 SCL 都应为高电平。PWM 周期为 **20 ms**。

## 2. B1 与联调顺序

用正式镜像启动 STM32，先断开舵机信号，用 Pi 发 `PING` 验证通信。接回机械臂后，先按 B1 验证空队列回 Home，再发一个两笔任务。重复执行并在写字中按 B1，确认回 Home 后可以提交下一单。

| 状态 | B1 的反应 | LD2 |
|---|---|---|
| 刚开机 | 短按一次就发 Home 指令。已有任务则等待 600 ms 后自动执行 | 按键前熄灭，回位等待时慢闪 |
| 回位等待或空闲 | 重发 Home 指令并重新计时，保留已排队的任务 | 慢闪 |
| 正在写字 | 取消剩余笔画，规划抬笔回 Home | 常亮 |
| 正在中止回程 | 继续当前回程 | 常亮，进入回位等待后慢闪 |
| 回放故障 | 回程无法规划时保持最近一次 PWM 目标并拒绝新任务 | 快闪 |

正式固件的 B1 按下判定带 **25 ms 消抖**。Home 是固定的初始和结束姿态。600 ms 是指令发出后的稳定时间，板端没有关节反馈。首次验证前确认当前位置到 Home 的路径畅通。先做悬空重放，落纸前测量纸面高度、笔尖姿态和抬笔间隙。[机械臂模型与标定](ARM_MODEL.md)

## 3. 数据流和模块入口

[main.c](app/main.c) 先初始化板级资源、PWM 和回放，再启动 I²C。主循环依次处理 **B1 与回放 → I²C 维护 → 新任务规划**。

| 模块 | 责任 |
|---|---|
| [board](app/board.h) | 时钟、SysTick、B1 和 LD2 |
| [i2c_target](app/i2c_target.c) | 收发 I²C 字节，把请求交给 Ray 协议层校验和分发 |
| [motion_task](app/motion_task.c) | 接收完整任务并预留缓冲区。在主循环计算，成功后发布完整轨迹，失败则释放预留 |
| [hover_plan](app/hover_plan.h) / [v4_kinematics](app/v4_kinematics.h) | 分笔、重采样、坐标映射、抬笔、IK 与脉宽限位 |
| [replay](app/replay.c) / [servo_pwm](app/servo_pwm.h) | 管理任务缓冲区、B1 状态与定时输出 |

I²C 每帧 **64 字节**，使用 **CRC16-CCITT-FALSE**。手写先发送 `START_HANDWRITING`，再用 `WRITE_CHUNK` 上传最多 384 条 `x, y, stroke_id` 记录，最后发 `COMMIT_HANDWRITING`。预设直接发送 `SELECT_FLASH` 和预设 ID。

`GET_STATUS` 的 `COMPLETED` 表示**轨迹已算好**。机械臂的执行进度看 `g_replay` 或 LD2。Pi 读完 `COMPLETED` 或 `ERROR` 后发 `ACK_RESULT`，协议状态才回到空闲。已排队或正在回放的缓冲区会继续由回放模块管理。

## 4. 验证与排障

### 主机回归

在本目录用 CMake 3.25+、Git 和本机 C 编译器运行。

~~~powershell
cmake -S tests/host -B build/host-tests
cmake --build build/host-tests --config Release
ctest --test-dir build/host-tests -C Release --output-on-failure
~~~

可加 `-R` 和下表中的名称，单独运行某组用例。

| CTest 名称 | 通过条件 |
|---|---|
| `wire_protocol` | 正常分包可以提交，错误 CRC 或偏移被拒绝，超时和规划失败后可恢复接单 |
| `v4_kinematics` | 已知点的计算脉宽符合预期，越界点被拒绝 |
| `v4_trajectory` | 两笔任务正确抬笔，限速和容量检查生效，预设可以从采样帧规划回 Home |
| `replay_state_machine` | 覆盖有无预排任务的首次 B1、重复按键、中止回位和回程故障 |

### 20 mm 基坐标方框台架

在 CubeIDE 选择 `cartesian-square`，构建并烧录 `build/cartesian-square/motionscribe_cartesian_square.elf`。先让笔尖悬空观察轨迹。短按 B1 后，固件回 Home、等待稳定，再自动描一圈。写到一半短按 B1 会中止并抬笔回 Home。重跑时按 RESET，再按 B1。

方框使用正式 IK、PWM 插补和回放，直接输入毫米坐标。面对机械臂时，笔尖从远端左角往右，随后走向近端，再往左，最后闭合。四角各停留约 300 ms。

| 角点 | X（前向，mm） | Y（观察者右向，mm） |
|---|---:|---:|
| 远端左 | 140 | −10 |
| 远端右 | 140 | 10 |
| 近端右 | 160 | 10 |
| 近端左 | 160 | −10 |

四边名义长度均为 20 mm，书写段模型高度为 112 mm，抬笔 3 mm。实际高度用尺确认。记录两轴实际边长、是否弯曲和闭合差。方框也变形时，优先查舵机或机械标定。固定方框正常而手写变形时，优先查屏幕坐标映射。规划失败时 LED 快闪，CubeIDE 的 Expressions 可查看 `square_plan_status`。

### 示波器台架

烧录 `pwm-scope`，断开舵机信号线。长按 B1 至少 1 秒并松手开启四路，用示波器相对 Nucleo GND 测量。

| 引脚 | 预期脉宽 | 周期 |
|---|---:|---:|
| D9 / S1 | 1460 µs | 20 ms |
| D6 / S2 | 1486 µs | 20 ms |
| D5 / S3 | 1164 µs | 20 ms |
| D3 / S4 | 1472 µs | 20 ms |
| D10 / 原 S5 | 持续低电平 | 无脉冲 |

短按轮流切换到单路 S1、S2、S3、S4，再关闭。启用时长按可直接关闭。测完切回正式镜像验证 I²C 和自动回放。

### 按症状定位

| 现象 | 先查 |
|---|---|
| Pi 的 `PING` 超时 | 确认正式固件正在运行，再看 SDA/SCL 空闲电平、共地和地址。CubeIDE 中读 `g_i2c_report`。若板端停止响应，读 `g_board_fault` |
| 新任务返回 `BUSY` | 读取新的 `GET_STATUS`。若上一任务为 `COMPLETED` 或 `ERROR`，先发 `ACK_RESULT`。正在回放或回程时，等它完成 |
| 手写上传中断 | 收包状态下 5 秒无有效新分包会释放预留。重新上传完整任务 |
| 规划返回 `FULL`、`OUTSIDE` 或限位错误 | 看 `g_motion` 和 `g_last_planning_error`。根据错误区分容量、坐标范围和脉宽限位 |
| 轨迹已算好但机械臂不动 | 看 B1、LD2 和 `g_replay`，再核对 PWM 和舵机供电。若短按出现在前台规划期间，可能漏采 |
| 机械臂动了但笔迹偏离 | 实测 Home 和几个可达点的笔尖坐标，再用两方向短直线和小方框校验方向及比例 |

排障记录附上固件提交、命令与序列号、预设 ID 或手写点数、返回码，以及相应的板端状态。
