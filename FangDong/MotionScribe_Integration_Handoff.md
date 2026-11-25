# ESE 5190 · MotionScribe 联调交接

更新于 2026-11-25｜Adeept V4 台架 · Raspberry Pi 触屏 · NUCLEO-F411RE

## 01｜先看这版能做什么

触屏可发送**手写笔画**或选择 **Ray 的 9 个 Flash 预设**。STM32 在板上完成轨迹规划、IK（逆运动学）和 PWM 生成，再用蓝色 **B1** 分两步启动。运行动作时无需由 Windows 电脑导出坐标。

当前演示是**悬空描摹**。它会区分描画和换笔高度。落纸写字还需要标定纸面、笔尖与笔姿。该镜像是联调台架版本，课程正式提交固件由团队自行维护。

## 02｜硬件接线

| 舵机 | 机构 | Nucleo 板标 | STM32 GPIO | PWM 通道 |
|---|---|---|---|---|
| S1 | 底座 | **D9** | PC7 / AF2 | TIM3_CH2 |
| S2 | 肩 | **D6** | PB10 / AF1 | TIM2_CH3 |
| S3 | 肘 | **D5** | PB4 / AF2 | TIM3_CH1 |
| S4 | 腕 | **D3** | PB3 / AF1 | TIM2_CH2 |
| S5 | 夹爪 | **D10** | PB6 / AF2 | TIM4_CH1 |

- **S2 接 D6，S3 接 D5。** 检查时沿舵机线束确认物理关节。S5 在当前笔架配置中已拆除，固件关闭该路 PWM。
- D 引脚接舵机信号线。舵机由独立稳压电源供电，电源负极、STM32 GND 和 Raspberry Pi GND 共地。若用 Adeept 板供电，确认同一舵机信号只有 STM32 驱动。
- PWM 周期为 **20 ms（50 Hz）**。STM32 定时器计数单位为 1 µs。

| Raspberry Pi 40-pin 接头 | Nucleo 板标 | 功能 |
|---|---|---|
| 物理 3 脚（GPIO2） | **D14 / PB9** | I²C1 SDA |
| 物理 5 脚（GPIO3） | **D15 / PB8** | I²C1 SCL |
| GND，例如物理 6 脚 | **GND** | 共地 |

I²C 地址为 **7-bit `0x42`**，总线使用 3.3 V 上拉。双方通电且总线空闲时，SDA、SCL 都应为高。PWM 和 I²C 的线是独立的。

## 03｜现场怎么跑，LD2 怎么看

1. 启动 STM32 和 Raspberry Pi，先用触屏 **PING** 检查通信。PING 不会启动舵机。
2. 在触屏选 **Robot / MEAM 6200** 或其他预设，也可以进入手写模式。点击 **Start**，等界面显示任务发送成功。
3. 清空笔尖和机械臂周围。第一次长按蓝色 **B1 约 1–2 秒并松手**，机械臂进入保位姿态。等绿色 **LD2 闪烁**。
4. 第二次长按 **B1 约 1–2 秒并松手**，开始悬空重放。完成后回到保位姿态，LD2 再次闪烁。要重放同一个已加载任务，在这个状态长按一次即可。

| 绿色 LD2 | 当前状态 | 怎么处理 |
|---|---|---|
| 熄灭 | 上电待命或已停止输出。第一次 B1 后进场的短时间也可能熄灭 | 刚开机先在触屏发送任务。已按第一次 B1 时等进场完成 |
| 闪烁，约亮 0.4 秒、灭 0.4 秒 | 到达起点并保持，或刚完成重放并回位 | 长按 B1 并松手会开始重放 |
| 常亮 | 正在重放，或 S2 空载测试已准备或正在运行。HardFault 记录器接管时也会点亮 | 根据刚才的操作和板端状态判断。若同时出现长时间无响应或 PING 超时，读故障记录 |

- 固件接受的长按范围是 **1–4 秒**，在**松手**时触发。进场或重放期间按 B1 会停止。绿灯闪烁时短按后松手也会关闭 PWM。停输出后会失去保持力，操作前支撑机械臂。
- Pi 上的 `PASS` 或 `COMPLETED` 表示 STM32 准备好了轨迹。是否已在机械臂上执行，要看 B1 和重放状态。界面的 `Local drawing complete` 表示屏幕本地预览画完。
- 如果发送后仍没有可用轨迹，长按 B1 会留在等待状态。反复按 B1 无法补回丢失或被拒绝的任务。

## 04｜两种输入共用一套执行链

```text
触屏手写 → Pi 上传坐标与 stroke_id ─────┐
触屏预设 → Pi 发预设 ID → STM32 查 Flash ─┤
                                      ↓
Ray 分笔、曲线处理、自适应重采样
  → FangDong 坐标映射与笔尖 IK
  → 每帧限位与速率检查
  → 20 ms PWM 帧缓冲
  → B1 进场和重放
```

| 输入 | I²C 命令 | 板端使用的数据 |
|---|---|---|
| 预设 | `SELECT_FLASH (0x07)`，payload 为 1 字节预设 ID | Ray Flash 表中的坐标和笔画 |
| 手写 | `START_HANDWRITING (0x04)` → `WRITE_CHUNK (0x05)` → `COMMIT_HANDWRITING (0x06)` | Pi 上传的 `x, y, stroke_id`，一条记录 5 字节，最多 384 点 |

有效预设为 **1 Happy、2 Angry、3 Thinking、4 Nano、5 Hardware / ESE 5190、7 Robot / MEAM 6200、8 UPenn、9 Yale、10 MIT**。ID 6 在这份 Ray 表里没有轨迹。

协议使用 64 字节帧和 CRC16-CCITT-FALSE。常用查询是 `PING (0x01)` 与 `GET_STATUS (0x03)`。状态字段是 `IDLE=0`、`RECEIVING=1`、`PLANNING=2`、`COMPLETED=4`、`ERROR=5`。主机读完结果后发送 `ACK_RESULT (0x0B)`，任务状态回到 `IDLE`，已生成的重放帧仍可由 B1 启动。

题材和坐标优化来自 Ray。FangDong 只编译 Ray 的协议、规划、坐标工具和预设表，使用 FangDong 的 IK 与舵机执行逻辑。Ray 源文件按原 commit 使用。

## 05｜当前轨迹与已验证结果

- **MEAM 6200** 是唯一使用 100 mm 字宽的预设。字形等比缩放，模型约为 **100 × 10 mm**，共 10 笔、145 个预设原始点。其他预设及手写任务仍按较小范围适配，最长横向目标为 18 mm，前后方向上限为 4 mm。
- 当前模型保位 Z 为 **112 mm**，悬空换笔抬高约 **3 mm**。S1–S4 保位指令为 **1472 / 1486 / 1166 / 1472 µs**。S4 在重放中保持固定角度。实际笔尖高度、方向和接触位置要以装好的机械臂为准。
- 每个重放帧相隔约 20 ms，各轴相邻帧变化不超过 **2 µs**，整个轨迹先检查再交给 B1。起点和末点回到同一保位脉宽。
- 本轮最后一次板端读回为 **38 次写入、38 次读取**，无 I²C 硬件错误或新 HardFault 记录。最后一轮 `MEAM 6200` 生成 **2440 帧**，执行到末帧并回到保位，名义重放约 **49 秒**。这是板端执行记录，实物路径精度和纸面结果另行标定。
- 之前失败的手写任务已收齐 **176 点**，首笔到达规划节点上限。新版以 **1、2、4 mm** 的规划采样间距做有界重试，在发布预览前先检查容量。同一组实机抓取数据在离线复算中以 2 mm 通过，约 772 帧。这个数字来自复算，最后一轮板端读回的是上面的 `MEAM 6200`。

### S2 独立测试

联调镜像还保留 S2 空载诊断。先支撑肩臂、关舵机电源并卸开肩连杆，再给空载舵机供电。在 ST-LINK VCP（本机 **COM12**，**115200 8N1**）发送 `r 2` 并回车。收到准备提示后长按 B1 并松开，S2 在 **D6** 从 `1486 µs` 慢速扫到 `1800 µs`、停约 0.6 秒再返回，总共约 **4.6 秒**。可用 `x` 加回车取消已准备的 S2 测试，或停止正在运行的 S2 测试。普通预设以 **1486 µs** 为 S2 起点。

独立的 1800 µs 测试版已经现场试过。恢复联调版后曾有一次 COM12 状态查询超时，联调版的串口命令应以收到准备提示为准。触屏操作走独立的 I²C 链路。

## 06｜出问题时先看哪一层

| 现象 | 查哪里 | 这轮发现 |
|---|---|---|
| PING 写入出错或超时 | STM32 I²C1 是否启用、`0x42`、两线电平及共地 | 曾读到 `BUSY` 且 SDA 持续低。把 STM32 SDA 切到输入和弱上拉后仍然低。重启 Pi 后 SDA、SCL 恢复高电平并重新收到包 |
| 跑完一轮后连续超时 | 看 STM32 毫秒计数与故障寄存器 | 曾读到 **HardFault / Lockup**，旧镜像 Flash 读回与预期一致。新版在正常运行时尝试恢复卡住的 I²C 外设，也记录 HardFault 现场。原异常触发原因待复现 |
| `13 / BAD_PRESET_ID` | 看命令 `0x07` 的 payload 和固件预设表 | 旧联调版只开放 ID 5 和 7。新版按完整 Ray 表查找 |
| `TASK_ERROR=5`，motion status `3 / FULL` | 检查收到的点数、单笔规划量和帧数 | 176 点与 384 点传输上限无冲突，失败发生在接收后。新版做规划密度重试 |
| `BUSY` 或任务状态未回 `IDLE` | 检查正在重放、已准备的 S2 诊断和主机是否发了 `ACK_RESULT` | 先结束当前操作，再发下一个任务 |
| 已发送成功，机械臂不动 | 确认 B1 的两步操作、LD2、独立舵机供电与 PWM 信号 | 先核对 S2/D6 和 S3/D5。若完全不动，量舵机插头的供电与对应信号相对舵机 GND |

遇到失败先保存**模式名、命令码、预设 ID 或点数、序列号和返回码**。SWD 可对照当前 ELF 的 `i2c_bench_report`（写、读、命令、返回码、硬件错误、外设恢复次数）、`g_motion`、`writing_rx_frames`、`square_state`、`square_frame`、`circle_hover_complete` 和 `bench_fault_report`。通过 `arm-none-eabi-nm` 查当前符号地址，重编后地址可能变化。

## 07｜复现构建和烧录

- FangDong 的接入与规划适配在 [writing_i2c_bench.c](STM32F411RE_BareMetal/tests/writing_i2c_bench.c)，B1、LED、PWM 与串口诊断在 [five_servo_bench.c](STM32F411RE_BareMetal/tests/five_servo_bench.c)，编译入口在 [CMakeLists.txt](STM32F411RE_BareMetal/CMakeLists.txt)。
- Ray 源码使用 commit **`7760674fc3a4ceb524f68e0ce46f33820c9fb640`**，路径为该 commit 下的 `Ray/Adaptive_Resampling/Core`。
- 本轮实际烧录的文件是 `STM32F411RE_BareMetal/build/i2c-recovery/nucleo_f411re_five_servo_pwm.elf`，SHA-256 为 `87957452B9A97BC158A25641FF62AF4EC7EA6045188A53B9082A0938E26DD0FF`。构建目录由 Git 忽略，传给队友时需单独附镜像，或同步源码后用以下步骤编译。

在 `FangDong/STM32F411RE_BareMetal` 的 PowerShell 里运行。需要 Git、`tar`、CMake、Ninja、ST GNU Arm 工具链和 STM32F4 Device Pack。若 CMake 没有加到 PATH，参考 [本项目 README](STM32F411RE_BareMetal/README.md) 的 STM32Cube 安装路径。

```powershell
$rayCommit = '7760674fc3a4ceb524f68e0ce46f33820c9fb640'
$repo = git rev-parse --show-toplevel
$rayRoot = Join-Path (Get-Location).Path 'build/ray-pinned'
New-Item -ItemType Directory -Force -Path $rayRoot | Out-Null
$archive = Join-Path $rayRoot 'ray-core.tar'
git -C $repo archive --format=tar "--output=$archive" $rayCommit Ray/Adaptive_Resampling/Core
if ($LASTEXITCODE) { throw 'Ray commit 不在本机，先 git fetch origin ray' }
tar -xf $archive -C $rayRoot
if ($LASTEXITCODE) { throw 'Ray 源码解包失败' }
$rayCore = Join-Path $rayRoot 'Ray/Adaptive_Resampling/Core'
cmake --preset nucleo-f411re-five-servo-pwm -B build/i2c-recovery "-DFANGDONG_RAY_CORE=$rayCore"
if ($LASTEXITCODE) { throw 'CMake 配置失败' }
cmake --build build/i2c-recovery --target nucleo_f411re_five_servo_pwm
```

离线配置可追加 `-DFETCHCONTENT_SOURCE_DIR_ARM_CMSIS_CORE=<CMSIS_5 5.9.0 源码根目录>` 与 `-DFETCHCONTENT_SOURCE_DIR_ST_CMSIS_DEVICE_F4=<CMSIS Device F4 2.6.11 源码根目录>`。联调镜像必须设置 `FANGDONG_RAY_CORE`。请用独立的构建目录，避免沿用 UART 上传或生成头文件的旧配置。

烧录前支撑机械臂，关闭舵机独立电源，保留 STM32 USB。用 **STM32CubeProgrammer + ST-LINK / SWD** 下载上面的 ELF，启用 **Verify**，然后复位。启动后五路 PWM 应为零。先保持舵机断电验证 PING，再确认机械净空并按第 03 节运行。
