# MotionScribe V4 开发指南

## A. 当前状态

正式联调用 `motionscribe-v4-mechanical-roll`，配置为 `PHASE2_MODE=3`、PWM-on。首次 B1 发送 Home。规划成功后直接发布轨迹，书写中止时按需生成回程。正式规则下九种预设和多笔画手写均通过软件验证，实体落纸和净空仍待确认。

### Demo Guide

纸面上表面距桌面 **75 mm**。将字框中心对准 S1 轴正前方 **156 mm**、左右居中的位置。Home 到 Home 的名义回放时间按帧数估算。

| 内容 | 帧数 | 名义回放 |
|---|---:|---:|
| HAPPY | 871 | 17.4 s |
| 手写 L 测试样本 | 456 | 9.1 s |
| THINKING | 993 | 19.84 s |
| MIT | 1,830 | 36.58 s |

彩排时先确认安全起始姿态、悬空 Home 和回程，再放纸验证书写方向、落笔和中止。

1. 确认镜像和已获准测试的机械起始姿态。使用 [Pi 触摸屏程序](../../HaoYu/11_25_MVP_DEMO/MotionScribe_Auto_UI_Points/motionscribe_auto_points_ui.py) 的 `--i2c` 模式。上电后先短按一次 B1，等实体 Home 稳定，再提交。
2. 从 Emoji 选 Happy，点一次 **START**。UI 的 `PASS` 表示规划成功且已 ACK。等待实际写完、抬笔回 Home，再提交下一项。
3. 进入手写页，短画一个 L，点 **START**。**CLEAR** 只清除屏幕草稿。UI **PAUSE** 只停本地动画。需要取消已提交任务时按实体 B1。
4. 接收或规划时按 B1 会丢弃未执行任务，旧上传随后会被拒绝。此时 UI 可能显示 transfer failed，等它退出再重新画或提交。Ready 空闲时重复按 B1 保持原姿态。运动中短按 B1 会丢弃余下轨迹、解除预压、抬笔并回 Home，回程中再按会被忽略。
5. 如失败，先确认正确 ELF 和 PWM 状态，再区分 **I²C/规划/实体回放**。`BUSY` 时等回程及 ACK。规划报错后，可用空闲时的 B1 清除错误结果，再发一个短任务。带载静止抖动时，先测舵机接头处的 PWM 和供电。

彩排先确认 D9/D6/D5/D3 的脉宽与供电、首次 Home 净空、纸面与笔尖压缩行程。然后做悬空 HAPPY、落纸 HAPPY、手写 L、书写中 B1 和连续两轮接单。站在纸张外侧、朝底座看，用 L 检查上下和左右方向。需要调字形时，按[参数表](#d-参数怎么改)从统一 XY 缩放、书写帧步长、抬笔高度或 S1/S4 代价入手，每次只改一项并重跑路径和中止回程。

## B. 系统工作流

~~~mermaid
flowchart TD
    A["Raspberry Pi：上传手写像素点与笔画 ID，或发送预设 ID"]
    B["I²C1 0x42：收发 64 字节帧，检查 CRC、序号和偏移"]
    C["motion_task：接收完整任务，预留回放缓冲区"]
    D["Ray 规划器：分笔、曲线采样与拐角标记，交出 IK 前的路径"]
    E["hover_plan：统一缩放与坐标转换，生成间距不超过 1 mm 的路点"]
    F["v4_coordination + v4_kinematics：选 Roll，求关节角，编码四路 PWM"]
    G["hover_plan + motion_task：检查帧数、限位、净空和各帧的 B1 回程"]
    H["replay：B1 回 Home 并等待稳定后，逐帧执行已通过预检的任务"]
    I["servo_pwm：同步 TIM2/TIM3，PWM 启用后驱动 S1–S4"]
    A --> B --> C --> D --> E --> F --> G --> H --> I
    H -- "书写中按 B1，取最后一条已下发的指令帧" --> J["hover_return_plan：抬笔、腕部回中、回 Home"]
    J --> H
~~~

Pi 的 `GET_STATUS = COMPLETED` 表示**轨迹规划完成并已发布**。执行状态看 CubeIDE 中的 `g_replay` 或板上 LD2。规划失败会返回 `ERROR` 并释放预留缓冲区。Pi 读取结果后发送 `ACK_RESULT`，协议状态回到空闲。回放模块继续持有正在排队或执行的轨迹。

## C. 使用现有模块

### 坐标、角度和数据类型

- **输入坐标**用原始像素。手写和自定义路径使用 `StrokeRecord {x, y, stroke_id}`，同一笔的点连续排列。预设的 `PresetXY` 在库内以 1/64 像素存储，由 `preset_tip()` 换算。Pi 保持发送原始尺度。
- **机械坐标**用 `Tip {x, y, z}`，单位 mm。原点为 S1 轴与桌面的交点，+X 是零 Yaw 时的前方，+Y 朝模型正 Yaw，+Z 向上。输入右移映射为 +Y，下移映射为 +X。XY 围绕输入包围框中心等比例缩放，Z 由物理配置决定。
- **关节**按 S1、S2、S3、S4 排列，分别为 Yaw、从竖直向前的 Shoulder Pitch、相对上臂向前的 Elbow Pitch、沿 S3→S4 轴的右手 Roll。函数角度单位为 rad。`ServoFrame` 存四个整数脉宽，单位 µs。

| 模块与文件 | 调用方式、输入和输出 | 何时修改 |
|---|---|---|
| **FK / IK** [接口](app/v4_kinematics.h) · [实现](app/v4_kinematics.c) | `v4_joint_fk(geometry, q)` 输入四轴角和 mm 几何，返回未压缩笔尖 XYZ。`v4_joint_ik(geometry, tip, roll, q)` 在指定 Roll 时求四轴角，返回 `MOTION_OK`、`BAD_INPUT` 或 `UNREACHABLE`。`v4_pen_tilt(q)` 返回相对竖直向下的倾角。几何计算可在主机运行。 | 轴定义或机构模型变更时。尺寸数值在配置头改。 |
| **四轴协同与 PWM 映射** [接口](app/v4_coordination.h) · [实现](app/v4_coordination.c) | 先调用 `v4_path_model_init(&model)`，再用 `v4_path_solve(&model, tip, previous, move, pulse)`。输入目标 XYZ、上一指令帧和阶段，输出四轴 PWM。书写阶段选择 Roll，保持 Yaw 连续，S2/S3 补偿位置。`v4_path_angles()` 反解指令角。`v4_path_tip()` 的 XY 含接触修正，Z 为未压缩笔尖的模型高度。 | 改 Roll 搜索、关节取舍或接触补偿时。 |
| **Cartesian 规划** [接口](app/hover_plan.h) · [实现](app/hover_plan.c) | `hover_plan()` 接收完整手写记录或 `PresetData`，产出包含 Home、落笔、抬笔、转场和回 Home 的帧，以及状态、帧数和笔画数。固件使用 `hover_plan_poll()`，回调处理 B1 和 I²C。规划器由前台独占，依赖固定版本的 Ray 重采样器、预设和头文件。 | 改路径阶段、轨迹采样或帧容量策略时。 |
| **坐标转换和缩放** [`plan_xy()`、`build_replay()`](app/hover_plan.c) | 内部函数，由 `hover_plan()` 调用。先取 Ray 的 IK 前路径，再统一做 XY 缩放与居中，落笔与抬笔高度由纸面配置决定。 | 改方向或居中方式时。字体大小直接改缩放参数。 |
| **任务管理** [实现](app/motion_task.c) | Ray 协议调用 `motion_command()` 交接任务，主循环调用 `motion_task_service(poll)` 规划并发布帧，进度及错误写入 `g_motion`。常见拒绝包括 `MOTION_BUSY`、`BAD_TASK_STATE`、`BAD_PRESET_ID`。 | 改输入交接、状态或规划节奏时。 |
| **Replay / B1** [接口](app/replay.h) · [实现](app/replay.c) | `replay_init()` 求当前 Home 帧。`replay_reserve()` 后使用 `replay_staging()`，规划成功后 `replay_publish(count)`。`replay_service()` 处理按键和帧时钟。首次 B1 下发 Home；后续 B1 可取消未开始任务，书写中则触发回程。 | 改 B1、LD2、回放或缓冲区释放时序时。 |
| **PWM 驱动** [接口](app/servo_pwm.h) · [实现](app/servo_pwm.c) | `servo_pwm_init()` 配置定时器。`servo_pwm_take_frame_tick()` 在 TIM3 更新且两组计数器均处于前 4 ms 窗口时返回真。`servo_pwm_set_pose(joints, wrist_us)` 把前三轴和 S4 写入 CCR 预装载寄存器。底层信任调用方脉宽，正式运动走任务与回放入口。 | 改引脚、定时器或 PWM 时序时。 |
| **I²C 通信** [目标端](app/i2c_target.c) · [Ray 依赖](cmake/ray-core.cmake) | I²C1 负责字节收发与总线恢复。`wire_request()` 校验 64 字节消息（CRC16-CCITT-FALSE），转交任务层并填充应答。`wire_tick()` 检查接收超时。 | 改总线行为时。协议字段变更需和 Pi 端一起验证。 |
| **机械标定** [配置](app/v4_calibration_config.h) | 机械 profile 启动时读取尺寸、参考角、参考脉宽、带符号斜率和三组限位。PWM 已启用时，配置校验失败会阻止执行。 | 实测尺寸、舵机映射、安全窗、纸面或压力后。 |

### 场景 1 · 从 XYZ 求角度和 PWM

先求指定 Roll 的几何解，再调用正式轨迹求解器计算符合当前阶段约束的指令。正式求解器使用上一帧，并检查量化后的笔尖位置。Home 指令可用 `hover_home_frame()` 查询。

~~~c
#include "v4_coordination.h"

static MotionStatus check_target(void)
{
    V4PathModel model;
    float q[SERVO_AXES];
    ServoFrame pulse;
    const Tip target = {156.0f, 0.0f, 75.0f};

    MotionStatus status = v4_path_model_init(&model);
    if (status != MOTION_OK) return status;

    status = v4_joint_ik(&v4_mechanical_calibration.geometry, target, 0.0f, q);
    if (status != MOTION_OK) return status;

    status = v4_path_solve(&model, target, model.home_pulse, V4_MOVE_TRANSIT, pulse);
    if (status == MOTION_OK) v4_path_angles(&model, pulse, q);
    return status;
}
~~~

### 场景 2–4 · 规划手写、调用预设、检查工作限位

以下示例供主机测试或调试工具使用。缓冲区用静态数组，大小 40,000 B。固件任务层直接复用已有的回放缓冲区。

~~~c
#include "hover_plan.h"

static ServoFrame frames[REPLAY_FRAME_LIMIT];

static MotionStatus check_job(bool use_mit)
{
    static const StrokeRecord two_strokes[] = {
        {40, 40, 0}, {65, 45, 0}, {80, 47, 0},
        {100, 65, 1}, {120, 67, 1}, {140, 70, 1},
    };
    const PresetData *preset = NULL;
    unsigned count, strokes;
    if (use_mit && !preset_get(PRESET_MIT, &preset)) return BAD_PRESET_ID;

    MotionStatus status = hover_plan(
        use_mit ? NULL : two_strokes, use_mit ? 0U : 6U,
        preset, use_mit ? PRESET_MIT : 0U,
        frames, REPLAY_FRAME_LIMIT, &count, &strokes);
    if (status != MOTION_OK) return status;

    for (unsigned i = 0; i < count; ++i) {
        status = hover_return_check(frames[i], REPLAY_FRAME_LIMIT, NULL);
        if (status != MOTION_OK) return status;
    }
    return MOTION_OK;
}
~~~

`v4_path_pulse_valid(pulse, transition)` 可单查一帧。传 `false` 检查书写窗，`true` 检查转场窗；两者也查已配置的总安全窗。需要覆盖不同阶段、净空和容量时，运行完整规划及回程预检。PWM-off 配置中，待实测的零值窗口会跳过对应物理限位，编码范围和模型检查仍然执行。常见错误包括 `FULL`（容量不足）、`OUTSIDE`（输入超出规划区）、`UNREACHABLE`（几何不可达）、`PULSE_LIMIT`（脉宽越界）、`JOINT_LIMIT`（姿态、载荷、净空或书写阶段无有效候选）和 `TIP_ERROR`（笔尖误差）。

### 场景 5–6 · Home、抬落笔和中止回程

- **Pi 提交任务**。先发 `PING`。手写用 `START_HANDWRITING → WRITE_CHUNK → COMMIT_HANDWRITING`，最多 384 条记录。MIT 用 `SELECT_FLASH`，ID 为 10。提交后轮询 `GET_STATUS`，读取终态及所需结果后发 `ACK_RESULT`。`READ_ORIGINAL` 和 `READ_PREIK` 提供 Ray 协议的输入及采样预览。
- **回 Home**。按 B1，`replay_service()` 在有效帧窗口下发 Home。首次按键直接使用目标 PWM；实体起始角未知。启用输出后，首次按键前须确认起始姿态和路径安全。
- **抬笔与落笔**。正常流程由 `hover_plan()` 处理 `TRAVEL_UP → LOWER → DRAW → LIFT`。抬笔目标为纸面上方 5 mm，跨笔画使用 10 mm 转场净高。调试回程可调用 `hover_return_plan(current, frames, capacity, &count)`，输入当前指令帧，产出经过检查的抬笔、腕部回中和 Home 帧。`frames = NULL` 时只检查并返回所需帧数。书写中按 B1 走同一回程规划。规划失败时保留最后一条 PWM 指令，LD2 快闪并拒绝新任务。运行中止后的回程计时以实体测试为准。

| 预设 | HAPPY | ANGRY | THINKING | NANO | HARDWARE | ROBOT | UPENN | YALE | MIT |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| ID | 1 | 2 | 3 | 4 | 5 | 7 | 8 | 9 | 10 |

## D. 参数怎么改

下表中“配置头”指 [`app/v4_calibration_config.h`](app/v4_calibration_config.h)，数组按 S1–S4。机械尺寸、坐标和标定参考见 [ARM_MODEL.md](ARM_MODEL.md)，当前联调值以配置头和本页为准。

| 参数 | 当前值和单位 | 修改位置及作用 | 修改后验证 |
|---|---|---|---|
| `V4_BASE_TOP_MM`、`V4_BASE_TO_S1_MM`、`V4_S1_TO_S2_MM`、`V4_SHOULDER_*_MM` | 10 / 38 / 40 mm；肩高 88 mm；前后和侧向偏移名义 0 mm | 配置头。定义肩轴及底盘基准。 | 实测桌面到肩轴，复核 Home 和全路径净空。 |
| `V4_UPPER_ARM_MM`、`V4_FOREARM_MM`、`V4_WRIST_TO_CLAMP_MM`、`V4_PEN_LENGTH_MM` | 65 / 60 / 58 / 73 mm | 配置头。轴间、笔夹距离及未压缩笔长。 | FK/IK、实测 TCP 和悬空距离。 |
| `V4_MECHANICAL_HOME_RAD`、`V4_MEASURED_HOME_US`、`V4_HOME_FIT_TOLERANCE_US` | 0 / 17.12 / 60.55 / 0°；名义 PWM 1472/1486/1164/1450 µs，实体参数仍待核对；拟合容差 2 µs | 配置头。Home 角进入 FK，实测脉宽用于核对映射。 | 直角姿态、首次 B1、正常及中止回程。 |
| `V4_MEASURED_REF_ANGLE_RAD`、`V4_MEASURED_REF_US`、`V4_MEASURED_SLOPE_US_PER_RAD` | 参考角 rad、脉宽 µs、斜率 µs/rad，四轴待测。联调 S4 机械零位为 1450 µs。兼容 Roll 的实测斜率和装机 PWM 窗仍待确认。 | 配置头。编码为 `reference_us + slope × (q − reference_angle)`。 | 测各轴方向与多个角度点，核对 Home 脉宽。 |
| `V4_MEASURED_SAFE_*`、`V4_MEASURED_WORK_*`、`V4_MEASURED_TRANSIT_*` | 三组 low/high，单位 µs，均待测 | 配置头。安全窗覆盖书写和转场，转场窗覆盖书写窗与 Home。 | 单轴悬空行程、多轴净空、完整回程余量。 |
| `V4_WRITING_MM_PER_PIXEL`、`V4_WRITING_CENTER_X_MM` | 0.124959 mm/输入像素、156 mm | 配置头。统一三倍尺寸及前后居中。 | MIT 约 45 × 12.2 mm，手写比例、方向和全部预设。 |
| `V4_PAPER_Z_MM`、`V4_PEN_PRELOAD_MM`、`V4_PEN_LIFT_MM`、`V4_TRANSIT_CLEARANCE_MM` | 75 / 0 / 5 / 10 mm | 配置头。`draw_z = paper_z - preload`，`hover_z = paper_z + lift`，`transit_z = paper_z + clearance`。 | 测桌面基准、抬落笔、转场及接触力。负落笔 Z 表示虚拟未压缩笔尖位置。 |
| `V4_SPRING_STROKE_MM`、`V4_*_RADIUS_MM`、`V4_RIGID_EXTENSION_MM` | 有效弹簧行程及刚体外廓（mm），当前为待测占位 NaN | 配置头。限制轴向压缩，给连杆和笔夹做净空检查。 | 确认有效弹簧行程和笔夹净空，检查抬笔及 B1 回程。 |
| S1/S4 运动分配 | Yaw 变化代价 7.0，Roll 变化代价 8.0 | [`v4_path_solve()`](app/v4_coordination.c) 的 cost；其余项约束 Pitch 变化、Roll 偏离零位和笔倾角。 | 与固定腕做 A/B，比较 S1 行程、反向、笔尖误差和压力。 |
| `MOTIONSCRIBE_CONTACT_TILT_DEG`、`V4_LIFT_TILT_DEG`、`V4_TRANSIT_TILT_DEG`、`V4_WRIST_ROLL_CAP_DEG`、`V4_ROLL_SEARCH_STEP_DEG` | 25 / 30 / 35 / 12 / 3° | 配置头。依次为落笔与书写、抬笔、转场、Roll 上限，以及书写路点相对上一 Roll 的搜索步幅。 | 预设、回程、压力及 Roll 实际贡献。 |
| 书写速度规划 | 连续 DRAW 段按弧长前后向 Lookahead；Ray `stop` 点速度为零，最大速度 8 mm/s、加速度 16 mm/s²、单轴 10°/s。 | [`hover_plan.c`](app/hover_plan.c)；参数见 [`v4_motion_profile_config.h`](app/v4_motion_profile_config.h)。每 20 ms 采 Cartesian 目标并重算四轴 IK；保留原始 Ray 路径和 2 µs 每帧保护。 | 核对 TCP 量化误差、关节速度、转角减速和 5,000 帧容量。 |
| 非书写移动 | 其余段仍按最多 0.40 mm 和 2 µs/轴/帧约束插帧。 | [`move_tip()`、`append_frames()`](app/hover_plan.c)。 | 抬笔、转场、回 Home 和回程余量。 |
| `SERVO_PERIOD_US`、`REPLAY_FRAME_LIMIT` | 20,000 µs（50 Hz）；5,000 帧 | [PWM](app/servo_pwm.h) 和 [回放](app/replay.h) 头文件。 | 舵机周期兼容性、两定时器相位、帧吞吐和 RAM。 |

| 调整目标 | 从这里开始 |
|---|---|
| 字体更大 | 调 `V4_WRITING_MM_PER_PIXEL`，复查完整路径的限位余量。 |
| 写字更慢 | 降低 `MOTIONSCRIBE_DRAW_MAX_SPEED_MM_S` 或 `MOTIONSCRIBE_DRAW_MAX_ACCEL_MM_S2`，检查 5,000 帧容量。 |
| 抬笔更高 | 调 `V4_PEN_LIFT_MM`；长距离净空另看 `V4_TRANSIT_CLEARANCE_MM`，后者须不低于前者。 |
| S4 多参与 | 在已标定的 Roll 窗内调 `v4_path_solve()` 的 Yaw/Roll 相对代价，检查压力、倾角和反向次数。 |
| 减少笔尖压力 | 对齐实际纸面 Z 后降低 `V4_PEN_PRELOAD_MM`，复查接触、有效弹簧行程和线条连续性。 |
| 改 Home | 配对更新 `V4_MECHANICAL_HOME_RAD` 和实测 Home 脉宽。重新检查首次 B1 和所有回程。 |

## E. 构建、测试与运行

### 固件构建

需要 Git、CMake 3.25+、STM32Cube 的 Ninja、ARM GCC、STM32F4 Device Family Pack 和 CMSIS 依赖。[Ray 配置](cmake/ray-core.cmake) 从本地 Git 对象提取提交 `7760674fc3a4ceb524f68e0ce46f33820c9fb640` 的协议、规划器和预设。缺少对象时先运行 `git fetch origin ray`。工具链和 pack 目录可通过 `CUBE_BUNDLE_PATH` 和 `CMSIS_PACK_ROOT` 指定。

从仓库根目录运行。若 CMake 已在 PATH 上，可把 `& $cmake` 换成 `cmake`；安装了其他版本时，使用本机的实际路径。

~~~powershell
Set-Location FangDong/STM32F411RE_BareMetal
$cmake = Join-Path $env:LOCALAPPDATA 'stm32cube\bundles\cmake\4.4.0+st.1\bin\cmake.exe'

& $cmake --preset motionscribe-v4-mechanical-roll
& $cmake --build --preset motionscribe-v4-mechanical-roll
& $cmake --preset motionscribe-v4-mechanical-fixed
& $cmake --build --preset motionscribe-v4-mechanical-fixed
~~~

| 用途 | Configure / Build preset | ELF（相对本目录） |
|---|---|---|
| 正式四轴联调，PWM 默认开启 | `motionscribe-v4-mechanical-roll` | `build/motionscribe-v4-mechanical-roll/motionscribe_hover.elf` |
| 固定腕 A/B 对照，PWM 默认关闭 | `motionscribe-v4-mechanical-fixed` | `build/motionscribe-v4-mechanical-fixed/motionscribe_hover.elf` |
| 旧 Home 协同 Roll 预览，PWM 关闭 | `motionscribe-v4-compat-roll-preview` | `build/motionscribe-v4-compat-roll-preview/motionscribe_hover.elf` |
| 示波器测四路 PWM | `pwm-scope` | `build/pwm-scope/motionscribe_pwm_scope.elf` |
| S1/S2/S3 单轴行程工具 | `pwm-scope` / `pwm-travel` | `build/pwm-scope/motionscribe_pwm_travel_s{1,2,3}.elf` |

`motionscribe-v4-1472` 和 `motionscribe-v4-extended` 使用旧坐标和 Home，默认打开 PWM，供旧版兼容用途。`motionscribe-v4-transition-review` 是 PWM-off 的旧回程窗口审查配置。
`motionscribe-v4-compat-roll` 是显式 PWM-on 候选；当前 S4 斜率和安全行程未完整确认，配置头将其保持在编译保护内。先用 `motionscribe-v4-compat-roll-preview` 做 PWM-off 数值检查。

### 主机回归

在固件目录运行以下命令。启用正式 PWM-on 的软件约束进行主机验证，测试不会驱动舵机。

~~~powershell
$ctest = Join-Path (Split-Path $cmake) 'ctest.exe'
$out = 'build/host-phase2-3'
& $cmake -S tests/host -B $out -DMOTIONSCRIBE_PHASE2_MODE=3 -DMOTIONSCRIBE_TEST_PRODUCTION_LIMITS=ON -DMOTIONSCRIBE_COMPAT_ROLL=OFF
& $cmake --build $out --config Release
& $ctest --test-dir $out -C Release --output-on-failure
~~~

| 测试程序 | CTest 名称及覆盖范围 |
|---|---|
| [kinematics_test.c](tests/host/kinematics_test.c) | `v4_kinematics`。直角参考姿态、FK/IK 往返、S2/S3 角度变换、旧 PWM 基准和越界拒绝。 |
| [trajectory_test.c](tests/host/trajectory_test.c) | `v4_trajectory`。预设、手写及自定义样本的尺度、姿态、帧步长、容量和各帧中止回程。 |
| [protocol_test.c](tests/host/protocol_test.c) | `wire_protocol`。CRC、序列、分包、超时、忙状态、规划期间轮询和提交/确认。 |
| [replay_test.c](tests/host/replay_test.c) | 四项 `replay_state_machine*`。首次 B1、预排任务、重复回 Home、完成后接单、中止及回程失败。 |

### PWM 台架和 CubeIDE

~~~powershell
& $cmake --preset pwm-scope
& $cmake --build --preset pwm-scope
& $cmake --build --preset pwm-travel
~~~

示波器目标用 [pwm_scope_main.c](tests/bench/pwm_scope_main.c)。断开舵机信号线，长按 B1 至少 1 s 后松手可开四路，短按依次切到各单路及关闭。D9/S1、D6/S2、D5/S3、D3/S4 的台架脉宽为 **1460、1486、1164、1472 µs**，周期 20 ms。D10/PB6 保持低电平。以 Nucleo GND 为测量基准。

单轴目标用 [pwm_travel_main.c](tests/bench/pwm_travel_main.c)。支撑机械臂，只连接所选轴的信号，确认该轴起始姿态安全。长按 1–3 s 后松手可启用，已启用时切换方向。短按走 4 µs，按 1 µs/帧推进。长按至少 3 s 后松手停止输出，提前做好失去保持力的支撑。台架窗口用于限制命令，实体行程须测量。

未来烧录时，在现有 STM32CubeIDE workspace 打开本 CMake 工程。用 **Run → Debug Configurations → STM32 C/C++ Application**，在现有 ST-LINK/SWD 配置中选择对应 ELF，核对目标和镜像路径，再执行下载并查看校验输出。停在 `main()` 时按 **Resume**。初次通信验证保持舵机信号断开，Pi 先发 `PING`。I²C 用 D14/PB9（SDA）和 D15/PB8（SCL），地址 `0x42`，使用 3.3 V 上拉。Pi、Nucleo 和独立舵机电源共地。

**正式配置**。默认开启 PWM，首次 B1 后输出 Home 指令。上机前确认支撑、已知安全起始姿态、纸面位置及净空。CubeIDE 的 Main 程序路径和 Startup 下载列表均应指向正式四轴 ELF。

## F. 当前验证结果与联调配置

正式规则下九种预设、多笔画手写及 9 个零预压接触点通过。Host 验证了 19,655 个中止回程起点。MIT 为 ID 10，共 1,830 帧，最大书写 TCP 数值误差 0.280 mm，落笔阶段最大倾角 5.82°。测试结果是模型和 PWM 命令的数值结果。独立运动学测试受 Windows 应用控制拦截，轨迹测试内的 81 点运动学检查通过。

手写和预设共用三倍缩放、180°方向修正及 75 mm 纸面。DRAW 段按弧长做前后向 Lookahead，在停点之间按 20 ms 采样并重新求四轴 IK。轨迹规划成功后直接发布。逐起点回程检查在 Host 执行，MCU 只在 B1 中止时规划一次回程。

S1–S4 正式 PWM 窗口分别为 1294–1683、1309–2134、1137–1533 和 1317–1583 µs。Home 指令为 1472 / 1486 / 1164 / 1450 µs。

速度参数集中在 [v4_motion_profile_config.h](app/v4_motion_profile_config.h)，当前默认值为：

| 调整项 | 参数与默认值 |
|---|---|
| 书写速度 / 切向加速度 | MOTIONSCRIBE_DRAW_MAX_SPEED_MM_S = 8 mm/s；MOTIONSCRIBE_DRAW_MAX_ACCEL_MM_S2 = 16 mm/s² |
| 书写关节限速 | MOTIONSCRIBE_DRAW_MAX_JOINT_SPEED_DEG_S = 10°/s，同时受 PWM 步长上限约束 |
| 近纸落笔 | MOTIONSCRIBE_LANDING_SLOW_ZONE_MM = 1 mm；MOTIONSCRIBE_LANDING_MAX_MM_PER_FRAME = 0.20 mm/帧；MOTIONSCRIBE_LANDING_MAX_PWM_STEP_US = 1 µs/帧 |
| 空中落笔、抬笔、转场与回程 | MOTIONSCRIBE_TRANSIT_MAX_MM_PER_FRAME = 0.40 mm/帧；MOTIONSCRIBE_MAX_PWM_STEP_US = 2 µs/帧，DRAW 同样受 2 µs 上限约束 |

改速后重新检查 TCP 误差、PWM 步长、5000 帧容量和逐帧中止回程。每帧距离是插值限制，实际回放还可能受关节步长限制。近纸区一直保留慢速直到达到预压目标。

### PWM 启用前的实测项目

- **四轴映射与 Home**。核对当前参考姿态 (0°, 17.12°, 60.55°, 0°) 的四轴 PWM。每轴至少记录两组已知物理角和 PWM，核对方向，求带符号斜率并填参考点。S4 零位为 1450 µs，仍需核实装机斜率和可用行程；S2、S3 的外推数值留在 PWM-off 验证。
- **安全、书写和转场窗口**。装机小步测各轴两端，记录内部干涉或异常受力之前、留有余量的脉宽。按带笔的书写和抬笔姿态分别定工作窗、转场窗。转场窗须包含工作窗与 Home，两者都须在共同安全窗内。实测映射计算的 Home 与记录差值须不超过 2 µs。
- **装配和落笔**。实测从桌面到肩轴中心的高度、肩轴相对底部坐标轴的前后及侧向偏移、纸面 Z、上臂/前臂/笔夹的外包半径和刚性下伸量，以及弹簧从自由位置到硬止点前的有效行程。确认零预压下的实际接触，Home 无预压且刚性结构有净空。

参数统一写在 [v4_calibration_config.h](app/v4_calibration_config.h)。正式 PWM-on 构建已通过软件回归。实体确认顺序为悬空 Home、方向和短笔画、落纸、B1 中止与连续接单。

## G. 已知问题与排障

| 现象 | 已知情况或可能原因 | 去哪里看，怎么验证 |
|---|---|---|
| 新 Home 或路径超出旧软件窗 | 历史参考姿态在新模型中为 (150, 0, 104) mm。九预设正常及逐帧中止需求为 S1 1294–1683、S2 1486–2134、S3 1137–1533、S4 1317–1583 µs。旧 S2/S3 宽窗为 1375–1585、990–1315 µs。 | [配置](app/v4_calibration_config.h) 和 [映射](app/v4_coordination.c)。实测 S2/S3 的角度方向、零点和比例，核对实体 Home 后重算限位余量。860 和 2101 µs 均为外推。 |
| Home 静止抖动 | 静止时定时器重复同一个目标。供电下陷、PWM 实际波形、支撑、间隙和舵机保持响应均待区分。 | [PWM 驱动](app/servo_pwm.c)。在抖动轴插头相对本地 GND 同时测脉宽及电源，对比悬空和接触纸面。查同步时同时测 D6 和 D9。 |
| 笔不落纸、压得过深或笔迹偏移 | 纸面 Z、未压缩笔长、装配偏移、弹簧行程或 Roll 时的接触姿态可能有误差。 | [配置](app/v4_calibration_config.h) 和 [接触补偿](app/v4_coordination.c)。测纸面、自由笔尖、轴向压缩和实际接触力，先验短线和小方框，再验 MIT。 |
| 提交后等待久或 B1 回程迟缓 | 提交后运行四轴轨迹规划。B1 中止后生成一次回程。正式版本的板端耗时待实测。 | [任务](app/motion_task.c) / [回放](app/replay.c)。分别量提交到结果、B1 去抖后到首个回程 PWM 的时间，记录输入和帧数。 |
| `PING` 超时、`BUSY` 或规划报错 | 通信、协议状态和回放缓冲区分别影响结果。 | 查 SDA/SCL、电平和共地，查看 `g_i2c_report`、`g_motion` 和 `g_replay`。确认是否需要 `ACK_RESULT`、是否仍在执行，并区分容量、坐标、姿态及脉宽错误。 |

## H. 后续优先级

- **P0** · 实测四轴映射、Home 和安全行程，测纸面与弹簧。用实测参数跑完整回归，完成 PWM 启用检查，再验证悬空 Home、MIT 落纸和书写中 B1 回程。
- **P1** · 根据实体笔迹做固定腕与四轴 A/B，调整 S1/S4 分配、倾角和压力。根据示波器及实测轨迹定位抖动、速度和加速度问题。测量并优化规划与 B1 响应时间。
- **P2** · 根据校准记录完善采样工具。实测显示性能需要改进时再优化轨迹规划，并补充可区分限位、净空和容量的错误反馈。
