#include "replay.h"
#include "board.h"
#include "hover_plan.h"
#include "stm32f411xe.h"

typedef enum {
    REPLAY_UNARMED, REPLAY_SETTLING, REPLAY_READY, REPLAY_WRITING,
    REPLAY_RETURNING, REPLAY_FAULT
} ReplayState;

enum { WRIST_PARK_US = 1472U, PARK_SETTLE_MS = 600U, BUTTON_DEBOUNCE_MS = 25U };

// 单个缓冲区依次交给任务规划、回放或中止后的回程规划。
// reserved 表示规划方已占用；count 大于零表示完整轨迹等待或正在回放。
static ServoFrame frames[REPLAY_FRAME_LIMIT];
static ServoFrame park_pose;
static volatile struct {
    ReplayState state;
    unsigned count, frame;
    bool reserved;
} g_replay;
static uint32_t parked_at;

void replay_init(void)
{
    if (hover_park_frame(park_pose) != MOTION_OK) {
        g_replay.state = REPLAY_FAULT;
    }
}

bool replay_reserve(void)
{
    if (g_replay.reserved || g_replay.count != 0U) {
        return false;
    }
    if (g_replay.state != REPLAY_UNARMED && g_replay.state != REPLAY_SETTLING &&
        g_replay.state != REPLAY_READY) {
        return false;
    }
    g_replay.reserved = true;
    return true;
}

ServoFrame *replay_staging(void)
{
    return frames;
}

void replay_publish(unsigned count)
{
    __DMB();
    g_replay.count = count;
    g_replay.reserved = false;
}

void replay_cancel(void)
{
    g_replay.count = 0U;
    g_replay.reserved = false;
}

static bool button_just_pressed(uint32_t now)
{
    // 上电时若已按住 B1，先等稳定松开，再接受新的按下沿。
    static bool last_pressed = true, stable_pressed = true;
    static uint32_t changed_at;

    const bool pressed = board_button_pressed();
    if (pressed != last_pressed) {
        last_pressed = pressed;
        changed_at = now;
    }
    if (pressed == stable_pressed || now - changed_at < BUTTON_DEBOUNCE_MS) {
        return false;
    }
    stable_pressed = pressed;
    return pressed;
}

static void settle_at_park(uint32_t now)
{
    // 发送 Park 指令并计时。系统没有关节反馈，不能从这次调用确认实际位置。
    servo_pwm_set_pose(park_pose, WRIST_PARK_US);
    parked_at = now;
    g_replay.state = REPLAY_SETTLING;
}

static void abort_and_return(void)
{
    ServoFrame current;
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    // 先锁定回程状态，再取出最近下发的帧，避免接收中断抢占缓冲区。
    g_replay.state = REPLAY_RETURNING;
    for (unsigned joint = 0U; joint < ARM_JOINTS; ++joint) {
        current[joint] = frames[g_replay.frame][joint];
    }
    replay_cancel();
    g_replay.frame = 0U;
    __set_PRIMASK(irq_mask);

    // 先完成整条回程的校验。失败时保留最近 PWM 目标并进入故障状态。
    unsigned count;
    if (hover_return_plan(current, frames, REPLAY_FRAME_LIMIT, &count) != MOTION_OK) {
        g_replay.state = REPLAY_FAULT;
        return;
    }
    g_replay.count = count;
}

void replay_service(void)
{
    const uint32_t now = board_millis();
    if (button_just_pressed(now)) {
        if (g_replay.state == REPLAY_UNARMED) {
            settle_at_park(now);
        } else if (g_replay.state == REPLAY_WRITING) {
            abort_and_return();
        }
    }

    // 只有 Park 等待完成且整条路径已发布，才开始写字。
    const bool tick = servo_pwm_take_frame_tick();
    if (g_replay.state == REPLAY_SETTLING && now - parked_at >= PARK_SETTLE_MS) {
        g_replay.state = REPLAY_READY;
    }
    if (g_replay.state == REPLAY_READY && !g_replay.reserved && g_replay.count >= 2U) {
        g_replay.frame = 0U;
        g_replay.state = REPLAY_WRITING;
    }
    if ((g_replay.state == REPLAY_WRITING || g_replay.state == REPLAY_RETURNING) && tick) {
        const unsigned next = g_replay.frame + 1U;
        if (next == g_replay.count) {
            // 定时器已启用最后一帧 Park 脉宽。释放缓冲区并重新等待稳定。
            replay_cancel();
            settle_at_park(now);
        } else {
            servo_pwm_set_pose(frames[next], WRIST_PARK_US);
            g_replay.frame = next;
        }
    }

    const ReplayState state = g_replay.state;
    board_set_led(state == REPLAY_WRITING || state == REPLAY_RETURNING ||
                  ((state == REPLAY_READY || state == REPLAY_SETTLING) &&
                   (now / 400U) % 2U == 0U) ||
                  (state == REPLAY_FAULT && (now / 100U) % 2U == 0U));
}
