#include "replay.h"
#include "board.h"
#include "hover_plan.h"
#include "motion_task.h"
#include "stm32f411xe.h"

typedef enum {
    REPLAY_UNARMED, REPLAY_HOMING, REPLAY_SETTLING, REPLAY_READY,
    REPLAY_WRITING, REPLAY_RETURNING, REPLAY_FAULT
} ReplayState;

enum { HOME_SETTLE_MS = 600U, BUTTON_DEBOUNCE_MS = 25U };

// 单个缓冲区依次交给任务规划、回放或中止后的回程规划。
// reserved 表示规划方已占用；count 大于零表示完整轨迹等待或正在回放。
static ServoFrame frames[REPLAY_FRAME_LIMIT];
static ServoFrame home_frame;
static volatile struct {
    ReplayState state;
    unsigned count, frame;
    bool reserved;
} g_replay;
static uint32_t home_latched_at;
static bool home_frame_queued;

void replay_init(void)
{
    if (hover_home_frame(home_frame) != MOTION_OK) {
        g_replay.state = REPLAY_FAULT;
    }
}

bool replay_reserve(void)
{
    if (g_replay.reserved || g_replay.count != 0U) {
        return false;
    }
    if (g_replay.state != REPLAY_UNARMED && g_replay.state != REPLAY_HOMING &&
        g_replay.state != REPLAY_SETTLING && g_replay.state != REPLAY_READY) {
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

static void request_home(void)
{
    home_frame_queued = false;
    g_replay.state = REPLAY_HOMING;
}

static void settle_home(uint32_t now)
{
    home_latched_at = now;
    g_replay.state = REPLAY_SETTLING;
}

static void abort_and_return(void)
{
    ServoFrame current;
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    // 先锁定回程状态，再取出最近下发的帧，避免接收中断抢占缓冲区。
    g_replay.state = REPLAY_RETURNING;
    for (unsigned joint = 0U; joint < SERVO_AXES; ++joint) {
        current[joint] = frames[g_replay.frame][joint];
    }
    motion_task_cancel_pending(true);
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
        switch (g_replay.state) {
        case REPLAY_UNARMED:
            motion_task_cancel_pending(false);
            request_home();
            break;
        case REPLAY_HOMING:
        case REPLAY_SETTLING:
        case REPLAY_READY:
            // Home 已命令。清理尚未开始的任务，避免重发 Home。
            motion_task_cancel_pending(g_replay.count != 0U);
            break;
        case REPLAY_WRITING:
            abort_and_return();
            break;
        case REPLAY_RETURNING:
        case REPLAY_FAULT:
            // 回程已在执行。故障时保持上一次输出，等待排查。
            break;
        }
    }

    const bool tick = servo_pwm_take_frame_tick();
    if (g_replay.state == REPLAY_HOMING && tick) {
        if (home_frame_queued) {
            settle_home(now);
        } else {
            // 没有位置反馈。首次 Home 仍需要从已知安全姿态启用。
            servo_pwm_set_pose(home_frame, home_frame[SERVO_WRIST]);
            home_frame_queued = true;
        }
    }

    // 等 Home 已锁存并稳定、整条路径已校验发布，再开始书写。
    if (g_replay.state == REPLAY_SETTLING && now - home_latched_at >= HOME_SETTLE_MS) {
        g_replay.state = REPLAY_READY;
    }
    if (g_replay.state == REPLAY_READY && !g_replay.reserved && g_replay.count >= 2U) {
        g_replay.frame = 0U;
        g_replay.state = REPLAY_WRITING;
    }
    if ((g_replay.state == REPLAY_WRITING || g_replay.state == REPLAY_RETURNING) && tick) {
        const unsigned next = g_replay.frame + 1U;
        if (next == g_replay.count) {
            // 定时器已启用最后一帧 Home 脉宽。释放缓冲区并重新等待稳定。
            replay_cancel();
            settle_home(now);
        } else {
            servo_pwm_set_pose(frames[next], frames[next][SERVO_WRIST]);
            g_replay.frame = next;
        }
    }

    const ReplayState state = g_replay.state;
    board_set_led(state == REPLAY_WRITING || state == REPLAY_RETURNING ||
                  ((state == REPLAY_HOMING || state == REPLAY_READY || state == REPLAY_SETTLING) &&
                   (now / 400U) % 2U == 0U) ||
                  (state == REPLAY_FAULT && (now / 100U) % 2U == 0U));
}
