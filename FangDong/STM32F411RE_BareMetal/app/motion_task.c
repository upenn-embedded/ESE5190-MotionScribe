#include "motion_task.h"
#include "hover_plan.h"
#include "motion_board.h"
#include "replay.h"
#include "wire_task_data.h"
#include "stm32f411xe.h"
#include <string.h>

volatile MotionReport g_motion;
static volatile MotionStatus g_last_planning_error;
// task 是通信侧的接收/规划状态。机械臂的执行状态由 replay.c 管理。
static volatile MotionTaskState task;
static const StrokeRecord *records;
static const PresetData *preset;
static size_t record_count;
static unsigned staged_frames, staged_strokes, checked_frames;
static bool cancel_requested;

bool motion_task_cancel_requested(void)
{
    return cancel_requested;
}

// The planner has released all borrowed input before this is called.
static void discard_pending_task(void)
{
    if (task != TASK_ERROR) {
        replay_cancel();
    }
    wire_discard_task_data();
    records = NULL;
    preset = NULL;
    record_count = 0U;
    staged_frames = 0U;
    g_motion = (MotionReport){0};
    cancel_requested = false;
    __DMB();
    task = TASK_IDLE;
}

void motion_task_cancel_pending(bool queued)
{
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    if (task == TASK_PLANNING) {
        // Keep the buffer reserved until the foreground planner unwinds.
        cancel_requested = true;
    } else if (queued || task == TASK_RECEIVING || task == TASK_ERROR) {
        discard_pending_task();
    }
    __set_PRIMASK(irq_mask);
}

// I²C 中断通过 wire_request() 分发命令；主循环只在提交成功后开始规划。
MotionTaskState motion_task_state(void)
{
    return task;
}

MotionStatus motion_command(MotionCommand command, uint8_t id, const StrokeRecord *input,
                            size_t count)
{
    switch (command) {
    case HANDWRITE_BEGIN:
        if (task != TASK_IDLE || !replay_reserve()) {
            return MOTION_BUSY;
        }
        records = NULL;
        preset = NULL;
        record_count = count;
        g_motion = (MotionReport){.records = count};
        task = TASK_RECEIVING;
        return MOTION_OK;
    case HANDWRITE_COMMIT:
        if (task != TASK_RECEIVING || !input || count != record_count) {
            return BAD_TASK_STATE;
        }
        // 先交接完整输入，再发布 TASK_PLANNING。规划结束前协议层不能覆写它。
        records = input;
        __DMB();
        task = TASK_PLANNING;
        return MOTION_OK;
    case HANDWRITE_CANCEL:
        if (task != TASK_RECEIVING) {
            return BAD_TASK_STATE;
        }
        replay_cancel();
        task = TASK_IDLE;
        return MOTION_OK;
    case TASK_ACK:
        // Pi 确认已读规划结果。此操作不释放仍在排队或执行的轨迹。
        if (task != TASK_COMPLETED && task != TASK_ERROR) {
            return BAD_TASK_STATE;
        }
        g_motion.status = MOTION_OK;
        task = TASK_IDLE;
        return MOTION_OK;
    case SELECT_PRESET: {
        const PresetData *selected;
        if (!preset_get(id, &selected)) {
            return BAD_PRESET_ID;
        }
        if (task != TASK_IDLE || !replay_reserve()) {
            return MOTION_BUSY;
        }
        records = NULL;
        preset = selected;
        record_count = selected->total;
        g_motion = (MotionReport){.records = selected->total};
        __DMB();
        task = TASK_PLANNING;
        return MOTION_OK;
    }
    }
    return BAD_INPUT;
}

static void finish_planning(MotionStatus status)
{
    // 耗时的路径计算在临界区外完成。轨迹发布和状态更新一起提交。
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    if (cancel_requested) {
        discard_pending_task();
        __set_PRIMASK(irq_mask);
        return;
    }
    if (status == MOTION_OK) {
        replay_publish(staged_frames);
        g_motion.frames = staged_frames;
        g_motion.strokes = staged_strokes;
    } else {
        // 失败时丢弃部分帧并释放预留，等 Pi 确认错误后再接受新任务。
        g_last_planning_error = status;
        replay_cancel();
    }
    staged_frames = 0U;
    g_motion.status = status;
    g_motion.done = 1U;
    __DMB();
    task = status == MOTION_OK ? TASK_COMPLETED : TASK_ERROR;
    __set_PRIMASK(irq_mask);
}

void motion_task_service(MotionPoll poll)
{
    if (task != TASK_PLANNING) {
        return;
    }
    __DMB();
    if (cancel_requested) {
        finish_planning(BAD_TASK_STATE);
        return;
    }

    ServoFrame *frames = replay_staging();
    if (staged_frames == 0U) {
        const MotionStatus status = hover_plan_poll(records, record_count, preset, frames,
                                                    REPLAY_FRAME_LIMIT, &staged_frames,
                                                    &staged_strokes, poll);
        if (status != MOTION_OK || cancel_requested) {
            finish_planning(status);
            return;
        }
        checked_frames = 0U;
    }

    // 按批检查每个可能的中止起点，期间保留缓冲区所有权，让前台继续处理 B1 和 I²C。
    for (unsigned i = 0U; i < 8U && checked_frames < staged_frames; ++i, ++checked_frames) {
        const unsigned frame = checked_frames;
        if (frame != 0U && memcmp(frames[frame], frames[frame - 1U], sizeof(ServoFrame)) == 0) {
            continue;
        }
        const MotionStatus status = hover_return_check(frames[frame], REPLAY_FRAME_LIMIT, poll);
        if (status != MOTION_OK) {
            finish_planning(status);
            return;
        }
    }

    if (checked_frames == staged_frames) {
        finish_planning(MOTION_OK);
    }
}
