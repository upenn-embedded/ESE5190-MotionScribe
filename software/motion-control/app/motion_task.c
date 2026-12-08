#include "motion_task.h"
#include "hover_plan.h"
#include "board.h"
#include "motion_board.h"
#include "replay.h"
#include "wire_task_data.h"
#include "stm32f411xe.h"

volatile MotionReport g_motion;
static volatile MotionStatus g_last_planning_error;
/* Board-clock markers for start-to-publication diagnostics, in milliseconds. */
static volatile struct {
    uint32_t received_begin, planning_begin, frames_ready, finished;
    unsigned published_frames;
} g_motion_timing;

static void begin_timing(void)
{
    g_motion_timing.received_begin = board_millis();
    g_motion_timing.planning_begin = 0U;
    g_motion_timing.frames_ready = 0U;
    g_motion_timing.finished = 0U;
    g_motion_timing.published_frames = 0U;
}
// task 是通信侧的接收/规划状态。机械臂的执行状态由 replay.c 管理。
static volatile MotionTaskState task;
static const StrokeRecord *records;
static const PresetData *preset;
static size_t record_count;
static unsigned staged_frames, staged_strokes;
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
        begin_timing();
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
        g_motion_timing.planning_begin = board_millis();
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
        begin_timing();
        g_motion = (MotionReport){.records = selected->total};
        __DMB();
        g_motion_timing.planning_begin = board_millis();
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
        g_motion_timing.published_frames = staged_frames;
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
    g_motion_timing.finished = board_millis();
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
    const MotionStatus status = hover_plan_poll(records, record_count, preset, frames,
                                                REPLAY_FRAME_LIMIT, &staged_frames,
                                                &staged_strokes, poll);
    if (status == MOTION_OK) {
        g_motion_timing.frames_ready = board_millis();
    }
    // B1 plans one return from the last commanded frame when pressed.
    finish_planning(status);
}
