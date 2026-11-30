#include "motion_task.h"
#include "hover_plan.h"
#include "motion_board.h"
#include "replay.h"
#include "stm32f411xe.h"

volatile MotionReport g_motion;
static volatile MotionStatus g_last_planning_error;
// task 是通信侧的接收/规划状态。机械臂的执行状态由 replay.c 管理。
static volatile MotionTaskState task;
static const StrokeRecord *records;
static const PresetData *preset;
static uint8_t preset_id;
static size_t record_count;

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
        preset_id = 0U;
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
        preset_id = id;
        record_count = selected->total;
        g_motion = (MotionReport){.records = selected->total};
        __DMB();
        task = TASK_PLANNING;
        return MOTION_OK;
    }
    }
    return BAD_INPUT;
}

void motion_task_service(void)
{
    if (task != TASK_PLANNING) {
        return;
    }
    __DMB();
    unsigned frames = 0U, strokes = 0U;
    const MotionStatus status = hover_plan(records, record_count, preset, preset_id,
                                            replay_staging(), REPLAY_FRAME_LIMIT,
                                            &frames, &strokes);
    // 耗时的路径计算在临界区外完成。轨迹发布和状态更新一起提交。
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    if (status == MOTION_OK) {
        replay_publish(frames);
        g_motion.frames = frames;
        g_motion.strokes = strokes;
    } else {
        // 失败时丢弃部分帧并释放预留，等 Pi 确认错误后再接受新任务。
        g_last_planning_error = status;
        replay_cancel();
    }
    g_motion.status = status;
    g_motion.done = 1U;
    __DMB();
    task = status == MOTION_OK ? TASK_COMPLETED : TASK_ERROR;
    __set_PRIMASK(irq_mask);
}
