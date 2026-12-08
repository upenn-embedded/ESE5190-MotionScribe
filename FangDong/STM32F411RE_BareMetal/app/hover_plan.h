#ifndef MOTIONSCRIBE_HOVER_PLAN_H
#define MOTIONSCRIBE_HOVER_PLAN_H

#include "motion.h"
#include "motion_task.h"
#include "preset_library.h"
#include "replay.h"

// 只计算轨迹。输入坐标的转换和限位在这里完成，实际 PWM 由 replay 控制。
typedef struct {
    Tip target;
    unsigned next_frame;
    int phase; // V4Move, or -1 for Home initialization.
} HoverPulseLocation;
#ifdef MOTIONSCRIBE_HOST_PHASE_TRACE
enum { HOVER_TRACE_HOME = LIFT + 1 };
extern void (*hover_trace_frames)(unsigned first, unsigned end, unsigned phase);
extern void (*hover_trace_draw_target)(unsigned frame, Tip target);
#endif
extern volatile HoverPulseLocation g_hover_pulse_location;
MotionStatus hover_home_frame(ServoFrame frame);
// frames 为 NULL 时仅检查可达性、工作限位和所需帧数，不写回放缓冲区。
MotionStatus hover_return_plan(const ServoFrame current, ServoFrame *frames,
                               unsigned capacity, unsigned *frame_count);
// Poll 维护外围状态，取消时返回 false，不得重入规划。检查不写回放缓冲区。
MotionStatus hover_return_check(const ServoFrame current, unsigned capacity, MotionPoll poll);
MotionStatus hover_plan_poll(const StrokeRecord *records, size_t record_count,
                             const PresetData *preset, ServoFrame *frames, unsigned capacity,
                             unsigned *frame_count, unsigned *strokes, MotionPoll poll);
// Maximum nominal FK-to-sampled-Cartesian error from the last successful plan.
float hover_plan_max_draw_tcp_error_mm(void);
// 主循环独占调用。用 preset 或手写 records 作为输入，成功后才能发布帧。
MotionStatus hover_plan(const StrokeRecord *records, size_t record_count,
                        const PresetData *preset, uint8_t preset_id, ServoFrame *frames,
                        unsigned capacity, unsigned *frame_count, unsigned *strokes);
#endif
