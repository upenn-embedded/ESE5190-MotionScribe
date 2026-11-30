#ifndef MOTIONSCRIBE_HOVER_PLAN_H
#define MOTIONSCRIBE_HOVER_PLAN_H

#include "motion.h"
#include "preset_library.h"
#include "replay.h"

// 只计算轨迹。输入坐标的转换和限位在这里完成，实际 PWM 由 replay 控制。
MotionStatus hover_home_frame(ServoFrame frame);
MotionStatus hover_return_plan(const ServoFrame current, ServoFrame *frames,
                               unsigned capacity, unsigned *frame_count);
// 主循环独占调用。用 preset 或手写 records 作为输入，成功后才能发布帧。
MotionStatus hover_plan(const StrokeRecord *records, size_t record_count,
                        const PresetData *preset, uint8_t preset_id, ServoFrame *frames,
                        unsigned capacity, unsigned *frame_count, unsigned *strokes);
#endif
