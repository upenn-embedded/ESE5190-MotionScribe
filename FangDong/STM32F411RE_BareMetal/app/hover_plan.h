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
// 直接从机械臂基坐标系的毫米坐标生成单笔轨迹，包含进场与回 Home。
MotionStatus hover_plan_cartesian_stroke(const Tip *points_mm, size_t point_count,
                                         ServoFrame *frames, unsigned capacity,
                                         unsigned *frame_count);
#endif
