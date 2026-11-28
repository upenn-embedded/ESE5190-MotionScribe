#ifndef MOTIONSCRIBE_HOVER_PLAN_H
#define MOTIONSCRIBE_HOVER_PLAN_H

#include "motion.h"
#include "preset_library.h"
#include "replay.h"

MotionStatus hover_park_frame(ServoFrame frame);
MotionStatus hover_return_plan(const ServoFrame current, ServoFrame *frames,
                               unsigned capacity, unsigned *frame_count);
MotionStatus hover_plan(const StrokeRecord *records, size_t record_count,
                        const PresetData *preset, uint8_t preset_id, ServoFrame *frames,
                        unsigned capacity, unsigned *frame_count, unsigned *strokes);
#endif
