#include "hover_plan.h"
#include "i2c_protocol.h"
#include "preik_capture.h"
#include "v4_kinematics.h"
#include <math.h>

static const float hover_lift_mm = 3.0f;

typedef struct {
    Tip tip;
    uint8_t stroke, phase;
    bool stop;
} HoverPoint;

static HoverPoint points[PREIK_CAPACITY];
static size_t point_count, preview_count;
MotionStatus preik_capture_point(Tip tip, uint8_t stroke, Phase phase, bool stop)
{

    if (point_count == PREIK_CAPACITY) {
        return FULL;
    }
    if (!isfinite(tip.x) || !isfinite(tip.y) || !isfinite(tip.z)) {
        return BAD_INPUT;
    }
    points[point_count] = (HoverPoint){tip, stroke, phase, stop};

    ++point_count;
    return MOTION_OK;
}

static bool check_preview_capacity(Tip tip, uint8_t stroke, uint8_t flags)
{
    (void)tip;

    (void)flags;
    return ++preview_count <= TRACE_POINTS;
}

static MotionStatus plan_handwriting(const Model *model, const StrokeRecord *records,
                                     const Segments *segments,
                                     bool publish_preview)
{
    point_count = 0U;
    preview_count = 0U;
    Tip above = map_point(model, records[0]);
    above.z += model->lift_mm;
    for (size_t i = 0U; i < segments->count; ++i) {
        const size_t start = segments->offset[i];
        StageTimes times = {
            .observe = publish_preview ? wire_observe : check_preview_capacity,
            .stroke = (uint8_t)i
        };
        const MotionStatus status = plan_stroke(model, records + start,
            segments->offset[i + 1U] - start, above, NULL, NULL, &times);
        if (status != MOTION_OK) {
            return status;
        }
        above = points[point_count - 1U].tip;
    }
    return MOTION_OK;
}

static MotionStatus plan_xy(const StrokeRecord *records, size_t record_count,
                            const PresetData *preset, unsigned *strokes)
{
    point_count = 0U;
    if (preset != NULL) {
        Tip above = preset_tip(&reference_model, &preset_plane, preset->points[0]);
        above.z += reference_model.lift_mm;
        for (size_t stroke = 0U; stroke < preset->count; ++stroke) {
            const size_t first = preset->offset[stroke];
            const size_t count = preset->offset[stroke + 1U] - first;
            StageTimes times = {.stroke = (uint8_t)stroke};
            const MotionStatus status = plan_preset_stroke(&reference_model, &preset_plane,
                preset->points + first, count, above, NULL, NULL, &times);
            if (status != MOTION_OK) {
                return status;
            }
            above = points[point_count - 1U].tip;
        }
        *strokes = preset->count;
        return MOTION_OK;
    }

    Segments segments;
    MotionStatus status = segment_records(records, record_count, &segments);
    if (status != MOTION_OK) {
        return status;
    }
    // Check capacity before publishing any points to Ray's preview buffer.
    // Increase geometric sampling space only. The PWM interpolation is unchanged.
    Model sampling = reference_model;
    for (unsigned attempt = 0U; attempt < 3U; ++attempt) {
        status = plan_handwriting(&sampling, records, &segments, false);
        if (status == MOTION_OK) {
            status = plan_handwriting(&sampling, records, &segments, true);
            if (status == MOTION_OK) {
                *strokes = segments.count;
            }
            return status;
        }
        if (status != FULL) {
            return status;
        }
        sampling.spacing *= 2.0f;
    }
    return FULL;
}

typedef struct {
    ServoFrame *frames;
    unsigned count, capacity;
    Tip tip;
    V4Calibration calibration;
    const PulseLimits *limits;
} Replay;

static MotionStatus append_frames(Replay *replay, const uint16_t target[ARM_JOINTS],
                                  float distance, bool drawing)
{
    const uint16_t *previous = replay->frames[replay->count - 1U];
    /* Keep the 50 Hz servo cadence. Use smaller steps on the writing surface. */
    const float max_mm_per_frame = drawing ? 0.20f : 0.40f;
    const unsigned max_us_per_frame = drawing ? 1U : 2U;
    unsigned steps = (unsigned)ceilf(distance / max_mm_per_frame);
    int deltas[ARM_JOINTS];
    for (unsigned joint = 0U; joint < ARM_JOINTS; ++joint) {
        const int delta = (int)target[joint] - previous[joint];
        const unsigned change = (unsigned)(delta < 0 ? -delta : delta);
        const unsigned needed = (change + max_us_per_frame - 1U) / max_us_per_frame;
        if (needed > steps) {
            steps = needed;
        }
        deltas[joint] = delta;
    }
    if (steps > replay->capacity - replay->count) {
        return FULL;
    }
    for (unsigned frame = 1U; frame <= steps; ++frame) {
        for (unsigned joint = 0U; joint < ARM_JOINTS; ++joint) {
            replay->frames[replay->count][joint] =
                (uint16_t)(previous[joint] + deltas[joint] * (int)frame / (int)steps);
        }
        ++replay->count;
    }
    return MOTION_OK;
}

static MotionStatus move_tip(Replay *replay, Tip target, bool drawing)
{
    const Tip from = replay->tip;
    // Solve long approaches and transfers in Cartesian space. Interpolating
    // the servo angles over an entire transfer can bow away from the hover plane.
    const unsigned segments = (unsigned)ceilf(tip_distance(from, target));
    for (unsigned i = 1U; i <= segments; ++i) {
        const float t = (float)i / segments;
        const Tip waypoint = i == segments ? target : (Tip){
            from.x + (target.x - from.x) * t,
            from.y + (target.y - from.y) * t,
            from.z + (target.z - from.z) * t
        };
        uint16_t pulse[ARM_JOINTS];
        MotionStatus status = v4_tip_to_pwm(waypoint, &replay->calibration, replay->limits, pulse);
        if (status == MOTION_OK) {
            status = append_frames(replay, pulse, tip_distance(replay->tip, waypoint), drawing);
        }
        if (status != MOTION_OK) {
            return status;
        }
        replay->tip = waypoint;
    }
    return MOTION_OK;
}

static MotionStatus settle_tip(Replay *replay)
{
    // Allow the servos two PWM periods to settle at the end of a vertical move.
    const unsigned hold_frames = 2U;
    if (hold_frames > replay->capacity - replay->count) {
        return FULL;
    }
    const uint16_t *previous = replay->frames[replay->count - 1U];
    for (unsigned i = 0U; i < hold_frames; ++i) {
        for (unsigned joint = 0U; joint < ARM_JOINTS; ++joint) {
            replay->frames[replay->count][joint] = previous[joint];
        }
        ++replay->count;
    }
    return MOTION_OK;
}

static MotionStatus build_replay(uint8_t preset_id, ServoFrame *frames,
                                 unsigned capacity, unsigned *frame_count)
{
    if (point_count == 0U) {
        return BAD_INPUT;
    }
    Tip low = points[0].tip, high = points[0].tip;
    for (size_t i = 1U; i < point_count; ++i) {
        low.x = fminf(low.x, points[i].tip.x);
        low.y = fminf(low.y, points[i].tip.y);
        high.x = fmaxf(high.x, points[i].tip.x);
        high.y = fmaxf(high.y, points[i].tip.y);
    }
    const float span_x = high.x - low.x, span_y = high.y - low.y;
    // Preserve the aspect ratio within the bounded workspace at both Z levels.
    const bool wide_robot = preset_id == PRESET_ROBOT;
    if (wide_robot && span_x <= 0.0f) {
        return BAD_INPUT;
    }
    const float scale = wide_robot ? 100.0f / span_x :
        fminf(18.0f / fmaxf(span_x, 18.0f), 4.0f / fmaxf(span_y, 4.0f));
    const float center_x = wide_robot ? 144.0f : 149.0f;
    const float mid_x = (low.x + high.x) * 0.5f, mid_y = (low.y + high.y) * 0.5f;
    Replay replay = {.frames = frames, .count = 1U, .capacity = capacity, .tip = v4_hover_park,
                    .limits = wide_robot ? &v4_wide_hover_limits : &v4_hover_limits};
    MotionStatus status = v4_calibration_init(&replay.calibration);
    if (status != MOTION_OK) {
        return status;
    }
    status = v4_tip_to_pwm(v4_hover_park, &replay.calibration, replay.limits, replay.frames[0]);
    if (status != MOTION_OK) {
        return status;
    }
    Tip raised_park = v4_hover_park;
    raised_park.z += hover_lift_mm;
    status = move_tip(&replay, raised_park, false);
    for (size_t i = 0U; i < point_count && status == MOTION_OK; ++i) {
        const float lift = (points[i].tip.z - reference_model.paper_z) / reference_model.lift_mm;
        if (lift < -0.001f || lift > 1.001f) {
            return TIP_ERROR;
        }
        const float fraction = fminf(1.0f, fmaxf(0.0f, lift));
        // Ray's first captured knot is already on the lowering segment. Move
        // above that stroke's XY before following its first vertical command.
        Tip target = {center_x - scale * (points[i].tip.y - mid_y),
                      scale * (points[i].tip.x - mid_x), v4_hover_park.z + hover_lift_mm * fraction};
        if (i == 0U) {
            Tip above_first = target;
            above_first.z = raised_park.z;
            status = move_tip(&replay, above_first, false);
        }
        if (status == MOTION_OK) {
            status = move_tip(&replay, target, points[i].phase == DRAW);
        }
        if (status == MOTION_OK && points[i].stop &&
            (points[i].phase == LOWER || points[i].phase == LIFT)) {
            status = settle_tip(&replay);
        }
    }
    if (status == MOTION_OK) {
        status = move_tip(&replay, raised_park, false);
    }
    if (status == MOTION_OK) {
        status = move_tip(&replay, v4_hover_park, false);
    }
    if (status == MOTION_OK) {
        *frame_count = replay.count;
    }
    return status;
}

MotionStatus hover_park_frame(ServoFrame frame)
{
    V4Calibration calibration;
    MotionStatus status = v4_calibration_init(&calibration);
    return status == MOTION_OK
         ? v4_tip_to_pwm(v4_hover_park, &calibration, &v4_hover_limits, frame)
         : status;
}

MotionStatus hover_return_plan(const ServoFrame current, ServoFrame *frames,
                               unsigned capacity, unsigned *frame_count)
{
    *frame_count = 0U;
    if (capacity == 0U) {
        return FULL;
    }

    Replay replay = {.frames = frames, .count = 1U, .capacity = capacity,
                     .limits = &v4_wide_hover_limits};
    MotionStatus status = v4_calibration_init(&replay.calibration);
    if (status != MOTION_OK) {
        return status;
    }
    for (unsigned joint = 0U; joint < ARM_JOINTS; ++joint) {
        frames[0][joint] = current[joint];
    }
    replay.tip = v4_pwm_to_tip(current, &replay.calibration);
    Tip raised_park = v4_hover_park;
    raised_park.z = fmaxf(raised_park.z + hover_lift_mm, replay.tip.z);
    Tip raised_tip = replay.tip;
    raised_tip.z = raised_park.z;

    status = move_tip(&replay, raised_tip, false);
    if (status == MOTION_OK) {
        status = settle_tip(&replay);
    }
    if (status == MOTION_OK) {
        status = move_tip(&replay, raised_park, false);
    }
    if (status == MOTION_OK) {
        status = move_tip(&replay, v4_hover_park, false);
    }
    if (status == MOTION_OK) {
        *frame_count = replay.count;
    }
    return status;
}

MotionStatus hover_plan(const StrokeRecord *records, size_t record_count,
                        const PresetData *preset, uint8_t preset_id, ServoFrame *frames,
                        unsigned capacity, unsigned *frame_count, unsigned *strokes)
{
    if (!frames || capacity < 2U || !frame_count || !strokes) {
        return BAD_INPUT;
    }
    *frame_count = 0U;
    *strokes = 0U;
    if (!preset && (!records || !record_count)) {
        return BAD_INPUT;
    }
    const MotionStatus status = plan_xy(records, record_count, preset, strokes);
    return status == MOTION_OK ? build_replay(preset_id, frames, capacity, frame_count) : status;
}
