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

// Ray 在调用期间写入 IK 前的采样点。共享工作区由主循环独占。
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
    points[point_count++] = (HoverPoint){tip, stroke, phase, stop};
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
    // 先试算预览容量，成功后再提交采样点。重试只增大几何采样间距，PWM 插值规则不变。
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
    // PWM 频率固定为 50 Hz。书写时限制更小的位移和脉宽增量。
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
    // 长距离空移先沿笛卡尔直线细分，再逐点做 IK，减少关节直插造成的高度偏差。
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

static MotionStatus hold_tip(Replay *replay, unsigned hold_frames)
{
    // 重复当前 PWM 目标，给舵机留出稳定时间。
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
    // 保持输入图形宽高比。普通轨迹和宽幅预设各用自己的工作区限位。
    const bool wide_robot = preset_id == PRESET_ROBOT;
    if (wide_robot && span_x <= 0.0f) {
        return BAD_INPUT;
    }
    const float scale = wide_robot ? 100.0f / span_x :
        fminf(18.0f / fmaxf(span_x, 18.0f), 4.0f / fmaxf(span_y, 4.0f));
    const float center_x = wide_robot ? 144.0f : 149.0f;
    const float mid_x = (low.x + high.x) * 0.5f, mid_y = (low.y + high.y) * 0.5f;
    Replay replay = {.frames = frames, .count = 1U, .capacity = capacity, .tip = v4_home_tip,
                    .limits = wide_robot ? &v4_wide_hover_limits : &v4_hover_limits};
    MotionStatus status = v4_calibration_init(&replay.calibration);
    if (status != MOTION_OK) {
        return status;
    }
    status = v4_tip_to_pwm(v4_home_tip, &replay.calibration, replay.limits, replay.frames[0]);
    if (status != MOTION_OK) {
        return status;
    }
    Tip raised_home = v4_home_tip;
    raised_home.z += hover_lift_mm;
    status = move_tip(&replay, raised_home, false);
    for (size_t i = 0U; i < point_count && status == MOTION_OK; ++i) {
        const float lift = (points[i].tip.z - reference_model.paper_z) / reference_model.lift_mm;
        if (lift < -0.001f || lift > 1.001f) {
            return TIP_ERROR;
        }
        const float fraction = fminf(1.0f, fmaxf(0.0f, lift));
        // Ray 的第一个采样点可能已在降笔段。先空移到首笔正上方，再按轨迹降笔。
        Tip target = {center_x - scale * (points[i].tip.y - mid_y),
                      scale * (points[i].tip.x - mid_x), v4_home_tip.z + hover_lift_mm * fraction};
        if (i == 0U) {
            Tip above_first = target;
            above_first.z = raised_home.z;
            status = move_tip(&replay, above_first, false);
        }
        if (status == MOTION_OK) {
            status = move_tip(&replay, target, points[i].phase == DRAW);
        }
        if (status == MOTION_OK && points[i].stop &&
            (points[i].phase == LOWER || points[i].phase == LIFT)) {
            status = hold_tip(&replay, 2U);
        }
    }
    if (status == MOTION_OK) {
        status = move_tip(&replay, raised_home, false);
    }
    if (status == MOTION_OK) {
        status = move_tip(&replay, v4_home_tip, false);
    }
    if (status == MOTION_OK) {
        *frame_count = replay.count;
    }
    return status;
}

MotionStatus hover_home_frame(ServoFrame frame)
{
    V4Calibration calibration;
    MotionStatus status = v4_calibration_init(&calibration);
    return status == MOTION_OK
         ? v4_tip_to_pwm(v4_home_tip, &calibration, &v4_hover_limits, frame)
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
    // 由最近下发的 PWM 估算当前笔尖。先抬到移动高度，再横移到 Home 正上方。
    replay.tip = v4_pwm_to_tip(current, &replay.calibration);
    Tip raised_home = v4_home_tip;
    raised_home.z = fmaxf(raised_home.z + hover_lift_mm, replay.tip.z);
    Tip raised_tip = replay.tip;
    raised_tip.z = raised_home.z;

    status = move_tip(&replay, raised_tip, false);
    if (status == MOTION_OK) {
        status = hold_tip(&replay, 2U);
    }
    if (status == MOTION_OK) {
        status = move_tip(&replay, raised_home, false);
    }
    if (status == MOTION_OK) {
        status = move_tip(&replay, v4_home_tip, false);
    }
    if (status == MOTION_OK) {
        *frame_count = replay.count;
    }
    return status;
}

MotionStatus hover_plan_cartesian_stroke(const Tip *points_mm, size_t point_count,
                                         ServoFrame *frames, unsigned capacity,
                                         unsigned *frame_count)
{
    if (!frame_count) {
        return BAD_INPUT;
    }
    *frame_count = 0U;
    if (!points_mm || point_count < 2U || !frames || capacity < 2U) {
        return BAD_INPUT;
    }

    Replay replay = {
        .frames = frames, .count = 1U, .capacity = capacity,
        .tip = v4_home_tip, .limits = &v4_wide_hover_limits
    };
    MotionStatus status = v4_calibration_init(&replay.calibration);
    if (status != MOTION_OK) {
        return status;
    }
    for (size_t i = 0U; i < point_count; ++i) {
        uint16_t checked[ARM_JOINTS];
        status = v4_tip_to_pwm(points_mm[i], &replay.calibration, replay.limits, checked);
        if (status != MOTION_OK) {
            return status;
        }
    }
    status = v4_tip_to_pwm(v4_home_tip, &replay.calibration, replay.limits, frames[0]);
    if (status != MOTION_OK) {
        return status;
    }

    // 沿用正式回放的限位、插补和抬笔高度，直接给出机械臂坐标系中的毫米坐标。
    Tip raised_home = v4_home_tip;
    raised_home.z += hover_lift_mm;
    Tip above = points_mm[0];
    above.z += hover_lift_mm;
    status = move_tip(&replay, raised_home, false);
    if (status == MOTION_OK) {
        status = move_tip(&replay, above, false);
    }
    if (status == MOTION_OK) {
        status = move_tip(&replay, points_mm[0], false);
    }
    for (size_t i = 1U; i < point_count && status == MOTION_OK; ++i) {
        status = hold_tip(&replay, 15U); // 300 ms 停留，便于记录角点。
        if (status == MOTION_OK) {
            status = move_tip(&replay, points_mm[i], true);
        }
    }
    if (status == MOTION_OK) {
        status = hold_tip(&replay, 15U);
    }
    if (status == MOTION_OK) {
        above = points_mm[point_count - 1U];
        above.z += hover_lift_mm;
        status = move_tip(&replay, above, false);
    }
    if (status == MOTION_OK) {
        status = move_tip(&replay, raised_home, false);
    }
    if (status == MOTION_OK) {
        status = move_tip(&replay, v4_home_tip, false);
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
