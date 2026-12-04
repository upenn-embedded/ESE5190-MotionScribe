#include "hover_plan.h"
#include "i2c_protocol.h"
#include "preik_capture.h"
#include "v4_coordination.h"
#include "v4_calibration_config.h"
#include <math.h>
#include <string.h>

typedef struct {
    Tip tip;
    uint8_t stroke, phase;
    bool stop;
} HoverPoint;

// Ray 在调用期间写入 IK 前的采样点。共享工作区由主循环独占。
static HoverPoint points[PREIK_CAPACITY];
static size_t point_count, preview_count;
volatile HoverPulseLocation g_hover_pulse_location;
static MotionPoll sampling_poll;
MotionStatus preik_capture_point(Tip tip, uint8_t stroke, Phase phase, bool stop)
{
    if (point_count == PREIK_CAPACITY) {
        return FULL;
    }
    if (!isfinite(tip.x) || !isfinite(tip.y) || !isfinite(tip.z)) {
        return BAD_INPUT;
    }
    points[point_count++] = (HoverPoint){tip, stroke, phase, stop};
    if (sampling_poll != NULL && point_count % 16U == 0U && !sampling_poll()) {
        return BAD_TASK_STATE;
    }
    return MOTION_OK;
}

static bool check_preview_capacity(Tip tip, uint8_t stroke, uint8_t flags)
{
    (void)tip;
    (void)stroke;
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
    sampling.xx = preset_plane.mm_per_pixel;
    sampling.yy = -preset_plane.mm_per_pixel;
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
    MotionPoll poll;
    unsigned count, capacity;
    Tip tip;
    V4PathModel model;
    ServoFrame pulse;
} Replay;

static MotionStatus append_frames(Replay *replay, const ServoFrame target,
                                  float distance, bool drawing)
{
    const float max_mm_per_frame = drawing ? 0.20f : 0.40f;
    const unsigned max_us_per_frame = drawing ? 1U : 2U;
    unsigned steps = (unsigned)ceilf(distance / max_mm_per_frame);
    int deltas[SERVO_AXES];
    for (unsigned joint = 0U; joint < SERVO_AXES; ++joint) {
        const int delta = (int)target[joint] - replay->pulse[joint];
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
    if (!v4_path_segment_clear(&replay->model, replay->pulse, target)) {
        return JOINT_LIMIT;
    }
    const bool check_stroke = v4_path_spring_limit_configured();
    if (replay->frames != NULL || check_stroke) {
        for (unsigned frame = 1U; frame <= steps; ++frame) {
            ServoFrame sample;
            for (unsigned joint = 0U; joint < SERVO_AXES; ++joint) {
                sample[joint] =
                    (uint16_t)(replay->pulse[joint] + deltas[joint] * (int)frame / (int)steps);
            }
            if (check_stroke && !v4_path_frame_load_valid(&replay->model, sample)) {
                return JOINT_LIMIT;
            }
            if (replay->frames != NULL) {
                memcpy(replay->frames[replay->count + frame - 1U], sample, sizeof(ServoFrame));
            }
        }
    }
    replay->count += steps;
    memcpy(replay->pulse, target, sizeof(ServoFrame));
    return MOTION_OK;
}

static MotionStatus move_tip(Replay *replay, Tip target, V4Move move)
{
    const bool slow = move == V4_MOVE_DRAW ||
                      (move == V4_MOVE_LOWER && replay->model.surface.preload_mm > 0.0f);
    const Tip from = replay->tip;
    const unsigned segments = (unsigned)ceilf(tip_distance(from, target));
    for (unsigned i = 1U; i <= segments; ++i) {
        const float t = (float)i / segments;
        const Tip waypoint = i == segments ? target : (Tip){
            from.x + (target.x - from.x) * t,
            from.y + (target.y - from.y) * t,
            from.z + (target.z - from.z) * t
        };
        ServoFrame pulse;
        MotionStatus status = v4_path_solve(&replay->model, waypoint, replay->pulse,
                                            move, pulse);
        if (status == MOTION_OK) {
            status = append_frames(replay, pulse, tip_distance(replay->tip, waypoint), slow);
        }
        if (status != MOTION_OK) {
            if (status == PULSE_LIMIT) {
                g_hover_pulse_location = (HoverPulseLocation){waypoint, replay->count, move};
            }
            return status;
        }
        replay->tip = waypoint;
        if (replay->poll != NULL && !replay->poll()) {
            return BAD_TASK_STATE;
        }
    }
    return MOTION_OK;
}

static MotionStatus settle_tip(Replay *replay, unsigned hold_frames)
{
    if (hold_frames > replay->capacity - replay->count) {
        return FULL;
    }
    if (replay->frames != NULL) {
        for (unsigned i = 0U; i < hold_frames; ++i) {
            memcpy(replay->frames[replay->count + i], replay->pulse, sizeof(ServoFrame));
        }
    }
    replay->count += hold_frames;
    return MOTION_OK;
}

static MotionStatus raise_for_transit(Replay *replay)
{
    Tip lifted = replay->tip;
    lifted.z = fmaxf(lifted.z, replay->model.surface.transit_z_mm);
    return move_tip(replay, lifted, V4_MOVE_RETURN_LIFT);
}

static MotionStatus recenter_wrist(Replay *replay)
{
    if (replay->pulse[SERVO_WRIST] != replay->model.home_pulse[SERVO_WRIST]) {
        float q[SERVO_AXES];
        v4_path_angles(&replay->model, replay->pulse, q);
        const float roll = q[SERVO_WRIST];
        const unsigned samples = (unsigned)ceilf(fabsf(roll) / V4_RAD(1.0f));
        for (unsigned i = 1U; i <= samples; ++i) {
            ServoFrame pulse;
            const float angle = roll * (float)(samples - i) / samples;
            MotionStatus status = v4_path_solve_roll(&replay->model, replay->tip, angle, pulse);
            if (status == PULSE_LIMIT) {
                g_hover_pulse_location = (HoverPulseLocation){replay->tip, replay->count, V4_MOVE_TRANSIT};
            }
            if (status == MOTION_OK) {
                status = append_frames(replay, pulse, 0.0f, false);
            }
            if (status != MOTION_OK) {
                return status;
            }
            if (replay->poll != NULL && !replay->poll()) {
                return BAD_TASK_STATE;
            }
        }
    }

    return MOTION_OK;
}

static MotionStatus prepare_lowering(Replay *replay, Tip target)
{
    const V4Surface *surface = &replay->model.surface;
    if (replay->pulse[SERVO_WRIST] != replay->model.home_pulse[SERVO_WRIST]) {
        const Tip landing = {target.x, target.y, surface->draw_z_mm};
        ServoFrame pulse;
        // 先在空中验证保持当前 Roll 能落笔。必要时在转场高度回中。
        if (v4_path_solve(&replay->model, landing, replay->pulse, V4_MOVE_LOWER, pulse) != MOTION_OK) {
            MotionStatus status = raise_for_transit(replay);
            if (status == MOTION_OK) {
                status = recenter_wrist(replay);
            }
            if (status != MOTION_OK) {
                return status;
            }
        }
    }

    return move_tip(replay, (Tip){target.x, target.y, surface->hover_z_mm}, V4_MOVE_LOWER);
}

static MotionStatus finish_home(Replay *replay)
{
    MotionStatus status = raise_for_transit(replay);
    if (status == MOTION_OK) {
        status = recenter_wrist(replay);
    }
    if (status != MOTION_OK) {
        return status;
    }

    Tip above_home = replay->model.home;
    above_home.z = fmaxf(above_home.z, replay->model.surface.transit_z_mm);
    status = move_tip(replay, above_home, V4_MOVE_TRANSIT);
    if (status == MOTION_OK) {
        status = move_tip(replay, replay->model.home, V4_MOVE_TRANSIT);
    }
    return status == MOTION_OK ? append_frames(replay, replay->model.home_pulse, 0.0f, false)
                               : status;
}

static MotionStatus build_replay(ServoFrame *frames, unsigned capacity, unsigned *frame_count,
                                 MotionPoll poll)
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
    const float scale = V4_WRITING_MM_PER_PIXEL / preset_plane.mm_per_pixel;
    const float mid_x = (low.x + high.x) * 0.5f, mid_y = (low.y + high.y) * 0.5f;
    Replay replay = {.frames = frames, .poll = poll, .count = 1U, .capacity = capacity};
    MotionStatus status = v4_path_model_init(&replay.model);
    if (status != MOTION_OK) {
        return status;
    }
    replay.tip = replay.model.home;
    memcpy(replay.pulse, replay.model.home_pulse, sizeof(ServoFrame));
    memcpy(frames[0], replay.pulse, sizeof(ServoFrame));
    const V4Surface *surface = &replay.model.surface;
    status = raise_for_transit(&replay);
    Phase last_phase = TRAVEL_UP;
    for (size_t i = 0U; i < point_count && status == MOTION_OK; ++i) {
        const float lift = (points[i].tip.z - reference_model.paper_z) / reference_model.lift_mm;
        if (lift < -0.001f || lift > 1.001f) {
            return TIP_ERROR;
        }
        const float fraction = fminf(1.0f, fmaxf(0.0f, lift));
        const Phase phase = (Phase)points[i].phase;
        Tip target = {surface->writing_x_mm - scale * (points[i].tip.y - mid_y),
                      scale * (points[i].tip.x - mid_x),
                      surface->draw_z_mm + (surface->hover_z_mm - surface->draw_z_mm) * fraction};
        if (i == 0U) {
            Tip entry = target;
            entry.z = surface->transit_z_mm;
            status = move_tip(&replay, entry, V4_MOVE_TRANSIT);
        }
        V4Move move = V4_MOVE_HOVER;
        switch (phase) {
        case TRAVEL_UP:
            if (status == MOTION_OK && last_phase != TRAVEL_UP) {
                status = raise_for_transit(&replay);
            }
            target.z = surface->transit_z_mm;
            move = V4_MOVE_TRANSIT;
            break;
        case LOWER:
            if (status == MOTION_OK && last_phase != LOWER) {
                status = prepare_lowering(&replay, target);
            }
            move = V4_MOVE_LOWER;
            break;
        case DRAW:
            move = V4_MOVE_DRAW;
            break;
        case LIFT:
            move = V4_MOVE_LIFT;
            break;
        }
        if (status == MOTION_OK) {
            status = move_tip(&replay, target, move);
        }
        last_phase = phase;
        if (status == MOTION_OK && points[i].stop) {
            if (points[i].phase == DRAW) {
                status = settle_tip(&replay, 1U);
            } else if (points[i].phase == LOWER || points[i].phase == LIFT) {
                status = settle_tip(&replay, 2U);
            }
        }
    }
    if (status == MOTION_OK) {
        status = finish_home(&replay);
    }
    if (status == MOTION_OK) {
        *frame_count = replay.count;
    }
    return status;
}

MotionStatus hover_home_frame(ServoFrame frame)
{
    V4PathModel model;
    const MotionStatus status = v4_path_model_init(&model);
    if (status == MOTION_OK) {
        memcpy(frame, model.home_pulse, sizeof(ServoFrame));
    }
    return status;
}

static MotionStatus plan_return(const ServoFrame current, ServoFrame *frames,
                                unsigned capacity, unsigned *frame_count, MotionPoll poll)
{
    *frame_count = 0U;
    if (capacity == 0U) {
        return FULL;
    }

    Replay replay = {.frames = frames, .poll = poll, .count = 1U, .capacity = capacity};
    MotionStatus status = v4_path_model_init(&replay.model);
    if (status != MOTION_OK) {
        return status;
    }
    if (!v4_path_pulse_valid(current, true)) {
        return PULSE_LIMIT;
    }
    memcpy(replay.pulse, current, sizeof(ServoFrame));
    if (frames != NULL) {
        memcpy(frames[0], current, sizeof(ServoFrame));
    }
    // 从最后的指令估算接触 XY 和未压缩 Z，先释放载荷再横移。
    replay.tip = v4_path_tip(&replay.model, current);
    status = raise_for_transit(&replay);
    if (status == MOTION_OK) {
        status = settle_tip(&replay, 2U);
    }
    if (status == MOTION_OK) {
        status = finish_home(&replay);
    }
    if (status == MOTION_OK) {
        *frame_count = replay.count;
    }
    return status;
}

MotionStatus hover_return_plan(const ServoFrame current, ServoFrame *frames,
                               unsigned capacity, unsigned *frame_count)
{
    return plan_return(current, frames, capacity, frame_count, NULL);
}

MotionStatus hover_return_check(const ServoFrame current, unsigned capacity, MotionPoll poll)
{
    unsigned frame_count;
    return plan_return(current, NULL, capacity, &frame_count, poll);
}

MotionStatus hover_plan_poll(const StrokeRecord *records, size_t record_count,
                             const PresetData *preset, ServoFrame *frames, unsigned capacity,
                             unsigned *frame_count, unsigned *strokes, MotionPoll poll)
{
    if (!frames || capacity < 2U || !frame_count || !strokes) {
        return BAD_INPUT;
    }
    *frame_count = 0U;
    *strokes = 0U;
    g_v4_pulse_rejection = (V4PulseRejection){0};
    g_hover_pulse_location = (HoverPulseLocation){.phase = -1};
    if (!preset && (!records || !record_count)) {
        return BAD_INPUT;
    }
    sampling_poll = poll;
    const MotionStatus status = plan_xy(records, record_count, preset, strokes);
    sampling_poll = NULL;
    return status == MOTION_OK ? build_replay(frames, capacity, frame_count, poll) : status;
}

MotionStatus hover_plan(const StrokeRecord *records, size_t record_count,
                        const PresetData *preset, uint8_t preset_id, ServoFrame *frames,
                        unsigned capacity, unsigned *frame_count, unsigned *strokes)
{
    (void)preset_id;
    return hover_plan_poll(records, record_count, preset, frames, capacity, frame_count,
                           strokes, NULL);
}
