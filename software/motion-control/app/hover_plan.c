#include "hover_plan.h"
#include "i2c_protocol.h"
#include "preik_capture.h"
#include "v4_coordination.h"
#include "v4_calibration_config.h"
#include "v4_motion_profile_config.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum { HOVER_PHASE_MASK = 0x07U, HOVER_STOP_FLAG = 0x80U };

typedef struct {
    Tip tip;
    uint16_t speed_q8_8;
    uint8_t stroke, phase_flags;
} HoverPoint;

// Ray 在调用期间写入 IK 前的采样点。共享工作区由主循环独占。
static HoverPoint points[PREIK_CAPACITY];
static size_t point_count, preview_count;
volatile HoverPulseLocation g_hover_pulse_location;
static MotionPoll sampling_poll;
static float max_draw_tcp_error_mm;

_Static_assert(sizeof(HoverPoint) == 16U, "HoverPoint must fit the existing PREIK workspace");

static Phase point_phase(const HoverPoint *point)
{
    return (Phase)(point->phase_flags & HOVER_PHASE_MASK);
}

static bool point_stops(const HoverPoint *point)
{
    return (point->phase_flags & HOVER_STOP_FLAG) != 0U;
}

static float point_speed(const HoverPoint *point)
{
    return (float)point->speed_q8_8 / 256.0f;
}

static void set_point_speed(HoverPoint *point, float speed)
{
    const float bounded = fminf(255.0f, fmaxf(0.0f, speed));
    point->speed_q8_8 = (uint16_t)floorf(bounded * 256.0f);
}

static void cap_point_speed(HoverPoint *point, float speed)
{
    if (speed < point_speed(point)) {
        set_point_speed(point, speed);
    }
}

MotionStatus preik_capture_point(Tip tip, uint8_t stroke, Phase phase, bool stop)
{
    if (point_count == PREIK_CAPACITY) {
        return FULL;
    }
    if (!isfinite(tip.x) || !isfinite(tip.y) || !isfinite(tip.z)) {
        return BAD_INPUT;
    }
    points[point_count++] = (HoverPoint){
        .tip = tip,
        .stroke = stroke,
        .phase_flags = (uint8_t)phase | (stop ? HOVER_STOP_FLAG : 0U)
    };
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
    unsigned roll_strategy;
} Replay;

static MotionStatus settle_tip(Replay *replay, unsigned hold_frames);
static MotionStatus move_tip(Replay *replay, Tip target, V4Move move);

static MotionStatus append_frames(Replay *replay, const ServoFrame target,
                                  float distance, bool drawing)
{
    const float max_mm_per_frame = drawing ? MOTIONSCRIBE_LANDING_MAX_MM_PER_FRAME
                                          : MOTIONSCRIBE_TRANSIT_MAX_MM_PER_FRAME;
    const unsigned max_us_per_frame = drawing ? MOTIONSCRIBE_LANDING_MAX_PWM_STEP_US
                                              : MOTIONSCRIBE_MAX_PWM_STEP_US;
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
    const bool check_stroke = steps != 0U && v4_path_spring_limit_configured() &&
        !v4_path_segment_above_paper(&replay->model, replay->pulse, target);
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

#ifdef MOTIONSCRIBE_HOST_PHASE_TRACE
void (*hover_trace_draw_target)(unsigned frame, Tip target);
#endif

static MotionStatus append_draw_frame(Replay *replay, Tip target, const ServoFrame max_step,
                                      float roll_weight)
{
    if (replay->count == replay->capacity) {
        return FULL;
    }

    ServoFrame pulse;
    const MotionStatus status = v4_path_solve_draw(&replay->model, target, replay->pulse,
                                                  max_step, roll_weight, pulse);
    if (status != MOTION_OK) {
        if (status == PULSE_LIMIT || status == BAD_TIMING) {
            g_hover_pulse_location = (HoverPulseLocation){target, replay->count, V4_MOVE_DRAW};
        }
        return status;
    }
    if (!v4_path_segment_clear(&replay->model, replay->pulse, pulse) ||
        !v4_path_frame_load_valid(&replay->model, pulse)) {
        return JOINT_LIMIT;
    }
    if (replay->frames != NULL) {
        memcpy(replay->frames[replay->count], pulse, sizeof pulse);
    }
#ifdef MOTIONSCRIBE_HOST_PHASE_TRACE
    if (hover_trace_draw_target != NULL) {
        hover_trace_draw_target(replay->count, target);
    }
#endif
    ++replay->count;
    memcpy(replay->pulse, pulse, sizeof pulse);
    replay->tip = target;
    const float error = tip_distance(v4_path_tip(&replay->model, pulse), target);
    max_draw_tcp_error_mm = fmaxf(max_draw_tcp_error_mm, error);
    return replay->poll != NULL && !replay->poll() ? BAD_TASK_STATE : MOTION_OK;
}

static MotionStatus plan_draw_speeds(Replay *replay, size_t first, size_t last)
{
    const float acceleration = MOTIONSCRIBE_DRAW_MAX_ACCEL_MM_S2;
    float previous_speed = 0.0f;
    Tip previous_tip = replay->tip;
    for (size_t i = first; i <= last; ++i) {
        const float distance = tip_distance(previous_tip, points[i].tip);
        const float reachable = sqrtf(previous_speed * previous_speed +
                                      2.0f * acceleration * distance);
        set_point_speed(&points[i], i == last ? 0.0f : fminf(MOTIONSCRIBE_DRAW_MAX_SPEED_MM_S,
                                                           reachable));
        previous_speed = point_speed(&points[i]);
        previous_tip = points[i].tip;
        if (replay->poll != NULL && !replay->poll()) {
            return BAD_TASK_STATE;
        }
    }

    for (size_t i = last; i > first; --i) {
        const float distance = tip_distance(points[i - 1U].tip, points[i].tip);
        const float speed = point_speed(&points[i]);
        cap_point_speed(&points[i - 1U], sqrtf(speed * speed + 2.0f * acceleration * distance));
        if (replay->poll != NULL && !replay->poll()) {
            return BAD_TASK_STATE;
        }
    }
    return MOTION_OK;
}

typedef struct {
    float distance, initial, final, peak;
    float accelerate_s, cruise_s, duration_s, accelerate_mm;
} DrawSegment;

static DrawSegment draw_segment(Tip start, size_t first, size_t index)
{
    const float a = MOTIONSCRIBE_DRAW_MAX_ACCEL_MM_S2;
    DrawSegment segment = {0};
    segment.distance = tip_distance(index == first ? start : points[index - 1U].tip,
                                    points[index].tip);
    if (segment.distance <= 1.0e-6f) {
        return segment;
    }
    segment.initial = index == first ? 0.0f : point_speed(&points[index - 1U]);
    segment.final = point_speed(&points[index]);
    const float peak = sqrtf(a * segment.distance +
                             0.5f * (segment.initial * segment.initial +
                                     segment.final * segment.final));
    segment.peak = fmaxf(fmaxf(segment.initial, segment.final),
                         fminf(MOTIONSCRIBE_DRAW_MAX_SPEED_MM_S, peak));
    segment.accelerate_s = (segment.peak - segment.initial) / a;
    const float decelerate_s = (segment.peak - segment.final) / a;
    segment.accelerate_mm = 0.5f * (segment.initial + segment.peak) * segment.accelerate_s;
    const float decelerate_mm = 0.5f * (segment.final + segment.peak) * decelerate_s;
    segment.cruise_s = fmaxf(0.0f, segment.distance - segment.accelerate_mm - decelerate_mm) /
                       segment.peak;
    segment.duration_s = segment.accelerate_s + segment.cruise_s + decelerate_s;
    return segment;
}

static float draw_segment_position(const DrawSegment *segment, float t)
{
    const float half_a = 0.5f * MOTIONSCRIBE_DRAW_MAX_ACCEL_MM_S2;
    if (t <= segment->accelerate_s) {
        return (segment->initial + half_a * t) * t;
    }
    if (t <= segment->accelerate_s + segment->cruise_s) {
        return segment->accelerate_mm + segment->peak * (t - segment->accelerate_s);
    }
    const float remaining = fmaxf(0.0f, segment->duration_s - t);
    return segment->distance - (segment->final + half_a * remaining) * remaining;
}

static MotionStatus sample_draw_section(Replay *replay, size_t first, size_t last,
                                        float duration, unsigned samples,
                                        const ServoFrame max_step, float roll_weight)
{
    const Tip start = replay->tip;
    size_t index = first;
    float elapsed = 0.0f;
    DrawSegment segment = draw_segment(start, first, index);
    for (unsigned sample = 1U; sample <= samples; ++sample) {
        Tip target = points[last].tip;
        if (sample < samples) {
            const float t = duration * (float)sample / (float)samples;
            while (index < last && t >= elapsed + segment.duration_s) {
                elapsed += segment.duration_s;
                segment = draw_segment(start, first, ++index);
            }
            if (segment.duration_s > 0.0f) {
                const float position = draw_segment_position(&segment, t - elapsed);
                const float fraction = fminf(1.0f, fmaxf(0.0f, position / segment.distance));
                const Tip from = index == first ? start : points[index - 1U].tip;
                const Tip to = points[index].tip;
                target = (Tip){from.x + fraction * (to.x - from.x),
                               from.y + fraction * (to.y - from.y),
                               from.z + fraction * (to.z - from.z)};
            }
        }
        const MotionStatus status = append_draw_frame(replay, target, max_step, roll_weight);
        if (status != MOTION_OK) {
            return status;
        }
    }
    return MOTION_OK;
}

static MotionStatus append_draw_section(Replay *replay, size_t first, size_t last,
                                        const ServoFrame max_step, float dt)
{
    MotionStatus status = plan_draw_speeds(replay, first, last);
    if (status != MOTION_OK) {
        return status;
    }
    float duration = 0.0f;
    for (size_t i = first; i <= last; ++i) {
        duration += draw_segment(replay->tip, first, i).duration_s;
    }
    if (duration == 0.0f) {
        return MOTION_OK;
    }
    const unsigned available = replay->capacity - replay->count;
    const float minimum = ceilf(duration / dt);
    if (!isfinite(minimum) || minimum > (float)available) {
        return FULL;
    }

    const unsigned start_count = replay->count;
    const Tip start_tip = replay->tip;
    const float start_error = max_draw_tcp_error_mm;
    ServoFrame start_pulse;
    memcpy(start_pulse, replay->pulse, sizeof start_pulse);
    unsigned samples = (unsigned)minimum;
    const float roll_weights[] = {0.85f, 8.0f, 4.0f, 0.0f};
    const unsigned strategies = sizeof roll_weights / sizeof roll_weights[0];
    for (unsigned attempt = 0U; attempt < 4U * strategies; ++attempt) {
        if (samples > available) {
            return FULL;
        }
        status = sample_draw_section(replay, first, last, duration, samples, max_step,
                                     roll_weights[(replay->roll_strategy + attempt) % strategies]);
        if (status != BAD_TIMING) {
            return status;
        }
        // Resample the whole section at 20 ms after a uniform time stretch.
        replay->count = start_count;
        replay->tip = start_tip;
        memcpy(replay->pulse, start_pulse, sizeof start_pulse);
        max_draw_tcp_error_mm = start_error;
        // Try a different continuous Roll allocation before stretching the clock.
        if ((attempt + 1U) % strategies == 0U) {
            samples += samples / 4U + 1U;
        }
    }
    return BAD_TIMING;
}

static MotionStatus append_draw_run(Replay *replay, size_t first, size_t last)
{
    const float speed = MOTIONSCRIBE_DRAW_MAX_SPEED_MM_S;
    const float acceleration = MOTIONSCRIBE_DRAW_MAX_ACCEL_MM_S2;
    const float joint_speed = MOTIONSCRIBE_DRAW_MAX_JOINT_SPEED_DEG_S;
    if (!isfinite(speed) || speed <= 0.0f || speed > 255.0f ||
        !isfinite(acceleration) || acceleration <= 0.0f ||
        !isfinite(joint_speed) || joint_speed <= 0.0f) {
        return BAD_CONFIG;
    }

    const float dt = (float)SERVO_PERIOD_US * 1.0e-6f;
    ServoFrame max_step;
    for (unsigned axis = 0U; axis < SERVO_AXES; ++axis) {
        const float ticks = fabsf(replay->model.signed_us_per_rad[axis]) * V4_RAD(joint_speed) * dt;
        max_step[axis] = (uint16_t)fminf((float)MOTIONSCRIBE_MAX_PWM_STEP_US, floorf(ticks + 1.0e-5f));
    }
    for (size_t i = first; i <= last; ++i) {
        if (i == last || point_stops(&points[i])) {
            const MotionStatus status = append_draw_section(replay, first, i, max_step, dt);
            if (status != MOTION_OK) {
                return status;
            }
            first = i + 1U;
        }
    }
    return MOTION_OK;
}

static MotionStatus move_tip(Replay *replay, Tip target, V4Move move)
{
    const V4Surface *surface = &replay->model.surface;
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
            // Keep slow stepping throughout the last millimeter above paper and through preload.
            const bool slow = move == V4_MOVE_DRAW ||
                (move == V4_MOVE_LOWER && surface->preload_mm > 0.0f &&
                 waypoint.z <= surface->paper_z_mm + MOTIONSCRIBE_LANDING_SLOW_ZONE_MM);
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

static MotionStatus map_replay_points(const V4PathModel *model)
{
    Tip low = points[0].tip, high = points[0].tip;
    for (size_t i = 1U; i < point_count; ++i) {
        low.x = fminf(low.x, points[i].tip.x);
        low.y = fminf(low.y, points[i].tip.y);
        high.x = fmaxf(high.x, points[i].tip.x);
        high.y = fmaxf(high.y, points[i].tip.y);
    }
    const float scale = V4_WRITING_MM_PER_PIXEL / preset_plane.mm_per_pixel;
    // Keep the longitudinal mapping; screen right follows +Y in the demo view.
    const float mid_x = (low.x + high.x) * 0.5f, mid_y = (low.y + high.y) * 0.5f;
    for (size_t i = 0U; i < point_count; ++i) {
        const float lift = (points[i].tip.z - reference_model.paper_z) / reference_model.lift_mm;
        if (lift < -0.001f || lift > 1.001f) {
            return TIP_ERROR;
        }
        const float fraction = fminf(1.0f, fmaxf(0.0f, lift));
        points[i].tip = (Tip){
            model->surface.writing_x_mm + scale * (points[i].tip.y - mid_y),
            scale * (points[i].tip.x - mid_x),
            model->surface.draw_z_mm +
                (model->surface.hover_z_mm - model->surface.draw_z_mm) * fraction
        };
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

static MotionStatus move_wrist(Replay *replay, uint16_t target_us)
{
    if (replay->pulse[SERVO_WRIST] != target_us) {
        float q[SERVO_AXES];
        v4_path_angles(&replay->model, replay->pulse, q);
        const float roll = q[SERVO_WRIST];
        const float target = q[SERVO_WRIST] +
            ((int)target_us - (int)replay->pulse[SERVO_WRIST]) /
                replay->model.signed_us_per_rad[SERVO_WRIST];
        const unsigned samples = (unsigned)ceilf(fabsf(target - roll) / V4_RAD(1.0f));
        for (unsigned i = 1U; i <= samples; ++i) {
            ServoFrame pulse;
            const float angle = roll + (target - roll) * (float)i / samples;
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
    const V4PathModel *model = &replay->model;
    const V4Surface *surface = &model->surface;
    const Tip landing = {target.x, target.y, surface->draw_z_mm};
    const Tip hover = {target.x, target.y, surface->hover_z_mm};
    const uint16_t current_roll = replay->pulse[SERVO_WRIST];
    uint16_t preferred_roll = current_roll;
    ServoFrame seed, pulse;
    memcpy(seed, replay->pulse, sizeof seed);
#if MOTIONSCRIBE_PHASE2_MODE == 3
    float best_tilt = INFINITY;
    const float roll_candidates[] = {0.0f, -3.0f, 3.0f, -6.0f, 6.0f,
                                    -9.0f, 9.0f, -12.0f, 12.0f};
    for (size_t i = 0U; i <= sizeof roll_candidates / sizeof roll_candidates[0]; ++i) {
        seed[SERVO_WRIST] = i == 0U ? current_roll :
            (uint16_t)lroundf(model->reference_us[SERVO_WRIST] +
                (V4_RAD(roll_candidates[i - 1U]) - model->reference_angle[SERVO_WRIST]) *
                    model->signed_us_per_rad[SERVO_WRIST]);
        if (v4_path_solve(model, hover, seed, V4_MOVE_LOWER, pulse) != MOTION_OK ||
            v4_path_solve(model, landing, seed, V4_MOVE_LOWER, pulse) != MOTION_OK) {
            continue;
        }
        float q[SERVO_AXES];
        v4_path_angles(model, pulse, q);
        const float tilt = v4_pen_tilt(q);
        if (tilt < best_tilt) {
            best_tilt = tilt;
            preferred_roll = pulse[SERVO_WRIST];
        }
    }
    if (!isfinite(best_tilt)) {
        return move_tip(replay, hover, V4_MOVE_LOWER);
    }
#else
    if (current_roll != model->home_pulse[SERVO_WRIST] &&
        v4_path_solve(model, landing, seed, V4_MOVE_LOWER, pulse) != MOTION_OK) {
        preferred_roll = model->home_pulse[SERVO_WRIST];
    }
#endif
    if (preferred_roll != current_roll) {
        MotionStatus status = raise_for_transit(replay);
        if (status == MOTION_OK) {
            status = move_wrist(replay, preferred_roll);
        }
        if (status != MOTION_OK) {
            return status;
        }
    }
    return move_tip(replay, hover, V4_MOVE_LOWER);
}

static MotionStatus finish_home(Replay *replay)
{
    MotionStatus status = raise_for_transit(replay);
    if (status == MOTION_OK) {
        status = move_wrist(replay, replay->model.home_pulse[SERVO_WRIST]);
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

#ifdef MOTIONSCRIBE_HOST_PHASE_TRACE
void (*hover_trace_frames)(unsigned first, unsigned end, unsigned phase);
#define TRACE_FRAMES(first, end, phase) do { \
    if (hover_trace_frames != NULL) hover_trace_frames(first, end, phase); \
} while (0)
#else
#define TRACE_FRAMES(first, end, phase) ((void)(first), (void)(end))
#endif

static MotionStatus build_replay(ServoFrame *frames, unsigned capacity, unsigned *frame_count,
                                 MotionPoll poll, unsigned roll_strategy)
{
    if (point_count == 0U) {
        return BAD_INPUT;
    }
    Replay replay = {.frames = frames, .poll = poll, .count = 1U, .capacity = capacity,
                     .roll_strategy = roll_strategy};
    MotionStatus status = v4_path_model_init(&replay.model);
    if (status != MOTION_OK) {
        return status;
    }
    if (roll_strategy == 0U) {
        status = map_replay_points(&replay.model);
        if (status != MOTION_OK) {
            return status;
        }
    }
    replay.tip = replay.model.home;
    memcpy(replay.pulse, replay.model.home_pulse, sizeof(ServoFrame));
    memcpy(frames[0], replay.pulse, sizeof(ServoFrame));
    const V4Surface *surface = &replay.model.surface;
    status = raise_for_transit(&replay);
    TRACE_FRAMES(1U, replay.count, TRAVEL_UP);
    Phase last_phase = TRAVEL_UP;
    for (size_t i = 0U; i < point_count && status == MOTION_OK;) {
        const unsigned phase_start = replay.count;
        const Phase phase = point_phase(&points[i]);
        Tip target = points[i].tip;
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
            // Ray emits the first stroke knot as the final LOWER waypoint.
            target.z = i + 1U < point_count && point_phase(&points[i + 1U]) == DRAW
                ? surface->draw_z_mm : surface->hover_z_mm;
            move = V4_MOVE_LOWER;
            break;
        case DRAW:
            move = V4_MOVE_DRAW;
            break;
        case LIFT:
            move = V4_MOVE_LIFT;
            break;
        }
        if (status == MOTION_OK && phase == DRAW) {
            size_t last = i;
            while (last + 1U < point_count && point_phase(&points[last + 1U]) == DRAW &&
                   points[last + 1U].stroke == points[i].stroke) {
                ++last;
            }
            status = append_draw_run(&replay, i, last);
            TRACE_FRAMES(phase_start, replay.count, DRAW);
            last_phase = DRAW;
            i = last + 1U;
            continue;
        }
        if (status == MOTION_OK) {
            status = move_tip(&replay, target, move);
        }
        last_phase = phase;
        if (status == MOTION_OK && point_stops(&points[i])) {
            if (phase == LOWER || phase == LIFT) {
                const bool landed = phase == LOWER && target.z == surface->draw_z_mm;
                status = settle_tip(&replay, 2U +
                    (landed ? MOTIONSCRIBE_EXTRA_LANDING_FRAMES : 0U));
            }
        }
        TRACE_FRAMES(phase_start, replay.count, phase);
        ++i;
    }
    if (status == MOTION_OK) {
        const unsigned home_start = replay.count;
        status = finish_home(&replay);
        TRACE_FRAMES(home_start, replay.count, HOVER_TRACE_HOME);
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
    max_draw_tcp_error_mm = 0.0f;
    g_v4_pulse_rejection = (V4PulseRejection){0};
    g_hover_pulse_location = (HoverPulseLocation){.phase = -1};
    if (!preset && (!records || !record_count)) {
        return BAD_INPUT;
    }
    sampling_poll = poll;
    const MotionStatus status = plan_xy(records, record_count, preset, strokes);
    sampling_poll = NULL;
    if (status != MOTION_OK) {
        return status;
    }
    MotionStatus planned = build_replay(frames, capacity, frame_count, poll, 0U);
    if (planned == BAD_TIMING) {
        // Section retries share the same entrance pose. Retry from Home with
        // a centering-first preference so earlier strokes can change that pose.
        max_draw_tcp_error_mm = 0.0f;
        planned = build_replay(frames, capacity, frame_count, poll, 3U);
    }
    return planned;
}

float hover_plan_max_draw_tcp_error_mm(void)
{
    return max_draw_tcp_error_mm;
}

MotionStatus hover_plan(const StrokeRecord *records, size_t record_count,
                        const PresetData *preset, uint8_t preset_id, ServoFrame *frames,
                        unsigned capacity, unsigned *frame_count, unsigned *strokes)
{
    (void)preset_id;
    return hover_plan_poll(records, record_count, preset, frames, capacity, frame_count,
                           strokes, NULL);
}
