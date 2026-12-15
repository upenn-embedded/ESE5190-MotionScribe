#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "hover_plan.h"
#include "v4_coordination.h"
#include "v4_calibration_config.h"
#include "v4_motion_profile_config.h"

static ServoFrame writing[REPLAY_FRAME_LIMIT];
static ServoFrame returning[REPLAY_FRAME_LIMIT];

static uint8_t frame_phase[REPLAY_FRAME_LIMIT];

static void trace_frames(unsigned first, unsigned end, unsigned phase)
{
    memset(frame_phase + first, (int)phase, end - first);
}

static void print_phase_stats(const V4PathModel *model, unsigned count)
{
    static const char *names[] = {"TRAVEL", "LOWER", "DRAW", "LIFT", "HOME"};
    const float dt = (float)SERVO_PERIOD_US * 1.0e-6f;
    unsigned low[5][SERVO_AXES], high[5][SERVO_AXES] = {{0}};
    for (unsigned p = 0; p < 5U; ++p) {
        for (unsigned axis = 0; axis < SERVO_AXES; ++axis) low[p][axis] = UINT16_MAX;
    }
    unsigned frames[5] = {0}, turns[5] = {0}, small_turns[5] = {0}, repeats[5] = {0};
    float speed[5] = {0}, accel[5] = {0};
    Tip last = v4_path_tip(model, writing[0]), previous_velocity = {0};
    int last_roll = 0;
    for (unsigned i = 1U; i < count; ++i) {
        const unsigned phase = frame_phase[i];
        assert(phase < 5U);
        const Tip tip = v4_path_tip(model, writing[i]);
        const Tip velocity = {(tip.x - last.x) / dt, (tip.y - last.y) / dt, (tip.z - last.z) / dt};
        const int roll = (int)writing[i][SERVO_WRIST] - (int)writing[i - 1U][SERVO_WRIST];
        if (roll != 0) {
            if (roll * last_roll < 0) {
                ++turns[phase];
                small_turns[phase] += abs(roll) == 1 && abs(last_roll) == 1;
            }
            last_roll = roll;
        }
        ++frames[phase];
        for (unsigned axis = 0; axis < SERVO_AXES; ++axis) {
            const unsigned pulse = writing[i][axis];
            if (pulse < low[phase][axis]) low[phase][axis] = pulse;
            if (pulse > high[phase][axis]) high[phase][axis] = pulse;
        }
        repeats[phase] += memcmp(writing[i], writing[i - 1U], sizeof(ServoFrame)) == 0;
        speed[phase] = fmaxf(speed[phase], tip_distance(velocity, (Tip){0}));
        accel[phase] = fmaxf(accel[phase], tip_distance(velocity, previous_velocity) / dt);
        previous_velocity = velocity;
        last = tip;
    }
    for (unsigned p = 0; p < 5U; ++p) {
        printf("  %s %.2f s frames=%u repeats=%u TCP %.2f mm/s %.1f mm/s^2 S4 turns=%u one-tick=%u\n",
               names[p], frames[p] * dt, frames[p], repeats[p], speed[p], accel[p], turns[p], small_turns[p]);
        if (frames[p] != 0U) {
            printf("  %s PWM", names[p]);
            for (unsigned axis = 0; axis < SERVO_AXES; ++axis) {
                printf(" %u-%u", low[p][axis], high[p][axis]);
            }
            puts("");
        }
    }
}

bool wire_observe(Tip tip, uint8_t stroke, uint8_t flags)
{
    (void)tip;
    (void)stroke;
    (void)flags;
    return true;
}

static void check_frames(ServoFrame *frames, unsigned count, const ServoFrame home)
{
    assert(count >= 2U && count <= REPLAY_FRAME_LIMIT);
    assert(memcmp(frames[count - 1U], home, sizeof(ServoFrame)) == 0);
    for (unsigned frame = 0U; frame < count; ++frame) {
        assert(v4_path_pulse_valid(frames[frame], true));
    }
    for (unsigned frame = 1U; frame < count; ++frame) {
        for (unsigned joint = 0U; joint < SERVO_AXES; ++joint) {
            assert(abs((int)frames[frame][joint] - frames[frame - 1U][joint]) <= 2);
        }
    }
}

static void check_two_stroke_lifts(unsigned count)
{
    V4PathModel model;
    assert(v4_path_model_init(&model) == MOTION_OK);
    bool raised = false;
    unsigned lifts = 0U;
    for (unsigned frame = 0U; frame < count; ++frame) {
        const Tip tip = v4_path_tip(&model, writing[frame]);
        if (tip.x < 135.0f) {
            continue;
        }
        assert(tip.z >= model.surface.draw_z_mm - 0.35f);
        if (tip.z >= model.surface.hover_z_mm - 0.30f && !raised) {
            ++lifts;
            raised = true;
        } else if (tip.z <= model.surface.draw_z_mm + 0.30f) {
            raised = false;
        }
    }
    /* Initial approach, transfer between strokes, and final return. */
    assert(lifts == 3U);
}

static void check_drawing_span(unsigned count, float width_mm, float depth_mm)
{
    V4PathModel model;
    assert(v4_path_model_init(&model) == MOTION_OK);
    float xmin = INFINITY, xmax = -INFINITY;
    float ymin = INFINITY, ymax = -INFINITY;
    for (unsigned frame = 0U; frame < count; ++frame) {
        const Tip tip = v4_path_tip(&model, writing[frame]);
        if (tip.x >= 135.0f && fabsf(tip.z - model.surface.draw_z_mm) <= 0.3f) {
            xmin = fminf(xmin, tip.x);
            xmax = fmaxf(xmax, tip.x);
            ymin = fminf(ymin, tip.y);
            ymax = fmaxf(ymax, tip.y);
        }
    }
    assert(fabsf((ymax - ymin) - width_mm) < 0.50f);
    assert(fabsf((xmax - xmin) - depth_mm) < 0.50f);
    printf("area %.3f x %.3f mm\n", ymax - ymin, xmax - xmin);
}

typedef struct {
    unsigned lo[SERVO_AXES], hi[SERVO_AXES], step[SERVO_AXES];
    unsigned travel[SERVO_AXES], reversals[SERVO_AXES], yaw_small_returns;
    float tilt_deg, lower_tilt_deg, roll_side_mm, spring_mm, rigid_gap_mm;
    float draw_tcp_step_mm, draw_joint_speed_deg_s, draw_joint_accel_deg_s2;
    float draw_tcp_error_mm, tcp_speed_mm_s, tcp_accel_mm_s2;
    float joint_accel_deg_s2[SERVO_AXES];
} PathStats;

static void track_bounds(PathStats *stats, const V4PathModel *model,
                         const ServoFrame *frames, unsigned count)
{
    for (unsigned i = 0U; i < count; ++i) {
#if MOTIONSCRIBE_PHASE2_MODE >= 2
        /* fminf/fmaxf ignore a single NaN. Check each sample before reduction. */
        const float gap = v4_path_rigid_clearance(model, frames[i]);
        const float spring = v4_path_spring_compression(model, frames[i]);
        assert(isfinite(spring));
        stats->spring_mm = fmaxf(stats->spring_mm, spring);
        if (isnan(gap)) {
            /* Only the explicitly unmeasured nominal envelope may omit this check. */
            assert(!V4_MECHANICAL_PWM_CONFIRMED && isnan(V4_UPPER_RADIUS_MM) &&
                   isnan(V4_FOREARM_RADIUS_MM) && isnan(V4_HOLDER_RADIUS_MM) &&
                   isnan(V4_RIGID_EXTENSION_MM) && !isfinite(stats->rigid_gap_mm));
            stats->rigid_gap_mm = NAN;
        } else {
            assert(isfinite(gap) && gap > 0.0f && !isnan(stats->rigid_gap_mm));
            stats->rigid_gap_mm = fminf(stats->rigid_gap_mm, gap);
        }
#else
        (void)model;
#endif
        for (unsigned a = 0U; a < SERVO_AXES; ++a) {
            if (frames[i][a] < stats->lo[a]) stats->lo[a] = frames[i][a];
            if (frames[i][a] > stats->hi[a]) stats->hi[a] = frames[i][a];
            if (i != 0U) {
                const unsigned step = (unsigned)abs((int)frames[i][a] - frames[i - 1U][a]);
                if (step > stats->step[a]) stats->step[a] = step;
            }
        }
    }
}

static PathStats measure(const V4PathModel *model, unsigned count)
{
    PathStats stats = {.lo = {65535, 65535, 65535, 65535}};
    stats.rigid_gap_mm = INFINITY;
    int prior[SERVO_AXES] = {0};
    track_bounds(&stats, model, writing, count);
    float previous_z = INFINITY;
    float previous_contact_q[SERVO_AXES] = {0};
    float previous_contact_delta[SERVO_AXES] = {0};
    Tip previous_contact_tip = {0};
    bool previous_contact = false;
    Tip prior_tip = v4_path_tip(model, writing[0]), prior_velocity = {0};
    const float dt = (float)SERVO_PERIOD_US * 1.0e-6f;
    for (unsigned frame = 0U; frame < count; ++frame) {
        if (frame != 0U) {
            for (unsigned a = 0U; a < SERVO_AXES; ++a) {
                const int step = (int)writing[frame][a] - writing[frame - 1U][a];
                stats.travel[a] += (unsigned)abs(step);
                if (frame > 1U) {
                    const int previous_step = (int)writing[frame - 1U][a] -
                                              (int)writing[frame - 2U][a];
                    if (a == 0U && step != 0 && abs(step) <= 2 && step == -previous_step) {
                        ++stats.yaw_small_returns;
                    }
                    const float slope = fabsf(model->signed_us_per_rad[a]);
                    if (slope > 0.0f) {
                        const float accel = (float)abs(step - previous_step) * 57.29577951f /
                                            (slope * dt * dt);
                        stats.joint_accel_deg_s2[a] = fmaxf(stats.joint_accel_deg_s2[a], accel);
                    }
                }
                const int direction = (step > 0) - (step < 0);
                if (direction != 0) {
                    stats.reversals[a] += prior[a] != 0 && direction != prior[a];
                    prior[a] = direction;
                }
            }
        }
        const Tip tip = v4_path_tip(model, writing[frame]);
        if (frame != 0U) {
            const Tip velocity = {(tip.x - prior_tip.x) / dt, (tip.y - prior_tip.y) / dt,
                                  (tip.z - prior_tip.z) / dt};
            stats.tcp_speed_mm_s = fmaxf(stats.tcp_speed_mm_s, tip_distance(velocity, (Tip){0}));
            if (frame > 1U) {
                stats.tcp_accel_mm_s2 = fmaxf(stats.tcp_accel_mm_s2,
                                             tip_distance(velocity, prior_velocity) / dt);
            }
            prior_velocity = velocity;
        }
        prior_tip = tip;
        const bool contact = fabsf(tip.z - model->surface.draw_z_mm) <= 0.30f;
        const bool lowering = tip.z > model->surface.draw_z_mm + 0.30f &&
                              tip.z <= model->surface.hover_z_mm + 0.30f && tip.z < previous_z;
        previous_z = tip.z;
        if (!(tip.x >= 135.0f && contact)) {
            previous_contact = false;
        }
        if (tip.x >= 135.0f && (contact || lowering)) {
            float q[SERVO_AXES];
            v4_path_angles(model, writing[frame], q);
#if MOTIONSCRIBE_PHASE2_MODE == 3
            assert(fabsf(q[SERVO_WRIST]) <= V4_RAD(V4_WRIST_ROLL_CAP_DEG + 0.001f));
            if (contact) {
                assert(v4_pen_tilt(q) <= V4_RAD(MOTIONSCRIBE_CONTACT_TILT_DEG + 0.1f));
            }
#endif
            const float tilt = v4_pen_tilt(q) * 57.29577951f;
            if (contact) {
                stats.tilt_deg = fmaxf(stats.tilt_deg, tilt);
                stats.roll_side_mm = fmaxf(stats.roll_side_mm,
                                         fabsf(v4_mechanical_calibration.geometry.pen_length_mm * sinf(q[SERVO_WRIST]) * cosf(q[0])));
                if (previous_contact) {
                    stats.draw_tcp_step_mm = fmaxf(stats.draw_tcp_step_mm,
                                                    tip_distance(tip, previous_contact_tip));
                    for (unsigned a = 0U; a < SERVO_AXES; ++a) {
                        const float delta = q[a] - previous_contact_q[a];
                        stats.draw_joint_speed_deg_s = fmaxf(stats.draw_joint_speed_deg_s,
                            fabsf(delta) / dt * 57.29577951f);
                        stats.draw_joint_accel_deg_s2 = fmaxf(stats.draw_joint_accel_deg_s2,
                            fabsf(delta - previous_contact_delta[a]) / (dt * dt) *
                                57.29577951f);
                        previous_contact_delta[a] = delta;
                        previous_contact_q[a] = q[a];
                    }
                } else {
                    memcpy(previous_contact_q, q, sizeof previous_contact_q);
                    memset(previous_contact_delta, 0, sizeof previous_contact_delta);
                    previous_contact = true;
                }
                previous_contact_tip = tip;
            }
            if (lowering) {
                stats.lower_tilt_deg = fmaxf(stats.lower_tilt_deg, tilt);
            }
        }
    }
    stats.draw_tcp_error_mm = hover_plan_max_draw_tcp_error_mm();
    assert(stats.draw_tcp_error_mm <= 0.35f);
    assert(stats.draw_joint_speed_deg_s <= MOTIONSCRIBE_DRAW_MAX_JOINT_SPEED_DEG_S + 0.05f);
    return stats;
}

static PathStats measure_input_returns(const V4PathModel *model, unsigned count, const ServoFrame home)
{
    PathStats stats = {.lo = {65535, 65535, 65535, 65535}, .rigid_gap_mm = INFINITY};
    for (unsigned frame = 0U; frame < count; ++frame) {
        unsigned n;
        assert(hover_return_plan(writing[frame], returning, REPLAY_FRAME_LIMIT, &n) == MOTION_OK);
        assert(memcmp(writing[frame], returning[0], sizeof(ServoFrame)) == 0);
        check_frames(returning, n, home);
        track_bounds(&stats, model, returning, n);
    }
    return stats;
}

static void print_stats(unsigned id, unsigned count, const V4PathModel *model,
                         const PathStats *normal, const PathStats *returns)
{
    printf("preset=%u frames=%u time=%.2fs draw_step=%.3f tcp_error=%.3f "
           "joint_speed=%.2f joint_accel=%.1f tilt=%.2f lower_tilt=%.2f "
           "roll_y=%.2f spring=%.3f/%.3f ",
           id, count, (count - 1U) * (float)SERVO_PERIOD_US * 1.0e-6f,
           normal->draw_tcp_step_mm, normal->draw_tcp_error_mm,
           normal->draw_joint_speed_deg_s, normal->draw_joint_accel_deg_s2,
           normal->tilt_deg, normal->lower_tilt_deg, normal->roll_side_mm,
           normal->spring_mm, returns->spring_mm);
    if (isfinite(normal->rigid_gap_mm) && isfinite(returns->rigid_gap_mm)) {
        printf("gap=%.3f/%.3f\n", normal->rigid_gap_mm, returns->rigid_gap_mm);
    } else {
        puts("gap=unavailable (no complete rigid clearance check)");
    }
    printf("  S1 adjacent 1-2 us returns=%u\n", normal->yaw_small_returns);
    printf("  peak quantized TCP speed=%.2f mm/s acceleration=%.1f mm/s^2 (all phases)\n",
           normal->tcp_speed_mm_s, normal->tcp_accel_mm_s2);
    for (unsigned a = 0U; a < SERVO_AXES; ++a) {
        const float slope = fabsf(model->signed_us_per_rad[a]);
        const float deg_per_us = slope == 0.0f ? 0.0f : 57.29577951f / slope;
        printf("  S%u normal=%u-%u abort=%u-%u step_us=%u/%u peak_deg_s=%.2f/%.2f "
               "peak_deg_s2=%.1f total_deg=%.2f reversals=%u\n", a + 1U, normal->lo[a], normal->hi[a],
               returns->lo[a], returns->hi[a], normal->step[a], returns->step[a],
               normal->step[a] * deg_per_us * 50.0f, returns->step[a] * deg_per_us * 50.0f,
               normal->joint_accel_deg_s2[a], normal->travel[a] * deg_per_us, normal->reversals[a]);
    }
}

#if MOTIONSCRIBE_PHASE2_MODE >= 2
static void check_demo_l(const V4PathModel *model, bool preset_mode)
{
    static const StrokeRecord letter[] = {{80, 60, 0}, {80, 160, 0}, {160, 160, 0}};
    static const PresetXY packed[] = {{80 * 64, 60 * 64}, {80 * 64, 160 * 64}, {160 * 64, 160 * 64}};
    static const uint16_t offsets[] = {0, 3};
    static const PresetData preset = {packed, offsets, 1, 3};
    const float left = 40.0f * V4_WRITING_MM_PER_PIXEL;
    const float top = model->surface.writing_x_mm + 50.0f * V4_WRITING_MM_PER_PIXEL;
    const float bottom = model->surface.writing_x_mm - 50.0f * V4_WRITING_MM_PER_PIXEL;
    const float draw = model->surface.draw_z_mm;
    const Tip start = {top, -left, draw}, corner = {bottom, -left, draw};
    const Tip end = {bottom, left, draw};
    unsigned count, strokes, contacts = 0U;
    Tip first = {0}, last = {0};
    float corner_error = INFINITY;
    const MotionStatus status = hover_plan(preset_mode ? NULL : letter, preset_mode ? 0U : 3U,
                                           preset_mode ? &preset : NULL, 0U, writing,
                                           REPLAY_FRAME_LIMIT, &count, &strokes);
    if (status != MOTION_OK) {
        unsigned written = 0U;
        while (written < REPLAY_FRAME_LIMIT &&
               (writing[written][0] != 0U || writing[written][1] != 0U ||
                writing[written][2] != 0U || writing[written][3] != 0U)) {
            ++written;
        }
        fprintf(stderr, "demo L planning failed: status=%u frame=%u phase=%d target=(%.3f,%.3f,%.3f)\n",
                status, g_hover_pulse_location.next_frame, g_hover_pulse_location.phase,
                g_hover_pulse_location.target.x, g_hover_pulse_location.target.y,
                g_hover_pulse_location.target.z);
        fprintf(stderr, "contiguous planned frames=%u max_draw_tcp_error=%.6f mm\n",
                written, hover_plan_max_draw_tcp_error_mm());
        if (written != 0U) {
            const ServoFrame *last = &writing[written - 1U];
            const Tip last_tip = v4_path_tip(model, *last);
            float last_q[SERVO_AXES];
            v4_path_angles(model, *last, last_q);
            fprintf(stderr, "last valid frame=%u pwm=%u,%u,%u,%u tip=(%.3f,%.3f,%.3f) "
                    "q_deg=(%.3f,%.3f,%.3f,%.3f)\n", written - 1U,
                    (*last)[0], (*last)[1], (*last)[2], (*last)[3],
                    last_tip.x, last_tip.y, last_tip.z,
                    last_q[0] * 57.29577951f, last_q[1] * 57.29577951f,
                    last_q[2] * 57.29577951f, last_q[3] * 57.29577951f);
        }
        fprintf(stderr, "last pulse rejection: joint=%u requested=%ld range=[%u,%u]\n",
                g_v4_pulse_rejection.joint, g_v4_pulse_rejection.requested_us,
                g_v4_pulse_rejection.low_us, g_v4_pulse_rejection.high_us);
    }
    assert(status == MOTION_OK);
    assert(strokes == 1U && memcmp(writing[0], model->home_pulse, sizeof(ServoFrame)) == 0);
    check_frames(writing, count, model->home_pulse);
    for (unsigned i = 0U; i < count; ++i) {
        const Tip tip = v4_path_tip(model, writing[i]);
        if (fabsf(tip.z - draw) > 0.30f) {
            continue;
        }
        if (contacts++ == 0U) {
            first = tip;
        }
        last = tip;
        corner_error = fminf(corner_error, tip_distance(corner, tip));
        assert(fminf(fabsf(tip.y + left), fabsf(tip.x - bottom)) < 0.55f);
    }
    assert(contacts > 0U && tip_distance(start, first) < 0.55f);
    assert(tip_distance(end, last) < 0.55f && corner_error < 0.35f);
    check_drawing_span(count, 2.0f * left, top - bottom);
    const PathStats normal = measure(model, count);
    const PathStats returns = measure_input_returns(model, count, model->home_pulse);
    printf("%s L: oriented start, corner and end checked, %u frames\n",
           preset_mode ? "preset" : "handwriting", count);
    print_stats(UINT8_MAX + 2U, count, model, &normal, &returns);
}

static void check_workspace_accuracy(const V4PathModel *model)
{
    float exact = 0.0f, quantized = 0.0f;
    ServoFrame previous;
    memcpy(previous, model->home_pulse, sizeof previous);
    for (int dx = -4; dx <= 4; dx += 4) {
        for (int y = -28; y <= 28; y += 7) {
            const float levels[] = {model->surface.draw_z_mm, model->surface.hover_z_mm,
                                    model->surface.transit_z_mm};
            for (unsigned level = 0U; level < sizeof levels / sizeof levels[0]; ++level) {
                const Tip target = {model->surface.writing_x_mm + dx, (float)y, levels[level]};
                ServoFrame pulse;
                const V4Move move = level == 0U ? V4_MOVE_DRAW : V4_MOVE_TRANSIT;
                assert(v4_path_solve(model, target, previous, move, pulse) == MOTION_OK);
                float q[SERVO_AXES];
                v4_path_angles(model, pulse, q);
                const V4Geometry *geometry = &v4_mechanical_calibration.geometry;
                const Tip raw = v4_joint_fk(geometry, q);
                assert(v4_joint_ik(geometry, raw, q[SERVO_WRIST], q) == MOTION_OK);
                exact = fmaxf(exact, tip_distance(v4_joint_fk(geometry, q), raw));
                quantized = fmaxf(quantized, tip_distance(v4_path_tip(model, pulse), target));
                memcpy(previous, pulse, sizeof previous);
            }
        }
    }
    assert(exact <= 0.05f && quantized <= 0.35f);
    printf("workspace_check points=81 exact_mm=%.5f quantized_mm=%.5f\n", exact, quantized);
}
#endif

static int audit_production_plans(void)
{
    V4PathModel model;
    assert(v4_path_model_init(&model) == MOTION_OK);
    unsigned contacts = 0U, plans = 0U, accepted = 0U;
    for (int dx = -4; dx <= 4; ++dx) {
        const Tip target = {model.surface.writing_x_mm + dx, 0.0f, model.surface.draw_z_mm};
        ServoFrame pulse;
        if (v4_path_solve(&model, target, model.home_pulse, V4_MOVE_DRAW, pulse) == MOTION_OK) {
            assert(v4_path_spring_compression(&model, pulse) == 0.0f);
            assert(tip_distance(v4_path_tip(&model, pulse), target) <= 0.35f);
            ++contacts;
        }
    }
    printf("Valid zero-preload contacts: %u/9\n", contacts);
    for (unsigned id = 1U; id <= UINT8_MAX; ++id) {
        const PresetData *preset;
        if (!preset_get((uint8_t)id, &preset)) {
            continue;
        }
        ++plans;
        unsigned count, strokes;
        const MotionStatus status = hover_plan(NULL, 0U, preset, (uint8_t)id, writing,
                                               REPLAY_FRAME_LIMIT, &count, &strokes);
        printf("Preset %u status=%u frames=%u", id, (unsigned)status, count);
        if (status == MOTION_OK) {
            ++accepted;
            check_frames(writing, count, model.home_pulse);
        } else if (status == PULSE_LIMIT) {
            printf(" S%u %ld us outside [%u,%u] at (%.2f, %.2f, %.2f)",
                   g_v4_pulse_rejection.joint, g_v4_pulse_rejection.requested_us,
                   g_v4_pulse_rejection.low_us, g_v4_pulse_rejection.high_us,
                   g_hover_pulse_location.target.x, g_hover_pulse_location.target.y,
                   g_hover_pulse_location.target.z);
        }
        puts("");
    }
    printf("Accepted %u/%u preset plans\n", accepted, plans);
    return contacts == 9U && plans == 9U && accepted == plans ? 0 : 1;
}

static Tip captured_targets[REPLAY_FRAME_LIMIT];

static void capture_target(unsigned frame, Tip target)
{
    captured_targets[frame] = target;
}

static int dump_fidelity(void)
{
    static const StrokeRecord letter[] = {{80,60,0}, {80,160,0}, {160,160,0}};
    static const StrokeRecord square[] = {{60,60,0}, {160,60,0}, {160,160,0},
                                         {60,160,0}, {60,60,0}};
    V4PathModel model;
    if (v4_path_model_init(&model) != MOTION_OK) return 1;

    puts("case,stage,stroke,frame,x,y,z,s1,s2,s3,s4,j1,j2,j3,j4,tilt");
    static const char *names[] = {"MIT", "L", "Square", "HAPPY", "ANGRY", "THINKING",
                                  "NANO", "HARDWARE", "ROBOT", "UPENN", "YALE"};
    static const uint8_t ids[] = {PRESET_MIT, 0U, 0U, PRESET_HAPPY, PRESET_ANGRY,
                                 PRESET_THINKING, PRESET_NANO, PRESET_HARDWARE,
                                 PRESET_ROBOT, PRESET_UPENN, PRESET_YALE};
    for (unsigned test = 0U; test < sizeof ids / sizeof ids[0]; ++test) {

        const PresetData *preset = NULL;
        const StrokeRecord *records = test == 1U ? letter : square;
        const unsigned n = test == 1U ? 3U : 5U;
        const uint8_t id = ids[test];
        if (id != 0U && !preset_get(id, &preset)) return 1;
        float pixels_x[384], pixels_y[384];
        unsigned stroke_ids[384];
        const unsigned source_count = preset ? preset->total : n;
        if (source_count > 384U) return 1;
        float lo_x = INFINITY, lo_y = INFINITY, hi_x = -INFINITY, hi_y = -INFINITY;
        unsigned group = 0U;
        for (unsigned i = 0U; i < source_count; ++i) {
            if (preset && i == preset->offset[group + 1U]) ++group;
            stroke_ids[i] = group;
            pixels_x[i] = preset ? preset->points[i].x / 64.0f : records[i].x;
            pixels_y[i] = preset ? preset->points[i].y / 64.0f : records[i].y;
            lo_x = fminf(lo_x, pixels_x[i]); hi_x = fmaxf(hi_x, pixels_x[i]);
            lo_y = fminf(lo_y, pixels_y[i]); hi_y = fmaxf(hi_y, pixels_y[i]);
        }
        unsigned frames, strokes;
        hover_trace_draw_target = capture_target;
        hover_trace_frames = trace_frames;
        memset(frame_phase, 255, sizeof frame_phase);
        const clock_t began = clock();
        const MotionStatus status = hover_plan(preset ? NULL : records, preset ? 0U : n,
                                               preset, id, writing, REPLAY_FRAME_LIMIT,
                                               &frames, &strokes);
        hover_trace_draw_target = NULL;
        hover_trace_frames = NULL;
        if (status != MOTION_OK) {
            fprintf(stderr, "%s failed, motion=%u\n", names[test], (unsigned)status);
            return 1;
        }
        fprintf(stderr, "%s frames=%u strokes=%u host_ms=%.2f\n", names[test], frames, strokes,
                1000.0 * (double)(clock() - began) / CLOCKS_PER_SEC);
        for (unsigned i = 0U; i < source_count; ++i) {
            const float x = model.surface.writing_x_mm -
                (pixels_y[i] - 0.5f * (lo_y + hi_y)) * V4_WRITING_MM_PER_PIXEL;
            const float y = (pixels_x[i] - 0.5f * (lo_x + hi_x)) * V4_WRITING_MM_PER_PIXEL;
            printf("%s,A,%u,%u,%.6f,%.6f,%.6f,,,,,,,,,\n", names[test],
                   stroke_ids[i], i, x, y, model.surface.draw_z_mm);
        }
        unsigned segment = 0U;
        for (unsigned i = 1U; i < frames; ++i) {
            if (frame_phase[i] != DRAW) continue;
            if (frame_phase[i - 1U] != DRAW) ++segment;
            const Tip target = captured_targets[i];
            const Tip tcp = v4_path_tip(&model, writing[i]);
            printf("%s,B,%u,%u,%.6f,%.6f,%.6f,,,,,,,,,\n", names[test],
                   segment - 1U, i, target.x, target.y, target.z);
            float q[SERVO_AXES], sensitivity[SERVO_AXES];
            v4_path_angles(&model, writing[i], q);
            for (unsigned axis = 0U; axis < SERVO_AXES; ++axis) {
                ServoFrame next;
                memcpy(next, writing[i], sizeof next);
                ++next[axis];
                sensitivity[axis] = tip_distance(v4_path_tip(&model, next), tcp);
            }
            printf("%s,C,%u,%u,%.6f,%.6f,%.6f,%u,%u,%u,%u,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                   names[test], segment - 1U, i, tcp.x, tcp.y, tcp.z,
                   writing[i][0], writing[i][1], writing[i][2], writing[i][3],
                   sensitivity[0], sensitivity[1], sensitivity[2], sensitivity[3],
                   v4_pen_tilt(q) * 57.29577951f);
        }
        if (segment != strokes) return 1;
    }
    return 0;
}
static const StrokeRecord handwriting[] = {
    {40, 40, 0}, {65, 45, 0}, {80, 47, 0},
    {100, 65, 1}, {120, 67, 1}, {140, 70, 1},
};

static void dump_replay_trace(const char *name, const V4PathModel *model, unsigned frames)
{
    for (unsigned i = 0U; i < frames; ++i) {
        const Tip tip = v4_path_tip(model, writing[i]);
        printf("%s,%u,%.3f,%u,%.6f,%.6f,%.6f,%u,%u,%u,%u\n",
               name, i, i * (SERVO_PERIOD_US * 1.0e-6),
               frame_phase[i], tip.x, tip.y, tip.z,
               writing[i][0], writing[i][1], writing[i][2], writing[i][3]);
    }
}

static int dump_transitions(void)
{
    const PresetData *mit;
    V4PathModel model;
    if (!preset_get(PRESET_MIT, &mit) || v4_path_model_init(&model) != MOTION_OK) return 1;

    puts("case,frame,time_s,phase,x,y,z,s1,s2,s3,s4");
    for (unsigned preset = 0U; preset < 2U; ++preset) {
        unsigned frames, strokes;
        memset(frame_phase, HOVER_TRACE_HOME, sizeof frame_phase);
        hover_trace_frames = trace_frames;
        const MotionStatus status = hover_plan(preset ? NULL : handwriting,
            preset ? 0U : sizeof handwriting / sizeof handwriting[0],
            preset ? mit : NULL, preset ? PRESET_MIT : 0U,
            writing, REPLAY_FRAME_LIMIT, &frames, &strokes);
        hover_trace_frames = NULL;
        if (status != MOTION_OK || strokes != (preset ? mit->count : 2U)) return 1;
        dump_replay_trace(preset ? "MIT" : "Handwriting", &model, frames);
        if (!preset) {
            unsigned first = 1U;
            while (first < frames && frame_phase[first] != DRAW) ++first;
            unsigned end = first;
            while (end < frames && frame_phase[end] == DRAW) ++end;
            if (first == end) return 1;
            ServoFrame current;
            memcpy(current, writing[first + (end - first) / 2U], sizeof current);
            if (hover_return_plan(current, writing, REPLAY_FRAME_LIMIT, &frames) != MOTION_OK) return 1;
            memset(frame_phase, HOVER_TRACE_HOME, frames);
            dump_replay_trace("B1 return", &model, frames);
        }
    }
    return 0;
}


int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IONBF, 0U);
    if (argc == 2 && strcmp(argv[1], "--fidelity") == 0) return dump_fidelity();
    if (argc == 2 && strcmp(argv[1], "--transition-trace") == 0) return dump_transitions();
    if (argc == 2 && strcmp(argv[1], "--production-audit") == 0) {
        return audit_production_plans();
    }
    ServoFrame home;
    assert(hover_home_frame(home) == MOTION_OK);
    V4PathModel model;
    assert(v4_path_model_init(&model) == MOTION_OK);
    assert(memcmp(home, model.home_pulse, sizeof home) == 0);
    printf("home xyz=%.2f,%.2f,%.2f pwm=%u,%u,%u,%u\n", model.home.x, model.home.y,
           model.home.z, home[0], home[1], home[2], home[3]);
    printf("paper=%.3f draw=%.3f hover=%.3f transit=%.3f center_x=%.3f\n",
           model.surface.paper_z_mm, model.surface.draw_z_mm, model.surface.hover_z_mm,
           model.surface.transit_z_mm, model.surface.writing_x_mm);
#if MOTIONSCRIBE_PHASE2_MODE >= 2
    if (MOTIONSCRIBE_CONTACT_TILT_DEG >= 25.0f) {
        check_workspace_accuracy(&model);
        check_demo_l(&model, false);
    check_demo_l(&model, true);
    }
#endif

    const size_t record_count = sizeof handwriting / sizeof handwriting[0];
    unsigned handwriting_frames, handwriting_strokes;
    assert(hover_plan(handwriting, record_count, NULL, 0U, writing, 2U,
                      &handwriting_frames, &handwriting_strokes) == FULL);
    assert(handwriting_frames == 0U);
    const bool strict_tilt = MOTIONSCRIBE_PHASE2_MODE >= 2 &&
                             MOTIONSCRIBE_CONTACT_TILT_DEG < 25.0f;
    const MotionStatus hand_status = hover_plan(handwriting, record_count, NULL, 0U, writing,
        REPLAY_FRAME_LIMIT, &handwriting_frames, &handwriting_strokes);
    if (strict_tilt && hand_status == JOINT_LIMIT) {
        assert(handwriting_frames == 0U);
        puts("handwriting rejected by planning");
    } else {
        assert(hand_status == MOTION_OK && handwriting_strokes == 2U);
        assert(memcmp(writing[0], home, sizeof home) == 0);
        check_frames(writing, handwriting_frames, home);
        check_two_stroke_lifts(handwriting_frames);
        check_drawing_span(handwriting_frames, 12.4959f, 3.74877f);
        const PathStats hand = measure(&model, handwriting_frames);
        const PathStats hand_return = measure_input_returns(&model, handwriting_frames, home);
        print_stats(0U, handwriting_frames, &model, &hand, &hand_return);
    }

    static const StrokeRecord square[] = {
        {100, 100, 0}, {200, 100, 0}, {200, 200, 0}, {100, 200, 0}, {100, 100, 0},
    };
    bool square_passed = false;
    const MotionStatus square_status = hover_plan(square, sizeof square / sizeof square[0],
        NULL, 0U, writing, REPLAY_FRAME_LIMIT, &handwriting_frames, &handwriting_strokes);
    if (strict_tilt && square_status == JOINT_LIMIT) {
        assert(handwriting_frames == 0U);
        puts("custom square rejected by planning");
    } else if (square_status == MOTION_OK) {
        square_passed = true;
        check_drawing_span(handwriting_frames, 12.4959f, 12.4959f);
        const PathStats custom = measure(&model, handwriting_frames);
        const PathStats custom_return = measure_input_returns(&model, handwriting_frames, home);
        print_stats(UINT8_MAX + 1U, handwriting_frames, &model, &custom, &custom_return);
    } else {
        fprintf(stderr, "Square status %u: S%u %ld us outside [%u,%u], XYZ (%.2f,%.2f,%.2f), phase %d.\n",
                square_status, g_v4_pulse_rejection.joint, g_v4_pulse_rejection.requested_us,
                g_v4_pulse_rejection.low_us, g_v4_pulse_rejection.high_us,
                g_hover_pulse_location.target.x, g_hover_pulse_location.target.y,
                g_hover_pulse_location.target.z, g_hover_pulse_location.phase);
        assert(handwriting_frames == 0U);
    }

#if MOTIONSCRIBE_PHASE2_MODE < 2
    static const StrokeRecord lines[][2] = {
        {{100, 100, 0}, {200, 100, 0}},
        {{100, 100, 0}, {100, 200, 0}},
    };
    bool lines_passed = true;
    for (unsigned line = 0U; line < 2U; ++line) {
        const bool across = line == 0U;
        unsigned count, strokes;
        const char *name = across ? "Horizontal" : "Vertical";
        const float half = 50.0f * V4_WRITING_MM_PER_PIXEL;
        const Tip endpoints[] = {
            {model.surface.writing_x_mm - (across ? 0.0f : half),
             across ? -half : 0.0f, model.surface.draw_z_mm},
            {model.surface.writing_x_mm + (across ? 0.0f : half),
             across ? half : 0.0f, model.surface.draw_z_mm},
        };
        float yaw[2];
        for (unsigned i = 0U; i < 2U; ++i) {
            float q[ARM_JOINTS];
            assert(v4_ik_angles(endpoints[i], q) == MOTION_OK);
            yaw[i] = q[0] * 57.29577951f;
        }
        printf("%s line: Cartesian delta XY %.3f, %.3f mm, S1 yaw %.3f to %.3f deg\n",
               name, endpoints[1].x - endpoints[0].x, endpoints[1].y - endpoints[0].y, yaw[0], yaw[1]);
        const MotionStatus status = hover_plan(lines[line], 2U, NULL, 0U, writing,
                                             REPLAY_FRAME_LIMIT, &count, &strokes);
        if (status != MOTION_OK) {
            fprintf(stderr, "%s line status %u: S%u %ld us outside [%u,%u], phase %d.\n",
                    name, status, g_v4_pulse_rejection.joint, g_v4_pulse_rejection.requested_us,
                    g_v4_pulse_rejection.low_us, g_v4_pulse_rejection.high_us,
                    g_hover_pulse_location.phase);
            assert(count == 0U);
            lines_passed = false;
            continue;
        }
        assert(strokes == 1U);
        check_frames(writing, count, home);
        const PathStats path = measure(&model, count);
        measure_input_returns(&model, count, home);
        if (across) {
            assert(path.lo[0] < home[0] && path.hi[0] > home[0]);
#ifdef MOTIONSCRIBE_COMPAT_ROLL
            assert(path.hi[SERVO_WRIST] - path.lo[SERVO_WRIST] >= 15U);
#endif
        } else {
            assert(path.lo[0] == home[0] && path.hi[0] == home[0]);
            assert(path.lo[SERVO_WRIST] == home[SERVO_WRIST] && path.hi[SERVO_WRIST] == home[SERVO_WRIST]);
        }
        for (unsigned axis = 0U; axis < SERVO_AXES; ++axis) {
            printf("%s line: S%u PWM %u-%u us, max step %u us\n",
                   name, axis + 1U, path.lo[axis], path.hi[axis], path.step[axis]);
        }
        printf("%s line: frames=%u time=%.2fs draw_step=%.3f tcp_error=%.3f "
               "joint_speed=%.2f joint_accel=%.1f deg/s^2\n",
               name, count, (count - 1U) * (float)SERVO_PERIOD_US * 1.0e-6f,
               path.draw_tcp_step_mm, path.draw_tcp_error_mm,
               path.draw_joint_speed_deg_s, path.draw_joint_accel_deg_s2);
    }
#endif

#if MOTIONSCRIBE_PHASE2_MODE >= 2 || defined(MOTIONSCRIBE_COMPAT_ROLL)
    // A short rest-to-rest segment and one full circle through the same handwriting API.
    static const StrokeRecord short_stroke[] = {{100, 100, 0}, {100, 100, 0}, {101, 100, 0}};
    StrokeRecord circle[33];
    for (unsigned i = 0U; i < 32U; ++i) {
        const float angle = V4_RAD(360.0f * i / 32.0f);
        circle[i] = (StrokeRecord){100 + (int32_t)lroundf(32.0f * cosf(angle)),
                                   100 + (int32_t)lroundf(32.0f * sinf(angle)), 0};
    }
    circle[32] = circle[0];
    const StrokeRecord *cases[] = {short_stroke, circle};
    const unsigned lengths[] = {sizeof short_stroke / sizeof short_stroke[0],
                                sizeof circle / sizeof circle[0]};
    for (unsigned i = 0U; i < 2U; ++i) {
        unsigned count, strokes;
        const MotionStatus status = hover_plan(cases[i], lengths[i], NULL, 0U, writing,
                                               REPLAY_FRAME_LIMIT, &count, &strokes);
        if (strict_tilt && status == JOINT_LIMIT) {
            assert(count == 0U);
            continue;
        }
        assert(status == MOTION_OK && strokes == 1U);
        check_frames(writing, count, home);
        if (i == 1U) {
            const float diameter = 64.0f * V4_WRITING_MM_PER_PIXEL;
            check_drawing_span(count, diameter, diameter);
        }
        const PathStats path = measure(&model, count);
        measure_input_returns(&model, count, home);
        printf("%s: frames=%u TCP error=%.3f mm\n", i == 0U ? "short stroke" : "circle",
               count, path.draw_tcp_error_mm);
    }
#endif

    unsigned tested = 0U, checked_presets = 0U, accepted_presets = 0U;
    for (unsigned id = 1U; id <= UINT8_MAX; ++id) {
        const PresetData *preset;
        if (!preset_get((uint8_t)id, &preset)) {
            continue;
        }
        unsigned count, strokes;
        hover_trace_frames = trace_frames;
        const clock_t plan_start = clock();
        const MotionStatus status = hover_plan(NULL, 0U, preset, (uint8_t)id, writing,
                                               REPLAY_FRAME_LIMIT, &count, &strokes);
        const double plan_ms = 1000.0 * (double)(clock() - plan_start) / CLOCKS_PER_SEC;
        hover_trace_frames = NULL;
        ++checked_presets;
        if (strict_tilt && status == JOINT_LIMIT) {
            assert(count == 0U);
            printf("preset=%u rejected by planning\n", id);
            continue;
        }
        if (status != MOTION_OK) {
            fprintf(stderr, "Preset %u failed with status %u at frame %u, phase %d.\n",
                    id, status, g_hover_pulse_location.next_frame, g_hover_pulse_location.phase);
            if (status == PULSE_LIMIT) {
                fprintf(stderr, "S%u %ld us outside [%u,%u] at XYZ (%.2f,%.2f,%.2f) mm.\n",
                        g_v4_pulse_rejection.joint, g_v4_pulse_rejection.requested_us,
                        g_v4_pulse_rejection.low_us, g_v4_pulse_rejection.high_us,
                        g_hover_pulse_location.target.x, g_hover_pulse_location.target.y,
                        g_hover_pulse_location.target.z);
            }
            assert(count == 0U);
            continue;
        }
        assert(strokes == preset->count);
        assert(memcmp(writing[0], home, sizeof home) == 0);
        if (id == PRESET_MIT) {
            assert(preset->total == 29U && strokes == 6U);
            float starts[6];
            unsigned stroke = 0U;
            for (unsigned i = 1U; i < count; ++i) {
                if (frame_phase[i] == DRAW && frame_phase[i - 1U] != DRAW) {
                    assert(stroke < 6U);
                    starts[stroke++] = v4_path_tip(&model, writing[i]).y;
                }
            }
            assert(stroke == 6U);
            assert(starts[0] < -15.0f);
            for (unsigned i = 1U; i <= 3U; ++i) {
                assert(fabsf(starts[i]) < 8.0f);
            }
            assert(starts[4] > 8.0f && starts[5] > 8.0f);
            printf("MIT stroke start Y (mm): %.2f %.2f %.2f %.2f %.2f %.2f\n",
                   starts[0], starts[1], starts[2], starts[3], starts[4], starts[5]);
            check_drawing_span(count, 44.925f, 12.0f);
        } else if (id == PRESET_ROBOT) {
            check_drawing_span(count, 90.33f, 9.18f);
        }
        check_frames(writing, count, home);
        const PathStats normal = measure(&model, count);
        PathStats abort = {.lo = {65535, 65535, 65535, 65535}, .rigid_gap_mm = INFINITY};
        unsigned rejected_returns = 0U;
        unsigned longest_return = 0U;
        const clock_t abort_start = clock();
        for (unsigned frame = 0U; frame < count; ++frame) {
            unsigned return_count;
            const MotionStatus returned = hover_return_plan(writing[frame], returning,
                                                           REPLAY_FRAME_LIMIT, &return_count);
            if (returned == PULSE_LIMIT) {
                if (rejected_returns == 0U) {
                    printf("preset=%u abort_start=%u rejected S%u %ld us outside [%u,%u] at %.2f,%.2f,%.2f mm phase=%d\n",
                           id, frame, g_v4_pulse_rejection.joint, g_v4_pulse_rejection.requested_us,
                           g_v4_pulse_rejection.low_us, g_v4_pulse_rejection.high_us,
                           g_hover_pulse_location.target.x, g_hover_pulse_location.target.y,
                           g_hover_pulse_location.target.z, g_hover_pulse_location.phase);
                }
                unsigned checked_count;
                assert(return_count == 0U);
                assert(hover_return_plan(writing[frame], NULL, REPLAY_FRAME_LIMIT,
                                         &checked_count) == PULSE_LIMIT && checked_count == 0U);
                ++rejected_returns;
                continue;
            }
            assert(returned == MOTION_OK);
            unsigned checked_count;
            assert(hover_return_plan(writing[frame], NULL, REPLAY_FRAME_LIMIT,
                                     &checked_count) == MOTION_OK && checked_count == return_count);
            assert(memcmp(returning[0], writing[frame], sizeof home) == 0);
            check_frames(returning, return_count, home);
            track_bounds(&abort, &model, returning, return_count);
            if (return_count > longest_return) longest_return = return_count;
            ++tested;
        }
        accepted_presets += rejected_returns == 0U;
        print_stats(id, count, &model, &normal, &abort);
        print_phase_stats(&model, count);
        printf("  longest abort=%u frames\n", longest_return);
        printf("  host plan=%.1f ms exhaustive abort audit=%.1f ms\n", plan_ms,
               1000.0 * (double)(clock() - abort_start) / CLOCKS_PER_SEC);
    }
    assert(checked_presets == 9U);
    printf("Checked %u preset plans, accepted %u, validated %u abort-return starting frames.\n",
           checked_presets, accepted_presets, tested);
#if MOTIONSCRIBE_PHASE2_MODE < 2
    assert(lines_passed);
#endif
    if (!strict_tilt) {
        assert(square_passed);
        assert(accepted_presets == 9U);
    }
    return 0;
}
