#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hover_plan.h"
#include "v4_coordination.h"
#include "v4_calibration_config.h"

static ServoFrame writing[REPLAY_FRAME_LIMIT];
static ServoFrame returning[REPLAY_FRAME_LIMIT];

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
    unsigned travel[SERVO_AXES], reversals[SERVO_AXES];
    float tilt_deg, lower_tilt_deg, roll_side_mm, spring_mm, rigid_gap_mm;
} PathStats;

static void track_bounds(PathStats *stats, const V4PathModel *model,
                         const ServoFrame *frames, unsigned count)
{
    for (unsigned i = 0U; i < count; ++i) {
#if MOTIONSCRIBE_PHASE2_MODE >= 2
        stats->rigid_gap_mm = fminf(stats->rigid_gap_mm, v4_path_rigid_clearance(model, frames[i]));
        stats->spring_mm = fmaxf(stats->spring_mm, v4_path_spring_compression(model, frames[i]));
        assert(stats->rigid_gap_mm > 0.0f && isfinite(stats->spring_mm));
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
    for (unsigned frame = 0U; frame < count; ++frame) {
        if (frame != 0U) {
            for (unsigned a = 0U; a < SERVO_AXES; ++a) {
                const int step = (int)writing[frame][a] - writing[frame - 1U][a];
                stats.travel[a] += (unsigned)abs(step);
                const int direction = (step > 0) - (step < 0);
                if (direction != 0) {
                    stats.reversals[a] += prior[a] != 0 && direction != prior[a];
                    prior[a] = direction;
                }
            }
        }
        const Tip tip = v4_path_tip(model, writing[frame]);
        const bool contact = fabsf(tip.z - model->surface.draw_z_mm) <= 0.30f;
        const bool lowering = tip.z > model->surface.draw_z_mm + 0.30f &&
                              tip.z <= model->surface.hover_z_mm + 0.30f && tip.z < previous_z;
        previous_z = tip.z;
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
            }
            if (lowering) {
                stats.lower_tilt_deg = fmaxf(stats.lower_tilt_deg, tilt);
            }
        }
    }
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
    printf("preset=%u frames=%u tilt=%.2f lower_tilt=%.2f roll_y=%.2f spring=%.3f/%.3f gap=%.3f/%.3f\n",
           id, count, normal->tilt_deg, normal->lower_tilt_deg, normal->roll_side_mm,
           normal->spring_mm, returns->spring_mm, normal->rigid_gap_mm, returns->rigid_gap_mm);
    for (unsigned a = 0U; a < SERVO_AXES; ++a) {
        const float slope = fabsf(model->signed_us_per_rad[a]);
        const float deg_per_us = slope == 0.0f ? 0.0f : 57.29577951f / slope;
        printf("  S%u normal=%u-%u abort=%u-%u step_us=%u/%u peak_deg_s=%.2f/%.2f "
               "total_deg=%.2f reversals=%u\n", a + 1U, normal->lo[a], normal->hi[a],
               returns->lo[a], returns->hi[a], normal->step[a], returns->step[a],
               normal->step[a] * deg_per_us * 50.0f, returns->step[a] * deg_per_us * 50.0f,
               normal->travel[a] * deg_per_us, normal->reversals[a]);
    }
}

#if MOTIONSCRIBE_PHASE2_MODE >= 2
static void check_demo_l(const V4PathModel *model)
{
    static const StrokeRecord letter[] = {{80, 60, 0}, {80, 160, 0}, {160, 160, 0}};
    const float left = -40.0f * V4_WRITING_MM_PER_PIXEL;
    const float top = model->surface.writing_x_mm - 50.0f * V4_WRITING_MM_PER_PIXEL;
    const float bottom = model->surface.writing_x_mm + 50.0f * V4_WRITING_MM_PER_PIXEL;
    const float draw = model->surface.draw_z_mm;
    const Tip start = {top, left, draw}, corner = {bottom, left, draw};
    const Tip end = {bottom, -left, draw};
    unsigned count, strokes, contacts = 0U;
    Tip first = {0}, last = {0};
    float corner_error = INFINITY;
    assert(hover_plan(letter, 3U, NULL, 0U, writing, REPLAY_FRAME_LIMIT, &count, &strokes) == MOTION_OK);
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
        assert(fminf(fabsf(tip.y - left), fabsf(tip.x - bottom)) < 0.55f);
    }
    assert(contacts > 0U && tip_distance(start, first) < 0.55f);
    assert(tip_distance(end, last) < 0.55f && corner_error < 0.35f);
    check_drawing_span(count, -2.0f * left, bottom - top);
    const PathStats normal = measure(model, count);
    const PathStats returns = measure_input_returns(model, count, model->home_pulse);
    printf("demo L: upright start, corner and end checked, %u frames\n", count);
    print_stats(UINT8_MAX + 2U, count, model, &normal, &returns);
}

static void check_workspace_accuracy(const V4PathModel *model)
{
    float exact = 0.0f, quantized = 0.0f;
    ServoFrame previous;
    memcpy(previous, model->home_pulse, sizeof previous);
    for (int x = 145; x <= 153; x += 4) {
        for (int y = -28; y <= 28; y += 7) {
            const float levels[] = {model->surface.draw_z_mm, model->surface.hover_z_mm,
                                    model->surface.transit_z_mm};
            for (unsigned level = 0U; level < sizeof levels / sizeof levels[0]; ++level) {
                const Tip target = {(float)x, (float)y, levels[level]};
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

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0U);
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
        check_demo_l(&model);
    }
#endif

    static const StrokeRecord handwriting[] = {
        {40, 40, 0}, {65, 45, 0}, {80, 47, 0},
        {100, 65, 1}, {120, 67, 1}, {140, 70, 1},
    };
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
    }
#endif

    unsigned tested = 0U, checked_presets = 0U, accepted_presets = 0U;
    for (unsigned id = 1U; id <= UINT8_MAX; ++id) {
        const PresetData *preset;
        if (!preset_get((uint8_t)id, &preset)) {
            continue;
        }
        unsigned count, strokes;
        const MotionStatus status = hover_plan(NULL, 0U, preset, (uint8_t)id, writing,
                                               REPLAY_FRAME_LIMIT, &count, &strokes);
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
            check_drawing_span(count, 44.925f, 12.0f);
        } else if (id == PRESET_ROBOT) {
            check_drawing_span(count, 90.33f, 9.18f);
        }
        check_frames(writing, count, home);
        const PathStats normal = measure(&model, count);
        PathStats abort = {.lo = {65535, 65535, 65535, 65535}, .rigid_gap_mm = INFINITY};
        unsigned rejected_returns = 0U;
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
            ++tested;
        }
        accepted_presets += rejected_returns == 0U;
        print_stats(id, count, &model, &normal, &abort);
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
