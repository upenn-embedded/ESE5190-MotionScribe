#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hover_plan.h"
#include "v4_kinematics.h"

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
    for (unsigned frame = 1U; frame < count; ++frame) {
        for (unsigned joint = 0U; joint < ARM_JOINTS; ++joint) {
            assert(abs((int)frames[frame][joint] - frames[frame - 1U][joint]) <= 2);
        }
    }
}

static void check_two_stroke_lifts(unsigned count)
{
    V4Calibration calibration;
    assert(v4_calibration_init(&calibration) == MOTION_OK);
    bool raised = false;
    unsigned lifts = 0U;
    for (unsigned frame = 0U; frame < count; ++frame) {
        const Tip tip = v4_pwm_to_tip(writing[frame], &calibration);
        assert(tip.z >= 111.65f && tip.z <= 115.35f);
        if (tip.z >= 114.70f && !raised) {
            ++lifts;
            raised = true;
        } else if (tip.z <= 112.30f) {
            raised = false;
        }
    }
    /* Initial approach, transfer between strokes, and final return. */
    assert(lifts == 3U && !raised);
}

int main(void)
{
    ServoFrame home;
    assert(hover_home_frame(home) == MOTION_OK);

    static const StrokeRecord handwriting[] = {
        {40, 40, 0}, {65, 45, 0}, {80, 47, 0},
        {100, 65, 1}, {120, 67, 1}, {140, 70, 1},
    };
    const size_t record_count = sizeof handwriting / sizeof handwriting[0];
    unsigned handwriting_frames, handwriting_strokes;
    assert(hover_plan(handwriting, record_count, NULL, 0U, writing, 2U,
                      &handwriting_frames, &handwriting_strokes) == FULL);
    assert(handwriting_frames == 0U);
    assert(hover_plan(handwriting, record_count, NULL, 0U, writing, REPLAY_FRAME_LIMIT,
                      &handwriting_frames, &handwriting_strokes) == MOTION_OK);
    assert(handwriting_strokes == 2U);
    assert(memcmp(writing[0], home, sizeof home) == 0);
    check_frames(writing, handwriting_frames, home);
    check_two_stroke_lifts(handwriting_frames);

    unsigned tested = 0U, presets = 0U;
    for (unsigned id = 1U; id <= UINT8_MAX; ++id) {
        const PresetData *preset;
        if (!preset_get((uint8_t)id, &preset)) {
            continue;
        }
        ++presets;
        unsigned count, strokes;
        assert(hover_plan(NULL, 0U, preset, (uint8_t)id, writing,
                          REPLAY_FRAME_LIMIT, &count, &strokes) == MOTION_OK);
        assert(memcmp(writing[0], home, sizeof home) == 0);
        check_frames(writing, count, home);
        for (unsigned frame = 0U; frame < count; ++frame) {
            unsigned return_count;
            assert(hover_return_plan(writing[frame], returning, REPLAY_FRAME_LIMIT,
                                     &return_count) == MOTION_OK);
            assert(memcmp(returning[0], writing[frame], sizeof home) == 0);
            check_frames(returning, return_count, home);
            ++tested;
        }
    }
    assert(presets != 0U);
    printf("Passed %u presets and %u abort-return starting frames.\n", presets, tested);
    return 0;
}
