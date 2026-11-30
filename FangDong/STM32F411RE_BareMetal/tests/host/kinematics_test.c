#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "v4_kinematics.h"

static void check_tip(Tip actual, Tip expected, float tolerance_mm)
{
    assert(tip_distance(actual, expected) < tolerance_mm);
}

int main(void)
{
    const float half_pi = 1.57079632679f;

    /* Hand-computed from the individual 65, 60, 58 and 73 mm vectors. */
    check_tip(v4_fk_tip((float[]){0.0f, 0.0f, 0.0f}),
              (Tip){183.0f, 0.0f, 23.0f}, 0.01f);
    check_tip(v4_fk_tip((float[]){half_pi, 0.0f, 0.0f}),
              (Tip){0.0f, 183.0f, 23.0f}, 0.01f);
    check_tip(v4_fk_tip((float[]){0.0f, 0.0f, half_pi}),
              (Tip){138.0f, 0.0f, 214.0f}, 0.01f);
    check_tip(v4_fk_tip((float[]){0.0f, half_pi, -half_pi}),
              (Tip){118.0f, 0.0f, 88.0f}, 0.01f);

    static const struct {
        Tip tip;
        uint16_t pulse[ARM_JOINTS];
    } cases[] = {
        {{150.0f,  0.0f, 110.0f}, {1472U, 1492U, 1162U}},
        {{150.0f,  0.0f, 112.0f}, {1472U, 1486U, 1164U}},
        {{149.0f,  6.0f, 111.0f}, {1448U, 1481U, 1154U}},
        {{152.0f, -6.0f, 113.0f}, {1495U, 1501U, 1186U}},
    };
    V4Calibration calibration;
    assert(v4_calibration_init(&calibration) == MOTION_OK);
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        float angles[ARM_JOINTS];
        uint16_t pulse[ARM_JOINTS];
        assert(v4_ik_angles(cases[i].tip, angles) == MOTION_OK);
        assert(angles[2] < 0.0f);
        check_tip(v4_fk_tip(angles), cases[i].tip, 0.05f);
        assert(v4_tip_to_pwm(cases[i].tip, &calibration, &v4_hover_limits, pulse) == MOTION_OK);
        assert(memcmp(pulse, cases[i].pulse, sizeof pulse) == 0);
        check_tip(v4_pwm_to_tip(pulse, &calibration), cases[i].tip, 0.30f);
    }

    float angles[ARM_JOINTS];
    assert(v4_ik_angles((Tip){NAN, 0.0f, 110.0f}, angles) == BAD_INPUT);
    assert(v4_ik_angles((Tip){400.0f, 0.0f, 110.0f}, angles) == UNREACHABLE);
    assert(v4_ik_angles((Tip){0.0f, 0.0f, 110.0f}, angles) == UNREACHABLE);
    /* A geometrically reachable point can still violate the pulse envelope. */
    const Tip outside_pulse_limit = {150.0f, 30.0f, 110.0f};
    uint16_t pulse[ARM_JOINTS] = {1U, 2U, 3U};
    assert(v4_ik_angles(outside_pulse_limit, angles) == MOTION_OK);
    assert(v4_tip_to_pwm(outside_pulse_limit, &calibration, &v4_hover_limits, pulse) == PULSE_LIMIT);
    assert(pulse[0] == 1U && pulse[1] == 2U && pulse[2] == 3U);
    puts("Passed V4 FK geometry, IK branch, PWM golden cases and rejection tests.");
    return 0;
}
