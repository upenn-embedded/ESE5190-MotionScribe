#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "v4_coordination.h"
#include "v4_calibration_config.h"

static void check_tip(Tip actual, Tip expected, float tolerance_mm)
{
    assert(tip_distance(actual, expected) < tolerance_mm);
}

int main(void)
{
    const float half_pi = V4_HALF_PI;
    const V4Geometry geometry = v4_mechanical_calibration.geometry;
    const float right_angle[SERVO_AXES] = {0.0f, 0.0f, half_pi, 0.0f};
    check_tip(v4_joint_fk(&geometry, right_angle), (Tip){118, 0, 80}, 0.001f);
    const float pose[SERVO_AXES] = {0.12f, 0.31f, 1.22f, -0.18f};
    const Tip rolled_tip = v4_joint_fk(&geometry, pose);
    float solved[SERVO_AXES];
    assert(v4_joint_ik(&geometry, rolled_tip, pose[SERVO_WRIST], solved) == MOTION_OK);
    for (unsigned axis = 0U; axis < SERVO_AXES; ++axis) {
        assert(fabsf(solved[axis] - pose[axis]) < 0.0001f);
    }
    check_tip(v4_joint_fk(&geometry, solved), rolled_tip, 0.001f);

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
    float reference[SERVO_AXES], slope[SERVO_AXES];
    uint16_t reference_us[SERVO_AXES];
    v4_legacy_reference(&calibration, reference, reference_us, slope);
    assert(slope[0] < 0.0f && slope[1] > 0.0f && slope[2] < 0.0f && slope[3] == 0.0f);
    assert(fabsf(reference[1] + calibration.reference_angles[1] - half_pi) < 1e-6f);
    assert(fabsf(reference[2] + calibration.reference_angles[2]) < 1e-6f);
    V4Geometry old_geometry = geometry;
    old_geometry.shoulder_height_mm = V4_LEGACY_SHOULDER_MM;
    const uint16_t changed[] = {reference_us[0], reference_us[1] + 10U, reference_us[2] + 15U};
    reference[1] += 10.0f / slope[1];
    reference[2] += 15.0f / slope[2];
    check_tip(v4_joint_fk(&old_geometry, reference), v4_pwm_to_tip(changed, &calibration), 0.001f);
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
    const Tip outside_pulse_limit = {150.0f, 60.0f, 110.0f};
    uint16_t pulse[ARM_JOINTS] = {1U, 2U, 3U};
    assert(v4_ik_angles(outside_pulse_limit, angles) == MOTION_OK);
    assert(v4_tip_to_pwm(outside_pulse_limit, &calibration, &v4_hover_limits, pulse) == PULSE_LIMIT);
    assert(pulse[0] == 1U && pulse[1] == 2U && pulse[2] == 3U);
    puts("Passed V4 FK geometry, IK branch, PWM golden cases and rejection tests.");
    return 0;
}
