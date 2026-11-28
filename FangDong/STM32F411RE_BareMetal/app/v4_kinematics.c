#include "v4_kinematics.h"
#include <math.h>

static const float shoulder_height_mm = 96.0f;
static const float upper_arm_mm = 65.0f;
#ifdef MOTIONSCRIBE_V4_1472_GEOMETRY
/* Nominal wrist frame at 1472 us: +X follows the forearm and wrist shaft.
 * S4 -> C lies on +X and C -> TCP lies on -Z at the reference wrist angle. */
static const float distal_x_mm = 60.0f + 58.0f;
static const float distal_z_mm = -73.0f;
#else
static const float distal_x_mm = 100.0f;
static const float distal_z_mm = 0.0f;
#endif
static const Tip pulse_reference_tip = {150.0f, 0.0f, 110.0f};
static const uint16_t pulse_reference_us[ARM_JOINTS] = {1472U, 1492U, 1162U};
static const int pulse_direction[ARM_JOINTS] = {-1, -1, 1};
static const float us_per_rad = 1856.0f / 3.14159265358979323846f;

const Tip v4_hover_park = {150.0f, 0.0f, 112.0f};
const PulseLimits v4_hover_limits = {{1432, 1432, 1101}, {1512, 1552, 1202}};
const PulseLimits v4_wide_hover_limits = {{1265, 1375, 990}, {1680, 1585, 1315}};

MotionStatus v4_ik_angles(Tip tip, float angles[ARM_JOINTS])
{
    if (!angles || !isfinite(tip.x) || !isfinite(tip.y) || !isfinite(tip.z)) {
        return BAD_INPUT;
    }

    const float height = tip.z - shoulder_height_mm;
    const float radius = hypotf(tip.x, tip.y);
    const float upper = upper_arm_mm, lower = hypotf(distal_x_mm, distal_z_mm);
    const float cosine = (radius * radius + height * height - upper * upper - lower * lower) /
                         (2.0f * upper * lower);
    if (tip.x <= 1.0f || fabsf(cosine) >= 0.995f) {
        return UNREACHABLE;
    }

    /* Keep the same elbow solution throughout the hover workspace. */
    const float elbow = -acosf(cosine);
    angles[0] = atan2f(tip.y, tip.x);
    angles[1] = atan2f(height, radius) -
                atan2f(lower * sinf(elbow), upper + lower * cosf(elbow));
    angles[2] = elbow - atan2f(distal_z_mm, distal_x_mm);
    return MOTION_OK;
}

Tip v4_fk_tip(const float angles[ARM_JOINTS])
{
    const float distal = angles[1] + angles[2];
    const float radius = upper_arm_mm * cosf(angles[1])
                       + distal_x_mm * cosf(distal) - distal_z_mm * sinf(distal);
    return (Tip){radius * cosf(angles[0]), radius * sinf(angles[0]),
        shoulder_height_mm + upper_arm_mm * sinf(angles[1])
            + distal_x_mm * sinf(distal) + distal_z_mm * cosf(distal)};
}

MotionStatus v4_calibration_init(V4Calibration *calibration)
{
    return v4_ik_angles(pulse_reference_tip, calibration->reference_angles) == MOTION_OK
           ? MOTION_OK : BAD_CONFIG;
}

Tip v4_pwm_to_tip(const uint16_t pulse[ARM_JOINTS], const V4Calibration *calibration)
{
    float angles[ARM_JOINTS];
    for (unsigned joint = 0U; joint < ARM_JOINTS; ++joint) {
        const int delta_us = (int)pulse[joint] - pulse_reference_us[joint];
        angles[joint] = calibration->reference_angles[joint]
                      + delta_us / (pulse_direction[joint] * us_per_rad);
    }
    return v4_fk_tip(angles);
}

MotionStatus v4_tip_to_pwm(Tip tip, const V4Calibration *calibration,
                           const PulseLimits *limits, uint16_t pulse[ARM_JOINTS])
{
    float angles[ARM_JOINTS];
    uint16_t candidate[ARM_JOINTS];

    MotionStatus status = v4_ik_angles(tip, angles);
    if (status != MOTION_OK) {
        return status;
    }
    if (tip_distance(v4_fk_tip(angles), tip) > 0.05f) {
        return TIP_ERROR;
    }

    for (unsigned joint = 0U; joint < ARM_JOINTS; ++joint) {
        const long us = lroundf(pulse_reference_us[joint] + pulse_direction[joint] * us_per_rad *
                                (angles[joint] - calibration->reference_angles[joint]));
        if (us < limits->low[joint] || us > limits->high[joint]) {
            return PULSE_LIMIT;
        }
        candidate[joint] = (uint16_t)us;
    }
    for (unsigned joint = 0U; joint < ARM_JOINTS; ++joint) {
        pulse[joint] = candidate[joint];
    }
    return MOTION_OK;
}
