#include "v4_kinematics.h"
#include <math.h>
#include <string.h>

const V4Geometry v4_legacy_geometry = {
    .shoulder_height_mm = V4_LEGACY_SHOULDER_MM, .upper_arm_mm = V4_UPPER_ARM_MM,
#ifdef MOTIONSCRIBE_V4_1472_GEOMETRY
    .forearm_mm = V4_FOREARM_MM, .clamp_offset_mm = V4_WRIST_TO_CLAMP_MM,
    .pen_length_mm = V4_PEN_LENGTH_MM,
#else
    .forearm_mm = V4_LEGACY_ALTERNATE_FORWARD_MM,
#endif
};
static const Tip pulse_reference_tip = V4_LEGACY_REF_TIP;
static const uint16_t pulse_reference_us[ARM_JOINTS] = V4_LEGACY_REF_US;
static const float mechanical_slope[ARM_JOINTS] = V4_LEGACY_SIGNED_SLOPE;

#ifdef MOTIONSCRIBE_COMPAT_ROLL
const PulseLimits v4_hover_limits = V4_COMPAT_ROLL_WORK;
#else
const PulseLimits v4_hover_limits = V4_LEGACY_WORK;
#endif
const PulseLimits v4_wide_hover_limits = V4_LEGACY_OUTER;

static float legacy_slope(unsigned axis)
{
    return axis == 0U ? mechanical_slope[axis] : -mechanical_slope[axis];
}

volatile V4PulseRejection g_v4_pulse_rejection;

bool v4_check_pulse(unsigned axis, long us, unsigned low, unsigned high)
{
    if (us >= (long)low && us <= (long)high) {
        return true;
    }
    g_v4_pulse_rejection = (V4PulseRejection){axis + 1U, us, low, high};
    return false;
}

bool v4_pulse_within_limits(const uint16_t pulse[ARM_JOINTS], const PulseLimits *limits)
{
    for (unsigned axis = 0U; axis < ARM_JOINTS; ++axis) {
        const unsigned safe_low = v4_wide_hover_limits.low[axis];
        const unsigned safe_high = v4_wide_hover_limits.high[axis];
        const unsigned low = limits->low[axis] > safe_low ? limits->low[axis] : safe_low;
        const unsigned high = limits->high[axis] < safe_high ? limits->high[axis] : safe_high;
        if (!v4_check_pulse(axis, pulse[axis], low, high)) {
            return false;
        }
    }
    return true;
}

static Tip forward_pitch(const V4Geometry *g, float yaw, float shoulder, float elbow, float roll)
{
    const float phi = shoulder + elbow;
    const float forward = g->forearm_mm + g->clamp_offset_mm;
    const float down = g->pen_length_mm * cosf(roll);
    const float r = g->shoulder_forward_mm + g->upper_arm_mm * cosf(shoulder)
                  + forward * cosf(phi) + down * sinf(phi);
    const float s = g->shoulder_side_mm + g->pen_length_mm * sinf(roll);
    const float cy = cosf(yaw), sy = sinf(yaw);
    return (Tip){r * cy - s * sy, r * sy + s * cy,
                 g->shoulder_height_mm + g->upper_arm_mm * sinf(shoulder) +
                 forward * sinf(phi) - down * cosf(phi)};
}

static MotionStatus inverse_pitch(const V4Geometry *g, Tip tip, float roll,
                                 float angles[ARM_JOINTS])
{
    if (!angles || !isfinite(tip.x) || !isfinite(tip.y) || !isfinite(tip.z) || !isfinite(roll)) {
        return BAD_INPUT;
    }
    const float s = g->shoulder_side_mm + g->pen_length_mm * sinf(roll);
    const float r2 = tip.x * tip.x + tip.y * tip.y - s * s;
    if (tip.x <= 1.0f || r2 <= 0.0f) {
        return UNREACHABLE;
    }

    const float base_r = s == 0.0f ? hypotf(tip.x, tip.y) : sqrtf(r2);
    const float r = base_r - g->shoulder_forward_mm;
    const float h = tip.z - g->shoulder_height_mm;
    const float forward = g->forearm_mm + g->clamp_offset_mm;
    const float down = g->pen_length_mm * cosf(roll);
    const float distal = hypotf(forward, down);
    const float upper = g->upper_arm_mm;
    const float cosine = (r * r + h * h - upper * upper - distal * distal) /
                         (2.0f * upper * distal);
    if (r <= 0.0f || fabsf(cosine) >= 0.995f) {
        return UNREACHABLE;
    }

    const float elbow = -acosf(cosine);
    angles[0] = atan2f(tip.y, tip.x) - atan2f(s, base_r);
    angles[1] = atan2f(h, r) - atan2f(distal * sinf(elbow), upper + distal * cosf(elbow));
    angles[2] = elbow - atan2f(-down, forward);
    return MOTION_OK;
}

Tip v4_joint_fk(const V4Geometry *geometry, const float q[SERVO_AXES])
{
    return forward_pitch(geometry, q[0], V4_HALF_PI - q[1], -q[2], q[3]);
}

MotionStatus v4_joint_ik(const V4Geometry *geometry, Tip tip, float roll, float q[SERVO_AXES])
{
    float pitch[ARM_JOINTS];
    const MotionStatus status = inverse_pitch(geometry, tip, roll, pitch);
    if (status == MOTION_OK) {
        q[0] = pitch[0];
        q[1] = V4_HALF_PI - pitch[1];
        q[2] = -pitch[2];
        q[3] = roll;
    }
    return status;
}

float v4_pen_tilt(const float q[SERVO_AXES])
{
    const float down = cosf(V4_HALF_PI - q[1] - q[2]) * cosf(q[3]);
    return acosf(fmaxf(-1.0f, fminf(1.0f, down)));
}

MotionStatus v4_ik_angles(Tip tip, float angles[ARM_JOINTS])
{
    return inverse_pitch(&v4_legacy_geometry, tip, 0.0f, angles);
}

Tip v4_fk_tip(const float angles[ARM_JOINTS])
{
    return forward_pitch(&v4_legacy_geometry, angles[0], angles[1], angles[2], 0.0f);
}

MotionStatus v4_calibration_init(V4Calibration *calibration)
{
    return v4_ik_angles(pulse_reference_tip, calibration->reference_angles) == MOTION_OK
           ? MOTION_OK : BAD_CONFIG;
}

void v4_legacy_reference(const V4Calibration *calibration, float angle[SERVO_AXES],
                         uint16_t pulse[SERVO_AXES], float slope[SERVO_AXES])
{
    angle[0] = calibration->reference_angles[0];
    angle[1] = V4_HALF_PI - calibration->reference_angles[1];
    angle[2] = -calibration->reference_angles[2];
    angle[SERVO_WRIST] = 0.0f;
    memcpy(pulse, pulse_reference_us, sizeof pulse_reference_us);
    memcpy(slope, mechanical_slope, sizeof mechanical_slope);
    pulse[SERVO_WRIST] = V4_WRIST_ZERO_US;
    slope[SERVO_WRIST] = 0.0f;
}

Tip v4_pwm_to_tip(const uint16_t pulse[ARM_JOINTS], const V4Calibration *calibration)
{
    float angles[ARM_JOINTS];
    for (unsigned axis = 0U; axis < ARM_JOINTS; ++axis) {
        const int delta_us = (int)pulse[axis] - pulse_reference_us[axis];
        angles[axis] = calibration->reference_angles[axis] + delta_us / legacy_slope(axis);
    }
    return v4_fk_tip(angles);
}

MotionStatus v4_tip_to_pwm(Tip tip, const V4Calibration *calibration,
                          const PulseLimits *limits, uint16_t pulse[ARM_JOINTS])
{
    float angles[ARM_JOINTS];
    uint16_t candidate[ARM_JOINTS];
    const MotionStatus status = v4_ik_angles(tip, angles);
    if (status != MOTION_OK) {
        return status;
    }
    if (tip_distance(v4_fk_tip(angles), tip) > 0.05f) {
        return TIP_ERROR;
    }
    for (unsigned axis = 0U; axis < ARM_JOINTS; ++axis) {
        const long us = lroundf(pulse_reference_us[axis] +
                               legacy_slope(axis) * (angles[axis] - calibration->reference_angles[axis]));
        if (!v4_check_pulse(axis, us, 0U, UINT16_MAX)) {
            return PULSE_LIMIT;
        }
        candidate[axis] = (uint16_t)us;
    }
    if (!v4_pulse_within_limits(candidate, limits)) {
        return PULSE_LIMIT;
    }
    memcpy(pulse, candidate, sizeof candidate);
    return MOTION_OK;
}
