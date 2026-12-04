#ifndef MOTIONSCRIBE_V4_KINEMATICS_H
#define MOTIONSCRIBE_V4_KINEMATICS_H

#include "motion.h"
#include "servo_pwm.h"

#include "v4_calibration_config.h"

typedef struct {
    float shoulder_height_mm, shoulder_forward_mm, shoulder_side_mm;
    float upper_arm_mm, forearm_mm, clamp_offset_mm, pen_length_mm;
} V4Geometry;

/* q1 yaw; q2 from vertical toward the front; q3 relative elbow toward the
 * front; q4 right-hand roll from S3 to S4. All angles are in radians. */
Tip v4_joint_fk(const V4Geometry *geometry, const float q[SERVO_AXES]);
MotionStatus v4_joint_ik(const V4Geometry *geometry, Tip tip, float roll, float q[SERVO_AXES]);
float v4_pen_tilt(const float q[SERVO_AXES]);

typedef struct {
    uint16_t low[ARM_JOINTS], high[ARM_JOINTS];
} PulseLimits;

typedef struct {
    float reference_angles[ARM_JOINTS];
} V4Calibration;

typedef struct {
    unsigned joint;  // S1 through S4, or zero if no violation is recorded.
    long requested_us;
    unsigned low_us, high_us;
} V4PulseRejection;

extern volatile V4PulseRejection g_v4_pulse_rejection;
bool v4_check_pulse(unsigned axis, long us, unsigned low, unsigned high);

extern const PulseLimits v4_hover_limits;
extern const PulseLimits v4_wide_hover_limits;
bool v4_pulse_within_limits(const uint16_t pulse[ARM_JOINTS], const PulseLimits *limits);

extern const V4Geometry v4_legacy_geometry;

/* Fixed-wrist adapter for the legacy horizontal pitch convention. */
MotionStatus v4_ik_angles(Tip tip, float angles[ARM_JOINTS]);
Tip v4_fk_tip(const float angles[ARM_JOINTS]);
MotionStatus v4_calibration_init(V4Calibration *calibration);
void v4_legacy_reference(const V4Calibration *calibration, float angle[SERVO_AXES],
                         uint16_t pulse[SERVO_AXES], float slope[SERVO_AXES]);
Tip v4_pwm_to_tip(const uint16_t pulse[ARM_JOINTS], const V4Calibration *calibration);
MotionStatus v4_tip_to_pwm(Tip tip, const V4Calibration *calibration,
                           const PulseLimits *limits, uint16_t pulse[ARM_JOINTS]);

#endif
