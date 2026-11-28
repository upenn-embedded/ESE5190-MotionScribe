#ifndef MOTIONSCRIBE_V4_KINEMATICS_H
#define MOTIONSCRIBE_V4_KINEMATICS_H

#include "motion.h"
#include "servo_pwm.h"

typedef struct {
    uint16_t low[ARM_JOINTS], high[ARM_JOINTS];
} PulseLimits;

typedef struct {
    float reference_angles[ARM_JOINTS];
} V4Calibration;

extern const Tip v4_hover_park;
extern const PulseLimits v4_hover_limits;
extern const PulseLimits v4_wide_hover_limits;

/* Current hover bench model. All XYZ values are base-frame millimeters. */
MotionStatus v4_ik_angles(Tip tip, float angles[ARM_JOINTS]);
Tip v4_fk_tip(const float angles[ARM_JOINTS]);
MotionStatus v4_calibration_init(V4Calibration *calibration);
Tip v4_pwm_to_tip(const uint16_t pulse[ARM_JOINTS], const V4Calibration *calibration);
MotionStatus v4_tip_to_pwm(Tip tip, const V4Calibration *calibration,
                           const PulseLimits *limits, uint16_t pulse[ARM_JOINTS]);

#endif
