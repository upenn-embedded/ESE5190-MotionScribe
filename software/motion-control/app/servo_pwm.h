#ifndef MOTIONSCRIBE_SERVO_PWM_H
#define MOTIONSCRIBE_SERVO_PWM_H

#include <stdbool.h>
#include <stdint.h>

enum { SERVO_PERIOD_US = 20000U, ARM_JOINTS = 3U, SERVO_WRIST = ARM_JOINTS, SERVO_AXES };

void servo_pwm_init(void);
void servo_pwm_set_pose(const uint16_t joints[ARM_JOINTS], uint16_t wrist_us);
void servo_pwm_disable(void);
bool servo_pwm_take_frame_tick(void);

#endif
