#ifndef MOTIONSCRIBE_REPLAY_H
#define MOTIONSCRIBE_REPLAY_H

#include "servo_pwm.h"

enum { REPLAY_FRAME_LIMIT = 5000U };
typedef uint16_t ServoFrame[ARM_JOINTS];

void replay_init(void);
bool replay_reserve(void);
ServoFrame *replay_staging(void);
void replay_publish(unsigned count);
void replay_cancel(void);
void replay_service(void);

#endif
