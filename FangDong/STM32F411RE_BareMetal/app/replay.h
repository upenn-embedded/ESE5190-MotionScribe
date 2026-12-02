#ifndef MOTIONSCRIBE_REPLAY_H
#define MOTIONSCRIBE_REPLAY_H

#include "servo_pwm.h"

enum { REPLAY_FRAME_LIMIT = 5000U };
typedef uint16_t ServoFrame[ARM_JOINTS];

// 初始化仅计算 Home 帧，首次有效 B1 按下后才输出 Home。
void replay_init(void);
// 任务层先预留，再在主循环填帧。整条轨迹成功后发布，失败则释放。
bool replay_reserve(void);
ServoFrame *replay_staging(void);
void replay_publish(unsigned count);
void replay_cancel(void);
void replay_service(void);

#endif
