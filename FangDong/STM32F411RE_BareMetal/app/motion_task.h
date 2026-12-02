#ifndef MOTIONSCRIBE_MOTION_TASK_H
#define MOTIONSCRIBE_MOTION_TASK_H
typedef void (*MotionPoll)(void);
void motion_task_service(MotionPoll poll);
#endif
