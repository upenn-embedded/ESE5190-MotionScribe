#ifndef MOTIONSCRIBE_MOTION_TASK_H
#define MOTIONSCRIBE_MOTION_TASK_H
#include <stdbool.h>

// Return false after processing a foreground cancellation request.
typedef bool (*MotionPoll)(void);
bool motion_task_cancel_requested(void);
void motion_task_cancel_pending(bool queued);
void motion_task_service(MotionPoll poll);
#endif
