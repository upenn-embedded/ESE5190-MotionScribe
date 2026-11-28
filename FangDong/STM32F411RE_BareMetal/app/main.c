#include "board.h"
#include "i2c_target.h"
#include "motion_task.h"
#include "replay.h"
#include "servo_pwm.h"

int main(void)
{
    board_init();
    servo_pwm_init();
    replay_init();
    i2c_target_init();

    for (;;) {
        replay_service();
        i2c_target_service();
        motion_task_service();
    }
}
