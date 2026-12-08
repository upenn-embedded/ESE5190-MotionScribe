#include "board.h"
#include "i2c_target.h"
#include "motion_task.h"
#include "replay.h"
#include "servo_pwm.h"

static bool service_board_io(void)
{
    replay_service();
    i2c_target_service();
    return !motion_task_cancel_requested();
}

int main(void)
{
    // 先准备时钟、GPIO 和回放状态，最后开放 I²C 中断接收任务。
    board_init();
    servo_pwm_init();
    replay_init();
    i2c_target_init();

    for (;;) {
        // 先处理 B1 和 PWM 帧，再维护通信并规划新任务。
        service_board_io();
        motion_task_service(service_board_io);
    }
}
