#include "board.h"
#include "hover_plan.h"
#include "i2c_protocol.h"
#include "replay.h"
#include "servo_pwm.h"
#include "v4_kinematics.h"

// 可在 CubeIDE 的 Expressions 中查看方框规划结果，0 表示成功。
volatile MotionStatus square_plan_status;

// 台架无需树莓派。保留正式规划文件的预览接口作为空操作。
bool wire_observe(Tip tip, uint8_t stroke, uint8_t flags)
{
    (void)tip;
    (void)stroke;
    (void)flags;
    return true;
}

int main(void)
{
    board_init();
    servo_pwm_init();
    replay_init();

    // 面对机械臂，从远端左角向右开始。Z 沿用正式固件的名义书写面。
    const float z = v4_home_tip.z;
    const Tip corners[] = {
        {140.0f, -10.0f, z}, {140.0f, 10.0f, z}, {160.0f, 10.0f, z},
        {160.0f, -10.0f, z}, {140.0f, -10.0f, z},
    };
    square_plan_status = BAD_CONFIG;
    if (replay_reserve()) {
        unsigned frames = 0U;
        square_plan_status = hover_plan_cartesian_stroke(
            corners, sizeof corners / sizeof corners[0],
            replay_staging(), REPLAY_FRAME_LIMIT, &frames);
        if (square_plan_status == MOTION_OK) {
            replay_publish(frames);
        } else {
            replay_cancel();
        }
    }

    for (;;) {
        if (square_plan_status == MOTION_OK) {
            replay_service();
        } else {
            board_set_led((board_millis() / 100U) % 2U == 0U);
        }
    }
}
