#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "hover_plan.h"
#include "replay.h"

static uint32_t now_ms;
static bool pressed, led, fail_return;
static unsigned writes, returns;
static uint16_t last_pulse;

uint32_t board_millis(void) { return now_ms; }
bool board_button_pressed(void) { return pressed; }
void board_set_led(bool on) { led = on; }
bool servo_pwm_take_frame_tick(void) { return true; }

void servo_pwm_set_pose(const uint16_t pulse[ARM_JOINTS], uint16_t wrist)
{
    assert(wrist == 1472U);
    last_pulse = pulse[0];
    ++writes;
}

MotionStatus hover_home_frame(ServoFrame frame)
{
    for (unsigned axis = 0U; axis < ARM_JOINTS; ++axis) {
        frame[axis] = 1472U;
    }
    return MOTION_OK;
}

MotionStatus hover_return_plan(const ServoFrame current, ServoFrame *frames,
                               unsigned capacity, unsigned *count)
{
    assert(capacity >= 3U && current[0] == 1500U);
    if (fail_return) {
        *count = 0U;
        return PULSE_LIMIT;
    }
    frames[0][0] = current[0];
    frames[1][0] = 1480U;
    frames[2][0] = 1472U;
    *count = 3U;
    ++returns;
    return MOTION_OK;
}

static void at(uint32_t time, bool down)
{
    now_ms = time;
    pressed = down;
    replay_service();
}

static void queue(unsigned count)
{
    assert(replay_reserve());
    assert(!replay_reserve());
    ServoFrame *frames = replay_staging();
    for (unsigned frame = 0U; frame < count; ++frame) {
        frames[frame][0] = frame != 0U && frame != count - 1U ? 1500U : 1472U;
    }
    replay_publish(count);
}

static void check_prequeued_job(void)
{
    queue(3U);
    at(0U, false);
    at(26U, false);
    assert(writes == 0U);
    at(40U, true);
    at(66U, true);
    assert(writes == 1U && last_pulse == 1472U);
    at(665U, true);
    assert(writes == 1U && last_pulse == 1472U);
    at(666U, true);
    assert(writes == 2U && last_pulse == 1500U);
    puts("Passed Home and dwell before replaying a task queued before B1.");
}

static void check_home_again(void)
{
    at(0U, false);
    at(26U, false);
    at(40U, true);
    at(66U, true);
    assert(writes == 1U && last_pulse == 1472U);
    at(80U, false);
    at(106U, false);

    at(200U, true);
    at(226U, true);
    assert(writes == 2U && last_pulse == 1472U);
    at(250U, false);
    at(276U, false);
    at(827U, false);
    assert(writes == 2U);

    at(850U, true);
    at(876U, true);
    assert(writes == 3U && last_pulse == 1472U);
    queue(3U);
    at(900U, false);
    at(926U, false);
    at(1475U, false);
    assert(writes == 3U);
    at(1476U, false);
    assert(writes == 4U && last_pulse == 1500U);
    puts("Passed repeated B1 while settling or ready, followed by automatic playback.");
}

static void check_return_failure(void)
{
    queue(100U);
    at(0U, false);
    at(26U, false);
    at(40U, true);
    at(66U, true);
    at(680U, false);
    assert(last_pulse == 1500U && writes == 2U);

    at(706U, false);
    fail_return = true;
    at(710U, true);
    const unsigned before_abort = writes;
    at(736U, true);
    assert(writes == before_abort && last_pulse == 1500U && !led);
    at(800U, true);
    assert(writes == before_abort && led && !replay_reserve());
    puts("Passed return-planning fault, hold-last-command and retry lockout.");
}

int main(int argc, char **argv)
{
    replay_init();
    if (argc == 2 && strcmp(argv[1], "prequeued") == 0) {
        check_prequeued_job();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "home-again") == 0) {
        check_home_again();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "return-failure") == 0) {
        check_return_failure();
        return 0;
    }
    at(0U, false);
    at(26U, false);
    assert(writes == 0U);
    at(40U, true);
    at(66U, true);
    assert(writes == 1U && last_pulse == 1472U && led);
    at(80U, false);
    at(106U, false);
    at(667U, false);
    assert(writes == 1U);

    queue(3U);
    at(680U, false);
    assert(last_pulse == 1500U && !replay_reserve());
    at(700U, false);
    at(720U, false);
    const unsigned finished = writes;
    at(1321U, false);
    at(1341U, false);
    assert(writes == finished && last_pulse == 1472U);

    queue(100U);
    at(1360U, false);
    at(1380U, true);
    at(1406U, true);
    assert(returns == 1U && last_pulse == 1480U && !replay_reserve());
    at(1426U, true);
    at(1446U, true);
    at(1470U, false);
    at(1496U, false);
    at(2047U, false);

    queue(3U);
    at(2067U, false);
    assert(last_pulse == 1500U && returns == 1U);
    puts("Passed Home without data, automatic start, completion, abort and next job.");
    return 0;
}
