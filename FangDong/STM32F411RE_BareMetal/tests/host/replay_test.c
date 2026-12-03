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
static bool pwm_tick = true;
static unsigned writes, returns, cancel_presses;
static uint16_t last_pulse, last_wrist;

uint32_t board_millis(void) { return now_ms; }
bool board_button_pressed(void) { return pressed; }
void board_set_led(bool on) { led = on; }
bool servo_pwm_take_frame_tick(void) { return pwm_tick; }

void motion_task_cancel_pending(bool queued)
{
    ++cancel_presses;
    if (queued) {
        replay_cancel();
    }
}

void servo_pwm_set_pose(const uint16_t pulse[ARM_JOINTS], uint16_t wrist)
{
    last_wrist = wrist;
    last_pulse = pulse[0];
    ++writes;
}

MotionStatus hover_home_frame(ServoFrame frame)
{
    for (unsigned axis = 0U; axis < SERVO_AXES; ++axis) {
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
    memcpy(frames[0], current, sizeof(ServoFrame));
    for (unsigned i = 1U; i <= 2U; ++i) {
        memcpy(frames[i], current, sizeof(ServoFrame));
    }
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
        assert(hover_home_frame(frames[frame]) == MOTION_OK);
        frames[frame][0] = frame != 0U && frame != count - 1U ? 1500U : 1472U;
    }
    replay_publish(count);
}

static void check_prequeued_job(void)
{
    queue(3U);
    replay_staging()[1][SERVO_WRIST] = 1500U;
    at(0U, false);
    at(26U, false);
    assert(writes == 0U);
    at(40U, true);
    pwm_tick = false;
    at(66U, true);
    assert(writes == 0U); /* B1 has debounced, but no frame can be staged yet. */
    pwm_tick = true;
    at(80U, true);
    assert(writes == 1U && last_pulse == 1472U && last_wrist == 1472U);
    at(100U, true); /* Next update latches the Home compare values. */
    at(699U, true);
    assert(writes == 1U && last_pulse == 1472U);
    at(700U, true);
    assert(writes == 2U && last_pulse == 1500U && last_wrist == 1500U);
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
    assert(writes == 1U && last_pulse == 1472U && cancel_presses == 2U);
    at(250U, false);
    at(276U, false);
    at(827U, false);
    assert(writes == 1U);

    at(850U, true);
    pwm_tick = false;
    queue(3U);
    at(876U, true);
    pwm_tick = true;
    assert(writes == 1U && last_pulse == 1472U && cancel_presses == 3U);
    queue(3U); /* The cancelled frame buffer is available to a new task. */
    at(900U, false);
    assert(writes == 2U && last_pulse == 1500U);
    puts("Passed repeated B1 at Home, queued cancellation and next playback.");
}

static void check_return_failure(void)
{
    queue(100U);
    at(0U, false);
    at(26U, false);
    at(40U, true);
    at(66U, true);
    at(80U, true);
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
    pwm_tick = false;
    at(1426U, true);
    at(1446U, false);
    at(1472U, false);
    at(1490U, true);
    at(1516U, true);
    assert(returns == 1U && last_pulse == 1480U && cancel_presses == 1U);
    pwm_tick = true;
    at(1536U, true);
    at(1556U, true);
    at(1576U, false);
    at(1602U, false);
    at(2156U, false);

    queue(3U);
    at(2176U, false);
    assert(last_pulse == 1500U && returns == 1U);
    puts("Passed Home without data, automatic start, completion, abort and next job.");
    return 0;
}
