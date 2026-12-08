#include "board.h"
#include "servo_pwm.h"

/* Independent bench. The limits only bound test commands. Mechanical travel
 * must be measured on a supported assembly with just the selected signal. */
#if PWM_TRAVEL_JOINT == 1
enum { START_US = 1472, LOW_US = 1345, HIGH_US = 1600 }; /* S1 D9 */
#elif PWM_TRAVEL_JOINT == 2
enum { START_US = 1486, LOW_US = 1432, HIGH_US = 1552 }; /* S2 D6 */
#elif PWM_TRAVEL_JOINT == 3
enum { START_US = 1164, LOW_US = 1101, HIGH_US = 1215 }; /* S3 D5 */
#else
#error "PWM_TRAVEL_JOINT must be 1, 2 or 3"
#endif

enum {
    BUTTON_DEBOUNCE_MS = 25U,
    REVERSE_HOLD_MS = 1000U,
    DISARM_HOLD_MS = 3000U,
    STEP_PER_PRESS_US = 4,
};

static volatile struct {
    uint16_t target_us;
    uint16_t commanded_us;
    int direction;
} g_pwm_travel = {.direction = 1};

static void handle_release(uint32_t held_ms)
{
    if (held_ms >= DISARM_HOLD_MS) {
        g_pwm_travel.target_us = 0U;
        g_pwm_travel.direction = 1;
        g_pwm_travel.commanded_us = 0U;
        servo_pwm_disable();
        board_set_led(false);
        return;
    }

    if (held_ms >= REVERSE_HOLD_MS) {
        if (g_pwm_travel.target_us == 0U) {
            g_pwm_travel.target_us = START_US;
            board_set_led(true);
        } else {
            g_pwm_travel.direction = -g_pwm_travel.direction;
        }
        return;
    }

    const uint16_t current = g_pwm_travel.commanded_us;
    if (current == 0U || current != g_pwm_travel.target_us) {
        return;
    }
    int next = current + STEP_PER_PRESS_US * g_pwm_travel.direction;
    if (next < LOW_US) {
        next = LOW_US;
    }
    if (next > HIGH_US) {
        next = HIGH_US;
    }
    g_pwm_travel.target_us = (uint16_t)next;
}

static void service_pwm(void)
{
    if (!servo_pwm_take_frame_tick()) {
        return;
    }

    const uint16_t target = g_pwm_travel.target_us;
    uint16_t current = g_pwm_travel.commanded_us;
    if (target == current) {
        return;
    }
    if (current == 0U) {
        /* First pulse is the existing Home reference. Confirm the joint's
         * actual starting pose and support before enabling servo power. */
        current = target;
    } else if (current < target) {
        ++current;
    } else {
        --current;
    }

    uint16_t pulses[ARM_JOINTS] = {0};
    pulses[PWM_TRAVEL_JOINT - 1] = current;
    servo_pwm_set_pose(pulses, 0U);
    g_pwm_travel.commanded_us = current;
}

int main(void)
{
    board_init();
    servo_pwm_init();

    bool last_sample = board_button_pressed();
    bool stable_pressed = last_sample;
    bool observed_release = !last_sample;
    uint32_t changed_at = board_millis();
    uint32_t pressed_at = changed_at;

    for (;;) {
        service_pwm();
        const bool sample = board_button_pressed();
        const uint32_t now = board_millis();
        if (sample != last_sample) {
            last_sample = sample;
            changed_at = now;
        }
        if (sample == stable_pressed || now - changed_at < BUTTON_DEBOUNCE_MS) {
            continue;
        }
        stable_pressed = sample;
        if (sample) {
            pressed_at = now;
        } else if (observed_release) {
            handle_release(now - pressed_at);
        } else {
            observed_release = true;
        }
    }
}
