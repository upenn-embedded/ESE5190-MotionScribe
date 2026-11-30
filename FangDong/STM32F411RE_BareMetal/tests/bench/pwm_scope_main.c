#include "board.h"
#include "servo_pwm.h"

enum { BUTTON_DEBOUNCE_MS = 25U, ARM_HOLD_MS = 1000U };

int main(void)
{
    static const uint16_t park_pulses[ARM_JOINTS] = {1472U, 1486U, 1166U};
    const uint16_t wrist_us = 1472U;

    board_init();
    servo_pwm_init();

    bool last_sample = board_button_pressed();
    bool stable_pressed = last_sample;
    bool output_enabled = false;
    bool observed_release = !last_sample;
    uint32_t changed_at = board_millis();
    uint32_t pressed_at = changed_at;

    for (;;) {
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
        if (stable_pressed) {
            pressed_at = now;
        } else if (!observed_release) {
            observed_release = true;
        } else if (output_enabled) {
            servo_pwm_disable();
            output_enabled = false;
            board_set_led(false);
        } else if (now - pressed_at >= ARM_HOLD_MS) {
            servo_pwm_set_pose(park_pulses, wrist_us);
            output_enabled = true;
            board_set_led(true);
        }
    }
}
