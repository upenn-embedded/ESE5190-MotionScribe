#include "board.h"
#include "servo_pwm.h"

enum {
    BUTTON_DEBOUNCE_MS = 25U,
    ARM_HOLD_MS = 1000U,
    ALL_CHANNELS = ARM_JOINTS + 1U,
    OUTPUT_OFF = ALL_CHANNELS + 1U,
};

static void select_output(unsigned selection)
{
    /* Distinct oscilloscope signatures on D9, D6, D5 and D3. */
    static const uint16_t test_us[ALL_CHANNELS] = {1460U, 1486U, 1164U, 1472U};
    uint16_t pulse[ARM_JOINTS] = {0};

    if (selection == OUTPUT_OFF) {
        servo_pwm_disable();
        board_set_led(false);
        return;
    }
    for (unsigned joint = 0; joint < ARM_JOINTS; ++joint) {
        if (selection == ALL_CHANNELS || selection == joint) {
            pulse[joint] = test_us[joint];
        }
    }
    const unsigned wrist = ARM_JOINTS;
    servo_pwm_set_pose(pulse, selection == wrist || selection == ALL_CHANNELS ? test_us[wrist] : 0U);
    board_set_led(true);
}

int main(void)
{
    board_init();
    servo_pwm_init();

    bool last_sample = board_button_pressed();
    bool stable_pressed = last_sample;
    bool observed_release = !last_sample;
    unsigned selection = OUTPUT_OFF;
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
        if (sample) {
            pressed_at = now;
            continue;
        }
        if (!observed_release) {
            observed_release = true;
            continue;
        }

        if (now - pressed_at >= ARM_HOLD_MS) {
            selection = selection == OUTPUT_OFF ? ALL_CHANNELS : OUTPUT_OFF;
        } else if (selection == ALL_CHANNELS) {
            selection = 0U;
        } else if (selection < ALL_CHANNELS) {
            selection = selection + 1U == ALL_CHANNELS ? OUTPUT_OFF : selection + 1U;
        }
        select_output(selection);
    }
}
