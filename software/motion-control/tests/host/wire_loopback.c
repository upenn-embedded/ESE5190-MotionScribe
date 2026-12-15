/* Hex lines carry complete wire frames. Only "drain" advances the mock PWM clock. */
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "i2c_protocol.h"
#include "motion_task.h"
#include "replay.h"

static uint32_t now;
static unsigned writes;
static bool pressed, homed, mismatch;

uint32_t board_millis(void) { return now; }
bool board_button_pressed(void) { return pressed; }
void board_set_led(bool on) { (void)on; }
bool servo_pwm_take_frame_tick(void) { return true; }

void servo_pwm_set_pose(const uint16_t joints[ARM_JOINTS], uint16_t wrist)
{
    /* The first output arms Home. Jobs replay from frame 1 on the next tick. */
    if (homed) {
        if (writes + 1U >= REPLAY_FRAME_LIMIT) {
            mismatch = true;
            return;
        }
        const uint16_t *expected = replay_staging()[writes + 1U];
        if (memcmp(joints, expected, ARM_JOINTS * sizeof *joints) != 0 ||
            wrist != expected[SERVO_WRIST]) mismatch = true;
    }
    ++writes;
}

static void advance(unsigned ticks, bool button)
{
    pressed = button;
    for (unsigned i = 0; i < ticks; ++i) {
        now += SERVO_PERIOD_US / 1000U;
        replay_service();
        wire_tick(now);
    }
}

int main(void)
{
    replay_init();
    advance(4, false);
    advance(4, true);
    advance(40, false);
    if (writes != 1U) return 1; /* Home */
    writes = 0;
    homed = true;

    char line[2 * WIRE_BYTES + 2];
    while (fgets(line, sizeof line, stdin)) {
        if (strcmp(line, "drain\n") == 0) {
            advance(REPLAY_FRAME_LIMIT + 40U, false);
            if (mismatch) {
                fputs("PWM output differs from the planned frame\n", stderr);
                return 3;
            }
            printf("%u\n", writes);
            writes = 0;
        } else {
            uint8_t request[WIRE_BYTES], reply[WIRE_BYTES];
            if (strlen(line) != 2 * WIRE_BYTES + 1) return 2;
            for (unsigned i = 0; i < WIRE_BYTES; ++i) {
                unsigned byte;
                if (sscanf(line + 2 * i, "%2x", &byte) != 1) return 2;
                request[i] = (uint8_t)byte;
            }
            wire_request(request, sizeof request, reply, now);
            motion_task_service(NULL);
            for (unsigned i = 0; i < WIRE_BYTES; ++i) printf("%02x", (unsigned)reply[i]);
            putchar('\n');
        }
        fflush(stdout);
    }
    return ferror(stdin) ? 1 : 0;
}
