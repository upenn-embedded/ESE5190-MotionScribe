#include "wire_task_data.h"

// Share the shared Ray protocol's private buffers so B1 can release them.
// The protocol implementation and its sequence/retry cache stay intact.
#define wire_request ray_wire_request
#include <i2c_protocol.c>
#undef wire_request

static bool error_reported;

void wire_discard_task_data(void)
{
    error_reported = false;
    owned = false;
    expected = received = traced = 0U;
}

void wire_request(const uint8_t *in, size_t n, uint8_t out[WIRE_BYTES], uint32_t ms)
{
    ray_wire_request(in, n, out, ms);
    if (motion_task_state() != TASK_ERROR) {
        error_reported = false;
        return;
    }
    if (n != WIRE_BYTES || out[7] != MOTION_OK) {
        return;
    }
    if (in[1] == GET_STATUS && out[6] == 9U && out[8] == TASK_ERROR) {
        error_reported = true;
    } else if (in[1] == PING && error_reported &&
               motion_command(TASK_ACK, 0U, NULL, 0U) == MOTION_OK) {
        // Pi starts each upload with PING and stops on a reported error.
        // Acknowledge only this terminal result. Keep the sequence cache.
        wire_discard_task_data();
    }
}
