#include "wire_task_data.h"

// Share the pinned Ray protocol's private buffers so B1 can release them.
// The protocol implementation and its sequence/retry cache stay intact.
#include <i2c_protocol.c>

void wire_discard_task_data(void)
{
    owned = false;
    expected = received = traced = 0U;
}
