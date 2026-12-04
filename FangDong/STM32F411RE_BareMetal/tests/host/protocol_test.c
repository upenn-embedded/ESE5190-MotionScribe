#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "hover_plan.h"
#include "i2c_protocol.h"
#include "motion_task.h"
#include "replay.h"

enum { WIRE_BAD_FORMAT = 32, WIRE_BAD_CRC = 33, WIRE_BAD_SEQUENCE = 34,
       WIRE_BAD_OFFSET = 35, WIRE_UNAVAILABLE = 36 };
static ServoFrame staging[REPLAY_FRAME_LIMIT];
static bool reserved, pending;
static unsigned publications;
static uint16_t sequence;
static uint32_t now_ms;

bool replay_reserve(void)
{
    if (reserved || pending) {
        return false;
    }
    reserved = true;
    return true;
}

void replay_cancel(void)
{
    assert(reserved || pending);
    reserved = false;
    pending = false;
}

ServoFrame *replay_staging(void)
{
    assert(reserved);
    return staging;
}

void replay_publish(unsigned count)
{
    ServoFrame home;
    assert(reserved && count > 1U && count <= REPLAY_FRAME_LIMIT);
    assert(hover_home_frame(home) == MOTION_OK);
    assert(memcmp(staging[0], home, sizeof home) == 0);
    assert(memcmp(staging[count - 1U], home, sizeof home) == 0);
    reserved = false;
    pending = true;
    ++publications;
}

static void put16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static uint16_t crc16(const uint8_t *p, unsigned count)
{
    uint16_t crc = 0xffffU;
    for (unsigned i = 0; i < count; ++i) {
        for (unsigned bit = 0x80U; bit != 0; bit >>= 1) {
            const bool feedback = ((p[i] & bit) != 0U) != ((crc & 0x8000U) != 0U);
            crc <<= 1;
            if (feedback) {
                crc ^= 0x1021U;
            }
        }
    }
    return crc;
}

static void exchange(uint8_t command, uint16_t seq, uint16_t offset,
                     const uint8_t *data, uint8_t count, bool corrupt,
                     uint8_t reply[WIRE_BYTES])
{
    uint8_t request[WIRE_BYTES] = {1U, command};
    put16(request + 2, seq);
    put16(request + 4, offset);
    request[6] = count;
    if (count != 0U) {
        memcpy(request + 8, data, count);
    }
    put16(request + WIRE_BYTES - 2, crc16(request, WIRE_BYTES - 2) ^ (corrupt ? 1U : 0U));
    wire_request(request, sizeof request, reply, now_ms++);
    assert(memcmp(request, reply, 6) == 0);
    const uint16_t crc = crc16(reply, WIRE_BYTES - 2);
    assert(reply[62] == (uint8_t)crc && reply[63] == (uint8_t)(crc >> 8));
}

static void expect(uint8_t command, uint16_t offset, const uint8_t *data, uint8_t count,
                   unsigned expected_status, uint8_t reply[WIRE_BYTES])
{
    exchange(command, sequence++, offset, data, count, false, reply);
    assert(reply[7] == expected_status);
}

static unsigned planner_polls;
static bool cancel_on_poll;
static bool planner_poll(void)
{
    assert(motion_task_state() == TASK_PLANNING && reserved && !pending);
    ++planner_polls;
    if (cancel_on_poll) {
        motion_task_cancel_pending(false);
        assert(motion_task_cancel_requested() && reserved && !pending);
        cancel_on_poll = false;
        return false;
    }
    return true;
}

static void finish_preflight(void)
{
    for (unsigned i = 0U; i <= REPLAY_FRAME_LIMIT && motion_task_state() == TASK_PLANNING; ++i) {
        motion_task_service(planner_poll);
    }
    assert(motion_task_state() != TASK_PLANNING);
}

static void check_b1_cancellation(void)
{
    uint8_t reply[WIRE_BYTES];
    static const uint8_t empty[] = {0U, 0U};
    static const uint8_t overlong[] = {129U, 1U}; /* 385 */
    static const uint8_t count[] = {1U, 0U};
    static const uint8_t dot[] = {64U, 0U, 64U, 0U, 0U};
    static const uint8_t preset[] = {PRESET_HAPPY};
    const unsigned prior = publications;

    expect(START_HANDWRITING, 0, empty, sizeof empty, WIRE_BAD_FORMAT, reply);
    expect(START_HANDWRITING, 0, overlong, sizeof overlong, WIRE_BAD_FORMAT, reply);
    expect(START_HANDWRITING, 0, count, sizeof count, MOTION_OK, reply);
    expect(WRITE_CHUNK, 0, dot, sizeof dot, MOTION_OK, reply);
    motion_task_cancel_pending(false);
    expect(WRITE_CHUNK, 1, dot, sizeof dot, MOTION_BUSY, reply);
    expect(COMMIT_HANDWRITING, 0, NULL, 0, MOTION_BUSY, reply);
    expect(GET_STATUS, 0, NULL, 0, MOTION_OK, reply);
    assert(reply[8] == TASK_IDLE && reply[11] == 0U && reply[12] == 0U && !reserved);

    expect(START_HANDWRITING, 0, count, sizeof count, MOTION_OK, reply);
    expect(WRITE_CHUNK, 0, dot, sizeof dot, MOTION_OK, reply);
    expect(COMMIT_HANDWRITING, 0, NULL, 0, MOTION_OK, reply);
    cancel_on_poll = true;
    motion_task_service(planner_poll);
    assert(!cancel_on_poll && !reserved && !pending && publications == prior);
    expect(GET_STATUS, 0, NULL, 0, MOTION_OK, reply);
    assert(reply[8] == TASK_IDLE && reply[11] == 0U && reply[12] == 0U);

    expect(SELECT_FLASH, 0, preset, sizeof preset, MOTION_OK, reply);
    motion_task_service(planner_poll);
    assert(motion_task_state() == TASK_PLANNING && reserved && !pending);
    cancel_on_poll = true;
    motion_task_service(planner_poll);
    assert(!cancel_on_poll && !reserved && !pending && publications == prior);

    expect(SELECT_FLASH, 0, preset, sizeof preset, MOTION_OK, reply);
    finish_preflight();
    expect(READ_ORIGINAL, 0, NULL, 0, WIRE_UNAVAILABLE, reply);
    assert(publications == prior + 1U && pending);
    motion_task_cancel_pending(true);
    assert(motion_task_state() == TASK_IDLE && !pending && !reserved);

    expect(START_HANDWRITING, 0, count, sizeof count, MOTION_OK, reply);
    expect(WRITE_CHUNK, 0, dot, sizeof dot, MOTION_OK, reply);
    expect(COMMIT_HANDWRITING, 0, NULL, 0, MOTION_OK, reply);
    finish_preflight();
    assert(motion_task_state() == TASK_COMPLETED && publications == prior + 2U && pending);
    expect(ACK_RESULT, 0, NULL, 0, MOTION_OK, reply);
    replay_cancel();
}

int main(void)
{
    uint8_t reply[WIRE_BYTES];
    uint8_t saved[WIRE_BYTES];
    static const uint8_t declared[] = {6U, 0U};
    static const uint8_t first[] = {40, 0, 40, 0, 0,  65, 0, 45, 0, 0,  80, 0, 47, 0, 0};
    static const uint8_t second[] = {100, 0, 65, 0, 1,  120, 0, 67, 0, 1,  140, 0, 70, 0, 1};

    assert(crc16((const uint8_t *)"123456789", 9U) == 0x29b1U);
    expect(PING, 0, NULL, 0, MOTION_OK, reply);
    assert(reply[6] == 1U && reply[8] == 1U && !reserved);
    exchange(GET_STATUS, sequence, 0, NULL, 0, true, reply);
    assert(reply[7] == WIRE_BAD_CRC);
    exchange(GET_STATUS, sequence + 2U, 0, NULL, 0, false, reply);
    assert(reply[7] == WIRE_BAD_SEQUENCE);
    expect(GET_STATUS, 0, NULL, 0, MOTION_OK, reply);
    assert(reply[6] == 9U && reply[8] == TASK_IDLE);

    expect(START_HANDWRITING, 0, declared, sizeof declared, MOTION_OK, reply);
    assert(reserved && motion_task_state() == TASK_RECEIVING);
    expect(WRITE_CHUNK, 1, first, sizeof first, WIRE_BAD_OFFSET, reply);
    expect(WRITE_CHUNK, 0, first, sizeof first, MOTION_OK, reply);
    memcpy(saved, reply, sizeof saved);
    exchange(WRITE_CHUNK, sequence - 1U, 0, first, sizeof first, false, reply);
    assert(memcmp(saved, reply, sizeof saved) == 0);

    expect(COMMIT_HANDWRITING, 0, NULL, 0, WIRE_BAD_OFFSET, reply);
    expect(WRITE_CHUNK, 3, second, sizeof second, MOTION_OK, reply);
    expect(COMMIT_HANDWRITING, 0, NULL, 0, MOTION_OK, reply);
    assert(motion_task_state() == TASK_PLANNING && publications == 0U);
    motion_task_service(NULL);
    assert(motion_task_state() == TASK_PLANNING && publications == 0U);
    finish_preflight();
    assert(publications == 1U && g_motion.frames > 0U && g_motion.strokes == 2U);
    assert(planner_polls > g_motion.frames);
    expect(GET_STATUS, 0, NULL, 0, MOTION_OK, reply);
    assert(reply[8] == TASK_COMPLETED && reply[9] == MOTION_OK && reply[10] == 1U);
    expect(READ_ORIGINAL, 0, NULL, 0, MOTION_OK, reply);
    assert(reply[6] >= 13U && memcmp(reply + 8, first, 5U) == 0);
    expect(ACK_RESULT, 0, NULL, 0, MOTION_OK, reply);
    assert(motion_task_state() == TASK_IDLE && pending);
    expect(START_HANDWRITING, 0, declared, sizeof declared, MOTION_BUSY, reply);
    replay_cancel(); /* Simulate playback releasing the published buffer. */

    expect(START_HANDWRITING, 0, declared, sizeof declared, MOTION_OK, reply);
    now_ms += 5000U;
    expect(PING, 0, NULL, 0, MOTION_OK, reply);
    assert(!reserved && motion_task_state() == TASK_IDLE);

    static const uint8_t one_record[] = {1U, 0U};
    static const uint8_t outside[] = {0xff, 0x7f, 40, 0, 0};
    expect(START_HANDWRITING, 0, one_record, sizeof one_record, MOTION_OK, reply);
    expect(WRITE_CHUNK, 0, outside, sizeof outside, MOTION_OK, reply);
    expect(COMMIT_HANDWRITING, 0, NULL, 0, MOTION_OK, reply);
    motion_task_service(NULL);
    expect(PING, 0, NULL, 0, MOTION_OK, reply);
    assert(motion_task_state() == TASK_ERROR);
    expect(GET_STATUS, 0, NULL, 0, MOTION_OK, reply);
    assert(reply[8] == TASK_ERROR && reply[9] == OUTSIDE && reply[10] == 1U);
    assert(!reserved && !pending && publications == 1U);
    expect(PING, 0, NULL, 0, MOTION_OK, reply);
    expect(GET_STATUS, 0, NULL, 0, MOTION_OK, reply);
    assert(reply[8] == TASK_IDLE && reply[9] == MOTION_OK && !reserved);

    static const uint8_t preset[] = {1U};
    expect(SELECT_FLASH, 0, preset, sizeof preset, MOTION_OK, reply);
    finish_preflight();
    expect(GET_STATUS, 0, NULL, 0, MOTION_OK, reply);
    assert(reply[8] == TASK_COMPLETED && publications == 2U);
    replay_cancel(); /* Playback finished, but the Pi has yet to ACK the result. */
    expect(START_HANDWRITING, 0, declared, sizeof declared, MOTION_BUSY, reply);
    assert(motion_task_state() == TASK_COMPLETED && !reserved && !pending);
    expect(ACK_RESULT, 0, NULL, 0, MOTION_OK, reply);
    expect(START_HANDWRITING, 0, declared, sizeof declared, MOTION_OK, reply);
    expect(CANCEL, 0, NULL, 0, MOTION_OK, reply);
    assert(motion_task_state() == TASK_IDLE && !reserved && !pending);

    static const uint8_t nano[] = {PRESET_NANO};
    expect(SELECT_FLASH, 0, nano, sizeof nano, MOTION_OK, reply);
    finish_preflight();
    expect(GET_STATUS, 0, NULL, 0, MOTION_OK, reply);
    assert(reply[8] == TASK_COMPLETED && publications == 3U && pending);
    replay_cancel();
    expect(ACK_RESULT, 0, NULL, 0, MOTION_OK, reply);
    check_b1_cancellation();
    puts("Passed wire rejects, retries, upload, B1 cancellation, buffer reuse and the next task.");
    return 0;
}
