/* I2C and hover integration bench. The foreground prepares a complete,
 * bounded replay; only the existing B1 handler can enable servo outputs. */
#include <math.h>
#include "stm32f411xe.h"
#include "i2c_protocol.h"
#include "preik_capture.h"
#include "preset_library.h"
#include "writing_i2c_bench.h"

enum {
    I2C_ADDRESS = 0x42, I2C_CLOCK_MHZ = 42,
    I2C_LINES = (1U << 8U) | (1U << 9U),
    I2C_CHECK_MS = 20U, I2C_STALL_MS = 250U, I2C_RETRY_MS = 1000U
};
static uint8_t request[WIRE_BYTES], response[WIRE_BYTES];
static unsigned received, sent;
static bool receiving, transmitting;
static volatile uint32_t bus_progress_ms;
static uint32_t last_recovery_ms;
static uint32_t last_bus_check_ms;
static volatile struct {
    uint32_t writes, reads, command, status, errors, recoveries;
} i2c_bench_report;

static void finish_write(void)
{
    if (receiving && received != 0U) {
        wire_request(request, received, response, writing_bench_millis());
        ++i2c_bench_report.writes;
        i2c_bench_report.command = response[1];
        i2c_bench_report.status = response[7];
    }
    receiving = false;
}

static void receive_byte(void)
{
    const uint8_t byte = (uint8_t)I2C1->DR;
    if (received < WIRE_BYTES) {
        request[received++] = byte;
    } else {
        received = WIRE_BYTES + 1U;
    }
}

void I2C1_EV_IRQHandler(void)
{
    uint32_t status = I2C1->SR1;
    // Drain a pending final byte before processing STOP or a repeated START.
    const uint32_t events = I2C_SR1_ADDR | I2C_SR1_RXNE | I2C_SR1_STOPF;
    if ((status & events) != 0U || (transmitting && (status & I2C_SR1_TXE) != 0U)) {
        bus_progress_ms = writing_bench_millis();
    }
    for (unsigned pending = 0U; receiving && (status & I2C_SR1_RXNE) != 0U &&
         pending < 2U; ++pending) {
        receive_byte();
        status = I2C1->SR1;
    }
    if ((status & I2C_SR1_STOPF) != 0U) {
        I2C1->CR1 |= I2C_CR1_PE;
        finish_write();
    }
    if ((status & I2C_SR1_ADDR) != 0U) {
        const bool reading = (I2C1->SR2 & I2C_SR2_TRA) != 0U;
        finish_write();
        transmitting = reading;
        if (reading) {
            ++i2c_bench_report.reads;
            sent = 0U;
        } else {
            received = 0U;
            receiving = true;
        }
        I2C1->CR2 |= I2C_CR2_ITBUFEN;
    }
    status = I2C1->SR1;
    if (receiving && (status & I2C_SR1_RXNE) != 0U) {
        receive_byte();
    } else if (transmitting && (status & I2C_SR1_TXE) != 0U &&
               (status & I2C_SR1_AF) == 0U) {
        I2C1->DR = sent < WIRE_BYTES ? response[sent++] : 0U;
    }
}

void I2C1_ER_IRQHandler(void)
{
    const uint32_t errors = I2C1->SR1 &
        (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR);
    I2C1->SR1 = ~errors;
    transmitting = false;
    I2C1->CR2 &= ~I2C_CR2_ITBUFEN;
    if ((errors & ~I2C_SR1_AF) != 0U) {
        i2c_bench_report.errors |= errors;
        receiving = false;
        received = 0U;
    }
}

static void reset_i2c_target(void)
{
    I2C1->CR2 = 0U;
    RCC->APB1RSTR |= RCC_APB1RSTR_I2C1RST;
    (void)RCC->APB1RSTR;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_I2C1RST;
    (void)RCC->APB1RSTR;
    NVIC_ClearPendingIRQ(I2C1_EV_IRQn);
    NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
    receiving = false;
    transmitting = false;
    received = 0U;
    sent = 0U;
    I2C1->CR2 = I2C_CLOCK_MHZ;
    I2C1->CCR = I2C_CLOCK_MHZ * 5U;
    I2C1->TRISE = I2C_CLOCK_MHZ + 1U;
    I2C1->OAR1 = (1U << 14U) | (I2C_ADDRESS << 1U);
    I2C1->CR1 = I2C_CR1_PE | I2C_CR1_ACK;
    I2C1->CR2 |= I2C_CR2_ITEVTEN | I2C_CR2_ITERREN;
}

static void recover_stalled_i2c(void)
{
    const uint32_t now = writing_bench_millis();
    if (now - last_bus_check_ms < I2C_CHECK_MS) {
        return;
    }
    last_bus_check_ms = now;
    if (now - last_recovery_ms < I2C_RETRY_MS) {
        return;
    }
    // Keep the protocol reply and the arm state. Only abandon the physical
    // transaction after a long interval without any bus progress.
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t checked_at = writing_bench_millis();
    if (checked_at - bus_progress_ms >= I2C_STALL_MS &&
        ((I2C1->SR2 & I2C_SR2_BUSY) != 0U || (GPIOB->IDR & I2C_LINES) != I2C_LINES)) {
        reset_i2c_target();
        last_recovery_ms = checked_at;
        ++i2c_bench_report.recoveries;
    }
    __set_PRIMASK(irq_mask);
}

void writing_i2c_init(void)
{
    const unsigned modes = (3U << 16U) | (3U << 18U);
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~0xffU) | 0x44U;
    GPIOB->OTYPER |= I2C_LINES;
    GPIOB->PUPDR &= ~modes;
    GPIOB->OSPEEDR = (GPIOB->OSPEEDR & ~modes) | (2U << 16U) | (2U << 18U);
    GPIOB->MODER = (GPIOB->MODER & ~modes) | (2U << 16U) | (2U << 18U);

    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    (void)RCC->APB1ENR;
    reset_i2c_target();
    NVIC_SetPriority(I2C1_EV_IRQn, 3U);
    NVIC_SetPriority(I2C1_ER_IRQn, 3U);
    NVIC_EnableIRQ(I2C1_EV_IRQn);
    NVIC_EnableIRQ(I2C1_ER_IRQn);
}

volatile MotionReport g_motion;
static volatile MotionTaskState task;
static const StrokeRecord *records;
static const PresetData *preset;
static uint8_t preset_id;
static size_t record_count;
static Tip points[PREIK_CAPACITY];
static bool settle_after[PREIK_CAPACITY];
static size_t point_count;
static size_t preview_count;

MotionTaskState motion_task_state(void)
{
    return task;
}

MotionStatus motion_command(MotionCommand command, uint8_t id, const StrokeRecord *input, size_t count)
{
    switch (command) {
    case HANDWRITE_BEGIN:
        if (task != TASK_IDLE || !writing_bench_claim()) {
            return MOTION_BUSY;
        }
        preset = NULL;
        preset_id = 0U;
        record_count = count;
        g_motion = (MotionReport){.records = count};
        task = TASK_RECEIVING;
        return MOTION_OK;
    case HANDWRITE_COMMIT:
        if (task != TASK_RECEIVING || input == NULL || count != record_count) {
            return BAD_TASK_STATE;
        }
        records = input;
        __DMB();
        task = TASK_PLANNING;
        return MOTION_OK;
    case HANDWRITE_CANCEL:
        if (task != TASK_RECEIVING) {
            return BAD_TASK_STATE;
        }
        task = TASK_IDLE;
        return MOTION_OK;
    case TASK_ACK:
        if (task != TASK_COMPLETED && task != TASK_ERROR) {
            return BAD_TASK_STATE;
        }
        task = TASK_IDLE;
        return MOTION_OK;
    case SELECT_PRESET: {
        const PresetData *selected;
        if (!preset_get(id, &selected)) {
            return BAD_PRESET_ID;
        }
        if (task != TASK_IDLE || !writing_bench_claim()) {
            return MOTION_BUSY;
        }
        preset = selected;
        preset_id = id;
        g_motion = (MotionReport){.records = selected->total};
        __DMB();
        task = TASK_PLANNING;
        return MOTION_OK;
    }
    }
    return BAD_INPUT;
}

MotionStatus preik_capture_point(Tip tip, uint8_t stroke, Phase phase, bool stop)
{
    (void)stroke;
    if (point_count == PREIK_CAPACITY) {
        return FULL;
    }
    if (!isfinite(tip.x) || !isfinite(tip.y) || !isfinite(tip.z)) {
        return BAD_INPUT;
    }
    points[point_count] = tip;
    settle_after[point_count] = stop && (phase == LOWER || phase == LIFT);
    ++point_count;
    return MOTION_OK;
}

static bool check_preview_capacity(Tip tip, uint8_t stroke, uint8_t flags)
{
    (void)tip;
    (void)stroke;
    (void)flags;
    return ++preview_count <= TRACE_POINTS;
}

static MotionStatus plan_handwriting(const Model *model, const Segments *segments,
                                     bool publish_preview)
{
    point_count = 0U;
    preview_count = 0U;
    Tip above = map_point(model, records[0]);
    above.z += model->lift_mm;
    for (size_t i = 0U; i < segments->count; ++i) {
        const size_t start = segments->offset[i];
        StageTimes times = {
            .observe = publish_preview ? wire_observe : check_preview_capacity,
            .stroke = (uint8_t)i
        };
        const MotionStatus status = plan_stroke(model, records + start,
            segments->offset[i + 1U] - start, above, NULL, NULL, &times);
        if (status != MOTION_OK) {
            return status;
        }
        above = points[point_count - 1U];
    }
    return MOTION_OK;
}

static MotionStatus plan_xy(void)
{
    point_count = 0U;
    if (preset != NULL) {
        Tip above = preset_tip(&reference_model, &preset_plane, preset->points[0]);
        above.z += reference_model.lift_mm;
        for (size_t stroke = 0U; stroke < preset->count; ++stroke) {
            const size_t first = preset->offset[stroke];
            const size_t count = preset->offset[stroke + 1U] - first;
            StageTimes times = {.stroke = (uint8_t)stroke};
            const MotionStatus status = plan_preset_stroke(&reference_model, &preset_plane,
                preset->points + first, count, above, NULL, NULL, &times);
            if (status != MOTION_OK) {
                return status;
            }
            above = points[point_count - 1U];
        }
        g_motion.strokes = preset->count;
        return MOTION_OK;
    }

    Segments segments;
    MotionStatus status = segment_records(records, record_count, &segments);
    if (status != MOTION_OK) {
        return status;
    }
    // Check capacity before publishing any points to Ray's preview buffer.
    // Increase geometric sampling space only. The PWM interpolation is unchanged.
    Model sampling = reference_model;
    for (unsigned attempt = 0U; attempt < 3U; ++attempt) {
        status = plan_handwriting(&sampling, &segments, false);
        if (status == MOTION_OK) {
            status = plan_handwriting(&sampling, &segments, true);
            if (status == MOTION_OK) {
                g_motion.strokes = segments.count;
            }
            return status;
        }
        if (status != FULL) {
            return status;
        }
        sampling.spacing *= 2.0f;
    }
    return FULL;
}

/* Fixed-wrist bench model. Stroke height is the recorded park height.
 * Travel is higher, including the approach to the first stroke and return. */
static const Tip calibration_tip = {150.0f, 0.0f, 110.0f};
static const uint16_t calibration_pulse[WRITING_AXES] = {1472U, 1492U, 1162U};
static const Tip park_tip = {150.0f, 0.0f, 112.0f};
static const float hover_lift_mm = 3.0f;

typedef struct {
    uint16_t low[WRITING_AXES], high[WRITING_AXES];
} PulseLimits;

static const PulseLimits bench_limits = {{1432, 1432, 1101}, {1512, 1552, 1202}};
// Bounds for the 100 mm Robot path at its closer replay center.
static const PulseLimits robot_limits = {{1265, 1375, 990}, {1680, 1585, 1315}};

static bool inverse_angles(Tip tip, float angles[WRITING_AXES])
{
    const float upper = 65.0f, lower = 100.0f;
    const float height = tip.z - 96.0f;
    const float radius = hypotf(tip.x, tip.y);
    const float cosine = (radius * radius + height * height - upper * upper - lower * lower) /
                         (2.0f * upper * lower);
    if (tip.x <= 1.0f || fabsf(cosine) >= 0.995f) {
        return false;
    }
    const float elbow = -acosf(cosine);
    angles[0] = atan2f(tip.y, tip.x);
    angles[1] = atan2f(height, radius) - atan2f(lower * sinf(elbow), upper + lower * cosf(elbow));
    angles[2] = elbow;
    return true;
}

static MotionStatus target_pulses(Tip tip, const float reference[WRITING_AXES],
                                  const PulseLimits *limits, uint16_t pulses[WRITING_AXES])
{
    static const int direction[] = {-1, -1, 1};
    const float us_per_rad = 1856.0f / 3.14159265358979323846f;
    float angles[WRITING_AXES];
    if (!inverse_angles(tip, angles)) {
        return UNREACHABLE;
    }
    for (unsigned joint = 0U; joint < WRITING_AXES; ++joint) {
        const long us = lroundf(calibration_pulse[joint] + direction[joint] * us_per_rad *
                               (angles[joint] - reference[joint]));
        if (us < limits->low[joint] || us > limits->high[joint]) {
            return PULSE_LIMIT;
        }
        pulses[joint] = (uint16_t)us;
    }
    return MOTION_OK;
}

typedef struct {
    uint16_t (*frames)[WRITING_AXES];
    unsigned count, capacity;
    Tip tip;
    const PulseLimits *limits;
} Replay;

static MotionStatus append_frames(Replay *replay, const uint16_t target[WRITING_AXES],
                                  float distance)
{
    const uint16_t *previous = replay->frames[replay->count - 1U];
    unsigned steps = (unsigned)ceilf(distance / 0.4f);
    int deltas[WRITING_AXES];
    for (unsigned joint = 0U; joint < WRITING_AXES; ++joint) {
        const int delta = (int)target[joint] - previous[joint];
        const unsigned change = (unsigned)(delta < 0 ? -delta : delta);
        const unsigned needed = (change + 1U) / 2U;
        if (needed > steps) {
            steps = needed;
        }
        deltas[joint] = delta;
    }
    if (steps > replay->capacity - replay->count) {
        return FULL;
    }
    for (unsigned frame = 1U; frame <= steps; ++frame) {
        for (unsigned joint = 0U; joint < WRITING_AXES; ++joint) {
            replay->frames[replay->count][joint] =
                (uint16_t)(previous[joint] + deltas[joint] * (int)frame / (int)steps);
        }
        ++replay->count;
    }
    return MOTION_OK;
}

static MotionStatus move_tip(Replay *replay, Tip target, const float reference[WRITING_AXES])
{
    const Tip from = replay->tip;
    // Solve long approaches and transfers in Cartesian space. Interpolating
    // the servo angles over an entire transfer can bow away from the hover plane.
    const unsigned segments = (unsigned)ceilf(tip_distance(from, target));
    for (unsigned i = 1U; i <= segments; ++i) {
        const float t = (float)i / segments;
        const Tip waypoint = i == segments ? target : (Tip){
            from.x + (target.x - from.x) * t,
            from.y + (target.y - from.y) * t,
            from.z + (target.z - from.z) * t
        };
        uint16_t pulse[WRITING_AXES];
        MotionStatus status = target_pulses(waypoint, reference, replay->limits, pulse);
        if (status == MOTION_OK) {
            status = append_frames(replay, pulse, tip_distance(replay->tip, waypoint));
        }
        if (status != MOTION_OK) {
            return status;
        }
        replay->tip = waypoint;
    }
    return MOTION_OK;
}

static MotionStatus settle_tip(Replay *replay)
{
    // Allow the servos two PWM periods to settle at the end of a vertical move.
    const unsigned hold_frames = 2U;
    if (hold_frames > replay->capacity - replay->count) {
        return FULL;
    }
    const uint16_t *previous = replay->frames[replay->count - 1U];
    for (unsigned i = 0U; i < hold_frames; ++i) {
        for (unsigned joint = 0U; joint < WRITING_AXES; ++joint) {
            replay->frames[replay->count][joint] = previous[joint];
        }
        ++replay->count;
    }
    return MOTION_OK;
}

static MotionStatus build_replay(unsigned *frames)
{
    if (point_count == 0U) {
        return BAD_INPUT;
    }
    Tip low = points[0], high = points[0];
    for (size_t i = 1U; i < point_count; ++i) {
        low.x = fminf(low.x, points[i].x);
        low.y = fminf(low.y, points[i].y);
        high.x = fmaxf(high.x, points[i].x);
        high.y = fmaxf(high.y, points[i].y);
    }
    const float span_x = high.x - low.x, span_y = high.y - low.y;
    // Preserve the aspect ratio within the bounded workspace at both Z levels.
    const bool wide_robot = preset_id == PRESET_ROBOT;
    if (wide_robot && span_x <= 0.0f) {
        return BAD_INPUT;
    }
    const float scale = wide_robot ? 100.0f / span_x :
        fminf(18.0f / fmaxf(span_x, 18.0f), 4.0f / fmaxf(span_y, 4.0f));
    const float center_x = wide_robot ? 144.0f : 149.0f;
    const float mid_x = (low.x + high.x) * 0.5f, mid_y = (low.y + high.y) * 0.5f;
    float reference[WRITING_AXES];
    if (!inverse_angles(calibration_tip, reference)) {
        return BAD_CONFIG;
    }
    Replay replay = {.count = 1U, .tip = park_tip,
                     .limits = wide_robot ? &robot_limits : &bench_limits};
    replay.frames = writing_bench_buffer(&replay.capacity);
    MotionStatus status = target_pulses(park_tip, reference, replay.limits, replay.frames[0]);
    if (status != MOTION_OK) {
        return status;
    }
    Tip raised_park = park_tip;
    raised_park.z += hover_lift_mm;
    status = move_tip(&replay, raised_park, reference);
    for (size_t i = 0U; i < point_count && status == MOTION_OK; ++i) {
        const float lift = (points[i].z - reference_model.paper_z) / reference_model.lift_mm;
        if (lift < -0.001f || lift > 1.001f) {
            return TIP_ERROR;
        }
        const float fraction = fminf(1.0f, fmaxf(0.0f, lift));
        // Ray's first captured knot is already on the lowering segment. Move
        // above that stroke's XY before following its first vertical command.
        Tip target = {center_x - scale * (points[i].y - mid_y),
                      scale * (points[i].x - mid_x), park_tip.z + hover_lift_mm * fraction};
        if (i == 0U) {
            Tip above_first = target;
            above_first.z = raised_park.z;
            status = move_tip(&replay, above_first, reference);
        }
        if (status == MOTION_OK) {
            status = move_tip(&replay, target, reference);
        }
        if (status == MOTION_OK && settle_after[i]) {
            status = settle_tip(&replay);
        }
    }
    if (status == MOTION_OK) {
        status = move_tip(&replay, raised_park, reference);
    }
    if (status == MOTION_OK) {
        status = move_tip(&replay, park_tip, reference);
    }
    *frames = replay.count;
    return status;
}

void writing_i2c_service(void)
{
    recover_stalled_i2c();
    if (task != TASK_PLANNING) {
        return;
    }
    __DMB();
    unsigned frames = 0U;
    MotionStatus status = plan_xy();
    if (status == MOTION_OK) {
        status = build_replay(&frames);
    }
    if (status == MOTION_OK) {
        g_motion.frames = frames;
        writing_bench_publish(frames);
    }
    g_motion.status = status;
    g_motion.done = 1U;
    __DMB();
    task = status == MOTION_OK ? TASK_COMPLETED : TASK_ERROR;
}
