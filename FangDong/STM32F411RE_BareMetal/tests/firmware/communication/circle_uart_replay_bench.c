/*
 * Purpose: Validate host-sent CDR1 circle packets, CRC32, and 20 ms playback scheduling.
 * Core Logic: Keep servo pins low by default, validate the closed path, replay on absolute
 * deadlines, and report a frame digest and maximum lateness; optional S1 jog is B1-gated.
 * Hardware Interface: USART2 VCP, B1, LD2; S1 diagnostic mode uses D9 / PC7 / TIM3_CH2.
 * Run/Verify: Build nucleo-f411re-circle-uart-replay or nucleo-f411re-circle-s1-jog.
 */
#include <stdbool.h>
#include <stdint.h>
#include "stm32f411xe.h"

enum {
    HSI_HZ = 16000000U,
    BAUD = 115200U,
    KNOTS = 17U,
    FRAME_MS = 20U,
    EDGE_STEPS = 15U,
    MOVE_STEPS = 10U,
    PAYLOAD_SIZE = 4U + 4U * KNOTS,
    RX_TIMEOUT_MS = 250U
};

/* 坐标用 0.01 mm 的整数表示，便于主机与板端逐帧比较。 */
typedef struct {
    int32_t x, y, z;
} Point;

typedef struct {
    uint32_t start_ms, frames, hash, max_late_ms;
#ifdef CIRCLE_S1_MOTION_BENCH
    int32_t s1_center_y, s1_extent_y;
#endif
} Playback;

static volatile uint32_t milliseconds;

void SysTick_Handler(void)
{
    ++milliseconds;
}

static void hold_low(GPIO_TypeDef *port, uint32_t pin)
{
    port->BSRR = 1U << (pin + 16U);
    port->OTYPER &= ~(1U << pin);
    port->MODER = (port->MODER & ~(3U << (2U * pin))) | (1U << (2U * pin));
}

#ifdef CIRCLE_S1_MOTION_BENCH
enum { B1_PIN = 13U, S1_PIN = 7U, S1_CENTER_US = 1472U, S1_SWING_US = 40U };

static bool b1_pressed(void)
{
    return (GPIOC->IDR & (1U << B1_PIN)) == 0U;
}

static void wait_for_b1(bool pressed)
{
    /* 要求电平持续 25 ms，开机时按住也不会直接启动。 */
    uint32_t stable_since = milliseconds;
    while (milliseconds - stable_since < 25U) {
        if (b1_pressed() != pressed) {
            stable_since = milliseconds;
        }
        __WFI();
    }
}

static void start_s1_pwm(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    (void)RCC->APB1ENR;
    TIM3->CR1 = TIM_CR1_ARPE;
    TIM3->PSC = HSI_HZ / 1000000U - 1U;
    TIM3->ARR = FRAME_MS * 1000U - 1U;
    TIM3->CCMR1 = TIM_CCMR1_OC2PE | (6U << TIM_CCMR1_OC2M_Pos);
    TIM3->CCR2 = S1_CENTER_US;
    TIM3->EGR = TIM_EGR_UG;
    while ((TIM3->SR & TIM_SR_UIF) == 0U) { }
    TIM3->SR = 0U;
    TIM3->CNT = TIM3->ARR;
    TIM3->CCER = TIM_CCER_CC2E;
    GPIOC->AFR[0] = (GPIOC->AFR[0] & ~(15U << (4U * S1_PIN))) | (2U << (4U * S1_PIN));
    GPIOC->MODER = (GPIOC->MODER & ~(3U << (2U * S1_PIN))) | (2U << (2U * S1_PIN));
    TIM3->CR1 |= TIM_CR1_CEN;
}

static void stop_s1_pwm(void)
{
    TIM3->CCR2 = 0U;
    TIM3->SR = 0U;
    while ((TIM3->SR & TIM_SR_UIF) == 0U) { }
    hold_low(GPIOC, S1_PIN);
    TIM3->CCER = 0U;
    TIM3->CR1 = 0U;
    RCC->APB1ENR &= ~RCC_APB1ENR_TIM3EN;
}
#endif

static void setup(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    (void)RCC->AHB1ENR;
    /* 开机先关闭所有执行输出。D9、D6、D5、D3、D10 均使用普通 GPIO。 */
    hold_low(GPIOC, 7U);
    hold_low(GPIOB, 10U);
    hold_low(GPIOB, 4U);
    hold_low(GPIOB, 3U);
    hold_low(GPIOB, 6U);
    hold_low(GPIOA, 5U);
#ifdef CIRCLE_S1_MOTION_BENCH
    GPIOC->MODER &= ~(3U << (2U * B1_PIN));
    GPIOC->PUPDR = (GPIOC->PUPDR & ~(3U << (2U * B1_PIN))) | (1U << (2U * B1_PIN));
#endif

    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) { }
    RCC->CFGR &= ~(RCC_CFGR_SW | RCC_CFGR_HPRE | RCC_CFGR_PPRE1);
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) { }
    SysTick_Config(HSI_HZ / 1000U);

    /* ST-LINK VCP：USART2 / PA2 TX、PA3 RX / AF7。 */
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~((15U << 8U) | (15U << 12U))) |
                   (7U << 8U) | (7U << 12U);
    GPIOA->MODER = (GPIOA->MODER & ~((3U << 4U) | (3U << 6U))) |
                   (2U << 4U) | (2U << 6U);
    USART2->BRR = (HSI_HZ + BAUD / 2U) / BAUD;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static void send_byte(char byte)
{
    while ((USART2->SR & USART_SR_TXE) == 0U) { }
    USART2->DR = (uint8_t)byte;
}

static void send_text(const char *message)
{
    while (*message != '\0') {
        send_byte(*message++);
    }
}

static void send_hex(uint32_t value)
{
    for (unsigned digit = 8U; digit > 0U; --digit) {
        send_byte("0123456789ABCDEF"[(value >> (4U * (digit - 1U))) & 15U]);
    }
}

static int read_byte(uint32_t timeout_ms)
{
    const uint32_t start = milliseconds;
    const uint32_t errors = USART_SR_ORE | USART_SR_FE | USART_SR_NE;
    while (milliseconds - start < timeout_ms) {
        const uint32_t status = USART2->SR;
        if ((status & (USART_SR_RXNE | errors)) != 0U) {
            const uint8_t byte = (uint8_t)USART2->DR;
            return (status & errors) == 0U ? byte : -1;
        }
    }
    return -1;
}

static uint32_t crc32(const uint8_t *data, unsigned size)
{
    uint32_t crc = UINT32_MAX;
    for (unsigned i = 0U; i < size; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0U; bit < 8U; ++bit) {
            const uint32_t mask = 0U - (crc & 1U);
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

static int32_t read_i16(const uint8_t *data)
{
    const int32_t value = data[0] | ((int32_t)data[1] << 8U);
    return value < 32768 ? value : value - 65536;
}

/* 接收 CDR1 + 两个 Z 高度 + 17 个 XY 点 + CRC32，损坏或未闭合即拒绝。 */
static bool receive(Point knots[KNOTS], int32_t *lift_z)
{
    const char sync[] = "CDR1";
    unsigned matched = 0U;
    while (matched < sizeof(sync) - 1U) {
        const int byte = read_byte(RX_TIMEOUT_MS);
        if (byte == sync[matched]) {
            ++matched;
        } else {
            matched = byte == sync[0] ? 1U : 0U;
        }
    }

    uint8_t data[PAYLOAD_SIZE];
    uint32_t received_crc = 0U;
    for (unsigned i = 0U; i < sizeof(data) + 4U; ++i) {
        const int byte = read_byte(RX_TIMEOUT_MS);
        if (byte < 0) {
            send_text("ERR RX\r\n");
            return false;
        }
        if (i < sizeof(data)) {
            data[i] = (uint8_t)byte;
        } else {
            received_crc |= (uint32_t)byte << (8U * (i - sizeof(data)));
        }
    }
    if (crc32(data, sizeof(data)) != received_crc) {
        send_text("ERR CRC\r\n");
        return false;
    }

    const int32_t draw_z = read_i16(data);
    *lift_z = read_i16(data + 2U);
    for (unsigned i = 0U; i < KNOTS; ++i) {
        const uint8_t *xy = data + 4U + i * 4U;
        knots[i] = (Point){read_i16(xy), read_i16(xy + 2U), draw_z};
    }
    if (*lift_z <= draw_z ||
        knots[0].x != knots[KNOTS - 1U].x || knots[0].y != knots[KNOTS - 1U].y) {
        send_text("ERR PATH\r\n");
        return false;
    }
    return true;
}

/* 绝对时间调度，避免逐帧累积延迟。虚拟执行端只计算实际消费坐标的摘要。 */
static bool consume(Playback *playback, Point point)
{
    const uint32_t due_ms = playback->frames * FRAME_MS;
    while (milliseconds - playback->start_ms < due_ms) {
#ifdef CIRCLE_S1_MOTION_BENCH
        if (playback->s1_extent_y != 0 && b1_pressed()) {
            return false;
        }
#endif
        __WFI();
    }
    const uint32_t late_ms = milliseconds - playback->start_ms - due_ms;
    if (late_ms >= FRAME_MS) {
        return false;
    }
    if (late_ms > playback->max_late_ms) {
        playback->max_late_ms = late_ms;
    }
#ifdef CIRCLE_S1_MOTION_BENCH
    if (playback->s1_extent_y != 0) {
        /* 用模拟 Y 的相位做 S1 点动。幅度限制来自原 S1 台架测试。 */
        const uint32_t pulse = (uint32_t)((int32_t)S1_CENTER_US +
            (point.y - playback->s1_center_y) * (int32_t)S1_SWING_US / playback->s1_extent_y);
        if (TIM3->CCR2 != pulse) {
            TIM3->CCR2 = pulse;
        }
    }
#endif
    playback->hash = (playback->hash ^ (uint32_t)point.x) * 16777619U;
    playback->hash = (playback->hash ^ (uint32_t)point.y) * 16777619U;
    playback->hash = (playback->hash ^ (uint32_t)point.z) * 16777619U;
    ++playback->frames;
    return true;
}

static bool move(Playback *playback, Point from, Point to, int32_t steps)
{
    for (int32_t step = 1; step <= steps; ++step) {
        const Point point = {
            from.x + (to.x - from.x) * step / steps,
            from.y + (to.y - from.y) * step / steps,
            from.z + (to.z - from.z) * step / steps
        };
        if (!consume(playback, point)) {
            return false;
        }
    }
    return true;
}

static bool play(Playback *playback, const Point knots[KNOTS], int32_t lift_z)
{
    const Point above = {knots[0].x, knots[0].y, lift_z};
    const Point park = {(knots[0].x + knots[KNOTS / 2U].x) / 2,
                        (knots[0].y + knots[KNOTS / 2U].y) / 2, lift_z};
    /* 悬空到起点 → 模拟落笔 → 描迹闭环 → 模拟抬笔 → 回停放点。 */
    if (!consume(playback, park) || !move(playback, park, above, MOVE_STEPS) ||
        !move(playback, above, knots[0], MOVE_STEPS)) {
        return false;
    }
    for (unsigned i = 1U; i < KNOTS; ++i) {
        if (!move(playback, knots[i - 1U], knots[i], EDGE_STEPS)) {
            return false;
        }
    }
    return move(playback, knots[KNOTS - 1U], above, MOVE_STEPS) &&
           move(playback, above, park, MOVE_STEPS);
}

#ifdef CIRCLE_S1_MOTION_BENCH
static void run_s1_demo(const Point knots[KNOTS], int32_t lift_z)
{
    const int32_t center_y = (knots[0].y + knots[KNOTS / 2U].y) / 2;
    int32_t extent_y = 0;
    for (unsigned i = 0U; i < KNOTS; ++i) {
        const int32_t delta = knots[i].y - center_y;
        const int32_t magnitude = delta < 0 ? -delta : delta;
        if (magnitude > extent_y) {
            extent_y = magnitude;
        }
    }
    if (extent_y == 0) {
        send_text("ERR S1 PATH\r\n");
        return;
    }

    send_text("ARMED S1: press and release B1. Press B1 again to stop.\r\n");
    GPIOA->BSRR = 1U << 5U;
    wait_for_b1(false);
    wait_for_b1(true);
    wait_for_b1(false);

    start_s1_pwm();
    Playback playback = {
        .start_ms = milliseconds,
        .hash = 2166136261U,
        .s1_center_y = center_y,
        .s1_extent_y = extent_y
    };
    const bool delivered = play(&playback, knots, lift_z);
    stop_s1_pwm();
    GPIOA->BSRR = 1U << (5U + 16U);
    send_text(delivered ? "S1 DONE\r\n" : "S1 STOPPED\r\n");
}
#endif

int main(void)
{
    setup();
    send_text("CDR1 READY GPIO LOW\r\n");
    for (;;) {
        Point knots[KNOTS];
        int32_t lift_z;
        if (!receive(knots, &lift_z)) {
            continue;
        }
        GPIOA->BSRR = 1U << 5U;
        Playback playback = {.start_ms = milliseconds, .hash = 2166136261U};
        const bool delivered = play(&playback, knots, lift_z);
        GPIOA->BSRR = 1U << (5U + 16U);
        if (!delivered) {
            send_text("ERR TIMING\r\n");
            continue;
        }
        send_text("OK ");
        send_hex(playback.frames);
        send_byte(' ');
        send_hex(playback.hash);
        send_byte(' ');
        send_hex(playback.max_late_ms);
        send_text("\r\n");
#ifdef CIRCLE_S1_MOTION_BENCH
        run_s1_demo(knots, lift_z);
#endif
    }
}
