/*
 * Purpose: Validate five-servo PWM, manual jogging, square motion, and circle playback.
 * Core Logic: A UART/B1-driven bench state machine updates trajectory pulses at timer boundaries;
 * the S2 Home build is separately compiled and limits output to D6.
 * Hardware Interface: D9/PC7, D6/PB10, D5/PB4, D3/PB3, D10/PB6; USART2 and B1.
 * Run/Verify: Build nucleo-f411re-five-servo-bench or nucleo-f411re-s2-home-bench.
 */
#include <stdbool.h>
#include <stdint.h>
#include "stm32f411xe.h"
#ifdef FANGDONG_WRITING_I2C
#include "writing_i2c_bench.h"
#endif
#ifndef S2_HOME_BENCH_US
#include "square_air_trajectory.h"
#if defined(FANGDONG_WRITING_UPLOAD)
#define HAVE_PEN_CIRCLE_PLAN
#define PEN_PATH_HOVER_ONLY
#define PEN_PATH_NAME "Uploaded hover"
enum { PEN_CIRCLE_FRAME_MS = 20U, PEN_CIRCLE_WRIST_US = 1472U };
#elif defined(FANGDONG_WRITING_HEADER)
#include FANGDONG_WRITING_HEADER
#define PEN_PATH_NAME "Handwriting"
#else
#include "pen_circle_trajectory.h"
#define PEN_PATH_NAME "Circle"
#endif
#endif

enum {
    /* 系统主频及 PWM 时基参数。 */
    CORE_HZ = 84000000U,
    PWM_TICK_HZ = 1000000U,
    PWM_PERIOD_US = 20000U,
    LED_PIN = 5U,
    BUTTON_PIN = 13U
};

typedef struct {
    /* 每一路舵机对应的 GPIO、复用功能及比较捕获寄存器。 */
    GPIO_TypeDef *port;
    uint8_t pin;
    uint8_t af;
    volatile uint32_t *compare;
} ServoOutput;

static const ServoOutput servos[] = {
    /* 软件按 S1–S5 排列。台架接线应逐根核对，尤其是 D6/S2 与 D5/S3。 */
    {GPIOC,  7U, 2U, &TIM3->CCR2},  /* S1 底座：D9 */
    {GPIOB, 10U, 1U, &TIM2->CCR3},  /* S2 肩部：D6 */
    {GPIOB,  4U, 2U, &TIM3->CCR1},  /* S3 肘部：D5 */
    {GPIOB,  3U, 1U, &TIM2->CCR2},  /* S4 腕部：D3 */
    {GPIOB,  6U, 2U, &TIM4->CCR1}   /* S5 夹爪：D10 */
};

enum {
    SERVO_COUNT = sizeof(servos) / sizeof(servos[0]),
    SHOULDER_INDEX = 1U,
    BUTTON_DEBOUNCE_MS = 25U
};

static void clock_setup(void)
{
    /* 使用片内 HSI 时钟启动 PLL，并将系统时钟配置为 84 MHz。 */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) { }

    RCC->CFGR &= ~RCC_CFGR_SW;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) { }

    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_VOS;  /* 设置电压调节范围为 Scale 1。 */
#ifdef FANGDONG_WRITING_I2C
    const uint32_t flash_latency = FLASH_ACR_LATENCY_3WS;
#else
    const uint32_t flash_latency = FLASH_ACR_LATENCY_2WS;
#endif
    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | flash_latency;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != flash_latency) { }

    RCC->CR &= ~RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) != 0U) { }

    /* HSI 16 MHz / 16 * 336 / 4 = 84 MHz；PLL 的 Q 分频未使用。 */
    RCC->PLLCFGR = (16U << RCC_PLLCFGR_PLLM_Pos) |
                   (336U << RCC_PLLCFGR_PLLN_Pos) |
                   (1U << RCC_PLLCFGR_PLLP_Pos) |
                   (7U << RCC_PLLCFGR_PLLQ_Pos);
    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 |
                               RCC_CFGR_PPRE2)) | RCC_CFGR_PPRE1_DIV2;
    RCC->DCKCFGR &= ~RCC_DCKCFGR_TIMPRE; /* APB1 定时器时钟为 2 * 42 MHz。 */

    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0U) { }
    while ((PWR->CSR & PWR_CSR_VOSRDY) == 0U) { }
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) { }
}

static void load_pwm_timebase(TIM_TypeDef *timer)
{
    /* 预分频后得到 1 MHz 时基，自动重装载值对应 20 ms 周期。 */
    timer->PSC = (CORE_HZ / PWM_TICK_HZ) - 1U;
    timer->ARR = PWM_PERIOD_US - 1U;
    timer->CR1 = TIM_CR1_ARPE;
    /* UG 将 PSC、ARR 和已写入的 CCR preload 装入当前周期。 */
    timer->EGR = TIM_EGR_UG;
}

#ifndef S2_HOME_BENCH_US
static void start_pwm_timer(TIM_TypeDef *timer, uint32_t channels)
{
    load_pwm_timebase(timer);
    timer->CCER = channels;
    timer->CR1 |= TIM_CR1_CEN;
}

static void pwm_setup(void)
{
    /* 开启 TIM2、TIM3、TIM4 的 APB1 时钟，并复位定时器后重新配置。 */
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN;
    (void)RCC->APB1ENR;
    RCC->APB1RSTR |= RCC_APB1RSTR_TIM2RST | RCC_APB1RSTR_TIM3RST |
                     RCC_APB1RSTR_TIM4RST;
    RCC->APB1RSTR &= ~(RCC_APB1RSTR_TIM2RST | RCC_APB1RSTR_TIM3RST |
                       RCC_APB1RSTR_TIM4RST);

    /* OCxM = 0b110：选择 PWM 模式 1；预装载功能使 CCR 在周期边界更新。 */
    const uint32_t pwm_ch1 = TIM_CCMR1_OC1PE | (6U << TIM_CCMR1_OC1M_Pos);
    const uint32_t pwm_ch2 = TIM_CCMR1_OC2PE | (6U << TIM_CCMR1_OC2M_Pos);
    TIM2->CCMR1 = pwm_ch2;
    TIM2->CCMR2 = TIM_CCMR2_OC3PE | (6U << TIM_CCMR2_OC3M_Pos);
    TIM3->CCMR1 = pwm_ch1 | pwm_ch2;
    TIM4->CCMR1 = pwm_ch1;

    start_pwm_timer(TIM2, TIM_CCER_CC2E | TIM_CCER_CC3E);
    start_pwm_timer(TIM3, TIM_CCER_CC1E | TIM_CCER_CC2E);
    start_pwm_timer(TIM4, TIM_CCER_CC1E);
}
#endif

static void gpio_setup(void)
{
    /* 使能 LED、按键和舵机所使用的 GPIO 端口时钟。 */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    (void)RCC->AHB1ENR;

    GPIOA->BSRR = 1U << (LED_PIN + 16U);
    GPIOA->MODER = (GPIOA->MODER & ~(3U << (2U * LED_PIN))) | (1U << (2U * LED_PIN));
    /* B1 按下时 PC13 为低电平。 */
    GPIOC->MODER &= ~(3U << (2U * BUTTON_PIN));
    GPIOC->PUPDR = (GPIOC->PUPDR & ~(3U << (2U * BUTTON_PIN))) |
                  (1U << (2U * BUTTON_PIN));

#ifdef S2_HOME_BENCH_US
    /* Home 台架只连接 S2 的 Timer 复用输出。未配置 Home 时 D6 由下拉保持低。 */
    const unsigned first = SHOULDER_INDEX;
    const unsigned end = SHOULDER_INDEX + 1U;
    const uint32_t pull = 2U;
#else
    const unsigned first = 0U;
    const unsigned end = SERVO_COUNT;
    const uint32_t pull = 0U;
#endif
    for (unsigned i = first; i < end; ++i) {
        /* 为每个舵机引脚选择定时器复用功能，并配置为推挽输出。 */
        GPIO_TypeDef *port = servos[i].port;
        uint32_t pin = servos[i].pin;
        uint32_t afr_shift = 4U * (pin % 8U);
        port->AFR[pin / 8U] = (port->AFR[pin / 8U] & ~(15U << afr_shift)) |
                              ((uint32_t)servos[i].af << afr_shift);
        port->OTYPER &= ~(1U << pin);
        port->PUPDR = (port->PUPDR & ~(3U << (2U * pin))) | (pull << (2U * pin));
        port->MODER = (port->MODER & ~(3U << (2U * pin))) | (2U << (2U * pin));
    }
}

static void serial_setup(void)
{
    /* PA2/PA3 复用为 AF7，连接 ST-LINK 虚拟串口；波特率为 115200 8N1。 */
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~((15U << 8U) | (15U << 12U))) |
                     (7U << 8U) | (7U << 12U);
    GPIOA->MODER = (GPIOA->MODER & ~((3U << 4U) | (3U << 6U))) |
                   (2U << 4U) | (2U << 6U);
    USART2->BRR = (CORE_HZ / 2U + 57600U) / 115200U;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static void serial_write(const char *message)
{
    /* 逐字节发送字符串，并等待发送寄存器为空。 */
    while (*message != '\0') {
        while ((USART2->SR & USART_SR_TXE) == 0U) { }
        USART2->DR = (uint8_t)*message++;
    }
}

static void serial_write_pulse(unsigned pulse_us)
{
    char digits[5] = {0};
    for (unsigned i = sizeof(digits) - 1U; i != 0U; --i) {
        digits[i - 1U] = (char)('0' + pulse_us % 10U);
        pulse_us /= 10U;
    }
    serial_write(digits);
}

static volatile uint32_t milliseconds;

#ifdef FANGDONG_WRITING_I2C
static volatile struct {
    uint32_t cfsr, hfsr, pc, lr, ticks, valid;
} bench_fault_report;

__attribute__((used, noinline, noreturn))
static void record_hard_fault(const uint32_t *frame)
{
    extern uint32_t _estack;
    bench_fault_report.cfsr = SCB->CFSR;
    bench_fault_report.hfsr = SCB->HFSR;
    if ((uintptr_t)frame >= SRAM_BASE &&
        (uintptr_t)frame <= (uintptr_t)&_estack - 8U * sizeof(uint32_t) &&
        ((uintptr_t)frame & 3U) == 0U) {
        bench_fault_report.lr = frame[5];
        bench_fault_report.pc = frame[6];
    }
    bench_fault_report.ticks = milliseconds;
    bench_fault_report.valid = 1U;
    // Release the target bus and signal a fault. The hardware timers continue
    // the last valid pulses until the arm is supported and power is removed.
    if ((RCC->APB1ENR & RCC_APB1ENR_I2C1EN) != 0U) {
        I2C1->CR2 = 0U;
        I2C1->CR1 = 0U;
    }
    if ((RCC->AHB1ENR & RCC_AHB1ENR_GPIOAEN) != 0U) {
        GPIOA->BSRR = 1U << LED_PIN;
    }
    __DSB();
    for (;;) { __NOP(); }
}

__attribute__((naked))
void HardFault_Handler(void)
{
    __asm volatile (
        "tst lr, #4\n"
        "ite eq\n"
        "mrseq r0, msp\n"
        "mrsne r0, psp\n"
        "b record_hard_fault\n"
    );
}
#endif

void SysTick_Handler(void)
{
    ++milliseconds;
}

static bool button_pressed(void)
{
    return (GPIOC->IDR & (1U << BUTTON_PIN)) == 0U;
}

#ifdef S2_HOME_BENCH_US
/* 0 表示未标定。非零值应来自本机 S2 的实测记录，并随 bench 镜像保存在 Flash。 */
_Static_assert(S2_HOME_BENCH_US >= 0 && S2_HOME_BENCH_US < PWM_PERIOD_US,
               "S2 Home must be zero or encode a pulse shorter than one PWM frame");

static void request_s2_home(void)
{
    volatile uint32_t *compare = servos[SHOULDER_INDEX].compare;
    if (S2_HOME_BENCH_US != 0U && *compare != S2_HOME_BENCH_US) {
        *compare = S2_HOME_BENCH_US;
    }
}

static void prepare_s2_home_pwm(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;
    RCC->APB1RSTR |= RCC_APB1RSTR_TIM2RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_TIM2RST;

    /* TIM2 停止且 CH3 尚未使能时写入 Home，首个有效周期直接使用该脉宽。 */
    TIM2->CCMR2 = TIM_CCMR2_OC3PE | (6U << TIM_CCMR2_OC3M_Pos);
    request_s2_home();
    load_pwm_timebase(TIM2);
    /* 等待 UG 生效，避免更新事件在设置 CNT 后又把计数器清零。 */
    while ((TIM2->SR & TIM_SR_UIF) == 0U) { }
    TIM2->SR = 0U;
    /* 接通 GPIO AF 前将 CNT 放在输出为低的区间。启动后的下一次回卷才产生上升沿。 */
    TIM2->CNT = TIM2->ARR;
    TIM2->CCER = TIM_CCER_CC3E;
}

static void poll_home_button(void)
{
    /* 上电先等一次稳定松开。之后每次稳定按下只处理一次。 */
    static bool last_pressed = true;
    static bool stable_pressed = true;
    static uint32_t changed_at;
    const uint32_t now = milliseconds;
    const bool pressed = button_pressed();
    if (pressed != last_pressed) {
        last_pressed = pressed;
        changed_at = now;
    }
    if (pressed != stable_pressed && now - changed_at >= BUTTON_DEBOUNCE_MS) {
        stable_pressed = pressed;
        if (pressed) {
            request_s2_home();
        }
    }
}

int main(void)
{
    clock_setup();
    prepare_s2_home_pwm();
    gpio_setup();
    if (S2_HOME_BENCH_US != 0U) {
        TIM2->CR1 |= TIM_CR1_CEN;
    }
    serial_setup();
    SysTick_Config(CORE_HZ / 1000U);

    if (S2_HOME_BENCH_US == 0U) {
        serial_write("S2 Home uncalibrated. PWM OFF.\r\n");
    } else {
        serial_write("S2 Home on D6: ");
        serial_write_pulse(S2_HOME_BENCH_US);
        serial_write(" us commanded. B1 requests the same target.\r\n");
    }

    for (;;) {
        /* TIM2 持续输出目标脉宽。机械位置、负载和供电需在台架实测。 */
        poll_home_button();
    }
}
#else

enum {
    ELBOW_INDEX = 2U,
    CENTER_US = 1472U,
    JOG_US = 40U,
    HOLD_MS = 3000U,
    SWEEP_STEP_MS = 600U,
    OFF_GAP_MS = 25U,
    BETWEEN_SERVOS_MS = 400U,
    TRAVEL_FRAME_MS = 20U,
    TRAVEL_STEP_US = 4U,
    TRAVEL_CENTER_MS = 400U,
    TRAVEL_END_MS = 600U,
    BUTTON_MIN_HOLD_MS = 1000U,
    BUTTON_MAX_HOLD_MS = 4000U
};

static const uint16_t sweep[] = {
    CENTER_US, CENTER_US - JOG_US, CENTER_US,
    CENTER_US + JOG_US, CENTER_US
};

/* 在这台机械臂上，S2 脉宽减小会抬肩。 */
static const uint16_t shoulder_sweep[] = {1492U, 1482U, 1472U, 1482U, 1492U};

/* Arduino 指令角度：S1 90→180、S2 92→132、S3 90→60。
 * 仅在拆除连杆后用于台架验证。 */
static const struct {
    uint16_t start_us;
    uint16_t end_us;
    bool return_to_start;
} unloaded_travel[] = {
    {1472U, 2400U, true},
#if defined(FANGDONG_S2_TRAVEL_1800) || defined(FANGDONG_WRITING_I2C)
    {1486U, 1800U, true},
#else
    {1492U, 1905U, true},
#endif
    {1472U, 1162U, false}
};

static const uint16_t *sweep_for(unsigned servo)
{
    return servo == SHOULDER_INDEX ? shoulder_sweep : sweep;
}

static volatile unsigned active_servo = SERVO_COUNT;
static uint32_t started_at;
static uint32_t stopped_at;
static unsigned sweep_step;
typedef enum { FIXED_PULSE, SMALL_SWEEP, UNLOADED_TRAVEL } OutputMode;
static OutputMode output_mode;
static volatile unsigned queued_travel = SERVO_COUNT;
static enum { IDLE, FULL_TEST, DRY_RUN } sequence;
static unsigned next_servo;
/* 通过 SWD 读取；每完成一路置对应位，五路全部完成时值为 0x1f。 */
static volatile uint32_t completed_mask;

enum {
    SQUARE_JOINTS = 3U,
    WRIST_INDEX = 3U,
    SQUARE_PREP_DWELL_MS = 600U,
    SQUARE_PREP_MS = 2800U,
    PEN_JOG_US = 10U,
    PEN_JOG_RATE_US = 2U,
    SHOULDER_TRIM_LIMIT_US = 60,
    ELBOW_TRIM_LIMIT_US = 40,
    SQUARE_KNOT_TICKS = SQUARE_SAMPLE_MS / TRAVEL_FRAME_MS,
    SQUARE_LAST_FRAME = (sizeof(square_knots) / sizeof(square_knots[0]) - 1U) *
                        SQUARE_KNOT_TICKS
};

static volatile enum {
    SQUARE_OFF, SQUARE_ARMED, SQUARE_APPROACH, SQUARE_READY, SQUARE_RUNNING, SQUARE_DONE,
    SQUARE_JOGGING, CIRCLE_ARMED, CIRCLE_RUNNING
} square_state;
static unsigned square_frame;
static unsigned jog_joint;
static unsigned jog_target_us;
#ifdef HAVE_PEN_CIRCLE_PLAN
static const uint16_t (*circle_frames)[SQUARE_JOINTS];
static unsigned circle_frame_count;
static bool circle_hover_complete;
_Static_assert((unsigned)PEN_CIRCLE_FRAME_MS == (unsigned)TRAVEL_FRAME_MS,
               "Circle sampling must match the PWM period");
#ifdef FANGDONG_WRITING_UPLOAD
enum { WRITING_MAX_FRAMES = 5000U, WRITING_FRAME_BYTES = 6U };
static uint16_t writing_frames[WRITING_MAX_FRAMES][SQUARE_JOINTS];
static volatile uint32_t writing_rx_frames;
#ifndef FANGDONG_WRITING_I2C
enum { WRITING_RX_IDLE, WRITING_RX_LOADING, WRITING_RX_READY, WRITING_RX_REJECTED };
static uint8_t writing_payload[2U + WRITING_MAX_FRAMES * WRITING_FRAME_BYTES + 4U];
static volatile uint32_t writing_rx_status;
static unsigned writing_magic_pos, writing_received, writing_expected;
static uint32_t writing_last_at;
#else
_Static_assert((unsigned)SQUARE_JOINTS == WRITING_AXES, "Writing buffer axes");
static uint16_t writing_approach_target[WRITING_AXES];

bool writing_bench_claim(void)
{
    if ((square_state != SQUARE_OFF && square_state != SQUARE_READY) || button_pressed() ||
        active_servo != SERVO_COUNT || queued_travel != SERVO_COUNT) {
        return false;
    }
    writing_rx_frames = 0U;
    return true;
}

uint16_t (*writing_bench_buffer(unsigned *capacity))[WRITING_AXES]
{
    *capacity = WRITING_MAX_FRAMES;
    return writing_frames;
}

void writing_bench_publish(unsigned count)
{
    __DMB();
    writing_rx_frames = count;
}

uint32_t writing_bench_millis(void)
{
    return milliseconds;
}
#endif
#else
_Static_assert(sizeof(pen_circle_hover_frames) > sizeof(pen_circle_hover_frames[0]) &&
               sizeof(pen_circle_draw_frames) > sizeof(pen_circle_draw_frames[0]),
               "Circle trajectories must include a start pose and motion");
#endif
#endif

static bool busy(void)
{
    return sequence != IDLE || active_servo != SERVO_COUNT || square_state >= SQUARE_APPROACH;
}

static void set_pulse(unsigned servo, unsigned pulse)
{
    if (sequence != DRY_RUN) {
        *servos[servo].compare = pulse;
    }
}

static void stop_output(void)
{
    if (active_servo == SERVO_COUNT) {
        return;
    }

    /* CCR 为 0 会停止位置脉冲，关节可能失去保持力。 */
    *servos[active_servo].compare = 0U;
    active_servo = SERVO_COUNT;
    stopped_at = milliseconds;
    GPIOA->BSRR = 1U << (LED_PIN + 16U);
    serial_write("PWM OFF\r\n");
}

static void disarm_travel(void)
{
    if (queued_travel != SERVO_COUNT) {
        queued_travel = SERVO_COUNT;
        GPIOA->BSRR = 1U << (LED_PIN + 16U);
    }
}

static void stop_square(void)
{
#ifdef HAVE_PEN_CIRCLE_PLAN
    circle_hover_complete = false;
#endif
    if (square_state >= SQUARE_APPROACH) {
        for (unsigned joint = 0U; joint <= WRIST_INDEX; ++joint) {
            set_pulse(joint, 0U);
        }
        stopped_at = milliseconds;
        serial_write("Square PWM OFF.\r\n");
    }
    if (square_state != SQUARE_OFF) {
        GPIOA->BSRR = 1U << (LED_PIN + 16U);
        square_state = SQUARE_OFF;
    }
}

static void abort_test(void)
{
    disarm_travel();
    stop_square();
    stop_output();
    sequence = IDLE;
}

static void start_output(unsigned index, unsigned pulse_us, OutputMode mode)
{
    active_servo = index;
    output_mode = mode;
    sweep_step = 0U;
    started_at = milliseconds;
    set_pulse(index, mode == SMALL_SWEEP ? sweep_for(index)[0] : pulse_us);
    GPIOA->BSRR = 1U << LED_PIN;
    serial_write("S");
    const char channel[] = {(char)('1' + index), '\0'};
    serial_write(channel);
    switch (mode) {
    case SMALL_SWEEP:
        serial_write(" sweep for 3 s.\r\n");
        break;
    case FIXED_PULSE:
        serial_write(" fixed pulse for 3 s.\r\n");
        break;
    case UNLOADED_TRAVEL:
        serial_write(" unloaded travel.\r\n");
        break;
    }
}

static void start_travel(unsigned index)
{
    start_output(index, unloaded_travel[index].start_us, UNLOADED_TRAVEL);
    queued_travel = SERVO_COUNT;
}

static unsigned travel_pulse(unsigned from, unsigned to, uint32_t elapsed, unsigned step_us)
{
    const unsigned span = from < to ? to - from : from - to;
    const unsigned distance = (elapsed / TRAVEL_FRAME_MS) * step_us;
    if (distance >= span) {
        return to;
    }
    return from < to ? from + distance : from - distance;
}

static void update_travel(uint32_t elapsed)
{
    const unsigned start = unloaded_travel[active_servo].start_us;
    const unsigned end = unloaded_travel[active_servo].end_us;
    const unsigned span = start < end ? end - start : start - end;
    const unsigned ramp_ms = ((span + TRAVEL_STEP_US - 1U) / TRAVEL_STEP_US) *
                             TRAVEL_FRAME_MS;
    const unsigned turn_at = TRAVEL_CENTER_MS + ramp_ms + TRAVEL_END_MS;
    const unsigned finish_at = turn_at + ramp_ms + TRAVEL_CENTER_MS;
    const bool returns = unloaded_travel[active_servo].return_to_start;
    if (returns && elapsed >= finish_at) {
        stop_output();
        return;
    }

    unsigned pulse = start;
    if (returns && elapsed >= turn_at) {
        pulse = travel_pulse(end, start, elapsed - turn_at, TRAVEL_STEP_US);
    } else if (elapsed >= TRAVEL_CENTER_MS) {
        pulse = travel_pulse(start, end, elapsed - TRAVEL_CENTER_MS, TRAVEL_STEP_US);
    }
    if (*servos[active_servo].compare != pulse) {
        set_pulse(active_servo, pulse);
    }
}

static void report_pen_pose(void)
{
    serial_write("S2=");
    serial_write_pulse(*servos[SHOULDER_INDEX].compare);
    serial_write(" us  S3=");
    serial_write_pulse(*servos[ELBOW_INDEX].compare);
    serial_write(" us\r\n");
}

static bool at_square_start(void)
{
    return *servos[SHOULDER_INDEX].compare == square_knots[0][SHOULDER_INDEX] &&
           *servos[ELBOW_INDEX].compare == square_knots[0][ELBOW_INDEX];
}

static void start_pen_jog(unsigned joint, char direction)
{
    if (square_state != SQUARE_READY || button_pressed()) {
        serial_write("Jog requires the square ready pose and B1 released.\r\n");
        return;
    }
    const int reference = square_knots[0][joint];
    const int current = (int)*servos[joint].compare;
    const bool raise = direction == '+';
    const bool increase_pulse = joint == SHOULDER_INDEX ? !raise : raise;
    const int delta = increase_pulse ? (int)PEN_JOG_US : -(int)PEN_JOG_US;
    const int target = current + delta;
    const int trim_limit = joint == SHOULDER_INDEX ? SHOULDER_TRIM_LIMIT_US : ELBOW_TRIM_LIMIT_US;
    if (target < reference - trim_limit || target > reference + trim_limit) {
        serial_write("Jog limit reached. Measure the pen height before extending the range.\r\n");
        return;
    }
    jog_joint = joint;
    jog_target_us = (unsigned)target;
#ifdef HAVE_PEN_CIRCLE_PLAN
    circle_hover_complete = false;
#endif
    TIM3->SR = 0U;
    square_state = SQUARE_JOGGING;
}

#ifdef HAVE_PEN_CIRCLE_PLAN
static void arm_pen_circle(bool draw)
{
#ifdef PEN_PATH_HOVER_ONLY
    if (draw) {
        serial_write("Paper contact disabled in the hover-only handwriting demonstration.\r\n");
        return;
    }
#endif
    if (square_state != SQUARE_READY || button_pressed()) {
        serial_write(PEN_PATH_NAME " requires the held start pose. Use q and hold/release B1 first.\r\n");
        return;
    }
    if (draw && !circle_hover_complete) {
        serial_write("Complete the hover path with c before selecting C to draw.\r\n");
        return;
    }
#ifdef FANGDONG_WRITING_UPLOAD
    const unsigned count = writing_rx_frames;
    if (!count) {
        serial_write("Send a valid hover packet first.\r\n");
        return;
    }
    const uint16_t (*frames)[SQUARE_JOINTS] = writing_frames;
#else
    const uint16_t (*frames)[SQUARE_JOINTS] = draw ? pen_circle_draw_frames : pen_circle_hover_frames;
    const unsigned count = draw ? sizeof(pen_circle_draw_frames) / sizeof(pen_circle_draw_frames[0]) :
                                  sizeof(pen_circle_hover_frames) / sizeof(pen_circle_hover_frames[0]);
#endif
    for (unsigned joint = 0U; joint < SQUARE_JOINTS; ++joint) {
        if (*servos[joint].compare != frames[0][joint]) {
            serial_write(PEN_PATH_NAME " start pulse mismatch. Restore the measured pose.\r\n");
            report_pen_pose();
            return;
        }
    }
    if (*servos[WRIST_INDEX].compare != PEN_CIRCLE_WRIST_US ||
        *servos[WRIST_INDEX + 1U].compare != 0U) {
        serial_write(PEN_PATH_NAME " requires the calibrated S4 pose and S5 off.\r\n");
        return;
    }
#ifdef FANGDONG_WRITING_I2C
    __disable_irq();
    if (writing_rx_frames != count) {
        __enable_irq();
        return;
    }
#endif
    circle_frames = frames;
    circle_frame_count = count;
    square_state = CIRCLE_ARMED;
#ifdef FANGDONG_WRITING_I2C
    __enable_irq();
#endif
    GPIOA->BSRR = 1U << LED_PIN;
    serial_write(draw ? PEN_PATH_NAME " draw armed. Hold and release B1 to start.\r\n" :
                        PEN_PATH_NAME " hover armed. Hold and release B1 to start.\r\n");
}
#endif

static void prepare_square(void)
{
#ifdef FANGDONG_WRITING_I2C
    __disable_irq();
    if (writing_rx_frames < 2U) {
        __enable_irq();
        return;
    }
    for (unsigned joint = 0U; joint < WRITING_AXES; ++joint) {
        writing_approach_target[joint] = writing_frames[0][joint];
    }
    square_state = SQUARE_APPROACH;
    __enable_irq();
    for (unsigned joint = 0U; joint < WRITING_AXES; ++joint) {
        set_pulse(joint, square_knots[0][joint]);
    }
#else
    set_pulse(0U, square_knots[0][0]);
    set_pulse(SHOULDER_INDEX, square_knots[0][SHOULDER_INDEX]);
    set_pulse(ELBOW_INDEX, CENTER_US);
#endif
    set_pulse(WRIST_INDEX, CENTER_US);
    square_frame = 0U;
    TIM3->SR = 0U;
#ifdef FANGDONG_WRITING_I2C
    serial_write("Entering hover start. Wait for blinking before the next B1 hold.\r\n");
#else
    square_state = SQUARE_APPROACH;
    serial_write("Entering square start. Check clearance before the next B1 hold.\r\n");
#endif
}

static void update_square(void)
{
    const uint32_t now = milliseconds;
    if (square_state == SQUARE_READY || square_state == SQUARE_DONE) {
        GPIOA->BSRR = (now / 400U) % 2U == 0U ? 1U << LED_PIN : 1U << (LED_PIN + 16U);
        return;
    }
    if ((square_state != SQUARE_APPROACH && square_state != SQUARE_RUNNING &&
         square_state != SQUARE_JOGGING && square_state != CIRCLE_RUNNING) ||
        (TIM3->SR & TIM_SR_UIF) == 0U) {
        return;
    }
    TIM3->SR = 0U;
    /* TIM2 先于 TIM3 启动；在两者计数回卷后立即更新全部目标。
     * 若错过本次边界，则等到下一次，不跳过任何目标值。 */
    if (TIM2->CNT > 4000U || TIM3->CNT > 4000U) {
        return;
    }

    if (square_state == SQUARE_JOGGING) {
        const unsigned current = *servos[jog_joint].compare;
        const unsigned pulse = travel_pulse(current, jog_target_us, TRAVEL_FRAME_MS, PEN_JOG_RATE_US);
        set_pulse(jog_joint, pulse);
        if (pulse == jog_target_us) {
            square_state = SQUARE_READY;
            report_pen_pose();
        }
        return;
    }
    ++square_frame;

#ifdef HAVE_PEN_CIRCLE_PLAN
    if (square_state == CIRCLE_RUNNING) {
        for (unsigned joint = 0U; joint < SQUARE_JOINTS; ++joint) {
            set_pulse(joint, circle_frames[square_frame][joint]);
        }
        if (square_frame == circle_frame_count - 1U) {
#ifdef FANGDONG_WRITING_UPLOAD
            circle_hover_complete = true;
#else
            circle_hover_complete = circle_frames == pen_circle_hover_frames;
#endif
            square_state = SQUARE_READY;
            serial_write(PEN_PATH_NAME " complete. Pen lifted; holding the recorded start pose.\r\n");
        }
        return;
    }
#endif

    if (square_state == SQUARE_APPROACH) {
        const unsigned elapsed = square_frame * TRAVEL_FRAME_MS;
#ifdef FANGDONG_WRITING_I2C
        if (elapsed < SQUARE_PREP_DWELL_MS) {
            return;
        }
        bool ready = true;
        for (unsigned joint = 0U; joint < WRITING_AXES; ++joint) {
            const unsigned target = writing_approach_target[joint];
            const unsigned pulse = travel_pulse(square_knots[0][joint], target,
                                                elapsed - SQUARE_PREP_DWELL_MS, PEN_JOG_RATE_US);
            set_pulse(joint, pulse);
            ready = ready && pulse == target;
        }
        if (ready) {
            square_state = SQUARE_READY;
            serial_write("Hover ready. Hold and release B1 to replay.\r\n");
        }
#else
        if (elapsed >= SQUARE_PREP_DWELL_MS) {
            set_pulse(ELBOW_INDEX, travel_pulse(CENTER_US, square_knots[0][ELBOW_INDEX],
                                               elapsed - SQUARE_PREP_DWELL_MS, TRAVEL_STEP_US));
        }
        if (elapsed >= SQUARE_PREP_MS) {
            square_state = SQUARE_READY;
            serial_write("Square ready. B1 to trace, or j 3 - to trim the pen pose.\r\n");
        }
#endif
        return;
    }

    const unsigned next_knot = (square_frame - 1U) / SQUARE_KNOT_TICKS + 1U;
    const int tick = (int)((square_frame - 1U) % SQUARE_KNOT_TICKS + 1U);
    for (unsigned joint = 0U; joint < SQUARE_JOINTS; ++joint) {
        const int from = square_knots[next_knot - 1U][joint];
        const int to = square_knots[next_knot][joint];
        int pulse = from + (to - from) * tick / (int)SQUARE_KNOT_TICKS;
        /* 旧方形轨迹表使用名义方向；圆轨迹帧已由规划器编码实装 S2 的方向。 */
        if (joint == SHOULDER_INDEX) {
            pulse = 2 * (int)square_knots[0][joint] - pulse;
        }
        set_pulse(joint, (unsigned)pulse);
    }
    if (square_frame == SQUARE_LAST_FRAME) {
        square_state = SQUARE_DONE;
        serial_write("Square closed. Holding start pose; B1 or x releases PWM.\r\n");
    }
}

static void start_sequence(bool dry_run)
{
    if (busy() || button_pressed()) {
        return;
    }
    disarm_travel();
    stop_square();
    completed_mask = 0U;
    next_servo = 0U;
    sequence = dry_run ? DRY_RUN : FULL_TEST;
    serial_write(dry_run ? "Dry run; outputs stay off.\r\n" : "Five-servo test.\r\n");
}

static void start_single(unsigned index, unsigned pulse, bool sweep_requested)
{
    if (busy() || button_pressed() || milliseconds - stopped_at < OFF_GAP_MS) {
        serial_write("Busy or B1 held. Wait for PWM OFF and retry.\r\n");
        return;
    }
    disarm_travel();
    stop_square();
    start_output(index, pulse, sweep_requested ? SMALL_SWEEP : FIXED_PULSE);
}

static void update_output(void)
{
    if (active_servo == SERVO_COUNT) {
        if (sequence != IDLE && !button_pressed() &&
            milliseconds - stopped_at >= BETWEEN_SERVOS_MS) {
            start_output(next_servo, CENTER_US, SMALL_SWEEP);
            ++next_servo;
        }
        return;
    }

    const uint32_t elapsed = milliseconds - started_at;
    if (output_mode == UNLOADED_TRAVEL) {
        update_travel(elapsed);
        return;
    }
    if (elapsed >= HOLD_MS) {
        const unsigned finished = active_servo;
        stop_output();
        if (sequence != IDLE) {
            completed_mask |= 1U << finished;
            if (next_servo == SERVO_COUNT) {
                sequence = IDLE;
                serial_write("Five-servo test complete.\r\n");
            }
        }
    } else if (output_mode == SMALL_SWEEP) {
        const unsigned step = elapsed / SWEEP_STEP_MS;
        if (step != sweep_step) {
            sweep_step = step;
            set_pulse(active_servo, sweep_for(active_servo)[step]);
        }
    }
}

static void poll_button(void)
{
    /* 此处处理扫描和轨迹测试。上电后先观察到稳定松开，再接受新按键。 */
    static bool last_pressed = true;
    static bool stable_pressed = true;
    static bool begin_on_release;
    static uint32_t changed_at;
    static uint32_t pressed_at;

    const uint32_t now = milliseconds;
    const bool pressed = button_pressed();
    if (pressed != last_pressed) {
        last_pressed = pressed;
        changed_at = now;
    }
    if (pressed == stable_pressed || now - changed_at < BUTTON_DEBOUNCE_MS) {
        return;
    }
    stable_pressed = pressed;
    if (pressed) {
        begin_on_release = !busy() || square_state == SQUARE_READY || square_state == CIRCLE_ARMED;
        pressed_at = now;
        if (!begin_on_release) {
            abort_test();
        }
    } else if (begin_on_release) {
        begin_on_release = false;
        const uint32_t held = now - pressed_at;
        const bool long_press = held >= BUTTON_MIN_HOLD_MS && held <= BUTTON_MAX_HOLD_MS;
#ifdef PEN_PATH_HOVER_ONLY
        if (square_state == SQUARE_READY && long_press) {
            arm_pen_circle(false);
            if (square_state != CIRCLE_ARMED) {
                return;
            }
        }
#endif
#ifdef HAVE_PEN_CIRCLE_PLAN
        if (square_state == CIRCLE_ARMED) {
            if (!long_press) {
                stop_square();
            } else {
                square_frame = 0U;
                TIM3->SR = 0U;
                square_state = CIRCLE_RUNNING;
            }
            return;
        }
#endif
        if (square_state == SQUARE_READY) {
            if (!long_press) {
                stop_square();
            } else if (!at_square_start()) {
                serial_write("Square blocked at trimmed pose. Jog back to the start first.\r\n");
                report_pen_pose();
            } else {
                square_frame = 0U;
                TIM3->SR = 0U;
                square_state = SQUARE_RUNNING;
                GPIOA->BSRR = 1U << LED_PIN;
                serial_write("Tracing air square.\r\n");
            }
        } else if (long_press) {
            if (square_state == SQUARE_ARMED) {
                prepare_square();
            } else if (queued_travel != SERVO_COUNT) {
                start_travel(queued_travel);
            } else {
#if defined(FANGDONG_S2_TRAVEL_1800)
                start_travel(SHOULDER_INDEX);
#elif defined(FANGDONG_WRITING_UPLOAD)
                if (writing_rx_frames) {
                    prepare_square();
                } else {
                    serial_write("Send a valid hover packet first.\r\n");
                }
#elif defined(PEN_PATH_HOVER_ONLY)
                prepare_square();
#else
                start_sequence(false);
#endif
            }
        }
    }
}

static void show_help(void)
{
#if defined(FANGDONG_S2_TRAVEL_1800)
    serial_write("S2 unloaded only | D6 | 1486 to 1800 us and back | Disconnect linkage, then hold B1.\r\n");
#elif defined(FANGDONG_WRITING_I2C)
    serial_write("FangDong I2C hover bench | PB8 SCL, PB9 SDA, 0x42 | Submit on Pi, hold B1 twice.\r\n"
                 "r 2 + Enter: arm S2 unloaded 1486..1800 us and back. Hold B1 to run.\r\n"
                 "x + Enter: cancel S2 test. s + Enter: status.\r\n");
#elif defined(FANGDONG_WRITING_UPLOAD)
    serial_write("FangDong UART hover bench | 115200 8N1 | Send MSH1 packet, then hold B1 twice.\r\n");
#else
    serial_write("Adeept V4 bench | 115200 8N1 | PWM off at boot\r\n"
                 "S1=D9 S2=D6 S3=D5 S4=D3 S5=D10\r\n"
                 "t 1       : S1 small unloaded sweep, then off\r\n"
                 "S2 sweep: 1472..1492 us, ends at 1492 before PWM off\r\n"
                 "r 1 / r 2 : select wide travel with linkage removed, then hold B1\r\n"
                 "r 3       : unloaded S3 90 -> 60 deg, hold until B1 or x\r\n"
                 "p 1 1472  : S1 fixed pulse 3 s (1432..1512 us)\r\n"
#ifndef PEN_PATH_HOVER_ONLY
                 "q: arm air square. B1 hold to approach; hold again when LED blinks.\r\n"
#endif
                 "j 2 +/- or j 3 +/-: ready pose only, 10 us per jog; s shows held pulses.\r\n"
                 "S2 installed direction: j 2 + reduces PWM to raise the shoulder.\r\n"
                 "Pen trim limits from start: S2 +/-60 us, S3 +/-40 us.\r\n"
#ifdef PEN_PATH_HOVER_ONLY
                 "Handwriting demo: hold B1 to approach, then hold B1 again to replay in air.\r\n"
#else
                 PEN_PATH_NAME ": c to hover; C to draw after hover. B1 to start.\r\n"
#endif
                 "B1: hold 1..4 s and release to sweep S1..S5; press again to stop\r\n"
                 "a: all five  d: dry run  s: status  x: stop PWM  ?: help\r\n");
#endif
}

static void handle_command(const char *line, unsigned length)
{
    if (length == 1U) {
        switch (line[0]) {
        case 'a':
            start_sequence(false);
            return;
        case 'd':
            start_sequence(true);
            return;
        case 'q':
            if (!busy() && !button_pressed() && milliseconds - stopped_at >= OFF_GAP_MS) {
                disarm_travel();
                square_state = SQUARE_ARMED;
                GPIOA->BSRR = 1U << LED_PIN;
                serial_write("Square armed, PWM OFF. Clear the arm, then hold B1.\r\n");
            }
            return;
        case 'c':
        case 'C':
#ifdef HAVE_PEN_CIRCLE_PLAN
            arm_pen_circle(line[0] == 'C');
#else
            serial_write(PEN_PATH_NAME " locked: generate a trajectory from calibrated data.\r\n");
#endif
            return;
        case 'x':
            abort_test();
            return;
        case 's':
            if (square_state == SQUARE_READY || square_state == SQUARE_JOGGING) {
                report_pen_pose();
                return;
            }
            serial_write(square_state == SQUARE_ARMED ? "Square armed, PWM OFF.\r\n" :
                         busy() ? "Test in progress or holding.\r\n" :
                         queued_travel == SERVO_COUNT ? "PWM OFF\r\n" : "Travel test armed. PWM OFF.\r\n");
            return;
        case '?':
            show_help();
            return;
        }
    }

    if (length >= 3U && line[1] == ' ' && line[2] >= '1' && line[2] <= '5') {
        const unsigned index = (unsigned)(line[2] - '1');
        if (line[0] == 'j' && length == 5U && line[3] == ' ' &&
            (index == SHOULDER_INDEX || index == ELBOW_INDEX) &&
            (line[4] == '+' || line[4] == '-')) {
            start_pen_jog(index, line[4]);
            return;
        }
        if (length == 3U && line[0] == 'r' && index < sizeof(unloaded_travel) / sizeof(unloaded_travel[0])) {
            if (!busy() && !button_pressed()) {
                stop_square();
                queued_travel = index;
                GPIOA->BSRR = 1U << LED_PIN;
                serial_write("Travel test armed. Unload the joint, then hold and release B1.\r\n");
            }
            return;
        }
        if (length == 3U && line[0] == 't') {
            start_single(index, CENTER_US, true);
            return;
        }
        if (length == 8U && line[0] == 'p' && line[3] == ' ') {
            unsigned pulse_us = 0U;
            for (unsigned i = 4U; i < length; ++i) {
                if (line[i] < '0' || line[i] > '9') {
                    serial_write("Invalid pulse. Use 1432..1512 us.\r\n");
                    return;
                }
                pulse_us = pulse_us * 10U + (unsigned)(line[i] - '0');
            }
            if (pulse_us >= CENTER_US - JOG_US && pulse_us <= CENTER_US + JOG_US) {
                start_single(index, pulse_us, false);
            } else {
                serial_write("Pulse out of range. Use 1432..1512 us.\r\n");
            }
            return;
        }
    }

    serial_write("Invalid command. Enter ? for help.\r\n");
}

#if defined(FANGDONG_S2_TRAVEL_1800)
static void poll_serial(void)
{
    const uint32_t errors = USART_SR_ORE | USART_SR_FE | USART_SR_NE;
    const uint32_t status = USART2->SR;
    if ((status & (USART_SR_RXNE | errors)) != 0U) {
        const char byte = (char)(uint8_t)USART2->DR;
        if ((status & errors) == 0U && (byte == 's' || byte == '?')) {
            handle_command(&byte, 1U);
        }
    }
}
#elif defined(FANGDONG_WRITING_UPLOAD) && !defined(FANGDONG_WRITING_I2C)
static uint16_t writing_word(unsigned offset)
{
    return (uint16_t)(writing_payload[offset] | ((uint16_t)writing_payload[offset + 1U] << 8U));
}

static bool validate_writing_packet(void)
{
    const unsigned body = writing_expected - 4U;
    const uint32_t expected_crc = writing_word(body) | ((uint32_t)writing_word(body + 2U) << 16U);
    uint32_t crc = UINT32_MAX;
    for (unsigned i = 0U; i < body; ++i) {
        crc ^= writing_payload[i];
        for (unsigned bit = 0U; bit < 8U; ++bit) {
            crc = (crc >> 1U) ^ ((crc & 1U) ? UINT32_C(0xedb88320) : 0U);
        }
    }
    if ((crc ^ UINT32_MAX) != expected_crc) {
        return false;
    }
    const unsigned count = writing_word(0U);
    static const uint16_t low[] = {1432U, 1432U, 1101U};
    static const uint16_t high[] = {1512U, 1552U, 1202U};
    for (unsigned frame = 0U; frame < count; ++frame) {
        for (unsigned axis = 0U; axis < SQUARE_JOINTS; ++axis) {
            const uint16_t pulse = writing_word(2U + frame * WRITING_FRAME_BYTES + axis * 2U);
            if (pulse < low[axis] || pulse > high[axis]) {
                return false;
            }
            const int previous = frame ? writing_frames[frame - 1U][axis] : square_knots[0][axis];
            const int change = (int)pulse - previous;
            if (change < -2 || change > 2 ||
                ((frame == 0U || frame == count - 1U) && pulse != square_knots[0][axis])) {
                return false;
            }
            writing_frames[frame][axis] = pulse;
        }
    }
    writing_rx_frames = count;
    return true;
}

static void reject_writing_packet(void)
{
    writing_rx_frames = 0U;
    writing_rx_status = WRITING_RX_REJECTED;
    writing_magic_pos = 0U;
}

static void poll_serial(void)
{
    const bool can_receive = square_state == SQUARE_OFF || square_state == SQUARE_READY;
    const uint32_t errors = USART_SR_ORE | USART_SR_FE | USART_SR_NE;
    const uint32_t status = USART2->SR;
    if (writing_rx_status == WRITING_RX_LOADING &&
        (!can_receive || milliseconds - writing_last_at >= 750U)) {
        reject_writing_packet();
    }
    if ((status & (USART_SR_RXNE | errors)) == 0U) {
        return;
    }
    const uint8_t byte = (uint8_t)USART2->DR;
    if (!can_receive || (status & errors) != 0U) {
        if (writing_rx_status == WRITING_RX_LOADING) {
            reject_writing_packet();
        }
        writing_magic_pos = 0U;
        return;
    }
    if (writing_rx_status != WRITING_RX_LOADING) {
        static const uint8_t magic[] = {'M', 'S', 'H', '1'};
        if (byte == magic[writing_magic_pos]) {
            if (++writing_magic_pos == sizeof(magic)) {
                writing_magic_pos = 0U;
                writing_rx_frames = 0U;
                writing_received = 0U;
                writing_expected = 0U;
                writing_last_at = milliseconds;
                writing_rx_status = WRITING_RX_LOADING;
            }
        } else {
            writing_magic_pos = byte == magic[0] ? 1U : 0U;
            if (byte == 's' || byte == '?') {
                const char command = (char)byte;
                handle_command(&command, 1U);
            }
        }
        return;
    }
    writing_last_at = milliseconds;
    writing_payload[writing_received++] = byte;
    if (writing_received == 2U) {
        const unsigned count = writing_word(0U);
        if (count < 2U || count > WRITING_MAX_FRAMES) {
            reject_writing_packet();
            return;
        }
        writing_expected = 2U + count * WRITING_FRAME_BYTES + 4U;
    }
    if (writing_received == writing_expected) {
        if (validate_writing_packet()) {
            writing_rx_status = WRITING_RX_READY;
            serial_write("Hover packet ready. B1 starts the two-step sequence.\r\n");
        } else {
            reject_writing_packet();
            serial_write("Hover packet rejected.\r\n");
        }
    }
}
#else
static void poll_serial(void)
{
    static char line[8];
    static unsigned used;
    static bool discard;

    const uint32_t errors = USART_SR_ORE | USART_SR_FE | USART_SR_NE;
    const uint32_t status = USART2->SR;
    if ((status & (USART_SR_RXNE | errors)) == 0U) {
        return;
    }

    const char byte = (char)(uint8_t)USART2->DR;
    if ((status & errors) != 0U) {
        discard = true;
        return;
    }
    if (byte == '\r' || byte == '\n') {
        if (!discard && used != 0U) {
#ifdef FANGDONG_WRITING_I2C
            const bool status_command = used == 1U && (line[0] == 's' || line[0] == '?');
            const bool arm_s2 = used == 3U && line[0] == 'r' && line[1] == ' ' && line[2] == '2';
            const bool stop_s2 = used == 1U && line[0] == 'x' &&
                                 (queued_travel == SHOULDER_INDEX || active_servo == SHOULDER_INDEX);
            if (status_command || arm_s2 || stop_s2) {
                handle_command(line, used);
            }
#else
            handle_command(line, used);
#endif
        }
        used = 0U;
        discard = false;
    } else if (!discard && used < sizeof(line) && byte >= ' ' && byte <= '~') {
        line[used++] = byte;
    } else {
        discard = true;
    }
}
#endif

int main(void)
{
    /* 先启动 Timer 并让 CCR 保持复位值 0，再将 PWM 接到 GPIO。 */
#ifdef FANGDONG_WRITING_I2C
    SCB->VTOR = FLASH_BASE;
    __DSB();
    __ISB();
#endif
    clock_setup();
    pwm_setup();
    gpio_setup();
    serial_setup();
    SysTick_Config(CORE_HZ / 1000U);

#ifdef FANGDONG_WRITING_I2C
    writing_i2c_init();
#endif
    show_help();

    for (;;) {
#ifdef FANGDONG_WRITING_I2C
        writing_i2c_service();
#endif
        poll_button();
        update_square();
        update_output();
        poll_serial();
    }
}
#endif
