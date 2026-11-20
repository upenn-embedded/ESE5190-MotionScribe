/*
 * NUCLEO-F411RE standalone hardware verification example.
 * PA5 / LD2: LED blink
 * PC7 / D9 / TIM3_CH2 (AF2): 50 Hz servo-style PWM
 *
 * 核心说明：
 * - clock_setup()：把内部高速时钟 HSI 设置为系统时钟，方便裸机运行。
 * - led_setup()：初始化板载 LED，使主循环能够直观显示测试阶段。
 * - pwm_setup()：配置 TIM3_CH2 输出舵机式 50 Hz PWM 信号。
 * - servo_set_pulse_us()：限制脉宽并写入定时器比较寄存器。
 *
 * Educational test only; not an integrated MotionScribe submission.
 * Requires the STM32F411 CMSIS device header/startup/linker from your
 * existing bare-metal CMake project. No HAL peripheral initialization.
 *
 * Assumes/re-establishes HSI 16 MHz as SYSCLK, APB1 prescaler /1.
 */

#include <stdint.h>
#include "stm32f411xe.h"

#define CLOCK_HZ       16000000UL
#define SERVO_CENTER   1500U
#define SERVO_LOW      1450U
#define SERVO_HIGH     1550U

/* Use HSI at 16 MHz, AHB /1, APB1 /1 and APB2 /1.
 * Do not reuse this clock setup unreviewed in your final FreeRTOS project. */
static void clock_setup(void)
{
    /* 启用 HSI，并等待内部高速时钟稳定后再切换系统时钟来源。 */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) { }

    /* 清除时钟源及 AHB/APB 分频设置，使 HSI 16 MHz 直接作为工作时钟。 */
    RCC->CFGR &= ~(RCC_CFGR_SW | RCC_CFGR_HPRE |
                   RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) { }
}

/* LD2 on PA5, push-pull output. */
static void led_setup(void)
{
    /* 使能 GPIOA 时钟，并确认时钟使能写入已生效。 */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    (void)RCC->AHB1ENR;

    /* PA5 配置为通用输出；关闭开漏和上下拉；初始状态为熄灭。 */
    GPIOA->MODER = (GPIOA->MODER & ~(3U << (5U * 2U))) |
                   (1U << (5U * 2U));
    GPIOA->OTYPER &= ~(1U << 5U);
    GPIOA->PUPDR &= ~(3U << (5U * 2U));
    GPIOA->BSRR = (1U << (5U + 16U)); /* LED initially off（初始熄灭）。 */
}

/* PC7 (Arduino D9) => Alternate Function 2 => TIM3_CH2.
 * Tick: 16 MHz/(15+1) = 1 MHz = 1 us per tick.
 * Period: (19999+1) * 1 us = 20 ms => 50 Hz.
 */
static void pwm_setup(void)
{
    /* 使能 GPIOC 和 TIM3 时钟。 */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    (void)RCC->APB1ENR;

    /* PC7 使用复用功能；AF2 将该引脚连接到 TIM3_CH2。 */
    GPIOC->MODER = (GPIOC->MODER & ~(3U << (7U * 2U))) |
                   (2U << (7U * 2U));
    GPIOC->OTYPER &= ~(1U << 7U);
    GPIOC->PUPDR &= ~(3U << (7U * 2U));
    GPIOC->AFR[0] = (GPIOC->AFR[0] & ~(0xFU << 28U)) |
                    (2U << 28U);

    /* 预分频后计数频率为 1 MHz，因此计数值 1 对应脉宽 1 us。 */
    TIM3->CR1 = 0U;
    TIM3->CCER &= ~TIM_CCER_CC2E;
    TIM3->PSC = 15U;
    TIM3->ARR = 19999U;
    TIM3->CCR2 = SERVO_CENTER;

    /* OC2 选择 PWM 模式 1，并用预装载寄存器平滑更新周期和比较值。 */
    TIM3->CCMR1 = (TIM3->CCMR1 & ~(TIM_CCMR1_CC2S |
                                   TIM_CCMR1_OC2M)) |
                  TIM_CCMR1_OC2PE |
                  (6U << TIM_CCMR1_OC2M_Pos); /* PWM 模式 1。 */
    TIM3->CCER &= ~TIM_CCER_CC2P; /* 有效电平为高电平。 */
    TIM3->CCER |= TIM_CCER_CC2E;

    TIM3->EGR = TIM_EGR_UG; /* 装载 PSC/ARR/CCR 的预装载值。 */
    TIM3->CR1 |= TIM_CR1_ARPE | TIM_CR1_CEN;
}

/* Deliberately limited to small test movements, not a servo calibration. */
static void servo_set_pulse_us(uint16_t pulse_us)
{
    /* 限位到安全测试范围，防止主循环写入异常脉宽。 */
    if (pulse_us < SERVO_LOW)  pulse_us = SERVO_LOW;
    if (pulse_us > SERVO_HIGH) pulse_us = SERVO_HIGH;
    /* CCR2 决定高电平持续时间，单位约为微秒。 */
    TIM3->CCR2 = pulse_us;
}

/* Simple polling delay for stand-alone hardware test ONLY.
 * In the future FreeRTOS application, let the RTOS own SysTick. */
static void delay_setup(void)
{
    /* 启动前停止 SysTick，重新设置为每 1 ms 触发一次。 */
    SysTick->CTRL = 0U;
    SysTick->LOAD = (CLOCK_HZ / 1000UL) - 1UL;
    SysTick->VAL = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

static void delay_ms(uint32_t ms)
{
    while (ms-- > 0U) {
        (void)SysTick->CTRL; /* 读取状态寄存器以清除旧的 COUNTFLAG。 */
        /* 等待 COUNTFLAG 从 0 变为 1，表示已过去约 1 ms。 */
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U) { }
    }
}

int main(void)
{
    /* 按顺序初始化时钟、LED、舵机 PWM 和延时计时器。 */
    clock_setup();
    led_setup();
    pwm_setup();
    delay_setup();

    /* 主循环依次输出中位、高位和低位脉宽，每个状态保持 1 秒。 */
    for (;;) {
        GPIOA->BSRR = (1U << 5U); /* LED 点亮，中位脉宽。 */
        servo_set_pulse_us(SERVO_CENTER);
        delay_ms(1000U);

        GPIOA->BSRR = (1U << (5U + 16U)); /* LED 熄灭，高位脉宽。 */
        servo_set_pulse_us(SERVO_HIGH);
        delay_ms(1000U);

        GPIOA->BSRR = (1U << 5U); /* LED 点亮，低位脉宽。 */
        servo_set_pulse_us(SERVO_LOW);
        delay_ms(1000U);
    }
}
