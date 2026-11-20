/*
 * NUCLEO-F411RE standalone hardware verification example.
 * PA5 / LD2: LED blink
 * PC7 / D9 / TIM3_CH2 (AF2): 50 Hz servo-style PWM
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
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) { }

    RCC->CFGR &= ~(RCC_CFGR_SW | RCC_CFGR_HPRE |
                   RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) { }
}

/* LD2 on PA5, push-pull output. */
static void led_setup(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    (void)RCC->AHB1ENR;

    GPIOA->MODER = (GPIOA->MODER & ~(3U << (5U * 2U))) |
                   (1U << (5U * 2U));
    GPIOA->OTYPER &= ~(1U << 5U);
    GPIOA->PUPDR &= ~(3U << (5U * 2U));
    GPIOA->BSRR = (1U << (5U + 16U)); /* LED initially off. */
}

/* PC7 (Arduino D9) => Alternate Function 2 => TIM3_CH2.
 * Tick: 16 MHz/(15+1) = 1 MHz = 1 us per tick.
 * Period: (19999+1) * 1 us = 20 ms => 50 Hz.
 */
static void pwm_setup(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    (void)RCC->APB1ENR;

    GPIOC->MODER = (GPIOC->MODER & ~(3U << (7U * 2U))) |
                   (2U << (7U * 2U));
    GPIOC->OTYPER &= ~(1U << 7U);
    GPIOC->PUPDR &= ~(3U << (7U * 2U));
    GPIOC->AFR[0] = (GPIOC->AFR[0] & ~(0xFU << 28U)) |
                    (2U << 28U);

    TIM3->CR1 = 0U;
    TIM3->CCER &= ~TIM_CCER_CC2E;
    TIM3->PSC = 15U;
    TIM3->ARR = 19999U;
    TIM3->CCR2 = SERVO_CENTER;

    TIM3->CCMR1 = (TIM3->CCMR1 & ~(TIM_CCMR1_CC2S |
                                   TIM_CCMR1_OC2M)) |
                  TIM_CCMR1_OC2PE |
                  (6U << TIM_CCMR1_OC2M_Pos); /* PWM mode 1. */
    TIM3->CCER &= ~TIM_CCER_CC2P; /* Active high. */
    TIM3->CCER |= TIM_CCER_CC2E;

    TIM3->EGR = TIM_EGR_UG; /* Load PSC/ARR/CCR preloads. */
    TIM3->CR1 |= TIM_CR1_ARPE | TIM_CR1_CEN;
}

/* Deliberately limited to small test movements, not a servo calibration. */
static void servo_set_pulse_us(uint16_t pulse_us)
{
    if (pulse_us < SERVO_LOW)  pulse_us = SERVO_LOW;
    if (pulse_us > SERVO_HIGH) pulse_us = SERVO_HIGH;
    TIM3->CCR2 = pulse_us;
}

/* Simple polling delay for stand-alone hardware test ONLY.
 * In the future FreeRTOS application, let the RTOS own SysTick. */
static void delay_setup(void)
{
    SysTick->CTRL = 0U;
    SysTick->LOAD = (CLOCK_HZ / 1000UL) - 1UL;
    SysTick->VAL = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

static void delay_ms(uint32_t ms)
{
    while (ms-- > 0U) {
        (void)SysTick->CTRL; /* Clear any old COUNTFLAG. */
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U) { }
    }
}

int main(void)
{
    clock_setup();
    led_setup();
    pwm_setup();
    delay_setup();

    for (;;) {
        GPIOA->BSRR = (1U << 5U); /* LED on. */
        servo_set_pulse_us(SERVO_CENTER);
        delay_ms(1000U);

        GPIOA->BSRR = (1U << (5U + 16U)); /* LED off. */
        servo_set_pulse_us(SERVO_HIGH);
        delay_ms(1000U);

        GPIOA->BSRR = (1U << 5U); /* LED on. */
        servo_set_pulse_us(SERVO_LOW);
        delay_ms(1000U);
    }
}
