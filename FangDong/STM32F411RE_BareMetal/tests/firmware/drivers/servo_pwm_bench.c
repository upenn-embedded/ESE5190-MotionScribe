/*
 * Purpose: Exercise a standalone SG92R-style PWM signal using three bench pulse widths.
 * Core Logic: Configure HSI, TIM3 PWM, and SysTick delays; switch between 1300/1500/1700 us.
 * Hardware Interface: NUCLEO-F411RE D9 / PC7 / TIM3_CH2 and PA5 / LD2.
 * Run/Verify: Build nucleo-f411re-servo-pwm-bench and measure 50 Hz PWM on D9.
 *
 * 核心说明：
 * - clock_setup()：把内部高速时钟 HSI 设置为系统时钟，方便裸机运行。
 * - led_setup()：初始化板载 LED，使主循环能够直观显示测试阶段。
 * - pwm_setup()：配置 TIM3_CH2 输出舵机式 50 Hz PWM 信号。
 * - servo_set_pulse_us()：限制脉宽并写入定时器比较寄存器。
 *
 * 仅用于教学和台架验证，不是 MotionScribe 集成提交固件。
 * 依赖现有裸机 CMake 项目中的 STM32F411 CMSIS 设备头文件、启动文件和链接脚本；
 * 不使用 HAL 初始化外设。
 *
 * 使用 HSI 16 MHz 作为系统时钟，APB1 不分频。
 */

#include <stdint.h>
#include "stm32f411xe.h"

#define CLOCK_HZ       16000000UL
#define SERVO_CENTER   1500U
#define SERVO_LOW      1300U
#define SERVO_HIGH     1700U

/* 使用 HSI 16 MHz，AHB、APB1、APB2 均不分频。
 * 未经评审，不要将此时钟配置直接移植到最终 FreeRTOS 项目。 */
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

/* 将 PA5 配置为 LD2 推挽输出。 */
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
    GPIOA->BSRR = (1U << (5U + 16U)); /* 初始关闭 LED。 */
}

/* PC7（Arduino D9）复用 AF2 连接 TIM3_CH2。
 * 计数频率：16 MHz/(15+1)=1 MHz，每个计数单位为 1 us。
 * 周期：(19999+1) us=20 ms，对应 50 Hz。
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
    TIM3->CCR2 = SERVO_LOW;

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

/* 限制为小幅台架动作，不可视为舵机标定结果。 */
static void servo_set_pulse_us(uint16_t pulse_us)
{
    /* 限位到安全测试范围，防止主循环写入异常脉宽。 */
    if (pulse_us < SERVO_LOW)  pulse_us = SERVO_LOW;
    if (pulse_us > SERVO_HIGH) pulse_us = SERVO_HIGH;
    /* CCR2 决定高电平持续时间，单位约为微秒。 */
    TIM3->CCR2 = pulse_us;
}

/* 仅供独立台架测试使用的 SysTick 忙等延时。
 * 后续 FreeRTOS 应用应由 RTOS 独占和管理 SysTick。 */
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

    /* 主循环依次输出低位、中位和高位脉宽，每个状态保持约 1 秒。 */
    for (;;) {
        GPIOA->BSRR = (1U << 5U); /* LED 点亮，低位脉宽。 */
        servo_set_pulse_us(SERVO_LOW);
        delay_ms(1000U);

        GPIOA->BSRR = (1U << 5U); /* LED 点亮，中位脉宽。 */
        servo_set_pulse_us(SERVO_CENTER);
        delay_ms(1000U);

        GPIOA->BSRR = (1U << (5U + 16U)); /* LED 熄灭，高位脉宽。 */
        servo_set_pulse_us(SERVO_HIGH);
        delay_ms(1000U);
    }
}
