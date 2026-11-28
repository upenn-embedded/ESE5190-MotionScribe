#include "servo_pwm.h"
#include "board.h"
#include "stm32f411xe.h"

typedef struct {
    GPIO_TypeDef *port;
    unsigned pin, alternate;
} PwmPin;

static const PwmPin pwm_pins[] = {
    {GPIOC, 7, 2},   /* S1 base,     D9, TIM3_CH2 */
    {GPIOB, 10, 1},  /* S2 shoulder, D6, TIM2_CH3 */
    {GPIOB, 4, 2},   /* S3 elbow,    D5, TIM3_CH1 */
    {GPIOB, 3, 1},   /* S4 wrist,    D3, TIM2_CH2 */
};

static void configure_timer(TIM_TypeDef *timer, uint32_t channels)
{
    const unsigned timer_hz = 2U * BOARD_APB1_HZ;
    timer->PSC = timer_hz / 1000000U - 1U;
    timer->ARR = SERVO_PERIOD_US - 1U;
    timer->CR1 = TIM_CR1_ARPE;
    timer->EGR = TIM_EGR_UG;
    timer->SR = 0U;
    timer->CCER = channels;
    timer->CR1 |= TIM_CR1_CEN;
}

void servo_pwm_init(void)
{
    const uint32_t timer_clocks = RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN;
    RCC->APB1ENR |= timer_clocks;
    (void)RCC->APB1ENR;
    servo_pwm_disable();

    const uint32_t pwm_ch1 = TIM_CCMR1_OC1PE | (6U << TIM_CCMR1_OC1M_Pos);
    const uint32_t pwm_ch2 = TIM_CCMR1_OC2PE | (6U << TIM_CCMR1_OC2M_Pos);
    TIM2->CCMR1 = pwm_ch2;
    TIM2->CCMR2 = TIM_CCMR2_OC3PE | (6U << TIM_CCMR2_OC3M_Pos);
    TIM3->CCMR1 = pwm_ch1 | pwm_ch2;
    configure_timer(TIM2, TIM_CCER_CC2E | TIM_CCER_CC3E);
    configure_timer(TIM3, TIM_CCER_CC1E | TIM_CCER_CC2E);

    /* S5 was removed for the pen holder. D10/PB6 stays low. */
    GPIOB->BSRR = 1U << (6U + 16U);
    GPIOB->MODER = (GPIOB->MODER & ~(3U << 12U)) | (1U << 12U);
    for (unsigned i = 0; i < sizeof pwm_pins / sizeof pwm_pins[0]; ++i) {
        const PwmPin *pin = &pwm_pins[i];

        const unsigned mode_shift = 2U * pin->pin;
        GPIO_TypeDef *port = pin->port;
#ifdef MOTIONSCRIBE_DISABLE_SERVO_PWM
        /* Keep the timer running for preview/replay timing; isolate every servo pin. */
        port->BSRR = 1U << (pin->pin + 16U);
        const unsigned output_mode = 1U;
#else
        const unsigned af_shift = 4U * (pin->pin % 8U);
        const unsigned output_mode = 2U;
        port->AFR[pin->pin / 8U] = (port->AFR[pin->pin / 8U] & ~(15U << af_shift)) |
                                  (pin->alternate << af_shift);
#endif
        port->OTYPER &= ~(1U << pin->pin);
        port->PUPDR &= ~(3U << mode_shift);
        port->MODER = (port->MODER & ~(3U << mode_shift)) | (output_mode << mode_shift);
    }
}

void servo_pwm_set_pose(const uint16_t joints[ARM_JOINTS], uint16_t wrist_us)
{
    TIM3->CCR2 = joints[0];
    TIM2->CCR3 = joints[1];
    TIM3->CCR1 = joints[2];
    TIM2->CCR2 = wrist_us;
}

void servo_pwm_disable(void)
{
    static const uint16_t off[ARM_JOINTS] = {0};
    servo_pwm_set_pose(off, 0U);
}

bool servo_pwm_take_frame_tick(void)
{
    if ((TIM3->SR & TIM_SR_UIF) == 0U) {
        return false;
    }
    TIM3->SR = ~TIM_SR_UIF;
    /* Both timers must be early in a frame before writing their preloads.
     * If servicing was delayed, repeat the previous target. */
    return TIM2->CNT <= 4000U && TIM3->CNT <= 4000U;
}
