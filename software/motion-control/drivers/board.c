#include "board.h"
#include "stm32f411xe.h"

enum { LED_PIN = 5U, BUTTON_PIN = 13U };
static volatile uint32_t milliseconds;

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
    const uint32_t flash_latency = FLASH_ACR_LATENCY_3WS;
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

static volatile struct {
    uint32_t cfsr, hfsr, pc, lr, ticks, valid;
} g_board_fault;

__attribute__((used, noinline, noreturn))
static void record_hard_fault(const uint32_t *frame)
{
    extern uint32_t _estack;
    g_board_fault.cfsr = SCB->CFSR;
    g_board_fault.hfsr = SCB->HFSR;
    if ((uintptr_t)frame >= SRAM_BASE &&
        (uintptr_t)frame <= (uintptr_t)&_estack - 8U * sizeof(uint32_t) &&
        ((uintptr_t)frame & 3U) == 0U) {
        g_board_fault.lr = frame[5];
        g_board_fault.pc = frame[6];
    }
    g_board_fault.ticks = milliseconds;
    g_board_fault.valid = 1U;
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

void board_init(void)
{
    clock_setup();
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    (void)RCC->AHB1ENR;
    board_set_led(false);
    GPIOA->MODER = (GPIOA->MODER & ~(3U << (2U * LED_PIN))) | (1U << (2U * LED_PIN));
    GPIOC->MODER &= ~(3U << (2U * BUTTON_PIN));
    GPIOC->PUPDR = (GPIOC->PUPDR & ~(3U << (2U * BUTTON_PIN))) | (1U << (2U * BUTTON_PIN));
    SysTick_Config(BOARD_CORE_HZ / 1000U);
}

void SysTick_Handler(void)
{
    ++milliseconds;
}

uint32_t board_millis(void)
{
    return milliseconds;
}

bool board_button_pressed(void)
{
    return (GPIOC->IDR & (1U << BUTTON_PIN)) == 0U;
}

void board_set_led(bool on)
{
    GPIOA->BSRR = 1U << (LED_PIN + (on ? 0U : 16U));
}
