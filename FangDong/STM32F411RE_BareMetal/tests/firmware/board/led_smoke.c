/*
 * Purpose: Confirm the NUCLEO-F411RE bare-metal clock and PA5 LED register access.
 * Core Logic: Toggle LD2 through GPIOA->ODR with a simple busy-wait delay.
 * Hardware Interface: PA5 / LD2 only; no external hardware or HAL.
 * Run/Verify: Build the nucleo-f411re-led-smoke preset and observe LD2 blinking.
 */
#include <stdint.h>

#define RCC_AHB1ENR (*(volatile uint32_t *)0x40023830UL)
#define GPIOA_MODER (*(volatile uint32_t *)0x40020000UL)
#define GPIOA_OTYPER (*(volatile uint32_t *)0x40020004UL)
#define GPIOA_OSPEEDR (*(volatile uint32_t *)0x40020008UL)
#define GPIOA_PUPDR (*(volatile uint32_t *)0x4002000CUL)
#define GPIOA_ODR (*(volatile uint32_t *)0x40020014UL)

#define LED_PIN (1UL << 5)

int main(void)
{
    RCC_AHB1ENR |= 1UL;
    GPIOA_MODER = (GPIOA_MODER & ~(3UL << 10)) | (1UL << 10);
    GPIOA_OTYPER &= ~LED_PIN;
    GPIOA_OSPEEDR &= ~(3UL << 10);
    GPIOA_PUPDR &= ~(3UL << 10);

    for (;;) {
        GPIOA_ODR ^= LED_PIN;
        for (volatile uint32_t delay = 0; delay < 400000U; ++delay) {
        }
    }
}
