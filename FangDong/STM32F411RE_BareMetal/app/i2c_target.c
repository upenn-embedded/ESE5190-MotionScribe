#include "i2c_target.h"
#include "board.h"
#include "i2c_protocol.h"
#include "stm32f411xe.h"

enum {
    I2C_ADDRESS = 0x42, I2C_CLOCK_MHZ = BOARD_APB1_HZ / 1000000U,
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
} g_i2c_report;

static void finish_write(void)
{
    if (receiving && received != 0U) {
        wire_request(request, received, response, board_millis());
        ++g_i2c_report.writes;
        g_i2c_report.command = response[1];
        g_i2c_report.status = response[7];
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
        bus_progress_ms = board_millis();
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
            ++g_i2c_report.reads;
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
        g_i2c_report.errors |= errors;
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
    const uint32_t now = board_millis();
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
    const uint32_t checked_at = board_millis();
    if (checked_at - bus_progress_ms >= I2C_STALL_MS &&
        ((I2C1->SR2 & I2C_SR2_BUSY) != 0U || (GPIOB->IDR & I2C_LINES) != I2C_LINES)) {
        reset_i2c_target();
        last_recovery_ms = checked_at;
        ++g_i2c_report.recoveries;
    }
    __set_PRIMASK(irq_mask);
}

void i2c_target_init(void)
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

void i2c_target_service(void)
{
    recover_stalled_i2c();

    /* The ISR and the timeout share Ray's protocol state. Never clear
     * a live physical frame or a committed task on a capacity failure. */
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    if (!receiving && !transmitting) {
        wire_tick(board_millis());
    }
    __set_PRIMASK(irq_mask);
}
