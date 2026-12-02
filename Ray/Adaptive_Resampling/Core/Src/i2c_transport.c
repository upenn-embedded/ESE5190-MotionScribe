#include "main.h"
#include "i2c_protocol.h"
#include "i2c_transport.h"
#include <string.h>

/* Controller issues separate STOP-terminated writes and reads. The published
 * reply is snapshotted at read address match; polling can never tear a reply. */
static uint8_t rx[64], mailbox[64], published[64], tx[64];
static unsigned nr,nt;
static volatile unsigned pending;
static bool writing;
static void finish_write(void){
    if(writing && !pending && nr){
        memcpy(mailbox,rx,nr<64?nr:64);pending=nr;
    }
    writing=false;
}
void I2C1_EV_IRQHandler(void){
    uint32_t sr=I2C1->SR1;
    if(sr&I2C_SR1_ADDR){
        uint32_t mode=I2C1->SR2;
        if(mode&I2C_SR2_TRA){finish_write();memcpy(tx,published,64);nt=0;}
        else{nr=0;writing=true;}
    }
    if(sr&I2C_SR1_RXNE){
        uint8_t v=I2C1->DR;
        if(nr<64)rx[nr++]=v;else nr=65;
    }
    if(sr&I2C_SR1_STOPF){I2C1->CR1|=I2C_CR1_PE;finish_write();}
    else if(!writing && (sr&I2C_SR1_TXE))I2C1->DR=nt<64?tx[nt++]:0;
}
void I2C1_ER_IRQHandler(void){
    uint32_t errors=I2C1->SR1 & (I2C_SR1_AF|I2C_SR1_BERR|I2C_SR1_ARLO|I2C_SR1_OVR);
    I2C1->SR1=~errors;
    if(errors & ~I2C_SR1_AF){writing=false;nr=0;}
}
void i2c_target_init(void){
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef io={.Pin=GPIO_PIN_8|GPIO_PIN_9,.Mode=GPIO_MODE_AF_OD,
        .Pull=GPIO_NOPULL,.Speed=GPIO_SPEED_FREQ_HIGH,.Alternate=GPIO_AF4_I2C1};
    HAL_GPIO_Init(GPIOB,&io);
    __HAL_RCC_I2C1_CLK_ENABLE();__HAL_RCC_I2C1_FORCE_RESET();__HAL_RCC_I2C1_RELEASE_RESET();
    unsigned mhz=HAL_RCC_GetPCLK1Freq()/1000000u;
    I2C1->CR2=mhz;I2C1->CCR=mhz*5;I2C1->TRISE=mhz+1;
    I2C1->OAR1=(1u<<14)|(0x42u<<1);
    I2C1->CR1=I2C_CR1_PE|I2C_CR1_ACK;
    NVIC_SetPriority(I2C1_EV_IRQn,3);NVIC_SetPriority(I2C1_ER_IRQn,3);
    NVIC_EnableIRQ(I2C1_EV_IRQn);NVIC_EnableIRQ(I2C1_ER_IRQn);
    I2C1->CR2|=I2C_CR2_ITEVTEN|I2C_CR2_ITBUFEN|I2C_CR2_ITERREN;
}
void i2c_target_service(void){
    uint8_t result[64];
    wire_tick(HAL_GetTick());
    if(!pending)return;
    wire_request(mailbox,pending,result,HAL_GetTick());
    NVIC_DisableIRQ(I2C1_EV_IRQn);
    memcpy(published,result,64);pending=0;
    NVIC_EnableIRQ(I2C1_EV_IRQn);
}
