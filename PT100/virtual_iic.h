
#ifndef __VIRTUAL_IIC_H
#define __VIRTUAL_IIC_H

#include "main.h"   /* STM32G0 HAL */

// IIC Port definition, also used for SPI clk, SPI SDI
typedef struct{
    GPIO_TypeDef *SCL_Port;
    GPIO_TypeDef *SDA_Port;
    uint16_t      SCL_Pin;
    uint16_t      SDA_Pin;
}VIIC_Port; 

void Virtual_I2C_Init(VIIC_Port *IIC);

void Virtual_I2C_DeInit(VIIC_Port *IIC);

uint8_t Virtual_I2C_Master_Transmit(VIIC_Port *IIC, uint8_t address, uint8_t *buf, uint8_t count);

uint8_t Virtual_I2C_Master_Receive(VIIC_Port *IIC, uint8_t address, uint8_t *buf, uint8_t count);

void DelayUs(uint16_t count);
void Delay_ms(uint16_t ms_value);

#endif // __VIRTUAL_IIC_H
