#ifndef CUSTOMER_PROTOCOL_H
#define CUSTOMER_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g0xx_hal.h"
#include <stdint.h>

void CustomerProtocol_Init(I2C_HandleTypeDef *hi2c,
                           ADC_HandleTypeDef *hadc,
                           UART_HandleTypeDef *huart);
void CustomerProtocol_BackgroundProcess(void);
void CustomerProtocol_UART3Frame(const uint8_t *data, uint16_t length);
void CustomerProtocol_I2CProcess(I2C_HandleTypeDef *hi2c);
void CustomerProtocol_ADCProcess(ADC_HandleTypeDef *hadc);

#ifdef __cplusplus
}
#endif

#endif /* CUSTOMER_PROTOCOL_H */

