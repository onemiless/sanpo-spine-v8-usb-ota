#ifndef CUSTOMER_APP_H
#define CUSTOMER_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g0xx_hal.h"
#include <stdint.h>

typedef struct
{
  uint32_t received_frames;
  uint32_t dropped_frames;
  uint32_t received_bytes;
} CustomerApp_UART3Stats;

void CustomerApp_Init(void);
void CustomerApp_BackgroundTask(void);
void CustomerApp_UART3Task(void);
void CustomerApp_I2CTask(void);
void CustomerApp_ADCTask(void);

HAL_StatusTypeDef CustomerApp_UART3Send(const uint8_t *data,
                                        uint16_t length,
                                        uint32_t timeout_ms);
void CustomerApp_GetUART3Stats(CustomerApp_UART3Stats *stats);

#ifdef __cplusplus
}
#endif

#endif /* CUSTOMER_APP_H */

