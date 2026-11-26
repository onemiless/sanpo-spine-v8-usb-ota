#ifndef CUSTOMER_OTA_H
#define CUSTOMER_OTA_H

#include <stdint.h>

void CustomerOta_Init(void);
uint8_t CustomerOta_Receive(const uint8_t *data, uint32_t length);
void CustomerOta_Process(void);

#endif
