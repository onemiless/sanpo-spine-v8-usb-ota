#ifndef TEST_STM32G0XX_HAL_H
#define TEST_STM32G0XX_HAL_H

#include <stdint.h>

typedef struct {uint32_t dummy;} FDCAN_GlobalTypeDef;
typedef struct {uint32_t dummy;} FDCAN_HandleTypeDef;
#define FDCAN1 ((FDCAN_GlobalTypeDef *)0)
#define FDCAN2 ((FDCAN_GlobalTypeDef *)0)

uint32_t HAL_GetTick(void);

#endif
