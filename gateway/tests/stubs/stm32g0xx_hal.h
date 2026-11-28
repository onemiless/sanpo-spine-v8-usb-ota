#ifndef TEST_STM32G0XX_HAL_H
#define TEST_STM32G0XX_HAL_H

#include <stdint.h>

typedef struct {uint32_t TXEFS;} FDCAN_GlobalTypeDef;
typedef struct {FDCAN_GlobalTypeDef *Instance;} FDCAN_HandleTypeDef;
typedef struct {uint32_t MessageMarker;} FDCAN_TxEventFifoTypeDef;
#define FDCAN_TXEFS_EFFL 1U
#define HAL_OK 0
int HAL_FDCAN_GetTxEvent(FDCAN_HandleTypeDef *, FDCAN_TxEventFifoTypeDef *);
#define FDCAN1 ((FDCAN_GlobalTypeDef *)0)
#define FDCAN2 ((FDCAN_GlobalTypeDef *)0)

uint32_t HAL_GetTick(void);

#endif
