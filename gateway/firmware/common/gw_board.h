#ifndef GW_BOARD_H
#define GW_BOARD_H

#include "stm32g0xx_hal.h"
#include "gw_types.h"

#ifndef GW_MCU_ROLE
#error "GW_MCU_ROLE must be 1 (MCU1 gateway) or 2 (MCU2 collector)"
#endif
#if GW_MCU_ROLE != 1 && GW_MCU_ROLE != 2
#error "GW_MCU_ROLE must be 1 or 2"
#endif
#if GW_MCU_ROLE == 1
#define GW_ROLE_NAME "MCU1"
#else
#define GW_ROLE_NAME "MCU2"
#endif

#if GW_PHASE != 1
#error "This tree implements Phase 0/1 only: car-side ports are strictly 0-TX"
#endif

/* IRQ priorities (Cortex-M0+: 0 highest .. 3 lowest). FDCAN RX FIFO is only 3 deep. */
#define GW_IRQ_PRIO_FDCAN 0U
#define GW_IRQ_PRIO_SPI   1U
#define GW_IRQ_PRIO_USB   2U

void GwBoard_Init(void);        /* HAL, 60 MHz PLL from 8 MHz HSE, HSI48 + CRS, 1 MHz TIM2 */
uint32_t GwBoard_Micros(void);  /* free-running 32-bit µs counter */
void GwBoard_Serial(char out[13]);
uint32_t GwBoard_ResetFlags(void);
void GwBoard_ClearEccFault(void);
uint8_t GwBoard_HadEccFault(void);
void Error_Handler(void);

#endif
