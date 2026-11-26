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

#if GW_PHASE != 2
#error "This tree implements Phase 2 only: car-side ports CAN1..CAN3 are strictly 0-TX, CAN4 (C3) forward TX"
#endif

/* IRQ priorities (Cortex-M0+: 0 highest .. 3 lowest). FDCAN RX FIFO is only 3 deep. */
#define GW_IRQ_PRIO_FDCAN 0U
#define GW_IRQ_PRIO_SPI   1U
#define GW_IRQ_PRIO_USB   2U

void GwBoard_Init(void);        /* HAL, 60 MHz PLL from 8 MHz HSE, HSI48 + CRS, 1 MHz TIM2, LEDs */
uint32_t GwBoard_Micros(void);  /* free-running 32-bit µs counter */
void GwBoard_Serial(char out[13]);
uint32_t GwBoard_ResetFlags(void);
void GwBoard_ClearEccFault(void);
uint8_t GwBoard_HadEccFault(void);
void Error_Handler(void);
/* LED1 (PA3): heartbeat 0.5 Hz SAFE_* / 2 Hz FORWARD_ACTIVE, inverted briefly on activity.
 * LED2 (PC5, active high): solid = peer seen and no fault, 1 Hz = waiting for SPI peer, 5 Hz = fault. */
void GwBoard_LedService(uint32_t now_ms, uint8_t peer_seen, uint8_t mode, uint8_t fault);
void GwBoard_LedActivity(uint32_t now_ms);

#endif
