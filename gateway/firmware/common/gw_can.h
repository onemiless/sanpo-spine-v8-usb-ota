/* FDCAN @ 500 kbit/s classic CAN. Car-side ports CAN1..CAN3 are forced into hardware BUS_MONITORING
 * (silent, no ACK, no TX) and additionally behind the software TX gate. Only CAN4 (C3, MCU1 FDCAN2)
 * runs in normal mode with automatic retransmission and can transmit, in FORWARD_ACTIVE only. */
#ifndef GW_CAN_H
#define GW_CAN_H

#include "gw_board.h"
#include "gw_ring.h"

typedef struct
{
  FDCAN_HandleTypeDef h; /* must stay first: HAL callbacks cast back to gw_can_t */
  gw_ring_t *ring;
  uint8_t port;
  uint8_t monitoring;
  volatile uint8_t bus_off, passive;
  volatile uint32_t rx, hw_lost, bus_off_events, tx;
  uint32_t bus_off_ms;
  uint8_t bus_off_armed;
} gw_can_t;

int GwCan_Init(gw_can_t *c, FDCAN_GlobalTypeDef *instance, uint8_t port, uint8_t monitoring, gw_ring_t *ring);
/* Queues f into the hardware TX FIFO. 0 = queued; -1 = refused (not CAN4, monitoring, TX gate
 * closed, bus-off or FIFO full). On MCU2 no FDCAN TX function is compiled in at all. */
int GwCan_Transmit(gw_can_t *c, const gw_can_frame_t *f, uint8_t mode);
uint32_t GwCan_TxFree(gw_can_t *c);    /* free hardware TX FIFO slots (0 when TX impossible) */
uint32_t GwCan_TxPending(const gw_can_t *c); /* bitmask of pending hardware TX buffers (0..7) */
uint32_t GwCan_TxAbort(gw_can_t *c);   /* abort pending TX requests; returns how many were pending */
void GwCan_Service(gw_can_t *c, uint32_t now_ms); /* bus-off auto-recovery after 100 ms, every port */

#endif
