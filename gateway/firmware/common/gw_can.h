/* FDCAN @ 500 kbit/s classic CAN. Car-side ports are forced into hardware BUS_MONITORING
 * (silent, no ACK, no TX) and additionally behind the software TX gate. */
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
} gw_can_t;

int GwCan_Init(gw_can_t *c, FDCAN_GlobalTypeDef *instance, uint8_t port, uint8_t monitoring, gw_ring_t *ring);
/* Software TX gate. Phase 1: always refuses (returns -1) and never touches the TX FIFO. */
int GwCan_Transmit(gw_can_t *c, const gw_can_frame_t *f, uint8_t mode);
void GwCan_Service(gw_can_t *c, uint32_t now_ms); /* bus-off recovery for non-monitoring ports */

#endif
