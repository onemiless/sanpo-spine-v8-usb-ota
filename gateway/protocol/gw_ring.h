/* Lock-free single-producer/single-consumer power-of-two CAN frame rings.
 * Producer = ISR (or SPI decode), consumer = superloop. Indices are free-running uint32_t. */
#ifndef GW_RING_H
#define GW_RING_H

#include "gw_types.h"

#define GW_CAN_RING_SLOTS 256U
#define GW_USB_RING_SLOTS 512U
#define GW_SPI_RING_SLOTS 512U /* MCU2 CAN1+CAN2 -> SPI and MCU1 SPI -> superloop (~3,300 fps peak) */
#define GW_TX_RING_SLOTS  64U  /* MCU1 forward queue in front of the 3-deep CAN4 TX FIFO */
#define GW_REV_RING_SLOTS 32U  /* Phase 3 reverse queues (MCU1 CAN3 TX / SPI REV_TX, MCU2 REV_TX RX) */

typedef struct
{
  gw_can_frame_t *buf;
  uint32_t mask;
  uint32_t head;  /* written by producer only */
  uint32_t tail;  /* written by consumer only */
  uint32_t drops; /* producer-side overflow count */
} gw_ring_t;

/* slots must be a power of two >= 2; returns 0 on success. */
int GwRing_Init(gw_ring_t *r, gw_can_frame_t *storage, uint32_t slots);
int GwRing_Push(gw_ring_t *r, const gw_can_frame_t *f); /* 0 = ok, -1 = full (dropped) */
int GwRing_Pop(gw_ring_t *r, gw_can_frame_t *f);        /* 0 = ok, -1 = empty */
uint32_t GwRing_Count(const gw_ring_t *r);
uint32_t GwRing_DiscardTlssc(gw_ring_t *q); /* superloop-owned TX queues only */
uint32_t GwRing_DiscardId(gw_ring_t *q, uint32_t id); /* superloop-owned TX queues only */
uint32_t GwRing_Free(const gw_ring_t *r);

#endif
