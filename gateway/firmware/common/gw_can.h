/* FDCAN @ 500 kbit/s classic CAN. Car-side ports CAN1..CAN3 always start in hardware BUS_MONITORING
 * (silent, no ACK, no TX). Phase 3 least privilege: GwCan_SetCarTxMode() switches a car port to normal
 * mode only while it is a reverse-rule exit in BIDIR_ACTIVE, and back as soon as it is not. CAN4 (C3, MCU1
 * FDCAN2) runs in normal mode with automatic retransmission. Every TX is behind the software TX gate. */
#ifndef GW_CAN_H
#define GW_CAN_H

#include "gw_board.h"
#include "gw_ring.h"
#include "gw_feature_rewrite.h"

typedef struct
{
  FDCAN_HandleTypeDef h; /* must stay first: HAL callbacks cast back to gw_can_t */
  gw_ring_t *ring;
  uint8_t port;
  uint8_t monitoring;
  volatile uint8_t bus_off, passive;
  volatile uint32_t rx, hw_lost, bus_off_events, tx;
  gw_service_tx_t service_tx;
  uint8_t tlssc_slots; /* bit n: slot n contains a locally asserted TLSSC frame */
  uint32_t tx_id[3]; /* last ID submitted to each hardware FIFO slot */
#if GW_MCU_ROLE == 2
  struct {
    volatile uint8_t valid;
    uint8_t data[19]; /* uptime_ms, PSR, ECR, TXBRP mask, three standard IDs */
  } first_error[2]; /* passive, bus-off; retained until reboot */
#endif
  uint32_t bus_off_ms;
  uint8_t bus_off_armed;
} gw_can_t;

int GwCan_Init(gw_can_t *c, FDCAN_GlobalTypeDef *instance, uint8_t port, uint8_t monitoring, gw_ring_t *ring);
/* Car port only: 1 = normal mode (TX-capable, auto-retransmission), 0 = hardware bus monitoring.
 * No-op when already in the requested mode. -1 = not a car port or HAL failure (TX stays refused). */
int GwCan_SetCarTxMode(gw_can_t *c, uint8_t enable_normal);
/* Queues f into the hardware TX FIFO. 0 = queued; -1 = refused (monitoring, TX gate closed for this port
 * in mode, bus-off, ext / RTR / DLC not 1..8, or FIFO full). */
int GwCan_Transmit(gw_can_t *c, const gw_can_frame_t *f, uint8_t mode);
int GwCan_TransmitTimed(gw_can_t *c, const gw_can_frame_t *f, uint8_t mode, uint32_t rx_us);
uint32_t GwCan_TxFree(gw_can_t *c, uint8_t mode); /* free hardware TX FIFO slots (0 when TX impossible) */
uint32_t GwCan_TxPending(const gw_can_t *c); /* bitmask of pending hardware TX buffers (0..7) */
uint32_t GwCan_TxAbort(gw_can_t *c);   /* abort pending TX requests; returns how many were pending */
uint32_t GwCan_TxAbortMask(gw_can_t *c, uint32_t mask);
void GwCan_Service(gw_can_t *c, uint32_t now_ms); /* bus-off auto-recovery after 100 ms, every port */

typedef struct
{
  uint32_t last_progress_ms, prev_pending;
} gw_tx_watch_t;

/* Feeds queue q into the hardware FIFO. TX impossible in mode: queue discarded + pending aborted (not
 * counted). Frames older than max_age_us (time base of now_us) are dropped; no hardware progress for
 * stall_ms aborts pending requests and flushes q. Returns frames dropped by age / stall. */
uint32_t GwCan_ServiceTxQueue(gw_can_t *c, gw_ring_t *q, gw_tx_watch_t *w, uint8_t mode, uint32_t now_ms,
                              uint32_t now_us, uint32_t stall_ms, uint32_t max_age_us);

#endif
