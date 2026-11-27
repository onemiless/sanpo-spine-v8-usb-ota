/* MCU1 gateway rewrite point, called from the forwarding superloop.
 *
 * The hook receives the frame that is about to be queued for transmission, so it may rewrite
 * the payload in place. It never changes port / ID / DLC / flags / ts_us: on the C3 -> car
 * path MCU2 re-verifies those against the mirrored Config v4 reverse rules
 * (GwRouter_VerifyCarTx) and on the car -> C3 path the CAN4 queue is fixed to CAN4, so an ID
 * or port edit would either be rejected downstream or desynchronise the router counters.
 * Only the data bytes move, and only for classic 11-bit data frames. */
#ifndef GATEWAY_HOOK_H
#define GATEWAY_HOOK_H

#include "gw_feature_rewrite.h"

/* Verdict from GwGateway_Observe: queue the (possibly rewritten) frame, or drop it. */
#define GW_HOOK_PASS 1
#define GW_HOOK_DROP 0

/* Optional extra-frame sink. A feature that has to *originate* a frame rather than rewrite one
 * (the periodic preheat request and the one-shot Service Mode request) hands the frame to this
 * callback. main.c implements it as an enqueue onto the same reverse-TX queue the C3 -> car
 * path uses, so the frame still has to pass GwTxGate_Allowed here and the MCU2 zero-trust
 * check on the far side. Returns 0 when the frame was accepted, -1 when it was refused. */
typedef struct
{
  int (*emit)(void *ctx, const gw_can_frame_t *frame);
  void *ctx;
} gw_gateway_tx_t;

/* Per-call context, built by main.c from the live gateway state. */
typedef struct
{
  gw_feature_settings_t settings; /* s_store.settings, persisted A/B Flash feature bits */
  const uint8_t *port_of_bus;     /* s_line.port_of_bus, GW_LOGICAL_BUS_COUNT entries, 0 = unknown */
  uint32_t now_ms;
  gw_gateway_tx_t tx;
} gw_gateway_ctx_t;

void GwGateway_Init(void);

/* Rewrite / drop decision for one frame that is about to be queued to destination_port.
 * Returns GW_HOOK_PASS or GW_HOOK_DROP. The frame pointer is writable; data may be modified. */
int GwGateway_Observe(gw_can_frame_t *frame, uint8_t destination_port, const gw_gateway_ctx_t *ctx);

/* Feeds age-out, the periodic preheat request and the Service Mode edge detector. */
void GwGateway_Tick(const gw_gateway_ctx_t *ctx);

#endif
