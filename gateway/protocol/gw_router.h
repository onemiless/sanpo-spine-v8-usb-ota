/* Portable forward router + CAN ID remapper (car CAN1..CAN3 -> C3 CAN4) and the Phase 3 reverse
 * matcher (C3 -> car), which is unit-tested now but always TX-gated off in Phase 2. */
#ifndef GW_ROUTER_H
#define GW_ROUTER_H

#include "gw_config.h"

typedef struct
{
  uint32_t forwarded; /* car frames matched by a forward rule */
  uint32_t remapped;  /* ... of which leave on C3 with a translated ID */
  uint32_t tx_drops;  /* CAN4 TX queue overflow / stall aborts (maintained by the caller) */
} gw_router_stats_t;

/* bus_of_port[p] = LOGICAL_BUS_x of car port CAN1 + p (from an IDENTIFIED gw_line_id_t).
 * Returns the matched rule index and fills *out (port CAN4, translated ID, same DLC and data),
 * or -1 for no match / ext / RTR / DLC 0 / DLC > 8 / non-car port. */
int GwRouter_Forward(const gw_config_t *cfg, const uint8_t bus_of_port[GW_CAR_PORT_COUNT],
                     const gw_can_frame_t *in, gw_can_frame_t *out, gw_router_stats_t *st);

/* Reverse translation of a C3 frame onto its car port (port_of_bus from IDENTIFIED line-ID).
 * Returns -1 no match, 0 matched but TX gate refused (always, for every car port in Phase 2),
 * 1 matched and allowed. *out is filled on any match. */
int GwRouter_MatchReverse(const gw_config_t *cfg, const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT],
                          const gw_can_frame_t *in, gw_can_frame_t *out, uint8_t phase, uint8_t mode);

#endif
