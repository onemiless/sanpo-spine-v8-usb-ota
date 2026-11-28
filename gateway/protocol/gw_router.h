/* Portable forward router + CAN ID remapper (car CAN1..CAN3 -> C3 CAN4) and the Phase 3 controlled
 * reverse path (C3 -> exactly one car port per C3 ID), shared by MCU1 (routing) and MCU2 (zero-trust
 * re-verification of every car-side TX frame it receives over SPI). */
#ifndef GW_ROUTER_H
#define GW_ROUTER_H

#include "gw_config.h"

#define GW_REV_MAX_AGE_US     100000U /* reverse frames older than 100 ms are never sent to the car */
#define GW_REV_MIN_INTERVAL_US 10000U /* <= 100 Hz per reverse rule (checked on MCU1) */
#define GW_REV_NO_MATCH (-1)
#define GW_REV_REFUSED  (-2)

typedef struct
{
  uint32_t forwarded; /* car frames matched by a forward rule */
  uint32_t remapped;  /* ... of which leave on C3 with a translated ID */
  uint32_t tx_drops;  /* CAN4 TX queue overflow / stall aborts (maintained by the caller) */
  /* Phase 3 reverse path (maintained by the caller) */
  uint32_t rev_forwarded; /* C3 frames accepted for a car port */
  uint32_t rev_remapped;  /* ... of which leave on the car with a translated ID */
  uint32_t rev_drops;     /* rate limit, queue overflow, TX stall aborts */
  uint32_t rev_expired;   /* older than GW_REV_MAX_AGE_US before reaching the car */
  uint32_t rev_rejected;  /* matched a reverse rule but a safety gate refused it */
} gw_router_stats_t;

/* bus_of_port[p] = LOGICAL_BUS_x of car port CAN1 + p (from an IDENTIFIED gw_line_id_t).
 * Returns the matched rule index and fills *out (port CAN4, translated ID, same DLC and data),
 * or -1 for no match / ext / RTR / DLC 0 / DLC > 8 / non-car port. */
int GwRouter_Forward(const gw_config_t *cfg, const uint8_t bus_of_port[GW_CAR_PORT_COUNT],
                     const gw_can_frame_t *in, gw_can_frame_t *out, gw_router_stats_t *st);

/* O(1) forward lookup built once per config: head[bus - 1][can_id] = first forward rule index + 1 for that
 * (logical bus, car ID), next[i] = following rule index + 1 with the same key (only rules with distinct
 * exact DLCs can share one), 0 = end. Chains keep config order, so matches equal the linear scan. */
typedef struct
{
  uint8_t head[GW_LOGICAL_BUS_COUNT][2048];
  uint8_t next[GW_CFG_MAX_RULES];
} gw_fwd_index_t;

void GwRouter_BuildForwardIndex(const gw_config_t *cfg, gw_fwd_index_t *ix);
/* Matching forward rule index for a car frame, or -1 (same conditions as GwRouter_Forward).
 * ix NULL = linear scan over cfg (reference path). */
int GwRouter_LookupForward(const gw_config_t *cfg, const gw_fwd_index_t *ix,
                           const uint8_t bus_of_port[GW_CAR_PORT_COUNT], const gw_can_frame_t *in);
/* Fills *out for a rule returned by GwRouter_LookupForward and counts it in st (may be NULL). */
void GwRouter_ApplyForward(const gw_config_t *cfg, int rule, const gw_can_frame_t *in, gw_can_frame_t *out,
                           gw_router_stats_t *st);

/* Reverse translation of a C3 frame onto its car port (port_of_bus from IDENTIFIED line-ID).
 * Returns the reverse rule index (>= 0) when matched AND allowed (Config ENABLE_REVERSE_TX + TX gate for
 * the exit port); GW_REV_REFUSED when matched but gated; GW_REV_NO_MATCH otherwise (incl. bus not
 * identified). *out (car port, car ID, same DLC / data / ts_us) is filled on any match. */
int GwRouter_MatchReverse(const gw_config_t *cfg, const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT],
                          const gw_can_frame_t *in, gw_can_frame_t *out, uint8_t phase, uint8_t mode);

/* 1 when port_of_bus is a bijection onto CAN1..CAN3 that agrees with every set expected_port_map entry. */
int GwRouter_ValidPortMap(const gw_config_t *cfg, const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT]);

/* MCU2 zero-trust check of a car-side TX frame f (already translated by MCU1): reverse TX enabled, TX gate
 * open for f->port, valid port map, and a reverse rule (dst = bus of f->port, can_id, exact dlc) exists.
 * Returns 1 = may transmit, 0 = reject. */
int GwRouter_VerifyCarTx(const gw_config_t *cfg, const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT],
                         const gw_can_frame_t *f, uint8_t phase, uint8_t mode);

/* Bitmask (1 << port) of the car ports that are reverse-rule exits; 0 unless mode == BIDIR_ACTIVE,
 * reverse TX is enabled and port_of_bus is valid. Least privilege: only these leave bus monitoring. */
uint8_t GwRouter_CarTxNeededMask(const gw_config_t *cfg, const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT], uint8_t mode);

static inline int GwRouter_IsExpired(uint32_t now_us, uint32_t ts_us)
{
  return (int32_t)(now_us - ts_us) > (int32_t)GW_REV_MAX_AGE_US;
}

/* Per-reverse-rule minimum interval limiter (indexed by rule index). */
typedef struct
{
  uint32_t last_us[GW_CFG_MAX_RULES];
  uint8_t seen[(GW_CFG_MAX_RULES + 7U) / 8U];
} gw_rev_limiter_t;

void GwRevLimiter_Reset(gw_rev_limiter_t *l);
/* 1 = allowed (and stamped), 0 = less than GW_REV_MIN_INTERVAL_US since the last allowed frame of rule. */
int GwRevLimiter_Allow(gw_rev_limiter_t *l, unsigned rule, uint32_t now_us);

#endif
