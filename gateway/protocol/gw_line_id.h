/* Passive 3-bus identification: maps LOGICAL_BUS_1..3 onto physical car ports CAN1..CAN3
 * using an exclusive (logical_bus, can_id, exact_dlc) fingerprint table from Config v4.
 * Strict bijection or fail closed. Observing never transmits anything.
 *
 * A port qualifies for logical bus b only when it saw hits from b alone and at least
 * min(3, n_cfg(b)) distinct fingerprints of b, each >= (n_cfg(b) >= 2 ? 2 : 1) times. */
#ifndef GW_LINE_ID_H
#define GW_LINE_ID_H

#include "gw_config.h"

#ifndef GW_LINE_DETECT_MS
#define GW_LINE_DETECT_MS 2000U
#endif

enum
{
  GW_LINE_UNCONFIGURED = 0, /* empty fingerprint table: never identifies */
  GW_LINE_PENDING = 1,
  GW_LINE_IDENTIFIED = 2,
  GW_LINE_AMBIGUOUS = 3,    /* cross-bus hits on a port, or two ports claim one logical bus */
  GW_LINE_INCOMPLETE = 4,   /* at least one car port silent or not (yet) qualified */
  GW_LINE_PORT_ISOLATED = 6, /* one car port isolated on single-port bus-off; healthy ports stay live */
  GW_LINE_MISMATCH = 5       /* bijection found but differs from configured expected_port_map */
};

typedef struct
{
  gw_fingerprint_t fps[GW_CFG_MAX_FPS];
  uint8_t fp_count;
  uint8_t expected[GW_LOGICAL_BUS_COUNT];
  uint8_t state;
  uint8_t isolated_port; /* valid when PORT_ISOLATED: CAN1..CAN3 */
  uint32_t started_ms;
  uint32_t hits[GW_CAR_PORT_COUNT][GW_LOGICAL_BUS_COUNT];
  uint8_t fp_hits[GW_CAR_PORT_COUNT][GW_CFG_MAX_FPS]; /* per-fingerprint hits, saturating at 255 */
  uint32_t ignored;
  uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT]; /* valid when IDENTIFIED: CAN1..CAN3 */
  uint8_t bus_of_port[GW_CAR_PORT_COUNT];    /* valid when IDENTIFIED: LOGICAL_BUS_1..3 */
} gw_line_id_t;

void GwLineId_Init(gw_line_id_t *ctx, const gw_config_t *cfg, uint32_t now_ms); /* cfg may be NULL */
void GwLineId_Restart(gw_line_id_t *ctx, uint32_t now_ms);
void GwLineId_IsolatePort(gw_line_id_t *ctx, uint8_t port, uint32_t now_ms);
void GwLineId_Observe(gw_line_id_t *ctx, const gw_can_frame_t *f, uint32_t now_ms);
uint8_t GwLineId_Tick(gw_line_id_t *ctx, uint32_t now_ms);

#endif
