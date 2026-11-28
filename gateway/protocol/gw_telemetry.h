/* R1-R4 read-only telemetry: latest raw frame of up to 24 key (logical_bus, can_id) pairs.
 * Keys come only from the loaded config (first 24 forward rules, in config order). */
#ifndef GW_TELEMETRY_H
#define GW_TELEMETRY_H

#include "gw_config.h"

#define GW_TELEM_MAX         24U
#define GW_TELEM_ENTRY_SIZE  20U /* bus u8 | dlc u8 | can_id u16 | data[8] | last_seen_ms u32 | rx_count u32 */
#define GW_TELEM_PAGE        16U /* entries per GET_TELEMETRY response */

typedef struct
{
  uint8_t logical_bus, rule_dlc, dlc;
  uint16_t can_id;
  uint8_t data[8];
  uint32_t last_seen_ms, rx_count;
} gw_telem_entry_t;

typedef struct
{
  gw_telem_entry_t e[GW_TELEM_MAX];
  uint8_t count;
  uint8_t of_rule[GW_CFG_MAX_RULES]; /* config rule index -> entry index + 1, 0 = not a telemetry key */
} gw_telemetry_t;

void GwTelemetry_Init(gw_telemetry_t *t, const gw_config_t *cfg); /* cfg may be NULL */
void GwTelemetry_Observe(gw_telemetry_t *t, uint8_t logical_bus, const gw_can_frame_t *f, uint32_t now_ms);
/* O(1) form for a frame already matched to forward rule (GwRouter_LookupForward); rule < 0 = no-op. */
void GwTelemetry_ObserveRule(gw_telemetry_t *t, int rule, const gw_can_frame_t *f, uint32_t now_ms);
/* GET_TELEMETRY response: status u8 | total u8 | start u8 | n u8 | now_ms u32 | n x 20 B. Returns length. */
uint16_t GwTelemetry_EncodePage(const gw_telemetry_t *t, uint8_t start, uint32_t now_ms, uint8_t *out);

#endif
