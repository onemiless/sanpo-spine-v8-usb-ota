/* Read-only interpretations of T2CAN frame fields for the pinned HW4 topology. */
#ifndef GW_T2CAN_H
#define GW_T2CAN_H

#include "gw_types.h"

#define GW_T2CAN_DAS_CONFIG_ID 0x331U
static inline int GwT2can_IsRestoreFrame(const gw_can_frame_t *f)
{
  return f->port == GW_PORT_CAN1 && f->id == GW_T2CAN_DAS_CONFIG_ID && f->dlc == 6U && f->flags == 0;
}
#define GW_T2CAN_SIGNALS 5U
#define GW_THERMAL_SIGNALS 6U
#define GW_T2CAN_STATUS_SIZE (3U + GW_T2CAN_SIGNALS * 8U)

typedef struct
{
  uint32_t at_ms, raw;
  uint16_t detail;
  uint8_t valid;
} gw_t2can_sample_t;

typedef struct
{
  gw_t2can_sample_t samples[GW_T2CAN_SIGNALS + GW_THERMAL_SIGNALS];
  uint8_t thermal_enabled;
  uint8_t live;      /* a sample may be valid: GwT2can_Tick has work to do */
  uint32_t swept_ms; /* last age sweep */
} gw_t2can_t;

int GwT2can_Wants(const gw_can_frame_t *f, uint8_t thermal_enabled);
uint16_t GwT2can_Thermal(gw_t2can_t *ctx, const uint8_t *payload, uint16_t len, uint32_t now_ms, int available, uint8_t *out);
void GwT2can_Observe(gw_t2can_t *ctx, const gw_can_frame_t *f, uint32_t now_ms, uint32_t now_us);
/* !available invalidates every sample at once. While available, samples older than 2 s are cleared by a
 * sweep at most every GW_T2CAN_SWEEP_MS (Encode / Thermal already hide them by age). No-op when idle. */
#define GW_T2CAN_SWEEP_MS 250U
void GwT2can_Tick(gw_t2can_t *ctx, uint32_t now_ms, int available);
void GwT2can_Encode(const gw_t2can_t *ctx, uint32_t now_ms, int available, uint8_t *out);

#endif
