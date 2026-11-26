/* Read-only interpretations of T2CAN frame fields for the pinned HW4 topology. */
#ifndef GW_T2CAN_H
#define GW_T2CAN_H

#include "gw_types.h"

#define GW_T2CAN_DAS_CONFIG_ID 0x331U
#define GW_T2CAN_SIGNALS 5U
#define GW_T2CAN_STATUS_SIZE (3U + GW_T2CAN_SIGNALS * 8U)

typedef struct
{
  uint32_t at_ms, raw;
  uint16_t detail;
  uint8_t valid;
} gw_t2can_sample_t;

typedef struct
{
  gw_t2can_sample_t samples[GW_T2CAN_SIGNALS];
} gw_t2can_t;

int GwT2can_Wants(const gw_can_frame_t *f);
void GwT2can_Observe(gw_t2can_t *ctx, const gw_can_frame_t *f, uint32_t now_ms, uint32_t now_us);
void GwT2can_Tick(gw_t2can_t *ctx, uint32_t now_ms, int available);
void GwT2can_Encode(const gw_t2can_t *ctx, uint32_t now_ms, int available, uint8_t *out);

#endif
