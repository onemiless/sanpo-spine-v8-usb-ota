#include "gw_t2can.h"

#include "gw_usb_proto.h"

#define OBSERVATION_MS 2000U

enum { BEHAVIOR, VISUALIZATION, DAS_CONFIG, GPS_MOTION, PACK_AVERAGE, PREHEAT_ALLOWED, HEATING_ACTIVE, HEAT_LIMIT, COOLANT_FLOW, FRONT_HEAT, REAR_HEAT };

static int slot(const gw_can_frame_t *f, uint8_t thermal_enabled)
{
  if (f->flags) return -1;
  if (f->port == GW_PORT_CAN1)
  {
    if (f->id == 0x24AU && f->dlc == 8U) return BEHAVIOR;
    if (f->id == 0x3FDU && f->dlc == 8U && (f->data[0] & 7U) == 0U) return VISUALIZATION;
    if (f->id == GW_T2CAN_DAS_CONFIG_ID && f->dlc == 6U) return DAS_CONFIG;
    if (f->id == 0x2F8U && f->dlc == 8U) return GPS_MOTION;
  }
  if (f->port == GW_PORT_CAN2 && f->id == 0x332U && f->dlc == 6U && (f->data[0] & 3U) == 0U)
    return PACK_AVERAGE;
  if (!thermal_enabled || f->port != GW_PORT_CAN2) return -1;
  if (f->id == 0x241U && f->dlc == 7U) return COOLANT_FLOW;
  if (f->dlc != 8U) return -1;
  switch (f->id)
  {
    case 0x212U: return PREHEAT_ALLOWED;
    case 0x2E1U: return (f->data[0] & 7U) == 0U ? HEATING_ACTIVE : -1;
    case 0x252U: return HEAT_LIMIT;
    case 0x2E5U: return FRONT_HEAT;
    case 0x266U: return REAR_HEAT;
    default: return -1;
  }
}

int GwT2can_Wants(const gw_can_frame_t *f, uint8_t thermal_enabled) { return slot(f, thermal_enabled) >= 0; }

void GwT2can_Observe(gw_t2can_t *ctx, const gw_can_frame_t *f, uint32_t now_ms, uint32_t now_us)
{
  int index = slot(f, ctx->thermal_enabled);
  uint32_t age_us = now_us - f->ts_us;
  if (index < 0 || age_us >= OBSERVATION_MS * 1000U) return;
  gw_t2can_sample_t *sample = &ctx->samples[index];
  uint32_t at_ms = now_ms - age_us / 1000U;
  /* Delayed SPI batch: never replace a newer observation. Only a still-fresh sample can be newer, which
   * also keeps a sample left from > 24.8 days ago (signed wrap) from blocking new ones. */
  if (sample->valid && now_ms - sample->at_ms < OBSERVATION_MS && (int32_t)(at_ms - sample->at_ms) < 0) return;
  sample->at_ms = at_ms;
  sample->valid = 1U;
  ctx->live = 1U;
  switch (index)
  {
    case BEHAVIOR: sample->raw = f->data[7] & 3U; break;
    case VISUALIZATION: sample->raw = (f->data[5] >> 6) & 1U; break;
    case DAS_CONFIG: sample->raw = f->data[0] & 0x3FU; break;
    case GPS_MOTION:
      sample->raw = gw_get_u32(f->data + 1); /* heading u16, speed u16 */
      sample->detail = (uint16_t)(f->data[0] | (uint16_t)((f->data[6] & 0x60U) << 8));
      break;
    case PREHEAT_ALLOWED: sample->raw = (f->data[0] >> 3) & 1U; break;
    case HEATING_ACTIVE: sample->raw = f->data[7] >> 7; break;
    case HEAT_LIMIT: sample->raw = (gw_get_u16(f->data + 4) & 0x3FFU) * 10U; break; /* W */
    case COOLANT_FLOW: sample->raw = gw_get_u16(f->data) & 0x1FFU; break; /* 0.1 L/min */
    case FRONT_HEAT:
    case REAR_HEAT: sample->raw = (uint32_t)f->data[4] * 80U; break; /* W */
    case PACK_AVERAGE: sample->raw = f->data[4]; break;
  }
}

void GwT2can_Tick(gw_t2can_t *ctx, uint32_t now_ms, int available)
{
  if (!ctx->live || (available && now_ms - ctx->swept_ms < GW_T2CAN_SWEEP_MS)) return;
  uint8_t live = 0U;
  for (unsigned i = 0; i < GW_T2CAN_SIGNALS + GW_THERMAL_SIGNALS; i++)
  {
    if (!available || now_ms - ctx->samples[i].at_ms >= OBSERVATION_MS) ctx->samples[i].valid = 0U;
    live |= ctx->samples[i].valid;
  }
  ctx->live = live;
  ctx->swept_ms = now_ms;
}

static void encode_samples(const gw_t2can_sample_t *samples, unsigned count, uint32_t now_ms, int available, uint8_t *out)
{
  for (unsigned i = 0; i < count; i++)
  {
    const gw_t2can_sample_t *s = &samples[i];
    uint32_t age_ms = now_ms - s->at_ms;
    int valid = available && s->valid && age_ms < OBSERVATION_MS;
    uint8_t *p = out + i * 8U;
    gw_put_u16(p, valid ? (uint16_t)age_ms : UINT16_MAX);
    gw_put_u32(p + 2, valid ? s->raw : 0U);
    gw_put_u16(p + 6, valid ? s->detail : 0U);
  }
}

void GwT2can_Encode(const gw_t2can_t *ctx, uint32_t now_ms, int available, uint8_t *out)
{
  out[0] = GW_ST_OK;
  out[1] = 1U;
  out[2] = available ? 1U : 0U;
  encode_samples(ctx->samples, GW_T2CAN_SIGNALS, now_ms, available, out + 3);
}

uint16_t GwT2can_Thermal(gw_t2can_t *ctx, const uint8_t *p, uint16_t len, uint32_t now_ms, int available, uint8_t *out)
{
  if (len == 1U && p[0] <= 1U)
  {
    ctx->thermal_enabled = p[0];
    if (!p[0])
      for (unsigned i = PREHEAT_ALLOWED; i <= REAR_HEAT; i++) ctx->samples[i].valid = 0U;
  }
  else if (len)
  {
    out[0] = GW_ST_BAD_LEN;
    return 1U;
  }
  out[0] = GW_ST_OK;
  out[1] = 1U;
  out[2] = available ? 1U : 0U;
  out[3] = ctx->thermal_enabled;
  encode_samples(ctx->samples + PREHEAT_ALLOWED, GW_THERMAL_SIGNALS, now_ms, available && ctx->thermal_enabled, out + 4);
  return 4U + GW_THERMAL_SIGNALS * 8U;
}
