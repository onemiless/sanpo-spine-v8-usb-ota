#include "gw_t2can.h"

#include "gw_usb_proto.h"

#define OBSERVATION_MS 2000U

enum { BEHAVIOR, VISUALIZATION, DAS_CONFIG, GPS_MOTION, PACK_AVERAGE };

static int slot(const gw_can_frame_t *f)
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
  return -1;
}

int GwT2can_Wants(const gw_can_frame_t *f) { return slot(f) >= 0; }

void GwT2can_Observe(gw_t2can_t *ctx, const gw_can_frame_t *f, uint32_t now_ms, uint32_t now_us)
{
  int index = slot(f);
  uint32_t age_us = now_us - f->ts_us;
  if (index < 0 || age_us >= OBSERVATION_MS * 1000U) return;
  gw_t2can_sample_t *sample = &ctx->samples[index];
  uint32_t at_ms = now_ms - age_us / 1000U;
  if (sample->valid && (int32_t)(at_ms - sample->at_ms) < 0) return; /* delayed SPI batch */
  sample->at_ms = at_ms;
  sample->valid = 1U;
  switch (index)
  {
    case BEHAVIOR: sample->raw = f->data[7] & 3U; break;
    case VISUALIZATION: sample->raw = (f->data[5] >> 6) & 1U; break;
    case DAS_CONFIG: sample->raw = f->data[0] & 0x3FU; break;
    case GPS_MOTION:
      sample->raw = gw_get_u32(f->data + 1); /* heading u16, speed u16 */
      sample->detail = (uint16_t)(f->data[0] | (uint16_t)((f->data[6] & 0x60U) << 8));
      break;
    case PACK_AVERAGE: sample->raw = f->data[4]; break;
  }
}

void GwT2can_Tick(gw_t2can_t *ctx, uint32_t now_ms, int available)
{
  for (unsigned i = 0; i < GW_T2CAN_SIGNALS; i++)
    if (!available || now_ms - ctx->samples[i].at_ms >= OBSERVATION_MS) ctx->samples[i].valid = 0U;
}

void GwT2can_Encode(const gw_t2can_t *ctx, uint32_t now_ms, int available, uint8_t *out)
{
  out[0] = GW_ST_OK;
  out[1] = 1U; /* payload version */
  out[2] = available ? 1U : 0U;
  for (unsigned i = 0; i < GW_T2CAN_SIGNALS; i++)
  {
    const gw_t2can_sample_t *s = &ctx->samples[i];
    uint32_t age_ms = now_ms - s->at_ms;
    int valid = available && s->valid && age_ms < OBSERVATION_MS;
    uint8_t *p = out + 3U + i * 8U;
    gw_put_u16(p, valid ? (uint16_t)age_ms : UINT16_MAX);
    gw_put_u32(p + 2, valid ? s->raw : 0U);
    gw_put_u16(p + 6, valid ? s->detail : 0U);
  }
}
