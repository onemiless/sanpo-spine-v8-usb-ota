#include "gw_line_id.h"

#include <string.h>

void GwLineId_Init(gw_line_id_t *ctx, const gw_config_t *cfg, uint32_t now_ms)
{
  memset(ctx, 0, sizeof(*ctx));
  if (cfg)
  {
    ctx->fp_count = cfg->fp_count;
    memcpy(ctx->fps, cfg->fps, sizeof(ctx->fps));
    memcpy(ctx->expected, cfg->expected_port_map, sizeof(ctx->expected));
  }
  GwLineId_Restart(ctx, now_ms);
}

void GwLineId_Restart(gw_line_id_t *ctx, uint32_t now_ms)
{
  memset(ctx->hits, 0, sizeof(ctx->hits));
  memset(ctx->port_of_bus, 0, sizeof(ctx->port_of_bus));
  ctx->ignored = 0U;
  ctx->started_ms = now_ms;
  ctx->state = ctx->fp_count ? GW_LINE_PENDING : GW_LINE_UNCONFIGURED;
}

void GwLineId_Observe(gw_line_id_t *ctx, const gw_can_frame_t *f)
{
  if (ctx->state != GW_LINE_PENDING) return;
  if (!GW_IS_CAR_PORT(f->port) || (f->flags & (GW_FRAME_FLAG_EXT | GW_FRAME_FLAG_RTR)) ||
      f->dlc == 0U || f->dlc > 8U)
  {
    ctx->ignored++;
    return;
  }
  for (unsigned i = 0; i < ctx->fp_count; i++)
  {
    const gw_fingerprint_t *fp = &ctx->fps[i];
    if (fp->can_id == f->id && fp->dlc == f->dlc)
    {
      uint32_t *h = &ctx->hits[f->port - GW_PORT_CAN2][fp->logical_bus - GW_LOGICAL_BUS_1];
      if (*h != UINT32_MAX) (*h)++;
    }
  }
}

uint8_t GwLineId_Tick(gw_line_id_t *ctx, uint32_t now_ms)
{
  if (ctx->state != GW_LINE_PENDING) return ctx->state;
  if ((uint32_t)(now_ms - ctx->started_ms) < GW_LINE_DETECT_MS) return ctx->state; /* wrap-safe */

  uint8_t bus_of_port[GW_CAR_PORT_COUNT] = {0};
  uint8_t has_bus[GW_CAR_PORT_COUNT] = {0};
  int missing = 0, ambiguous = 0;
  for (unsigned p = 0; p < GW_CAR_PORT_COUNT; p++)
  {
    unsigned n = 0;
    for (unsigned b = 0; b < GW_LOGICAL_BUS_COUNT; b++)
      if (ctx->hits[p][b]) { n++; bus_of_port[p] = (uint8_t)b; }
    if (n == 0U) missing = 1;
    else if (n == 1U) has_bus[p] = 1U;
    else ambiguous = 1;
  }
  for (unsigned i = 0; i < GW_CAR_PORT_COUNT; i++)
    for (unsigned j = i + 1U; j < GW_CAR_PORT_COUNT; j++)
      if (has_bus[i] && has_bus[j] && bus_of_port[i] == bus_of_port[j]) ambiguous = 1;
  if (ambiguous) return ctx->state = GW_LINE_AMBIGUOUS;
  if (missing) return ctx->state = GW_LINE_INCOMPLETE;

  uint8_t map[GW_LOGICAL_BUS_COUNT];
  for (unsigned p = 0; p < GW_CAR_PORT_COUNT; p++) map[bus_of_port[p]] = (uint8_t)(GW_PORT_CAN2 + p);
  for (unsigned b = 0; b < GW_LOGICAL_BUS_COUNT; b++)
    if (ctx->expected[b] != GW_PORT_NONE && ctx->expected[b] != map[b]) return ctx->state = GW_LINE_MISMATCH;
  memcpy(ctx->port_of_bus, map, sizeof(map));
  return ctx->state = GW_LINE_IDENTIFIED;
}
