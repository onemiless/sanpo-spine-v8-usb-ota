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
  memset(ctx->fp_hits, 0, sizeof(ctx->fp_hits));
  memset(ctx->port_of_bus, 0, sizeof(ctx->port_of_bus));
  memset(ctx->bus_of_port, 0, sizeof(ctx->bus_of_port));
  ctx->ignored = 0U;
  ctx->isolated_port = GW_PORT_NONE;
  ctx->started_ms = now_ms;
  ctx->state = ctx->fp_count ? GW_LINE_PENDING : GW_LINE_UNCONFIGURED;
}

void GwLineId_IsolatePort(gw_line_id_t *ctx, uint8_t port, uint32_t now_ms)
{
  if (!GW_IS_CAR_PORT(port)) { GwLineId_Restart(ctx, now_ms); return; }
  memset(ctx->fp_hits[port - GW_PORT_CAN1], 0, sizeof(ctx->fp_hits[0]));
  ctx->isolated_port = port;
  ctx->started_ms = now_ms;
  ctx->state = GW_LINE_PORT_ISOLATED;
}

void GwLineId_Observe(gw_line_id_t *ctx, const gw_can_frame_t *f, uint32_t now_ms)
{
  if (ctx->state == GW_LINE_UNCONFIGURED) return;
  if (!GW_IS_CAR_PORT(f->port) || f->flags ||
      f->dlc == 0U || f->dlc > 8U)
  {
    ctx->ignored++;
    return;
  }
  unsigned p = f->port - GW_PORT_CAN1;
  for (unsigned i = 0; i < ctx->fp_count; i++)
  {
    const gw_fingerprint_t *fp = &ctx->fps[i];
    if (fp->can_id == f->id && fp->dlc == f->dlc)
    {
      if (ctx->state == GW_LINE_IDENTIFIED || ctx->state == GW_LINE_PORT_ISOLATED)
      {
        if (ctx->bus_of_port[p] == fp->logical_bus)
        {
          if (ctx->state == GW_LINE_PORT_ISOLATED && p == (unsigned)(ctx->isolated_port - GW_PORT_CAN1) &&
              ctx->fp_hits[p][i] != UINT8_MAX)
            ctx->fp_hits[p][i]++;
          return;
        }
        /* Silence is normal when parked. Only positive contradictory evidence revokes a live map. */
        GwLineId_Restart(ctx, now_ms);
      }
      uint32_t *h = &ctx->hits[p][fp->logical_bus - GW_LOGICAL_BUS_1];
      if (*h != UINT32_MAX) (*h)++;
      if (ctx->fp_hits[p][i] != UINT8_MAX) ctx->fp_hits[p][i]++;
    }
  }
}

static int port_qualifies(const gw_line_id_t *ctx, unsigned p, unsigned b)
{
  unsigned n_cfg = 0, strong = 0;
  for (unsigned i = 0; i < ctx->fp_count; i++)
    if (ctx->fps[i].logical_bus == GW_LOGICAL_BUS_1 + b) n_cfg++;
  unsigned req_ids = n_cfg >= 3U ? 3U : n_cfg, req_frames = n_cfg >= 2U ? 2U : 1U;
  for (unsigned i = 0; i < ctx->fp_count; i++)
    if (ctx->fps[i].logical_bus == GW_LOGICAL_BUS_1 + b && ctx->fp_hits[p][i] >= req_frames) strong++;
  return req_ids && strong >= req_ids;
}

uint8_t GwLineId_Tick(gw_line_id_t *ctx, uint32_t now_ms)
{
  if (ctx->state == GW_LINE_UNCONFIGURED || ctx->state == GW_LINE_IDENTIFIED) return ctx->state;
  if ((uint32_t)(now_ms - ctx->started_ms) < GW_LINE_DETECT_MS) return ctx->state; /* wrap-safe */

  if (ctx->state == GW_LINE_PORT_ISOLATED)
  {
    unsigned p = (unsigned)(ctx->isolated_port - GW_PORT_CAN1);
    if (port_qualifies(ctx, p, ctx->bus_of_port[p] - GW_LOGICAL_BUS_1))
    {
      ctx->isolated_port = GW_PORT_NONE;
      ctx->state = GW_LINE_IDENTIFIED;
    }
    else
      GwLineId_IsolatePort(ctx, ctx->isolated_port, now_ms);
    return ctx->state;
  }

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
    else ambiguous = 1; /* strict exclusivity: one port, two logical buses */
  }
  /* Duplicate claims are checked on raw hits before 'missing', so a silent port never masks them. */
  for (unsigned i = 0; i < GW_CAR_PORT_COUNT; i++)
    for (unsigned j = i + 1U; j < GW_CAR_PORT_COUNT; j++)
      if (has_bus[i] && has_bus[j] && bus_of_port[i] == bus_of_port[j]) ambiguous = 1;
  if (ambiguous)
  {
    GwLineId_Restart(ctx, now_ms);
    return ctx->state = GW_LINE_AMBIGUOUS;
  }
  for (unsigned p = 0; p < GW_CAR_PORT_COUNT; p++)
    if (has_bus[p] && !port_qualifies(ctx, p, bus_of_port[p])) missing = 1; /* stray hits only */
  if (missing)
  {
    uint8_t prev = ctx->state;
    GwLineId_Restart(ctx, now_ms);
    return ctx->state = prev == GW_LINE_AMBIGUOUS || prev == GW_LINE_MISMATCH ? prev : GW_LINE_INCOMPLETE;
  }

  uint8_t map[GW_LOGICAL_BUS_COUNT];
  for (unsigned p = 0; p < GW_CAR_PORT_COUNT; p++) map[bus_of_port[p]] = (uint8_t)(GW_PORT_CAN1 + p);
  for (unsigned b = 0; b < GW_LOGICAL_BUS_COUNT; b++)
    if (ctx->expected[b] != GW_PORT_NONE && ctx->expected[b] != map[b])
    {
      GwLineId_Restart(ctx, now_ms);
      return ctx->state = GW_LINE_MISMATCH;
    }
  memcpy(ctx->port_of_bus, map, sizeof(map));
  for (unsigned p = 0; p < GW_CAR_PORT_COUNT; p++) ctx->bus_of_port[p] = (uint8_t)(GW_LOGICAL_BUS_1 + bus_of_port[p]);
  return ctx->state = GW_LINE_IDENTIFIED;
}
