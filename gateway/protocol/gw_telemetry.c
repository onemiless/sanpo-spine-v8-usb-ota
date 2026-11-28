#include "gw_telemetry.h"

#include <string.h>

void GwTelemetry_Init(gw_telemetry_t *t, const gw_config_t *cfg)
{
  memset(t, 0, sizeof(*t));
  for (unsigned i = 0; cfg && i < cfg->rule_count && t->count < GW_TELEM_MAX; i++)
  {
    const gw_rule_t *r = &cfg->rules[i];
    if (r->dir != GW_RULE_FORWARD) continue;
    t->of_rule[i] = (uint8_t)(t->count + 1U);
    gw_telem_entry_t *e = &t->e[t->count++];
    e->logical_bus = r->src;
    e->rule_dlc = r->dlc;
    e->can_id = r->can_id;
  }
}

static void record(gw_telem_entry_t *e, const gw_can_frame_t *f, uint32_t now_ms)
{
  e->dlc = f->dlc;
  memcpy(e->data, f->data, 8);
  e->last_seen_ms = now_ms;
  if (e->rx_count != UINT32_MAX) e->rx_count++;
}

void GwTelemetry_Observe(gw_telemetry_t *t, uint8_t logical_bus, const gw_can_frame_t *f, uint32_t now_ms)
{
  if (f->flags & (GW_FRAME_FLAG_EXT | GW_FRAME_FLAG_RTR) || f->dlc == 0U || f->dlc > 8U) return;
  for (unsigned i = 0; i < t->count; i++)
  {
    gw_telem_entry_t *e = &t->e[i];
    if (e->logical_bus != logical_bus || e->can_id != f->id || (e->rule_dlc && e->rule_dlc != f->dlc)) continue;
    record(e, f, now_ms);
    return;
  }
}

void GwTelemetry_ObserveRule(gw_telemetry_t *t, int rule, const gw_can_frame_t *f, uint32_t now_ms)
{
  if (rule >= 0 && rule < (int)GW_CFG_MAX_RULES && t->of_rule[rule]) record(&t->e[t->of_rule[rule] - 1U], f, now_ms);
}

uint16_t GwTelemetry_EncodePage(const gw_telemetry_t *t, uint8_t start, uint32_t now_ms, uint8_t *out)
{
  uint8_t n = 0;
  out[0] = 0U;
  out[1] = t->count;
  out[2] = start;
  gw_put_u32(out + 4, now_ms);
  for (unsigned i = start; i < t->count && n < GW_TELEM_PAGE; i++, n++)
  {
    const gw_telem_entry_t *e = &t->e[i];
    uint8_t *p = out + 8 + n * GW_TELEM_ENTRY_SIZE;
    p[0] = e->logical_bus;
    p[1] = e->dlc;
    gw_put_u16(p + 2, e->can_id);
    memcpy(p + 4, e->data, 8);
    gw_put_u32(p + 12, e->last_seen_ms);
    gw_put_u32(p + 16, e->rx_count);
  }
  out[3] = n;
  return (uint16_t)(8U + n * GW_TELEM_ENTRY_SIZE);
}
