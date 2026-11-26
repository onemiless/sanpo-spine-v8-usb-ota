#include "gw_router.h"

static int classic_std(const gw_can_frame_t *f)
{
  return !(f->flags & (GW_FRAME_FLAG_EXT | GW_FRAME_FLAG_RTR)) && f->dlc >= 1U && f->dlc <= 8U && f->id <= 0x7FFU;
}

int GwRouter_Forward(const gw_config_t *cfg, const uint8_t bus_of_port[GW_CAR_PORT_COUNT],
                     const gw_can_frame_t *in, gw_can_frame_t *out, gw_router_stats_t *st)
{
  if (!GW_IS_CAR_PORT(in->port) || !classic_std(in)) return -1;
  uint8_t bus = bus_of_port[in->port - GW_PORT_CAN1];
  if (!GW_IS_LOGICAL_BUS(bus)) return -1;
  for (unsigned i = 0; i < cfg->rule_count; i++)
  {
    const gw_rule_t *r = &cfg->rules[i];
    if (r->dir != GW_RULE_FORWARD || r->src != bus || r->can_id != in->id || (r->dlc && r->dlc != in->dlc)) continue;
    *out = *in; /* DLC and data[8] byte-for-byte */
    out->port = GW_PORT_C3;
    out->id = GwRule_C3Id(r);
    out->flags = 0U;
    if (st)
    {
      st->forwarded++;
      if (r->remap_id && r->remap_id != r->can_id) st->remapped++;
    }
    return (int)i;
  }
  return -1;
}

int GwRouter_MatchReverse(const gw_config_t *cfg, const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT],
                          const gw_can_frame_t *in, gw_can_frame_t *out, uint8_t phase, uint8_t mode)
{
  if (in->port != GW_PORT_C3 || !classic_std(in)) return -1;
  for (unsigned i = 0; i < cfg->rule_count; i++)
  {
    const gw_rule_t *r = &cfg->rules[i];
    if (r->dir != GW_RULE_REVERSE || GwRule_C3Id(r) != in->id || r->dlc != in->dlc) continue;
    uint8_t port = port_of_bus[r->dst - GW_LOGICAL_BUS_1];
    if (!GW_IS_CAR_PORT(port)) return -1; /* bus not identified */
    *out = *in;
    out->port = port;
    out->id = r->can_id;
    out->flags = 0U;
    return GwTxGate_Allowed(phase, mode, port) ? 1 : 0;
  }
  return -1;
}
