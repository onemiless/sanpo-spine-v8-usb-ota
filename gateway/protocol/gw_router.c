#include "gw_router.h"
#include "gw_feature_rewrite.h"

#include <string.h>

static int classic_std(const gw_can_frame_t *f)
{
  return !(f->flags & (GW_FRAME_FLAG_EXT | GW_FRAME_FLAG_RTR)) && f->dlc >= 1U && f->dlc <= 8U && f->id <= 0x7FFU;
}

static int forward_match(const gw_rule_t *r, uint8_t bus, const gw_can_frame_t *in)
{
  return r->dir == GW_RULE_FORWARD && r->src == bus && r->can_id == in->id && (!r->dlc || r->dlc == in->dlc);
}

void GwRouter_BuildForwardIndex(const gw_config_t *cfg, gw_fwd_index_t *ix)
{
  memset(ix, 0, sizeof(*ix));
  for (unsigned i = cfg->rule_count < GW_CFG_MAX_RULES ? cfg->rule_count : GW_CFG_MAX_RULES; i-- > 0U;)
  {
    const gw_rule_t *r = &cfg->rules[i];
    if (r->dir != GW_RULE_FORWARD || !GW_IS_LOGICAL_BUS(r->src) || r->can_id > 0x7FFU) continue;
    uint8_t *head = &ix->head[r->src - GW_LOGICAL_BUS_1][r->can_id];
    ix->next[i] = *head; /* built back to front: chains stay in config order */
    *head = (uint8_t)(i + 1U);
  }
}

int GwRouter_LookupForward(const gw_config_t *cfg, const gw_fwd_index_t *ix,
                           const uint8_t bus_of_port[GW_CAR_PORT_COUNT], const gw_can_frame_t *in)
{
  if (!GW_IS_CAR_PORT(in->port) || !classic_std(in)) return -1;
  uint8_t bus = bus_of_port[in->port - GW_PORT_CAN1];
  if (!GW_IS_LOGICAL_BUS(bus)) return -1;
  if (!ix)
  {
    for (unsigned i = 0; i < cfg->rule_count; i++)
      if (forward_match(&cfg->rules[i], bus, in)) return (int)i;
    return -1;
  }
  for (uint8_t n = ix->head[bus - GW_LOGICAL_BUS_1][in->id]; n; n = ix->next[n - 1U])
    if (forward_match(&cfg->rules[n - 1U], bus, in)) return n - 1;
  return -1;
}

void GwRouter_ApplyForward(const gw_config_t *cfg, int rule, const gw_can_frame_t *in, gw_can_frame_t *out,
                           gw_router_stats_t *st)
{
  const gw_rule_t *r = &cfg->rules[rule];
  *out = *in; /* DLC and data[8] byte-for-byte */
  out->port = GW_PORT_C3;
  out->id = GwRule_C3Id(r);
  out->flags = 0U;
  if (st)
  {
    st->forwarded++;
    if (r->remap_id && r->remap_id != r->can_id) st->remapped++;
  }
}

int GwRouter_Forward(const gw_config_t *cfg, const uint8_t bus_of_port[GW_CAR_PORT_COUNT],
                     const gw_can_frame_t *in, gw_can_frame_t *out, gw_router_stats_t *st)
{
  int rule = GwRouter_LookupForward(cfg, NULL, bus_of_port, in);
  if (rule >= 0) GwRouter_ApplyForward(cfg, rule, in, out, st);
  return rule;
}

int GwRouter_MatchReverse(const gw_config_t *cfg, const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT],
                          const gw_can_frame_t *in, gw_can_frame_t *out, uint8_t phase, uint8_t mode)
{
  if (in->port != GW_PORT_C3 || !classic_std(in)) return GW_REV_NO_MATCH;
  for (unsigned i = 0; i < cfg->rule_count; i++)
  {
    const gw_rule_t *r = &cfg->rules[i];
    if (r->dir != GW_RULE_REVERSE || GwRule_C3Id(r) != in->id || r->dlc != in->dlc) continue;
    /* Local feature exits never accept C3 payloads, including via a remapped ID. */
    if (r->can_id == GW_FEAT_ID_DAS_CTRL || r->can_id == GW_FEAT_ID_DAS_CONFIG ||
        r->can_id == GW_FEAT_ID_CHASSIS_CTRL || r->can_id == GW_FEAT_ID_ASSIST_CTRL ||
        r->can_id == GW_FEAT_ID_SERVICE_REQ || r->can_id == GW_FEAT_ID_PREHEAT_HW4 ||
        r->can_id == GW_FEAT_ID_PREHEAT_STD) return GW_REV_REFUSED;
    uint8_t port = port_of_bus[r->dst - GW_LOGICAL_BUS_1];
    if (!GW_IS_CAR_PORT(port)) return GW_REV_NO_MATCH; /* bus not identified */
    *out = *in; /* DLC, data[8] and ts_us byte-for-byte */
    out->port = port;
    out->id = r->can_id;
    out->flags = 0U;
    if (!(cfg->flags & GW_CFG_FLAG_ENABLE_REVERSE_TX) || !GwRouter_ValidPortMap(cfg, port_of_bus) ||
        !GwTxGate_Allowed(phase, mode, port))
      return GW_REV_REFUSED;
    return (int)i;
  }
  return GW_REV_NO_MATCH;
}

int GwRouter_ValidPortMap(const gw_config_t *cfg, const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT])
{
  uint8_t used = 0U;
  for (unsigned b = 0; b < GW_LOGICAL_BUS_COUNT; b++)
  {
    uint8_t p = port_of_bus[b];
    if (!GW_IS_CAR_PORT(p) || (used & (1U << p))) return 0;
    if (cfg->expected_port_map[b] != GW_PORT_NONE && cfg->expected_port_map[b] != p) return 0;
    used = (uint8_t)(used | (1U << p));
  }
  return 1;
}

int GwRouter_VerifyCarTx(const gw_config_t *cfg, const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT],
                         const gw_can_frame_t *f, uint8_t phase, uint8_t mode)
{
  if (!(cfg->flags & GW_CFG_FLAG_ENABLE_REVERSE_TX) || !GW_IS_CAR_PORT(f->port) ||
      !GwTxGate_Allowed(phase, mode, f->port) || !classic_std(f) || !GwRouter_ValidPortMap(cfg, port_of_bus))
    return 0;
  uint8_t bus = 0U;
  for (unsigned b = 0; b < GW_LOGICAL_BUS_COUNT; b++)
    if (port_of_bus[b] == f->port) bus = (uint8_t)(GW_LOGICAL_BUS_1 + b);
  for (unsigned i = 0; i < cfg->rule_count && i < GW_CFG_MAX_RULES; i++)
  {
    const gw_rule_t *r = &cfg->rules[i];
    if (r->dir == GW_RULE_REVERSE && r->dst == bus && r->can_id == f->id && r->dlc == f->dlc) return 1;
  }
  return 0;
}

uint8_t GwRouter_CarTxNeededMask(const gw_config_t *cfg, const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT], uint8_t mode)
{
  if (mode != GW_MODE_BIDIR_ACTIVE || !(cfg->flags & GW_CFG_FLAG_ENABLE_REVERSE_TX) ||
      !GwRouter_ValidPortMap(cfg, port_of_bus))
    return 0U;
  uint8_t mask = 0U;
  for (unsigned i = 0; i < cfg->rule_count && i < GW_CFG_MAX_RULES; i++)
  {
    const gw_rule_t *r = &cfg->rules[i];
    if (r->dir == GW_RULE_REVERSE && GW_IS_LOGICAL_BUS(r->dst))
      mask = (uint8_t)(mask | (1U << port_of_bus[r->dst - GW_LOGICAL_BUS_1]));
  }
  return mask;
}

void GwRevLimiter_Reset(gw_rev_limiter_t *l) { memset(l, 0, sizeof(*l)); }

int GwRevLimiter_Allow(gw_rev_limiter_t *l, unsigned rule, uint32_t now_us)
{
  if (rule >= GW_CFG_MAX_RULES) return 0;
  uint8_t bit = (uint8_t)(1U << (rule & 7U));
  if ((l->seen[rule >> 3] & bit) && (uint32_t)(now_us - l->last_us[rule]) < GW_REV_MIN_INTERVAL_US) return 0;
  l->seen[rule >> 3] = (uint8_t)(l->seen[rule >> 3] | bit);
  l->last_us[rule] = now_us;
  return 1;
}
