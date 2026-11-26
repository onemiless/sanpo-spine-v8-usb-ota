#include "gw_config.h"

#include "gw_crc.h"
#include <string.h>

#define OFF_MAP   16U
#define OFF_RULES 20U
#define OFF_FPS   (OFF_RULES + GW_CFG_MAX_RULES * 8U)
#define OFF_CRC   (OFF_FPS + GW_CFG_MAX_FPS * 4U)

#if OFF_CRC + 4U != GW_CFG_IMAGE_SIZE
#error "Config v3 layout size mismatch"
#endif

int GwConfig_Validate(const gw_config_t *cfg)
{
  if (cfg->rule_count > GW_CFG_MAX_RULES || cfg->fp_count > GW_CFG_MAX_FPS) return GW_CFG_E_COUNT;
  if (cfg->flags != 0U) return GW_CFG_E_RESERVED;

  for (unsigned i = 0; i < cfg->rule_count; i++)
  {
    const gw_rule_t *r = &cfg->rules[i];
    if (r->dir == GW_RULE_FORWARD)
    {
      if (!GW_IS_LOGICAL_BUS(r->src) || r->dst != GW_PORT_CAN1) return GW_CFG_E_RULE_BUS;
      if (r->dlc > 8U) return GW_CFG_E_RULE_DLC;
    }
    else if (r->dir == GW_RULE_REVERSE)
    {
      if (r->src != GW_PORT_CAN1 || !GW_IS_LOGICAL_BUS(r->dst)) return GW_CFG_E_RULE_BUS;
      if (r->dlc < 1U || r->dlc > 8U) return GW_CFG_E_RULE_DLC;
    }
    else return GW_CFG_E_RULE_DIR;
    if (r->can_id > 0x7FFU) return GW_CFG_E_RULE_ID;

    for (unsigned j = 0; j < i; j++)
    {
      const gw_rule_t *o = &cfg->rules[j];
      if (o->can_id != r->can_id) continue;
      if (o->dir == GW_RULE_FORWARD && r->dir == GW_RULE_FORWARD) return GW_CFG_E_FWD_CONFLICT;
      if (o->dir == GW_RULE_REVERSE && r->dir == GW_RULE_REVERSE) return GW_CFG_E_REV_MULTI_EXIT;
      return GW_CFG_E_LOOP; /* same ID forwarded to CAN1 and reversed from CAN1 */
    }
  }

  for (unsigned i = 0; i < cfg->fp_count; i++)
  {
    const gw_fingerprint_t *f = &cfg->fps[i];
    if (!GW_IS_LOGICAL_BUS(f->logical_bus)) return GW_CFG_E_FP_BUS;
    if (f->can_id > 0x7FFU) return GW_CFG_E_FP_ID;
    if (f->dlc < 1U || f->dlc > 8U) return GW_CFG_E_FP_DLC;
    for (unsigned j = 0; j < i; j++)
      if (cfg->fps[j].can_id == f->can_id) return GW_CFG_E_FP_CONFLICT; /* exclusive IDs only */
  }

  for (unsigned i = 0; i < GW_LOGICAL_BUS_COUNT; i++)
  {
    uint8_t p = cfg->expected_port_map[i];
    if (p == GW_PORT_NONE) continue;
    if (!GW_IS_CAR_PORT(p)) return GW_CFG_E_PORT_MAP;
    for (unsigned j = 0; j < i; j++)
      if (cfg->expected_port_map[j] == p) return GW_CFG_E_PORT_MAP;
  }
  return GW_CFG_OK;
}

uint32_t GwConfig_Serialize(const gw_config_t *cfg, uint8_t out[GW_CFG_IMAGE_SIZE])
{
  memset(out, 0, GW_CFG_IMAGE_SIZE);
  gw_put_u32(out, GW_CFG_MAGIC);
  gw_put_u16(out + 4, GW_CFG_VERSION);
  out[6] = cfg->rule_count;
  out[7] = cfg->fp_count;
  gw_put_u32(out + 8, cfg->revision);
  gw_put_u16(out + 12, cfg->flags);
  memcpy(out + OFF_MAP, cfg->expected_port_map, GW_LOGICAL_BUS_COUNT);
  for (unsigned i = 0; i < cfg->rule_count && i < GW_CFG_MAX_RULES; i++)
  {
    uint8_t *p = out + OFF_RULES + i * 8U;
    p[0] = cfg->rules[i].dir; p[1] = cfg->rules[i].src; p[2] = cfg->rules[i].dst; p[3] = cfg->rules[i].dlc;
    gw_put_u16(p + 4, cfg->rules[i].can_id);
  }
  for (unsigned i = 0; i < cfg->fp_count && i < GW_CFG_MAX_FPS; i++)
  {
    uint8_t *p = out + OFF_FPS + i * 4U;
    p[0] = cfg->fps[i].logical_bus; p[1] = cfg->fps[i].dlc;
    gw_put_u16(p + 2, cfg->fps[i].can_id);
  }
  uint32_t crc = GwCrc32(out, OFF_CRC);
  gw_put_u32(out + OFF_CRC, crc);
  return crc;
}

static int all_zero(const uint8_t *p, size_t n)
{
  while (n--) if (*p++) return 0;
  return 1;
}

int GwConfig_Parse(const uint8_t *img, size_t len, gw_config_t *cfg)
{
  static gw_config_t tmp; /* 1 KiB: keep off the MCU stack. Superloop-only, not reentrant. */
  if (len != GW_CFG_IMAGE_SIZE) return GW_CFG_E_LEN;
  if (gw_get_u32(img) != GW_CFG_MAGIC) return GW_CFG_E_MAGIC;
  if (gw_get_u16(img + 4) != GW_CFG_VERSION) return GW_CFG_E_VERSION;
  if (GwCrc32(img, OFF_CRC) != gw_get_u32(img + OFF_CRC)) return GW_CFG_E_CRC;
  memset(&tmp, 0, sizeof(tmp));
  tmp.rule_count = img[6];
  tmp.fp_count = img[7];
  if (tmp.rule_count > GW_CFG_MAX_RULES || tmp.fp_count > GW_CFG_MAX_FPS) return GW_CFG_E_COUNT;
  tmp.revision = gw_get_u32(img + 8);
  tmp.flags = gw_get_u16(img + 12);
  if (gw_get_u16(img + 14) != 0U || img[OFF_MAP + 3] != 0U) return GW_CFG_E_RESERVED;
  memcpy(tmp.expected_port_map, img + OFF_MAP, GW_LOGICAL_BUS_COUNT);
  for (unsigned i = 0; i < tmp.rule_count; i++)
  {
    const uint8_t *p = img + OFF_RULES + i * 8U;
    if (gw_get_u16(p + 6) != 0U) return GW_CFG_E_RESERVED;
    tmp.rules[i] = (gw_rule_t){p[0], p[1], p[2], p[3], gw_get_u16(p + 4)};
  }
  for (unsigned i = 0; i < tmp.fp_count; i++)
  {
    const uint8_t *p = img + OFF_FPS + i * 4U;
    tmp.fps[i] = (gw_fingerprint_t){p[0], p[1], gw_get_u16(p + 2)};
  }
  if (!all_zero(img + OFF_RULES + tmp.rule_count * 8U, (GW_CFG_MAX_RULES - tmp.rule_count) * 8U) ||
      !all_zero(img + OFF_FPS + tmp.fp_count * 4U, (GW_CFG_MAX_FPS - tmp.fp_count) * 4U))
    return GW_CFG_E_RESERVED;
  int rc = GwConfig_Validate(&tmp);
  if (rc == GW_CFG_OK) *cfg = tmp;
  return rc;
}

int GwCfgSession_Begin(gw_cfg_session_t *s, uint16_t total)
{
  GwCfgSession_Abort(s);
  if (total != GW_CFG_IMAGE_SIZE) return GW_CFG_E_LEN;
  s->total = total;
  s->active = 1U;
  return GW_CFG_OK;
}

int GwCfgSession_Write(gw_cfg_session_t *s, uint16_t offset, const uint8_t *data, uint16_t len)
{
  if (!s->active || offset != s->received || len == 0U || (uint32_t)offset + len > s->total) return GW_CFG_E_LEN;
  memcpy(s->buf + offset, data, len);
  s->received = (uint16_t)(s->received + len);
  return GW_CFG_OK;
}

int GwCfgSession_Commit(gw_cfg_session_t *s, gw_config_t *out)
{
  int rc = (!s->active || s->received != s->total) ? GW_CFG_E_LEN : GwConfig_Parse(s->buf, s->total, out);
  s->active = 0U;
  return rc;
}

void GwCfgSession_Abort(gw_cfg_session_t *s)
{
  s->active = 0U;
  s->total = s->received = 0U;
}

uint8_t GwTxGate_Allowed(uint8_t phase, uint8_t mode, uint8_t port)
{
  if (phase < 2U) return 0U;              /* Phase 1: strictly 0-TX on every port */
  if (mode != GW_MODE_ACTIVE) return 0U;  /* SAFE_UNCONFIGURED / SAFE_LISTEN never transmit */
  return (uint8_t)(port >= GW_PORT_CAN1 && port <= GW_PORT_CAN4);
}
