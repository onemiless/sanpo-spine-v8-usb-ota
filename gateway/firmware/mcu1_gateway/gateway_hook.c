#include "gateway_hook.h"

static gw_feature_state_t s_state;
static uint32_t s_preheat_ms, s_service_ms;
static uint8_t s_service_sent, s_service_pending;

void GwGateway_ResetInputs(void)
{
  GwFeat_StateInit(&s_state);
}

void GwGateway_Expire(uint32_t now_ms) { GwFeat_ExpireState(&s_state, now_ms); }

int GwGateway_Forward(const gw_config_t *cfg, const uint8_t bus_of_port[GW_CAR_PORT_COUNT], int rule,
                      const gw_can_frame_t *in, gw_can_frame_t *out, gw_router_stats_t *stats,
                      const gw_feature_settings_t *settings, uint32_t now_ms, uint32_t now_us)
{
  if (!GW_IS_CAR_PORT(in->port)) return -1;
  const int bench = cfg->flags == GW_CFG_FLAG_BENCH_CAN4;
  const uint8_t bus = bus_of_port[in->port - GW_PORT_CAN1];
  if (bench)
  {
    /* State expiry runs once per superloop pass (GwGateway_Expire / GwGateway_Tick), not per frame. */
    const uint32_t age_us = now_us - in->ts_us;
    if (age_us <= GW_REV_MAX_AGE_US &&
        bus == (in->id == 0x399U ? GW_LOGICAL_BUS_1 : GW_LOGICAL_BUS_2))
      GwFeat_ObserveState(&s_state, in, now_ms - age_us / 1000U);
  }

  if (rule < 0) return -1;
  GwRouter_ApplyForward(cfg, rule, in, out, stats);
  if (bench && bus == GW_LOGICAL_BUS_1 && in->id == out->id)
    GwFeat_RewriteFrame(out, settings, &s_state);
  return rule;
}

void GwGateway_ServiceSent(uint8_t level)
{
  s_service_sent = level;
  s_service_pending = 0U;
}

void GwGateway_Tick(const gw_feature_settings_t *settings, uint32_t now_ms, uint32_t now_us, gw_ring_t *can4_tx)
{
  GwFeat_ExpireState(&s_state, now_ms);
  gw_can_frame_t f = {.port = GW_PORT_C3, .dlc = GW_FEAT_DLC_SERVICE, .ts_us = now_us};
  const uint8_t service = (settings->enabled_mask & GW_FEAT_BIT_SERVICE) != 0U;
  /* Allow the 50 ms software queue and hardware stall deadlines to elapse before retry. */
  if (service != s_service_sent && (!s_service_pending || now_ms - s_service_ms >= 250U))
  {
    f.id = GW_FEAT_ID_SERVICE_REQ;
    f.flags = GW_FRAME_FLAG_TX;
    GwFeat_ServicePayload(f.data, service);
    if (GwRing_Push(can4_tx, &f) == 0)
    {
      s_service_pending = 1U;
      s_service_ms = now_ms;
    }
  }
  if (GwFeat_PreheatDue(now_ms, 0U, s_preheat_ms, settings, &s_state))
  {
    f.flags = 0U;
    f.id = s_state.trip_hw4 ? GW_FEAT_ID_PREHEAT_HW4 : GW_FEAT_ID_PREHEAT_STD;
    f.dlc = GW_FEAT_DLC_PREHEAT;
    GwFeat_PreheatPayload(f.data, s_state.trip_hw4);
    if (GwRing_Push(can4_tx, &f) == 0) s_preheat_ms = now_ms;
  }
}
