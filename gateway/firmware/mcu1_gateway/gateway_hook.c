#include "gateway_hook.h"
#include "gw_usb_proto.h"

static gw_feature_state_t s_state;
static gw_restore_backfill_t s_restore;
static uint8_t s_can3_overlay_pending;
static uint32_t s_preheat_ms, s_service_ms;
static uint8_t s_service_sent, s_service_pending;

static void observe_input(uint8_t bus, const gw_can_frame_t *in, uint32_t now_ms, uint32_t now_us)
{
  const uint32_t age_us = now_us - in->ts_us;
  const int chassis_status = in->id == 0x399U || in->id == GW_FEAT_ID_ACC_STATUS;
  if (age_us <= GW_REV_MAX_AGE_US && bus == (chassis_status ? GW_LOGICAL_BUS_1 : GW_LOGICAL_BUS_2))
    GwFeat_ObserveState(&s_state, in, now_ms - age_us / 1000U);
  /* State expiry runs once per superloop pass (GwGateway_Expire / GwGateway_Tick*), not per frame. */
}

static int enqueue_car(const gw_config_t *cfg, const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT],
                       const gw_can_frame_t *f, gw_ring_t *rev_spi_tx, gw_ring_t *can3_tx)
{
  if (!GwRouter_VerifyCarTx(cfg, port_of_bus, f, GW_PHASE, GW_MODE_BIDIR_ACTIVE)) return -2;
  gw_ring_t *q = f->port == GW_PORT_CAN3 ? can3_tx : rev_spi_tx;
  return q ? GwRing_Push(q, f) : -1;
}

void GwGateway_ResetInputs(void)
{
  GwFeat_StateInit(&s_state);
  GwFeat_RestoreInit(&s_restore);
  s_preheat_ms = 0U;
  s_service_ms = 0U;
  s_service_sent = 0U;
  s_service_pending = 0U;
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
    observe_input(bus, in, now_ms, now_us);
    if (bus == GW_LOGICAL_BUS_1 && in->id == GW_FEAT_ID_DAS_CONFIG && in->dlc == GW_DAS_CFG_DLC && in->flags == 0U)
      GwFeat_RestoreOnCarRx(&s_restore, now_ms);
  }

  if (rule < 0) return -1;
  GwRouter_ApplyForward(cfg, rule, in, out, stats);
  if (bench && bus == GW_LOGICAL_BUS_1 && in->id == out->id)
    GwFeat_RewriteFrame(out, settings, &s_state);
  return rule;
}

void GwGateway_CarProcess(const gw_config_t *cfg, const uint8_t bus_of_port[GW_CAR_PORT_COUNT],
                          const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT], const gw_can_frame_t *in,
                          const gw_feature_settings_t *settings, uint32_t now_ms, uint32_t now_us,
                          gw_ring_t *rev_spi_tx, gw_ring_t *can3_tx)
{
  if (!cfg || !in || !settings || !GW_IS_CAR_PORT(in->port)) return;
  if (!(cfg->flags & GW_CFG_FLAG_ENABLE_REVERSE_TX)) return;
  const uint8_t bus = bus_of_port[in->port - GW_PORT_CAN1];
  observe_input(bus, in, now_ms, now_us);

  /* MCU2-attached car ports (CAN1/CAN2) rewrite and transmit locally on MCU2 without SPI round-trip. */
  if (bus != GW_LOGICAL_BUS_1 || in->port != GW_PORT_CAN3) return;
  if (in->id == GW_FEAT_ID_DAS_CONFIG && in->dlc == GW_DAS_CFG_DLC && in->flags == 0U)
    GwFeat_RestoreOnCarRx(&s_restore, now_ms);
  if ((uint32_t)(now_us - in->ts_us) > GW_REV_MAX_AGE_US) return;
  gw_can_frame_t car_tx = *in;
  if (GwFeat_RewriteCarFrame(&car_tx, in->port, settings, &s_state) &&
      enqueue_car(cfg, port_of_bus, &car_tx, rev_spi_tx, can3_tx) == 0)
    s_can3_overlay_pending |= car_tx.tlssc_overlay;
}

int GwGateway_WithdrawTlssc(const gw_feature_settings_t *settings, uint32_t now_ms)
{
  if (!s_can3_overlay_pending) return 0;
  GwFeat_ExpireState(&s_state, now_ms);
  if (GwFeat_TlsscAllowed(settings, &s_state)) return 0;
  s_can3_overlay_pending = 0U;
  return 1;
}

void GwGateway_ServiceSent(uint8_t level)
{
  s_service_sent = level;
  s_service_pending = 0U;
}

void GwGateway_Tick(const gw_feature_settings_t *settings, const gw_das_cfg_cache_t *das_cfg,
                    uint32_t now_ms, uint32_t now_us, gw_ring_t *can4_tx)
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
  if (das_cfg)
  {
    gw_can_frame_t rf = {.port = GW_PORT_C3, .ts_us = now_us};
    if (GwFeat_RestoreDue(&s_restore, settings, das_cfg, now_ms, &rf) && GwRing_Push(can4_tx, &rf) == 0)
      GwFeat_RestoreOnTx(&s_restore, now_ms);
  }
}

void GwGateway_TickCar(const gw_config_t *cfg, const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT],
                       const gw_feature_settings_t *settings, const gw_das_cfg_cache_t *das_cfg,
                       uint32_t now_ms, uint32_t now_us, gw_ring_t *rev_spi_tx, gw_ring_t *can3_tx,
                       gw_service_tx_t *service_tx)
{
  if (!cfg || !port_of_bus || !settings || !(cfg->flags & GW_CFG_FLAG_ENABLE_REVERSE_TX)) return;
  GwFeat_ExpireState(&s_state, now_ms);
  const uint8_t chassis = port_of_bus[GW_LOGICAL_BUS_1 - GW_LOGICAL_BUS_1];
  if (chassis == GW_PORT_CAN3 && das_cfg)
  {
    gw_can_frame_t rf = {.port = chassis, .id = GW_FEAT_ID_DAS_CONFIG, .dlc = GW_DAS_CFG_DLC, .ts_us = now_us};
    if (GwRouter_VerifyCarTx(cfg, port_of_bus, &rf, GW_PHASE, GW_MODE_BIDIR_ACTIVE) &&
        GwFeat_RestoreDue(&s_restore, settings, das_cfg, now_ms, &rf) &&
        enqueue_car(cfg, port_of_bus, &rf, rev_spi_tx, can3_tx) == 0)
      GwFeat_RestoreOnTx(&s_restore, now_ms);
  }
  const uint8_t vehicle = port_of_bus[GW_LOGICAL_BUS_2 - GW_LOGICAL_BUS_1];
  /* MCU2-attached Vehicle port (CAN1/CAN2) originates Service/Preheat locally on MCU2. */
  if (vehicle != GW_PORT_CAN3) return;

  gw_can_frame_t f = {.port = vehicle, .dlc = GW_FEAT_DLC_SERVICE, .ts_us = now_us};
  const uint8_t service = (settings->enabled_mask & GW_FEAT_BIT_SERVICE) != 0U;
  if (GwFeat_ServiceRequest(service_tx, service, now_ms, &f) &&
      enqueue_car(cfg, port_of_bus, &f, rev_spi_tx, can3_tx) == 0)
  {
    service_tx->requested = f.service_marker;
    service_tx->submitted_ms = now_ms;
  }
  if (GwFeat_PreheatDue(now_ms, 0U, s_preheat_ms, settings, &s_state))
  {
    f.id = s_state.trip_hw4 ? GW_FEAT_ID_PREHEAT_HW4 : GW_FEAT_ID_PREHEAT_STD;
    f.dlc = GW_FEAT_DLC_PREHEAT;
    f.flags = 0U;
    GwFeat_PreheatPayload(f.data, s_state.trip_hw4);
    if (enqueue_car(cfg, port_of_bus, &f, rev_spi_tx, can3_tx) == 0)
      s_preheat_ms = now_ms ? now_ms : 1U;
  }
}
