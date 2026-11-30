/* MCU2 collector (Phase 3, flashed onto 206C387F4B4B): CAN1 (FDCAN1) + CAN2 (FDCAN2) car ports in
 * hardware bus monitoring, SPI1 slave DMA to MCU1, RAM-only Config v4 mirror via CFG_SYNC + CFG_ACK,
 * local bus-off recovery, local USB CDC identity / status / capture / OTA. No Flash writes.
 *
 * Phase 3 reverse TX (zero trust): a car port leaves bus monitoring only while MCU1 is online, in
 * BIDIR_ACTIVE, on the same config hash as the local mirror, with a valid line map, and the port is a
 * reverse-rule exit of the mirror. Every REV_TX frame from MCU1 is independently re-verified against the
 * mirror (rule, port map, TX gate), must be < 100 ms old and its port neither bus-off nor monitoring.
 *
 * SPI selective filter: unless MCU1 sets GW_SPI_FLAG_CAPTURE_ALL (Mac capture of CAN1/CAN2), only frames
 * whose ID is a fingerprint or a forward-rule car ID of the mirrored config cross SPI. */
#include "gw_board.h"
#include "gw_can.h"
#include "gw_mgmt.h"
#include "gw_ota.h"
#include "gw_feature_rewrite.h"
#include "gw_router.h"
#include "gw_t2can.h"
#include "gw_spi_link.h"
#include "usb_device.h"
#include <string.h>

#if GW_MCU_ROLE != 2
#error "mcu2_collector must be built with GW_MCU_ROLE=2"
#endif

#define DRAIN_BURST 16 /* keep SlaveService() latency short so the DMA is re-armed before the next CS */
#define CAR_TX_STALL_MS 20U
/* SPI glitch tolerance: queues are voided and the software TX gate closes at once, but a car port keeps
 * its normal (TX-capable) hardware mode for this long before CAN2 is re-initialised into monitoring.
 * An explicit MCU1 withdrawal (valid packet leaving BIDIR_ACTIVE, epoch 0, map moving off the port, or
 * hash change) is immediate. */
#define CAR_TX_HOLD_MS 80U

static gw_can_frame_t s_can1_store[GW_CAN_RING_SLOTS], s_can2_store[GW_CAN_RING_SLOTS];
static gw_can_frame_t s_spi_store[GW_SPI_RING_SLOTS], s_cap_store[GW_USB_RING_SLOTS];
static gw_can_frame_t s_rev_rx_store[GW_REV_RING_SLOTS], s_txq1_store[GW_REV_RING_SLOTS], s_txq2_store[GW_REV_RING_SLOTS];
static gw_ring_t s_can1_ring, s_can2_ring, s_spi_ring, s_cap_ring, s_rev_rx_ring, s_txq1, s_txq2;
static gw_tx_watch_t s_watch1, s_watch2;
static gw_can_t s_can1, s_can2;
static gw_spi_slave_t s_spi;
static uint8_t s_peer_online;
static uint8_t s_hw_tx_mask, s_holding; /* ports left in normal mode / hold-off running */
static uint32_t s_hold_ms;
static uint32_t s_rev_rejected, s_rev_drops;
static gw_feature_state_t s_feat_state;
static gw_restore_backfill_t s_restore;
static gw_das_cfg_cache_t s_local_das_cfg;
static uint8_t s_das_seen;   /* bit p: native DAS config seen on local port p since the last apply */
static uint32_t s_das_ms[2]; /* last native DAS config RX time on CAN1 / CAN2 */
static uint32_t s_preheat_ms;
static uint8_t s_tlssc_may_be_pending;
static uint8_t s_local_latched;
static uint8_t s_latched_ports[GW_LOGICAL_BUS_COUNT];
static uint32_t s_latched_hash;
static gw_feature_settings_t s_latched_feat;

static void reset_local_features(void)
{
  GwFeat_StateInit(&s_feat_state);
  s_preheat_ms = 0U;
}

static uint16_t feature_bits(uint32_t id)
{
  switch (id)
  {
    case GW_FEAT_ID_DAS_CONFIG: return GW_FEAT_BIT_RESTORE;
    case GW_FEAT_ID_DAS_CTRL: return GW_FEAT_BIT_TLSSC | GW_FEAT_BIT_HIGHWAY | GW_FEAT_BIT_NOA |
                                   GW_FEAT_BIT_FSD | GW_FEAT_BIT_FSD_AP_PAUSE | GW_FEAT_BIT_R79 | GW_FEAT_BIT_SUMMON_FORCE0;
    case GW_FEAT_ID_CHASSIS_CTRL: return GW_FEAT_BIT_ALC_ENABLE;
    case GW_FEAT_ID_ASSIST_CTRL: return GW_FEAT_BIT_CONFIRM_FREE | GW_FEAT_BIT_OFF_HWY_ALC | GW_FEAT_BLIND_SPOT_MASK;
    case GW_FEAT_ID_SERVICE_REQ: return GW_FEAT_BIT_SERVICE;
    case GW_FEAT_ID_PREHEAT_HW4:
    case GW_FEAT_ID_PREHEAT_STD: return GW_FEAT_BIT_HEAT;
    default: return 0U;
  }
}

static void abort_revoked_slots(gw_can_t *c, uint8_t remote_revoked, uint16_t changed)
{
  uint32_t slots = 0U;
  for (unsigned i = 0; i < 3U; i++)
  {
    uint16_t bits = feature_bits(c->tx_id[i]);
    if ((!bits && remote_revoked) || (bits & changed)) slots |= 1U << i;
  }
  if (slots) (void)GwCan_TxAbortMask(c, slots);
}

static uint8_t local_feat_exit_mask(const gw_config_t *cfg, const uint8_t ports[GW_LOGICAL_BUS_COUNT])
{
  if (!(cfg->flags & GW_CFG_FLAG_ENABLE_REVERSE_TX) || !GwRouter_ValidPortMap(cfg, ports)) return 0U;
  uint8_t mask = 0U;
  for (unsigned i = 0; i < cfg->rule_count && i < GW_CFG_MAX_RULES; i++)
  {
    const gw_rule_t *r = &cfg->rules[i];
    if (r->dir == GW_RULE_REVERSE && feature_bits(r->can_id))
      mask |= (uint8_t)(1U << ports[r->dst - GW_LOGICAL_BUS_1]);
  }
  return mask;
}

/* MCU2's own view of whether MCU1's BIDIR_ACTIVE claim can be trusted. */
static uint8_t bidir_ok(void)
{
  return s_peer_online && GwSpiLink_SlaveHealthy() && s_spi.mirror_valid && s_spi.master_mode == GW_MODE_BIDIR_ACTIVE &&
         s_spi.master_hash == s_spi.mirror_hash && s_spi.master_map_epoch > 0U &&
         GwRouter_ValidPortMap(&s_spi.mirror, s_spi.master_port_of_bus);
}

/* Local car-side T2CAN TX requires an initial confirmed line map, then stays latched across SPI dropouts
 * until reboot, config change, or local bus-off. */
static uint8_t local_feat_ok(void)
{
  return s_local_latched && s_spi.mirror_valid && s_spi.mirror_hash == s_latched_hash &&
         (s_spi.mirror.flags & GW_CFG_FLAG_ENABLE_REVERSE_TX) &&
         !s_can1.bus_off && !s_can2.bus_off &&
         GwRouter_ValidPortMap(&s_spi.mirror, s_latched_ports);
}

static void update_local_latch(uint8_t ok)
{
  if (s_can1.bus_off || s_can2.bus_off)
  {
    GwFeat_RestoreInit(&s_restore);
    s_das_seen = 0U;
  }
  if (!s_spi.mirror_valid || !(s_spi.mirror.flags & GW_CFG_FLAG_ENABLE_REVERSE_TX) ||
      s_can1.bus_off || s_can2.bus_off ||
      (s_local_latched && s_spi.mirror_hash != s_latched_hash))
  {
    s_local_latched = 0U;
    memset(s_latched_ports, 0, sizeof(s_latched_ports));
    s_latched_hash = 0U;
    memset(&s_latched_feat, 0, sizeof(s_latched_feat));
    return;
  }
  if (ok && local_feat_exit_mask(&s_spi.mirror, s_spi.master_port_of_bus) != 0U)
  {
    if (!s_local_latched || memcmp(s_latched_ports, s_spi.master_port_of_bus, sizeof(s_latched_ports)) != 0)
    {
      memcpy(s_latched_ports, s_spi.master_port_of_bus, sizeof(s_latched_ports));
      s_latched_hash = s_spi.mirror_hash;
      s_local_latched = 1U;
    }
    s_latched_feat = s_spi.feat_settings;
  }
}

static uint8_t mode(void)
{
  if (!s_spi.mirror_valid) return GW_MODE_SAFE_UNCONFIGURED;
  return bidir_ok() ? GW_MODE_BIDIR_ACTIVE : GW_MODE_SAFE_LISTEN;
}
static const uint8_t *cfg_image(void) { return s_spi.mirror_valid ? s_spi.mirror_image : NULL; }

static void fill_status(gw_status_t *st)
{
  st->mode = mode();
  st->line_state = 0U; /* line identification runs on MCU1 */
  st->config_hash = s_spi.mirror_valid ? s_spi.mirror_hash : 0U;
  st->map_epoch = s_spi.master_map_epoch;
  st->rx_frames[0] = s_can1.rx;
  st->rx_frames[1] = s_can2.rx;
  st->drops = s_can1_ring.drops + s_can2_ring.drops + s_spi_ring.drops;
  st->bus_off_mask = (uint8_t)((s_can1.bus_off ? 0x02U : 0U) | (s_can2.bus_off ? 0x04U : 0U));
  st->passive_mask = (uint8_t)((s_can1.passive ? 0x02U : 0U) | (s_can2.passive ? 0x04U : 0U));
  st->spi_ok = s_spi.rx_ok;
  st->spi_err = s_spi.rx_err;
  st->peer_seen = s_peer_online;
  st->peer_cfg_synced = s_spi.mirror_valid;
  st->tx_frames = s_can1.tx + s_can2.tx; /* reverse frames only, BIDIR_ACTIVE only */
  st->hw_lost = s_can1.hw_lost + s_can2.hw_lost;
  st->rev_forwarded = s_can1.tx + s_can2.tx;
  st->rev_drops = s_rev_drops + s_rev_rx_ring.drops + s_spi.rev_flushed;
  st->rev_rejected = s_rev_rejected + s_spi.rev_rejected;
  st->car_tx_mask = (uint8_t)((s_can1.monitoring ? 0U : 0x02U) | (s_can2.monitoring ? 0U : 0x04U));
}

static uint16_t diag(uint8_t type, const uint8_t *p, uint16_t len, uint8_t *out)
{
  (void)p;
  if (type != GW_CMD_GET_CAN1_ERRORS || len)
  {
    out[0] = type != GW_CMD_GET_CAN1_ERRORS ? GW_ST_NOT_SUPPORTED : GW_ST_BAD_LEN;
    return 1U;
  }
  out[0] = GW_ST_OK;
  uint16_t n = 2U;
  out[1] = 0U;
  for (unsigned i = 0; i < 2; i++)
    if (s_can1.first_error[i].valid)
    {
      out[1] |= (uint8_t)(1U << i);
      memcpy(out + n, s_can1.first_error[i].data, sizeof(s_can1.first_error[i].data));
      n += sizeof(s_can1.first_error[i].data);
    }
  return n;
}

static const gw_mgmt_hooks_t s_hooks = {fill_status, NULL, cfg_image, mode, diag};

static int local_car_tx(gw_can_t *c, gw_ring_t *txq, const gw_can_frame_t *f,
                        uint32_t local_rx_us, uint8_t has_rx_us, uint32_t now_us)
{
  int restore = GwT2can_IsRestoreFrame(f);
  if (!c || !local_feat_ok() || c->bus_off || c->monitoring ||
      !GwRouter_VerifyCarTx(&s_spi.mirror, s_latched_ports, f, GW_PHASE, GW_MODE_BIDIR_ACTIVE))
  {
    if (restore) gw_restore_counts[GW_RS_BLOCKED]++;
    return 0;
  }
  if (has_rx_us && GwRouter_IsExpired(now_us, local_rx_us))
  {
    if (restore) gw_restore_counts[GW_RS_EXPIRED]++;
    s_rev_drops++;
    return 0;
  }
  int sent_now = GwRing_Count(txq) == 0U &&
                 (has_rx_us ? GwCan_TransmitTimed(c, f, GW_MODE_BIDIR_ACTIVE, local_rx_us)
                            : GwCan_Transmit(c, f, GW_MODE_BIDIR_ACTIVE)) == 0;
  if (sent_now)
  {
    if (restore) gw_restore_counts[GW_RS_QUEUED]++;
    return 1;
  }
  /* Periodic requests are recomputed from live settings and BMS state on the next tick. */
  if (!has_rx_us) return 0;
  gw_can_frame_t qf = *f;
  qf.ts_us = (uint32_t)(local_rx_us + (uint32_t)s_spi.time_offset_us);
  int queued = GwRing_Push(txq, &qf) == 0;
  if (restore) gw_restore_counts[queued ? GW_RS_QUEUED : GW_RS_FULL]++;
  if (!queued) s_rev_drops++;
  return queued;
}

static void revoke_inactive_tlssc(uint32_t now_ms)
{
  GwFeat_ExpireState(&s_feat_state, now_ms);
  if (!s_tlssc_may_be_pending || GwFeat_TlsscAllowed(&s_latched_feat, &s_feat_state)) return;

  gw_can_t *ports[] = {&s_can1, &s_can2};
  gw_ring_t *queues[] = {&s_txq1, &s_txq2};
  for (unsigned i = 0; i < 2; i++)
  {
    gw_can_t *c = ports[i];
    if (c->tlssc_slots) (void)GwCan_TxAbortMask(c, c->tlssc_slots);
    s_rev_drops += GwRing_DiscardTlssc(queues[i]);
  }
  s_tlssc_may_be_pending = 0U;
}

/* Only the latched chassis port (the backfill TX port) backs off; pre-latch frames apply once it is known. */
static void apply_das_backoff(void)
{
  if (!s_local_latched || !s_das_seen) return;
  const uint8_t p = s_latched_ports[GW_LOGICAL_BUS_1 - GW_LOGICAL_BUS_1];
  gw_can_t *dc = p == GW_PORT_CAN1 ? &s_can1 : (p == GW_PORT_CAN2 ? &s_can2 : NULL);
  if (dc && (s_das_seen & (1U << p)))
  {
    /* BACKFILL or EXHAUSTED: the last submitted frame may still sit in a hardware slot. */
    if (s_restore.phase != GW_RESTORE_QUIET_WAIT) abort_revoked_slots(dc, 0U, GW_FEAT_BIT_RESTORE);
    GwFeat_RestoreOnCarRx(&s_restore, s_das_ms[p - GW_PORT_CAN1]);
  }
  s_das_seen = 0U;
}

static void local_car_rx(const gw_can_frame_t *f, uint32_t now_ms, uint32_t now_us)
{
  int restore = GwT2can_IsRestoreFrame(f);
  /* While a port is bus-off the backfill is held re-armed, so frames drained then do not count. */
  if (f->id == GW_FEAT_ID_DAS_CONFIG && f->dlc == GW_DAS_CFG_DLC && f->flags == 0U &&
      (f->port == GW_PORT_CAN1 || f->port == GW_PORT_CAN2) && !s_can1.bus_off && !s_can2.bus_off)
  {
    if (s_local_latched && f->port == s_latched_ports[0] && !s_local_das_cfg.valid)
    {
      s_local_das_cfg.valid = 1U;
      memcpy(s_local_das_cfg.data, f->data, GW_DAS_CFG_DLC);
    }
    s_das_seen |= (uint8_t)(1U << f->port);
    s_das_ms[f->port - GW_PORT_CAN1] = now_ms;
  }
  apply_das_backoff();
  if (!local_feat_ok())
  {
    if (restore) gw_restore_counts[GW_RS_BLOCKED]++;
    return;
  }
  uint8_t chassis = s_latched_ports[GW_LOGICAL_BUS_1 - GW_LOGICAL_BUS_1];
  uint8_t vehicle = s_latched_ports[GW_LOGICAL_BUS_2 - GW_LOGICAL_BUS_1];
  if ((f->port == chassis && (f->id == 0x399U || f->id == GW_FEAT_ID_ACC_STATUS)) ||
      (f->port == vehicle && (f->id == 0x238U || f->id == 0x332U || f->id == 0x212U ||
                              f->id == GW_FEAT_ID_PREHEAT_STD || f->id == GW_FEAT_ID_PREHEAT_HW4)))
  {
    uint32_t age_us = now_us - f->ts_us;
    if (age_us <= GW_REV_MAX_AGE_US)
    {
      GwFeat_ObserveState(&s_feat_state, f, now_ms - age_us / 1000U);
      revoke_inactive_tlssc(now_ms);
    }
  }
  if (f->port == chassis && (f->id == GW_FEAT_ID_DAS_CONFIG || f->id == GW_FEAT_ID_DAS_CTRL ||
                             f->id == GW_FEAT_ID_CHASSIS_CTRL || f->id == GW_FEAT_ID_ASSIST_CTRL))
  {
    if (restore && !(s_latched_feat.enabled_mask & GW_FEAT_BIT_RESTORE))
    {
      gw_restore_counts[GW_RS_BLOCKED]++;
      return;
    }
    revoke_inactive_tlssc(now_ms);
    gw_can_frame_t car_tx = *f;
    if (GwFeat_RewriteCarFrame(&car_tx, chassis, &s_latched_feat, &s_feat_state))
    {
      if (restore) gw_restore_counts[GW_RS_REQUIRED]++;
      gw_can_t *c = chassis == GW_PORT_CAN1 ? &s_can1 : (chassis == GW_PORT_CAN2 ? &s_can2 : NULL);
      gw_ring_t *txq = chassis == GW_PORT_CAN1 ? &s_txq1 : &s_txq2;
      if (local_car_tx(c, txq, &car_tx, f->ts_us, 1U, now_us) && car_tx.tlssc_overlay)
        s_tlssc_may_be_pending = 1U;
    }
    else if (restore)
    {
      gw_restore_counts[GW_RS_UNCHANGED]++;
    }
  }
}

static void local_car_tick(uint32_t now_ms, uint32_t now_us)
{
  GwFeat_ExpireState(&s_feat_state, now_ms);
  if (!local_feat_ok()) return;
  apply_das_backoff();
  uint8_t chassis = s_latched_ports[GW_LOGICAL_BUS_1 - GW_LOGICAL_BUS_1];
  gw_can_t *cc = chassis == GW_PORT_CAN1 ? &s_can1 : (chassis == GW_PORT_CAN2 ? &s_can2 : NULL);
  if (cc)
  {
    gw_ring_t *chassis_rx = chassis == GW_PORT_CAN1 ? &s_can1_ring : &s_can2_ring;
    gw_ring_t *ctxq = chassis == GW_PORT_CAN1 ? &s_txq1 : &s_txq2;
    gw_can_frame_t rf = {.port = chassis, .id = GW_FEAT_ID_DAS_CONFIG, .dlc = GW_DAS_CFG_DLC, .ts_us = now_us};
    if (GwRing_Count(chassis_rx) == 0 &&
        GwRouter_VerifyCarTx(&s_spi.mirror, s_latched_ports, &rf, GW_PHASE, GW_MODE_BIDIR_ACTIVE) &&
        GwFeat_RestoreDue(&s_restore, &s_latched_feat, &s_local_das_cfg, now_ms, &rf) &&
        local_car_tx(cc, ctxq, &rf, now_us, 0U, now_us))
      GwFeat_RestoreOnTx(&s_restore, now_ms);
  }
  uint8_t vehicle = s_latched_ports[GW_LOGICAL_BUS_2 - GW_LOGICAL_BUS_1];
  gw_can_t *c = vehicle == GW_PORT_CAN1 ? &s_can1 : (vehicle == GW_PORT_CAN2 ? &s_can2 : NULL);
  gw_ring_t *txq = vehicle == GW_PORT_CAN1 ? &s_txq1 : &s_txq2;
  if (!c) return;
  gw_can_frame_t f = {.port = vehicle, .dlc = GW_FEAT_DLC_SERVICE, .ts_us = now_us};
  const uint8_t service = (s_latched_feat.enabled_mask & GW_FEAT_BIT_SERVICE) != 0U;
  if (GwFeat_ServiceRequest(&c->service_tx, service, now_ms, &f) && local_car_tx(c, txq, &f, now_us, 0U, now_us))
  {
    c->service_tx.requested = f.service_marker;
    c->service_tx.submitted_ms = now_ms;
  }
  gw_ring_t *vehicle_rx = vehicle == GW_PORT_CAN1 ? &s_can1_ring : &s_can2_ring;
  if (GwRing_Count(vehicle_rx) == 0 && GwFeat_PreheatDue(now_ms, 0U, s_preheat_ms, &s_latched_feat, &s_feat_state))
  {
    f.id = s_feat_state.trip_hw4 ? GW_FEAT_ID_PREHEAT_HW4 : GW_FEAT_ID_PREHEAT_STD;
    f.dlc = GW_FEAT_DLC_PREHEAT;
    f.flags = 0U;
    GwFeat_PreheatPayload(f.data, s_feat_state.trip_hw4);
    if (local_car_tx(c, txq, &f, now_us, 0U, now_us)) s_preheat_ms = now_ms ? now_ms : 1U;
  }
}

static void drain(gw_ring_t *r, uint32_t now_ms)
{
  gw_can_frame_t f;
  for (int i = 0; i < DRAIN_BURST && GwRing_Pop(r, &f) == 0; i++)
  {
    local_car_rx(&f, now_ms, GwBoard_Micros());
    (void)GwSpiSlave_Offer(&s_spi, &f); /* selective filter; consumed by the SPI exchange */
    GwMgmt_Capture(&f);
  }
}

/* REV_TX frames from MCU1: all six zero-trust gates, then the per-port TX queue. */
static void drain_rev(uint32_t master_now_us)
{
  gw_can_frame_t f;
  for (int i = 0; i < DRAIN_BURST && GwRing_Pop(&s_rev_rx_ring, &f) == 0; i++)
  {
    gw_can_t *c = f.port == GW_PORT_CAN1 ? &s_can1 : (f.port == GW_PORT_CAN2 ? &s_can2 : NULL);
    if (!c || feature_bits(f.id) || !bidir_ok() || c->bus_off || c->monitoring ||
        !GwRouter_VerifyCarTx(&s_spi.mirror, s_spi.master_port_of_bus, &f, GW_PHASE, GW_MODE_BIDIR_ACTIVE))
    {
      if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[GW_RS_BLOCKED]++;
      s_rev_rejected++;
      continue;
    }
    if (GwRouter_IsExpired(master_now_us, f.ts_us))
    {
      if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[GW_RS_EXPIRED]++;
      s_rev_drops++;
      continue;
    }
    int queued = GwRing_Push(c == &s_can1 ? &s_txq1 : &s_txq2, &f) == 0;
    if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[queued ? GW_RS_QUEUED : GW_RS_FULL]++;
    if (!queued) s_rev_drops++;
  }
}

/* The authorization was lost to a transport fault, not withdrawn by a valid MCU1 packet (a withdrawal
 * stays authoritative even when a bad packet follows it before this pass). */
static uint8_t link_glitch(void)
{
  return s_peer_online && !s_spi.withdrawn && (s_spi.link_fault || !GwSpiLink_SlaveHealthy());
}

static uint8_t hw_tx_mask(uint8_t ok, uint32_t now_ms)
{
  if (ok)
  {
    s_holding = 0U;
    return GwRouter_CarTxNeededMask(&s_spi.mirror, s_spi.master_port_of_bus, GW_MODE_BIDIR_ACTIVE);
  }
  if (!s_hw_tx_mask || !link_glitch()) return 0U;
  if (!s_holding)
  {
    s_holding = 1U;
    s_hold_ms = now_ms;
  }
  return (uint32_t)(now_ms - s_hold_ms) < CAR_TX_HOLD_MS ? s_hw_tx_mask : 0U;
}

static void flush_tx_queues(void)
{
  gw_can_frame_t f;
  while (GwRing_Pop(&s_txq1, &f) == 0)
  {
    if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[GW_RS_BLOCKED]++;
    s_rev_drops++;
  }
  while (GwRing_Pop(&s_txq2, &f) == 0)
  {
    if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[GW_RS_BLOCKED]++;
    s_rev_drops++;
  }
  (void)GwCan_TxAbort(&s_can1);
  (void)GwCan_TxAbort(&s_can2);
}

static void flush_remote_rev_only(gw_ring_t *q)
{
  gw_can_frame_t f;
  for (uint32_t n = GwRing_Count(q); n > 0; n--)
  {
    (void)GwRing_Pop(q, &f);
    if (feature_bits(f.id)) (void)GwRing_Push(q, &f);
    else s_rev_drops++;
  }
}

/* These destination IDs are reserved for local requests by GwRouter_MatchReverse. */
static void discard_changed_requests(gw_ring_t *q, uint16_t changed)
{
  gw_can_frame_t f;
  for (uint32_t n = GwRing_Count(q); n > 0; n--)
  {
    (void)GwRing_Pop(q, &f);
    if (feature_bits(f.id) & changed)
    {
      if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[GW_RS_BLOCKED]++;
      s_rev_drops++;
    }
    else (void)GwRing_Push(q, &f);
  }
}

/* Least privilege: remote C3 reverse exits require live bidir_ok(); local T2CAN exits stay latched after
 * the initial confirmed line map until reboot, config change, or local bus-off. */
static void service_tx(uint32_t now_ms)
{
  /* Consume SPI before taking the authorization snapshot for both hardware queues. */
  GwSpiLink_SlaveService();
  if (s_spi.das_cfg.valid) s_local_das_cfg = s_spi.das_cfg;
  uint8_t ok = bidir_ok();
  uint8_t was_latched = s_local_latched;
  uint8_t revoked = s_spi.local_revoked || (!ok && s_spi.feat_changed);
  if (revoked) s_local_latched = 0U;
  s_spi.local_revoked = 0U;
  update_local_latch(ok);
  uint8_t local_ok = local_feat_ok();
  if (was_latched && !local_ok) revoked = 1U;
  if (revoked || !ok || s_spi.rev_invalidated)
  {
    if (!ok)
    {
      gw_can_frame_t f;
      while (GwRing_Pop(&s_rev_rx_ring, &f) == 0)
      {
        if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[GW_RS_BLOCKED]++;
        s_rev_drops++;
      }
    }
    if (revoked || !local_ok)
    {
      flush_tx_queues();
      reset_local_features();
    }
    else
    {
      abort_revoked_slots(&s_can1, 1U, 0U);
      abort_revoked_slots(&s_can2, 1U, 0U);
      flush_remote_rev_only(&s_txq1);
      flush_remote_rev_only(&s_txq2);
    }
    s_spi.rev_invalidated = 0U;
  }
  if (s_spi.feat_changed)
  {
    abort_revoked_slots(&s_can1, 0U, s_spi.feat_changed);
    abort_revoked_slots(&s_can2, 0U, s_spi.feat_changed);
    discard_changed_requests(&s_txq1, s_spi.feat_changed);
    discard_changed_requests(&s_txq2, s_spi.feat_changed);
    s_spi.feat_changed = 0U;
  }
  uint8_t local_need = local_ok ? local_feat_exit_mask(&s_spi.mirror, s_latched_ports) : 0U;
  /* While held (ok == 0) mode() is SAFE_LISTEN: drain_rev rejects and remote-only queues are discarded;
   * a held port that is not a live local exit keeps its software TX gate closed (m1/m2 below). */
  uint8_t need = (uint8_t)(hw_tx_mask(ok, now_ms) | local_need);
  (void)GwCan_SetCarTxMode(&s_can1, (need & (1U << GW_PORT_CAN1)) != 0U);
  (void)GwCan_SetCarTxMode(&s_can2, (need & (1U << GW_PORT_CAN2)) != 0U);
  s_hw_tx_mask = (uint8_t)((s_can1.monitoring ? 0U : 1U << GW_PORT_CAN1) | (s_can2.monitoring ? 0U : 1U << GW_PORT_CAN2));
  if (!s_hw_tx_mask) s_holding = 0U;
  revoke_inactive_tlssc(now_ms);
  drain(&s_can1_ring, now_ms);
  drain(&s_can2_ring, now_ms);
  uint32_t now_us = GwBoard_Micros();
  uint32_t master_now = now_us + (uint32_t)s_spi.time_offset_us; /* frame ts_us are MCU1 time */
  revoke_inactive_tlssc(now_ms);
  drain_rev(master_now);
  uint8_t m1 = (local_need & (1U << GW_PORT_CAN1)) ? GW_MODE_BIDIR_ACTIVE : mode();
  uint8_t m2 = (local_need & (1U << GW_PORT_CAN2)) ? GW_MODE_BIDIR_ACTIVE : mode();
  s_rev_drops += GwCan_ServiceTxQueue(&s_can1, &s_txq1, &s_watch1, m1, now_ms, master_now, CAR_TX_STALL_MS, GW_REV_MAX_AGE_US);
  s_rev_drops += GwCan_ServiceTxQueue(&s_can2, &s_txq2, &s_watch2, m2, now_ms, master_now, CAR_TX_STALL_MS, GW_REV_MAX_AGE_US);
  local_car_tick(now_ms, now_us);
  s_spi.slave_flags = (uint8_t)((s_can1.monitoring ? 0U : GW_SPI_SLAVE_FLAG_TX_A) |
                                (s_can2.monitoring ? 0U : GW_SPI_SLAVE_FLAG_TX_B));
}

int main(void)
{
  GwBoard_Init();
  GwRing_Init(&s_can1_ring, s_can1_store, GW_CAN_RING_SLOTS);
  GwRing_Init(&s_can2_ring, s_can2_store, GW_CAN_RING_SLOTS);
  GwRing_Init(&s_spi_ring, s_spi_store, GW_SPI_RING_SLOTS);
  GwRing_Init(&s_cap_ring, s_cap_store, GW_USB_RING_SLOTS);
  GwRing_Init(&s_rev_rx_ring, s_rev_rx_store, GW_REV_RING_SLOTS);
  GwRing_Init(&s_txq1, s_txq1_store, GW_REV_RING_SLOTS);
  GwRing_Init(&s_txq2, s_txq2_store, GW_REV_RING_SLOTS);
  if (GwCan_Init(&s_can1, FDCAN1, GW_PORT_CAN1, 1U, &s_can1_ring) != 0) Error_Handler();
  if (GwCan_Init(&s_can2, FDCAN2, GW_PORT_CAN2, 1U, &s_can2_ring) != 0) Error_Handler();

  memset(&s_local_das_cfg, 0, sizeof(s_local_das_cfg));
  GwFeat_RestoreInit(&s_restore);
  reset_local_features();
  GwSpiSlave_Init(&s_spi, &s_spi_ring);
  s_spi.rev_ring = &s_rev_rx_ring;
  GwSpiLink_Init(0U);
  GwSpiLink_SlaveStart(&s_spi);

  GwMgmt_Init(&s_hooks, &s_cap_ring);

  uint32_t last_peer_rx = 0U, last_peer_ms = 0U, dplus_ms = HAL_GetTick();
  uint8_t usb_up = 0U;
  for (;;)
  {
    uint32_t now_ms = HAL_GetTick();
    if (!usb_up && GwOta_ReleaseUsbDplus(dplus_ms, now_ms)) { MX_USB_Device_Init(); usb_up = 1U; }
    if (s_spi.rx_ok != last_peer_rx) { last_peer_rx = s_spi.rx_ok; last_peer_ms = now_ms; s_peer_online = 1U; }
    else if (s_peer_online && (uint32_t)(now_ms - last_peer_ms) >= 250U) s_peer_online = 0U;
    s_spi.mode = mode();
    s_spi.drops = s_can1_ring.drops + s_can2_ring.drops;
    s_spi.can_activity = s_can1.rx + s_can2.rx + s_can1.tx + s_can2.tx;
    s_spi.health = (uint8_t)((s_can1.bus_off ? GW_HEALTH_BUSOFF_A : 0U) | (s_can2.bus_off ? GW_HEALTH_BUSOFF_B : 0U) |
                             (s_can1.passive ? GW_HEALTH_PASSIVE_A : 0U) | (s_can2.passive ? GW_HEALTH_PASSIVE_B : 0U));
    service_tx(now_ms);
    GwSpiLink_SlaveService();
    GwCan_Service(&s_can1, now_ms);
    GwCan_Service(&s_can2, now_ms);
    GwBoard_LedService(now_ms, s_peer_online, mode(), (uint8_t)(s_can1.bus_off || s_can2.bus_off));
    GwMgmt_Process();
    GwSpiLink_SlaveService();
  }
}
