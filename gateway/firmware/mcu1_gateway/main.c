/* MCU1 gateway (Phase 3, flashed onto 2077308F4D4D):
 *   FDCAN1 = CAN3 car port (hardware bus monitoring; normal mode only while it is a reverse-rule exit
 *            in BIDIR_ACTIVE)
 *   FDCAN2 = CAN4 fixed C3 bus1 (normal mode, auto-retransmission; TX in FORWARD_ACTIVE / BIDIR_ACTIVE)
 *   SPI1 master to MCU2 (CAN1/CAN2), Config v4 A/B Flash store, strict-bijection line identification
 *   over CAN1..CAN3, forward router + ID remapper -> CAN4, controlled single-exit reverse path
 *   CAN4 -> CAN3 (local) / CAN1, CAN2 (SPI REV_TX to MCU2), R1-R4 telemetry, R5 blackbox,
 *   R6 fault snapshots (read-only report; faults freeze the RAM blackbox, no Flash write), USB CDC
 *   management + capture. Feature settings apply in RAM and reach Flash only once every bus is quiet. */
#include "gw_blackbox.h"
#include "gw_board.h"
#include "gw_can.h"
#include "gw_fault_store.h"
#include "gw_flash_stm32.h"
#include "gw_line_id.h"
#include "gw_mgmt.h"
#include "gw_ota.h"
#include "gw_router.h"
#include "gw_spi_link.h"
#include "gw_telemetry.h"
#include "gw_t2can.h"
#include "gateway_hook.h"
#include "usb_device.h"
#include <string.h>

#if GW_MCU_ROLE != 1
#error "mcu1_gateway must be built with GW_MCU_ROLE=1"
#endif

#define TX_STALL_MS 50U     /* frames older than this are aborted rather than delivered late to C3 */
#define CAR_TX_STALL_MS 20U /* car port not acknowledging reverse TX: abort, never retry late */
#define DRAIN_BURST 16      /* per ring per pass, CAN4 FIFO refilled in between (3-deep, ~0.7 ms at 500k) */
#define SPI_IDLE_US 500U    /* fixed bus-idle gap after each transfer completes: MCU2 reply window */

static gw_can_frame_t s_can3_store[GW_CAN_RING_SLOTS], s_c3rx_store[GW_CAN_RING_SLOTS];
static gw_can_frame_t s_spi_store[GW_SPI_RING_SLOTS], s_cap_store[GW_USB_RING_SLOTS], s_tx_store[GW_TX_RING_SLOTS];
static gw_can_frame_t s_can3_tx_store[GW_REV_RING_SLOTS], s_rev_spi_store[GW_REV_RING_SLOTS];
static gw_ring_t s_can3_ring, s_c3rx_ring, s_spi_ring, s_cap_ring, s_tx_ring, s_can3_tx_ring, s_rev_spi_ring;
static gw_tx_watch_t s_c3_watch, s_can3_watch;
static gw_rev_limiter_t s_rev_lim;
static gw_can_t s_can3, s_c3;
static gw_spi_master_t s_spi;
static gw_flash_store_t s_store;
static gw_config_t s_cfg;
static uint8_t s_image[GW_CFG_IMAGE_SIZE];
static uint8_t s_have_cfg;
static uint8_t s_id_filter[GW_ID_FILTER_BYTES];
static gw_fwd_index_t s_fwd_ix;
static gw_quiet_t s_quiet;
static gw_line_id_t s_line;
static gw_router_stats_t s_router;
static gw_telemetry_t s_telem;
static gw_t2can_t s_t2can;
static gw_blackbox_t s_bb;
static gw_fault_store_t s_faults;
static uint32_t s_map_epoch;
static uint32_t s_rx_remote[2]; /* CAN1/CAN2 frames received via SPI */
static uint8_t s_prev_car_bo, s_prev_c3_bo;
static uint8_t s_das_seen;      /* bit p: native DAS config seen on car port p since the last apply */
static uint32_t s_das_ms[3];    /* last native DAS config RX time per car port (CAN1..CAN3) */
static gw_das_cfg_cache_t s_seen_das_cfg;

static void maybe_cache_das_cfg(const uint8_t data[GW_DAS_CFG_DLC])
{
  if (!s_seen_das_cfg.valid)
  {
    s_seen_das_cfg.valid = 1U;
    memcpy(s_seen_das_cfg.data, data, GW_DAS_CFG_DLC);
  }
  if (s_have_cfg && (s_store.settings.enabled_mask & GW_FEAT_BIT_RESTORE) && !s_store.das_cfg.valid)
    (void)GwFlashStore_CacheDasConfig(&s_store, s_seen_das_cfg.data);
}

static uint8_t car_bus_off_mask(void)
{
  return (uint8_t)(((s_spi.slave_health & GW_HEALTH_BUSOFF_A) ? 0x02U : 0U) |
                   ((s_spi.slave_health & GW_HEALTH_BUSOFF_B) ? 0x04U : 0U) | (s_can3.bus_off ? 0x08U : 0U));
}

static uint8_t iso_bit(void)
{
  return (s_line.state == GW_LINE_PORT_ISOLATED && GW_IS_CAR_PORT(s_line.isolated_port))
             ? (uint8_t)(1U << s_line.isolated_port)
             : 0U;
}

static uint8_t mode(void)
{
  if (!s_have_cfg) return GW_MODE_SAFE_UNCONFIGURED;
  if (s_line.state == GW_LINE_PORT_ISOLATED && !s_c3.bus_off &&
      !(car_bus_off_mask() & ~iso_bit()) && GwSpiMaster_CfgSynced(&s_spi))
    return GW_MODE_FORWARD_ACTIVE;
  if (s_line.state != GW_LINE_IDENTIFIED || s_c3.bus_off || car_bus_off_mask()) return GW_MODE_SAFE_LISTEN;
  /* Reverse TX needs the Config opt-in AND MCU2 holding the identical config (it re-verifies every frame). */
  if ((s_cfg.flags & GW_CFG_FLAG_ENABLE_REVERSE_TX) && GwSpiMaster_CfgSynced(&s_spi)) return GW_MODE_BIDIR_ACTIVE;
  return GW_MODE_FORWARD_ACTIVE;
}

static int t2can_available(void)
{
  static const uint8_t hw4_ports[] = {GW_PORT_CAN1, GW_PORT_CAN2, GW_PORT_CAN3};
  return s_line.state == GW_LINE_IDENTIFIED && !car_bus_off_mask() && GwSpiMaster_CfgSynced(&s_spi) &&
         memcmp(s_cfg.expected_port_map, hw4_ports, sizeof(hw4_ports)) == 0 &&
         memcmp(s_line.port_of_bus, hw4_ports, sizeof(hw4_ports)) == 0;
}

static uint8_t car_tx_mask(void)
{
  return (uint8_t)(((s_spi.slave_flags & GW_SPI_SLAVE_FLAG_TX_A) ? 0x02U : 0U) |
                   ((s_spi.slave_flags & GW_SPI_SLAVE_FLAG_TX_B) ? 0x04U : 0U) | (s_can3.monitoring ? 0U : 0x08U));
}

static uint8_t fault_reason(void)
{
  if (car_bus_off_mask() || s_c3.bus_off) return GW_FAULT_BUS_OFF;
  if (s_line.state == GW_LINE_AMBIGUOUS) return GW_FAULT_LINE_AMBIGUOUS;
  if (s_line.state == GW_LINE_MISMATCH) return GW_FAULT_LINE_MISMATCH;
  return GW_FAULT_NONE;
}

static const uint8_t *cfg_image(void) { return s_have_cfg ? s_image : NULL; }

static void apply_config(void)
{
  GwGateway_ResetInputs();
  s_tx_ring.tail = s_tx_ring.head;
  (void)GwCan_TxAbort(&s_c3);
  GwLineId_Init(&s_line, s_have_cfg ? &s_cfg : NULL, HAL_GetTick());
  GwT2can_Tick(&s_t2can, 0U, 0);
  GwTelemetry_Init(&s_telem, s_have_cfg ? &s_cfg : NULL);
  if (s_have_cfg) GwConfig_BuildIdFilter(&s_cfg, s_id_filter);
  else memset(s_id_filter, 0, sizeof(s_id_filter));
  if (s_have_cfg) GwRouter_BuildForwardIndex(&s_cfg, &s_fwd_ix);
  s_spi.cfg_image = s_have_cfg ? s_image : NULL;
  s_spi.cfg_hash = s_have_cfg ? GwConfig_ImageHash(s_image) : 0U;
  GwSpiMaster_FlushRev(&s_spi);
  GwRevLimiter_Reset(&s_rev_lim);
}

static int cfg_commit(const uint8_t *image, uint32_t *hash)
{
  if (GwConfig_Parse(image, GW_CFG_IMAGE_SIZE, &s_cfg) != GW_CFG_OK) return GW_ST_CFG_INVALID;
  gw_feature_settings_t live_settings = s_store.settings;
  gw_das_cfg_cache_t live_das_cfg = s_store.das_cfg;
  uint8_t was_dirty = s_store.settings_dirty;
  if (GwFlashStore_Save(&s_store, image) != GW_STORE_OK)
  {
    /* Keep running on whatever the store now considers active (fail closed if none),
     * without rolling back unsaved live RAM settings. */
    s_have_cfg = GwFlashStore_Load(&s_store, &g_gw_flash_stm32_ops, &s_cfg, s_image) == GW_STORE_OK;
    s_store.settings = live_settings;
    s_store.das_cfg = live_das_cfg;
    s_store.settings_dirty = was_dirty;
    apply_config();
    return GW_ST_FLASH_ERROR;
  }
  memcpy(s_image, image, GW_CFG_IMAGE_SIZE);
  s_have_cfg = 1U;
  apply_config();
  *hash = GwConfig_ImageHash(s_image);
  return GW_ST_OK;
}

static uint32_t total_drops(void) { return s_can3_ring.drops + s_c3rx_ring.drops + s_spi_ring.drops + s_spi.slave_drops; }

static void fill_status(gw_status_t *st)
{
  st->mode = mode();
  st->line_state = s_line.state;
  memcpy(st->port_of_bus, s_line.port_of_bus, 3);
  st->config_hash = s_have_cfg ? GwConfig_ImageHash(s_image) : 0U;
  st->map_epoch = s_map_epoch;
  st->rx_frames[0] = s_rx_remote[0];
  st->rx_frames[1] = s_rx_remote[1];
  st->rx_frames[2] = s_can3.rx;
  st->rx_frames[3] = s_c3.rx;
  st->drops = total_drops();
  st->bus_off_mask = (uint8_t)(car_bus_off_mask() | (s_c3.bus_off ? 0x10U : 0U));
  st->passive_mask = (uint8_t)(((s_spi.slave_health & GW_HEALTH_PASSIVE_A) ? 0x02U : 0U) |
                               ((s_spi.slave_health & GW_HEALTH_PASSIVE_B) ? 0x04U : 0U) |
                               (s_can3.passive ? 0x08U : 0U) | (s_c3.passive ? 0x10U : 0U));
  st->spi_ok = s_spi.rx_ok;
  st->spi_err = s_spi.rx_err;
  st->peer_seen = s_spi.slave_seen;
  st->peer_cfg_synced = (uint8_t)GwSpiMaster_CfgSynced(&s_spi);
  st->tx_frames = s_c3.tx + s_can3.tx; /* CAN3 transmits only reverse frames in BIDIR_ACTIVE */
  st->hw_lost = s_can3.hw_lost + s_c3.hw_lost;
  st->forwarded = s_router.forwarded;
  st->remapped = s_router.remapped;
  st->tx_drops = s_router.tx_drops;
  st->rev_forwarded = s_router.rev_forwarded;
  st->rev_remapped = s_router.rev_remapped;
  st->rev_drops = s_router.rev_drops + s_router.rev_expired + s_spi.rev_expired;
  st->rev_rejected = s_router.rev_rejected;
  st->car_tx_mask = car_tx_mask();
}

static void withdraw_can3_tlssc(uint32_t now_ms)
{
  if (GwGateway_WithdrawTlssc(&s_store.settings, now_ms))
  {
    (void)GwCan_TxAbortMask(&s_can3, s_can3.tlssc_slots);
    s_router.rev_drops += GwRing_DiscardTlssc(&s_can3_tx_ring);
  }
}

/* Drop queued and hardware-pending CAN3 DAS config frames (stale backfill once the car is back or Restore is off). */
static void withdraw_can3_restore(void)
{
  uint32_t slots = 0U;
  for (unsigned i = 0; i < 3U; i++)
    if (s_can3.tx_id[i] == GW_FEAT_ID_DAS_CONFIG) slots |= 1U << i;
  if (slots) (void)GwCan_TxAbortMask(&s_can3, slots);
  s_router.rev_drops += GwRing_DiscardId(&s_can3_tx_ring, GW_FEAT_ID_DAS_CONFIG);
}

/* Only the identified chassis port (the backfill TX port) backs off; pre-ID frames apply once the map is known. */
static void apply_das_backoff(void)
{
  if (s_line.state != GW_LINE_IDENTIFIED || !s_das_seen) return;
  const uint8_t p = s_line.port_of_bus[0];
  if (GW_IS_CAR_PORT(p) && (s_das_seen & (1U << p)) && GwGateway_NativeDasCfg(s_das_ms[p - GW_PORT_CAN1]))
    withdraw_can3_restore();
  s_das_seen = 0U;
}

static uint16_t diag(uint8_t type, const uint8_t *p, uint16_t len, uint8_t *out)
{
  switch (type)
  {
    case GW_CMD_GET_TELEMETRY:
      return GwTelemetry_EncodePage(&s_telem, len >= 1U ? p[0] : 0U, HAL_GetTick(), out);
    case GW_CMD_BLACKBOX_CTRL:
      if (len != 1U || p[0] < GW_BB_OP_FREEZE || p[0] > GW_BB_OP_CLEAR) break;
      if (p[0] == GW_BB_OP_FREEZE) GwBlackbox_Freeze(&s_bb, GW_FAULT_MANUAL);
      else if (p[0] == GW_BB_OP_RESUME) GwBlackbox_Resume(&s_bb);
      else GwBlackbox_Clear(&s_bb);
      return GwBlackbox_EncodeState(&s_bb, out);
    case GW_CMD_BLACKBOX_READ:
      if (len != 2U) break;
      return GwBlackbox_EncodePage(&s_bb, gw_get_u16(p), out);
    case GW_CMD_FEATURE_SETTINGS:
    {
      if (!s_have_cfg) { out[0] = GW_ST_NO_CONFIG; return 1U; }
      if (len)
      {
        uint16_t mask;
        uint8_t val;
        if (len == 2U) { mask = p[0]; val = p[1]; }
        else if (len == 3U) { mask = gw_get_u16(p); val = p[2]; }
        else break;
        gw_feature_settings_t next = s_store.settings;
        if (mask == 0U && val >= 20U && val <= 50U) next.target_c = val;
        else if (mask == GW_FEAT_BLIND_SPOT_MASK && val <= 3U)
          next.enabled_mask = (uint16_t)((next.enabled_mask & (uint16_t)~GW_FEAT_BLIND_SPOT_MASK) |
                                         (uint16_t)((uint16_t)val << GW_FEAT_BLIND_SPOT_SHIFT));
        else if (mask && mask <= GW_FEATURE_MASK_MAX && !(mask & (mask - 1U)) && val <= 1U)
          next.enabled_mask = val ? (uint16_t)(next.enabled_mask | mask) : (uint16_t)(next.enabled_mask & (uint16_t)~mask);
        else break;
        const uint16_t was_mask = s_store.settings.enabled_mask;
        /* Live in RAM now; Flash follows once every bus is quiet (main loop, GwQuiet_Due). */
        if (GwFlashStore_SetSettings(&s_store, next) != GW_STORE_OK)
        {
          out[0] = GW_ST_FLASH_ERROR;
          return 1U;
        }
        if ((s_store.settings.enabled_mask & GW_FEAT_BIT_RESTORE) && !s_store.das_cfg.valid && s_seen_das_cfg.valid)
          (void)GwFlashStore_CacheDasConfig(&s_store, s_seen_das_cfg.data);
        if ((was_mask & ~s_store.settings.enabled_mask) & GW_FEAT_BIT_RESTORE) withdraw_can3_restore();
        withdraw_can3_tlssc(HAL_GetTick());
      }
      out[0] = GW_ST_OK;
      out[1] = (uint8_t)(s_store.settings.enabled_mask & 0xFFU);
      out[2] = s_store.settings.target_c;
      gw_put_u32(out + 3, s_store.generation);
      out[7] = (uint8_t)(s_store.settings.enabled_mask >> 8);
      return 8U;
    }
    case GW_CMD_T2CAN_THERMAL:
      return GwT2can_Thermal(&s_t2can, p, len, HAL_GetTick(), t2can_available(), out);
    case GW_CMD_GET_T2CAN:
      if (len) break;
      GwT2can_Encode(&s_t2can, HAL_GetTick(), t2can_available(), out);
      return GW_T2CAN_STATUS_SIZE;
    case GW_CMD_GET_FAULTS:
      return GwFaultStore_EncodeReport(&s_faults, out);
    default:
      break;
  }
  out[0] = GW_ST_BAD_LEN;
  return 1U;
}

static const gw_mgmt_hooks_t s_hooks = {fill_status, cfg_commit, cfg_image, mode, diag};

/* Car-side frame (CAN1/CAN2 via SPI, CAN3 local): line-ID, blackbox, telemetry, forward to C3. */
static void process_car(const gw_can_frame_t *f, uint32_t now_ms)
{
  if (f->port == GW_PORT_CAN1) s_rx_remote[0]++;
  if (f->port == GW_PORT_CAN2) s_rx_remote[1]++;
  uint8_t isolated = s_line.state == GW_LINE_PORT_ISOLATED;
  if (isolated && f->port == s_line.isolated_port &&
      ((car_bus_off_mask() & iso_bit()) || (uint32_t)(now_ms - s_line.started_ms) <= TX_STALL_MS ||
       (uint32_t)(GwBoard_Micros() - f->ts_us) > TX_STALL_MS * 1000U)) return;
  /* Every fingerprint ID is in s_id_filter, so line-ID only needs the frames that pass it. */
  const int wanted = s_have_cfg && GwIdFilter_Has(s_id_filter, f);
  if (wanted)
  {
    uint8_t was_identified = s_line.state == GW_LINE_IDENTIFIED || isolated;
    GwLineId_Observe(&s_line, f, now_ms);
    if (was_identified && s_line.state != GW_LINE_IDENTIFIED && s_line.state != GW_LINE_PORT_ISOLATED)
    {
      GwGateway_ResetInputs();
      s_map_epoch++;
      GwT2can_Tick(&s_t2can, now_ms, 0);
    }
  }
  if (GwT2can_Wants(f, s_t2can.thermal_enabled) && t2can_available()) GwT2can_Observe(&s_t2can, f, now_ms, GwBoard_Micros());
  const int chassis_das_cfg = s_have_cfg && s_line.state == GW_LINE_IDENTIFIED &&
                              f->port == s_line.port_of_bus[0] && f->id == GW_FEAT_ID_DAS_CONFIG &&
                              f->dlc == GW_DAS_CFG_DLC && f->flags == 0U;
  if (chassis_das_cfg) maybe_cache_das_cfg(f->data);
  if (s_have_cfg && GW_IS_CAR_PORT(f->port) && f->id == GW_FEAT_ID_DAS_CONFIG && f->dlc == GW_DAS_CFG_DLC &&
      f->flags == 0U)
  {
    s_das_seen |= (uint8_t)(1U << f->port);
    s_das_ms[f->port - GW_PORT_CAN1] = now_ms;
  }
  apply_das_backoff();
  /* CAN3 TLSSC state inputs (0x2B9/0x399/0x238) and native DAS config are observed even without a forward rule. */
  if (!wanted && !(s_have_cfg && mode() == GW_MODE_BIDIR_ACTIVE &&
                   (GwFeat_Can3TlsscInput(s_line.port_of_bus, f) || (chassis_das_cfg && f->port == GW_PORT_CAN3))))
    return;
  GwBlackbox_Record(&s_bb, f);
  /* Read-only RX resumes on the isolated port once hardware clears bus-off + settle; BIDIR waits for 2 s re-ID. */
  if (s_line.state != GW_LINE_IDENTIFIED &&
      (s_line.state != GW_LINE_PORT_ISOLATED || (f->port == s_line.isolated_port && (car_bus_off_mask() & iso_bit()))))
    return;
  const int rule = GwRouter_LookupForward(&s_cfg, &s_fwd_ix, s_line.bus_of_port, f); /* O(1) */
  GwTelemetry_ObserveRule(&s_telem, rule, f, now_ms);
  uint8_t m = mode();
  if (m != GW_MODE_FORWARD_ACTIVE && m != GW_MODE_BIDIR_ACTIVE) return;
  if (s_cfg.flags == GW_CFG_FLAG_BENCH_CAN4 && !GwSpiMaster_CfgSynced(&s_spi)) return;
  uint32_t now_us = GwBoard_Micros();
  if (m == GW_MODE_BIDIR_ACTIVE && (s_cfg.flags & GW_CFG_FLAG_ENABLE_REVERSE_TX))
  {
    GwGateway_CarProcess(&s_cfg, s_line.bus_of_port, s_line.port_of_bus, f, &s_store.settings,
                         now_ms, now_us, &s_rev_spi_ring, &s_can3_tx_ring);
    withdraw_can3_tlssc(now_ms);
  }
  gw_can_frame_t out;
  if (GwGateway_Forward(&s_cfg, s_line.bus_of_port, rule, f, &out, &s_router, &s_store.settings,
                        now_ms, now_us) < 0) return;
  if (GwRing_Push(&s_tx_ring, &out) != 0) s_router.tx_drops++;
}

/* C3 frame: controlled reverse path (BIDIR_ACTIVE only) onto exactly one car port. */
static void process_c3(const gw_can_frame_t *f)
{
  uint8_t m = mode();
  if (m != GW_MODE_BIDIR_ACTIVE) return;
  gw_can_frame_t out;
  int ri = GwRouter_MatchReverse(&s_cfg, s_line.port_of_bus, f, &out, GW_PHASE, m);
  if (ri == GW_REV_NO_MATCH) return;
  if (ri < 0) { s_router.rev_rejected++; return; }
  if (!GwRevLimiter_Allow(&s_rev_lim, (unsigned)ri, f->ts_us)) { s_router.rev_drops++; return; }
  if (GwRing_Push(out.port == GW_PORT_CAN3 ? &s_can3_tx_ring : &s_rev_spi_ring, &out) != 0)
  {
    s_router.rev_drops++;
    return;
  }
  s_router.rev_forwarded++;
  if (s_cfg.rules[ri].remap_id && s_cfg.rules[ri].remap_id != s_cfg.rules[ri].can_id) s_router.rev_remapped++;
  out.flags |= GW_FRAME_FLAG_TX;
  GwBlackbox_Record(&s_bb, &out);
}

static void drain(gw_ring_t *r, uint32_t now_ms)
{
  gw_can_frame_t f;
  for (int i = 0; i < DRAIN_BURST && GwRing_Pop(r, &f) == 0; i++)
  {
    if (GW_IS_CAR_PORT(f.port)) process_car(&f, now_ms);
    else if (f.port == GW_PORT_C3) process_c3(&f);
    GwMgmt_Capture(&f);
  }
}

/* CAN4 forward queue and CAN3 reverse queue -> 3-deep hardware FIFOs; never deliver stale frames.
 * Least privilege: CAN3 leaves bus monitoring only while it is a reverse exit in BIDIR_ACTIVE. */
static void feed_c3(uint8_t m, uint32_t now_ms, uint32_t now_us)
{
  s_router.tx_drops += GwCan_ServiceTxQueue(&s_c3, &s_tx_ring, &s_c3_watch, m, now_ms, now_us, TX_STALL_MS,
                                            TX_STALL_MS * 1000U);
}

static void service_tx(uint32_t now_ms, uint32_t now_us)
{
  uint8_t m = mode();
  withdraw_can3_tlssc(now_ms);
  if (m != GW_MODE_BIDIR_ACTIVE) GwSpiMaster_FlushRev(&s_spi);
  feed_c3(m, now_ms, now_us);
  uint8_t need = s_line.state == GW_LINE_IDENTIFIED ? GwRouter_CarTxNeededMask(&s_cfg, s_line.port_of_bus, m) : 0U;
  (void)GwCan_SetCarTxMode(&s_can3, (need & (1U << GW_PORT_CAN3)) != 0U);
  s_router.rev_drops += GwCan_ServiceTxQueue(&s_can3, &s_can3_tx_ring, &s_can3_watch, m, now_ms, now_us,
                                             CAR_TX_STALL_MS, GW_REV_MAX_AGE_US);
}

static void check_car_bus_off(uint32_t now_ms)
{
  uint8_t car_bo = car_bus_off_mask();
  if (car_bo & ~s_prev_car_bo)
  {
    GwGateway_ResetInputs();
    s_das_seen = 0U; /* bus recovery opens a fresh window: pre-bus-off RX must not back it off */
    s_map_epoch++;
    GwSpiMaster_FlushRev(&s_spi);
    /* Queued CAN4 frames no longer carry their source port after routing. */
    s_tx_ring.tail = s_tx_ring.head;
    (void)GwCan_TxAbort(&s_c3);
    uint8_t single = car_bo && !(car_bo & (car_bo - 1U));
    if (single && !s_c3.bus_off && GwSpiMaster_CfgSynced(&s_spi) &&
        (s_line.state == GW_LINE_IDENTIFIED || (s_line.state == GW_LINE_PORT_ISOLATED && car_bo == iso_bit())))
      GwLineId_IsolatePort(&s_line, (uint8_t)__builtin_ctz(car_bo), now_ms);
    else
      GwLineId_Restart(&s_line, now_ms);
  }
  if (s_line.state == GW_LINE_PORT_ISOLATED)
  {
    if (s_c3.bus_off || !GwSpiMaster_CfgSynced(&s_spi)) GwLineId_Restart(&s_line, now_ms);
    else if (!car_bo && s_prev_car_bo) GwLineId_IsolatePort(&s_line, s_line.isolated_port, now_ms);
  }
  s_prev_car_bo = car_bo;
  /* Bench backfill targets CAN4: its bus-off recovery is a restart window too. */
  if (s_c3.bus_off && !s_prev_c3_bo && s_cfg.flags == GW_CFG_FLAG_BENCH_CAN4) GwGateway_RearmRestore();
  s_prev_c3_bo = s_c3.bus_off;
}

/* RAM only: a fault (often a bus-off with traffic still flowing) must never stall the CPU on a Flash
 * page erase. GET_FAULTS keeps reporting the stored snapshots read-only. */
static void on_fault(uint8_t reason) { GwBlackbox_Freeze(&s_bb, reason); }

/* Deferred settings persistence: only after every bus (CAN3, CAN4, CAN1/CAN2 via SPI) has been quiet,
 * our own TX included (bench preheat / service frames on CAN4, reverse frames on CAN3). */
static void service_settings(uint32_t now_ms)
{
  uint32_t activity = s_can3.rx + s_c3.rx + s_spi.frames_rx + s_spi.slave_act_bumps + s_can3.tx + s_c3.tx;
  if (!s_spi.slave_seen || s_spi.err_streak != 0U)
  {
    s_quiet.activity = activity;
    s_quiet.since_ms = now_ms;
    return;
  }
  if (GwQuiet_Due(&s_quiet, activity, now_ms) && s_store.settings_dirty)
    (void)GwFlashStore_FlushSettings(&s_store, s_image); /* on failure RAM settings stay live */
}

int main(void)
{
  GwBoard_Init();
  GwRing_Init(&s_can3_ring, s_can3_store, GW_CAN_RING_SLOTS);
  GwRing_Init(&s_c3rx_ring, s_c3rx_store, GW_CAN_RING_SLOTS);
  GwRing_Init(&s_spi_ring, s_spi_store, GW_SPI_RING_SLOTS);
  GwRing_Init(&s_cap_ring, s_cap_store, GW_USB_RING_SLOTS);
  GwRing_Init(&s_tx_ring, s_tx_store, GW_TX_RING_SLOTS);
  GwRing_Init(&s_can3_tx_ring, s_can3_tx_store, GW_REV_RING_SLOTS);
  GwRing_Init(&s_rev_spi_ring, s_rev_spi_store, GW_REV_RING_SLOTS);
  /* CAN first: listening within a few ms of reset (cold boot target < 150 ms). */
  if (GwCan_Init(&s_can3, FDCAN1, GW_PORT_CAN3, 1U, &s_can3_ring) != 0) Error_Handler();
  if (GwCan_Init(&s_c3, FDCAN2, GW_PORT_C3, 0U, &s_c3rx_ring) != 0) Error_Handler();

  GwSpiMaster_Init(&s_spi);
  s_spi.rev_ring = &s_rev_spi_ring;
  GwBlackbox_Clear(&s_bb);
  memset(&s_seen_das_cfg, 0, sizeof(s_seen_das_cfg));
  s_have_cfg = GwFlashStore_Load(&s_store, &g_gw_flash_stm32_ops, &s_cfg, s_image) == GW_STORE_OK;
  apply_config(); /* both slots empty/corrupt -> SAFE_UNCONFIGURED */
  (void)GwFaultStore_Init(&s_faults, &g_gw_flash_stm32_ops);
  GwSpiLink_Init(1U);

  GwMgmt_Init(&s_hooks, &s_cap_ring);

  /* USB starts once the board-hub D+ hold ends; the superloop (CAN draining) runs meanwhile. */
  uint32_t dplus_ms = HAL_GetTick(), last_done_us = GwBoard_Micros();
  uint8_t usb_up = 0U, xfer_active = 0U, prev_fault = GW_FAULT_NONE;
  for (;;)
  {
    uint32_t now_ms = HAL_GetTick(), now_us;
    if (!usb_up && GwOta_ReleaseUsbDplus(dplus_ms, now_ms)) { MX_USB_Device_Init(); usb_up = 1U; }
    int done = xfer_active ? GwSpiLink_MasterDone(now_ms) : 0;
    if (done)
    {
      xfer_active = 0U;
      last_done_us = GwBoard_Micros();
      if (done > 0) (void)GwSpiMaster_Receive(&s_spi, g_spi_rx, &s_spi_ring);
      else GwSpiMaster_TransportError(&s_spi);
    }
    check_car_bus_off(now_ms); /* invalidate mapping before draining or queuing any CAN4 TX */
    if (s_have_cfg) GwGateway_Expire(now_ms); /* bench rewrite and car-side CarProcess state, once per pass */
    drain(&s_spi_ring, now_ms); /* CAN1/CAN2 from MCU2 first so Chassis Restore is handled before Party frames */
    feed_c3(mode(), now_ms, GwBoard_Micros()); /* keep the 3-deep CAN4 FIFO busy between drains */
    drain(&s_can3_ring, now_ms);
    drain(&s_c3rx_ring, now_ms); /* C3 side: reverse path in BIDIR_ACTIVE + capture */
    now_us = GwBoard_Micros();

    uint8_t prev = s_line.state;
    if (GwLineId_Tick(&s_line, now_ms) == GW_LINE_IDENTIFIED && prev != GW_LINE_IDENTIFIED) s_map_epoch++;
    if (!xfer_active && (uint32_t)(now_us - last_done_us) >= SPI_IDLE_US)
    {
      s_spi.mode = mode();
      s_spi.map_epoch = s_map_epoch;
      if (s_line.state == GW_LINE_IDENTIFIED) memcpy(s_spi.port_of_bus, s_line.port_of_bus, 3);
      else memset(s_spi.port_of_bus, 0, 3);
      s_spi.drops = s_can3_ring.drops + s_c3rx_ring.drops + s_spi_ring.drops;
      s_spi.thermal_enabled = s_t2can.thermal_enabled;
      s_spi.feat_settings = s_have_cfg ? s_store.settings : (gw_feature_settings_t){0, 40};
      s_spi.das_cfg = s_have_cfg ? s_store.das_cfg : (gw_das_cfg_cache_t){0};
      s_spi.capture_all = (GwMgmt_CaptureMask() & ((1U << GW_PORT_CAN1) | (1U << GW_PORT_CAN2))) ? 1U : 0U;
      s_spi.health = (uint8_t)((s_can3.bus_off ? GW_HEALTH_BUSOFF_A : 0U) | (s_c3.bus_off ? GW_HEALTH_BUSOFF_B : 0U) |
                               (s_have_cfg ? GW_HEALTH_CFG_VALID : 0U));
      GwSpiMaster_Build(&s_spi, g_spi_tx, now_us);
      if (GwSpiLink_MasterStart() == 0) xfer_active = 1U;
      else
      {
        GwSpiMaster_TransportError(&s_spi);
        last_done_us = now_us;
      }
    }

    service_tx(now_ms, GwBoard_Micros());
    GwT2can_Tick(&s_t2can, now_ms, t2can_available());
    FDCAN_TxEventFifoTypeDef event;
    while ((s_c3.h.Instance->TXEFS & FDCAN_TXEFS_EFFL) != 0U &&
           HAL_FDCAN_GetTxEvent(&s_c3.h, &event) == HAL_OK)
      GwGateway_ServiceSent((uint8_t)event.MessageMarker);
    if (s_line.state == GW_LINE_IDENTIFIED && s_cfg.flags == GW_CFG_FLAG_BENCH_CAN4 && mode() == GW_MODE_FORWARD_ACTIVE &&
        GwSpiMaster_CfgSynced(&s_spi))
    {
      apply_das_backoff();
      GwGateway_Tick(&s_store.settings, &s_store.das_cfg, now_ms, GwBoard_Micros(), &s_tx_ring);
    }
    else if ((s_cfg.flags & GW_CFG_FLAG_ENABLE_REVERSE_TX) && mode() == GW_MODE_BIDIR_ACTIVE)
    {
      apply_das_backoff();
      GwGateway_TickCar(&s_cfg, s_line.port_of_bus, &s_store.settings, &s_store.das_cfg, now_ms, GwBoard_Micros(),
                        &s_rev_spi_ring, &s_can3_tx_ring, &s_can3.service_tx);
    }

    uint8_t fault = fault_reason();
    if (fault != GW_FAULT_NONE && prev_fault == GW_FAULT_NONE) on_fault(fault);
    prev_fault = fault;
    service_settings(now_ms);

    GwCan_Service(&s_can3, now_ms);
    GwCan_Service(&s_c3, now_ms);
    GwBoard_LedService(now_ms, s_spi.slave_seen, mode(), fault != GW_FAULT_NONE);
    GwMgmt_Process();
  }
}
