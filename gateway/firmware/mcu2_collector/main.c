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
#include "gw_router.h"
#include "gw_spi_link.h"
#include "usb_device.h"
#include <string.h>

#if GW_MCU_ROLE != 2
#error "mcu2_collector must be built with GW_MCU_ROLE=2"
#endif

#define DRAIN_BURST 16 /* keep SlaveService() latency short so the DMA is re-armed before the next CS */
#define CAR_TX_STALL_MS 20U

static gw_can_frame_t s_can1_store[GW_CAN_RING_SLOTS], s_can2_store[GW_CAN_RING_SLOTS];
static gw_can_frame_t s_spi_store[GW_SPI_RING_SLOTS], s_cap_store[GW_USB_RING_SLOTS];
static gw_can_frame_t s_rev_rx_store[GW_REV_RING_SLOTS], s_txq1_store[GW_REV_RING_SLOTS], s_txq2_store[GW_REV_RING_SLOTS];
static gw_ring_t s_can1_ring, s_can2_ring, s_spi_ring, s_cap_ring, s_rev_rx_ring, s_txq1, s_txq2;
static gw_tx_watch_t s_watch1, s_watch2;
static gw_can_t s_can1, s_can2;
static gw_spi_slave_t s_spi;
static uint8_t s_peer_online;
static uint32_t s_rev_rejected, s_rev_drops;
static uint32_t s_tx_gen_hash, s_tx_gen_epoch;
static uint8_t s_tx_gen_map[GW_LOGICAL_BUS_COUNT];

/* MCU2's own view of whether MCU1's BIDIR_ACTIVE claim can be trusted. */
static uint8_t bidir_ok(void)
{
  return s_peer_online && s_spi.mirror_valid && s_spi.master_mode == GW_MODE_BIDIR_ACTIVE &&
         s_spi.master_hash == s_spi.mirror_hash && s_spi.master_map_epoch > 0U;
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
  st->rev_drops = s_rev_drops + s_rev_rx_ring.drops;
  st->rev_rejected = s_rev_rejected + s_spi.rev_rejected;
  st->car_tx_mask = (uint8_t)((s_can1.monitoring ? 0U : 0x02U) | (s_can2.monitoring ? 0U : 0x04U));
}

static const gw_mgmt_hooks_t s_hooks = {fill_status, NULL, cfg_image, mode, NULL};

static void drain(gw_ring_t *r)
{
  gw_can_frame_t f;
  for (int i = 0; i < DRAIN_BURST && GwRing_Pop(r, &f) == 0; i++)
  {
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
    if (!c || !bidir_ok() || c->bus_off || c->monitoring ||
        !GwRouter_VerifyCarTx(&s_spi.mirror, s_spi.master_port_of_bus, &f, GW_PHASE, GW_MODE_BIDIR_ACTIVE))
    {
      s_rev_rejected++;
      continue;
    }
    if (GwRouter_IsExpired(master_now_us, f.ts_us)) { s_rev_drops++; continue; }
    if (GwRing_Push(c == &s_can1 ? &s_txq1 : &s_txq2, &f) != 0) s_rev_drops++;
  }
}

static void flush_all_rev(void)
{
  gw_can_frame_t f;
  while (GwRing_Pop(&s_rev_rx_ring, &f) == 0) s_rev_drops++;
  while (GwRing_Pop(&s_txq1, &f) == 0) s_rev_drops++;
  while (GwRing_Pop(&s_txq2, &f) == 0) s_rev_drops++;
  (void)GwCan_TxAbort(&s_can1);
  (void)GwCan_TxAbort(&s_can2);
}

/* Least privilege: only reverse exits leave bus monitoring, and only while bidir_ok(). */
static void service_tx(uint32_t now_ms, uint32_t now_us)
{
  uint8_t ok = bidir_ok(), m = ok ? GW_MODE_BIDIR_ACTIVE : mode();
  if (!ok || s_spi.master_hash != s_tx_gen_hash || s_spi.master_map_epoch != s_tx_gen_epoch ||
      memcmp(s_spi.master_port_of_bus, s_tx_gen_map, GW_LOGICAL_BUS_COUNT) != 0)
  {
    flush_all_rev();
    s_tx_gen_hash = ok ? s_spi.master_hash : 0U;
    s_tx_gen_epoch = ok ? s_spi.master_map_epoch : 0U;
    if (ok) memcpy(s_tx_gen_map, s_spi.master_port_of_bus, GW_LOGICAL_BUS_COUNT);
    else memset(s_tx_gen_map, 0, GW_LOGICAL_BUS_COUNT);
  }
  uint8_t need = ok ? GwRouter_CarTxNeededMask(&s_spi.mirror, s_spi.master_port_of_bus, GW_MODE_BIDIR_ACTIVE) : 0U;
  (void)GwCan_SetCarTxMode(&s_can1, (need & (1U << GW_PORT_CAN1)) != 0U);
  GwSpiLink_SlaveService();
  (void)GwCan_SetCarTxMode(&s_can2, (need & (1U << GW_PORT_CAN2)) != 0U);
  GwSpiLink_SlaveService();
  uint32_t master_now = now_us + (uint32_t)s_spi.time_offset_us; /* frame ts_us are MCU1 time */
  drain_rev(master_now);
  s_rev_drops += GwCan_ServiceTxQueue(&s_can1, &s_txq1, &s_watch1, m, now_ms, master_now, CAR_TX_STALL_MS, GW_REV_MAX_AGE_US);
  s_rev_drops += GwCan_ServiceTxQueue(&s_can2, &s_txq2, &s_watch2, m, now_ms, master_now, CAR_TX_STALL_MS, GW_REV_MAX_AGE_US);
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

  GwSpiSlave_Init(&s_spi, &s_spi_ring);
  s_spi.rev_ring = &s_rev_rx_ring;
  GwSpiLink_Init(0U);
  GwSpiLink_SlaveStart(&s_spi);

  GwOta_ReleaseUsbDplus();
  GwMgmt_Init(&s_hooks, &s_cap_ring);
  MX_USB_Device_Init();

  uint32_t last_peer_rx = 0U, last_peer_ms = 0U;
  for (;;)
  {
    uint32_t now_ms = HAL_GetTick();
    if (s_spi.rx_ok != last_peer_rx) { last_peer_rx = s_spi.rx_ok; last_peer_ms = now_ms; s_peer_online = 1U; }
    else if (s_peer_online && (uint32_t)(now_ms - last_peer_ms) >= 250U) s_peer_online = 0U;
    s_spi.mode = mode();
    s_spi.drops = s_can1_ring.drops + s_can2_ring.drops;
    s_spi.health = (uint8_t)((s_can1.bus_off ? GW_HEALTH_BUSOFF_A : 0U) | (s_can2.bus_off ? GW_HEALTH_BUSOFF_B : 0U) |
                             (s_can1.passive ? GW_HEALTH_PASSIVE_A : 0U) | (s_can2.passive ? GW_HEALTH_PASSIVE_B : 0U));
    drain(&s_can1_ring);
    GwSpiLink_SlaveService();
    drain(&s_can2_ring);
    GwSpiLink_SlaveService();
    service_tx(now_ms, GwBoard_Micros());
    GwSpiLink_SlaveService();
    GwCan_Service(&s_can1, now_ms);
    GwCan_Service(&s_can2, now_ms);
    GwBoard_LedService(now_ms, s_peer_online, mode(), (uint8_t)(s_can1.bus_off || s_can2.bus_off));
    GwMgmt_Process();
    GwSpiLink_SlaveService();
  }
}
