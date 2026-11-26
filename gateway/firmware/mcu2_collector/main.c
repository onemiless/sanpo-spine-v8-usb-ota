/* MCU2 collector (Phase 2, flashed onto 206C387F4B4B): CAN1 (FDCAN1) + CAN2 (FDCAN2) car ports in
 * hardware bus monitoring, SPI1 slave DMA to MCU1, RAM-only Config v4 mirror via CFG_SYNC + CFG_ACK,
 * local bus-off recovery, local USB CDC identity / status / capture / OTA. No Flash writes, no TX.
 *
 * SPI selective filter: unless MCU1 sets GW_SPI_FLAG_CAPTURE_ALL (Mac capture of CAN1/CAN2), only frames
 * whose ID is a fingerprint or a forward-rule car ID of the mirrored config cross SPI. */
#include "gw_board.h"
#include "gw_can.h"
#include "gw_mgmt.h"
#include "gw_ota.h"
#include "gw_spi_link.h"
#include "usb_device.h"
#include <string.h>

#if GW_MCU_ROLE != 2
#error "mcu2_collector must be built with GW_MCU_ROLE=2"
#endif

#define DRAIN_BURST 16 /* keep SlaveService() latency short so the DMA is re-armed before the next CS */

static gw_can_frame_t s_can1_store[GW_CAN_RING_SLOTS], s_can2_store[GW_CAN_RING_SLOTS];
static gw_can_frame_t s_spi_store[GW_SPI_RING_SLOTS], s_cap_store[GW_USB_RING_SLOTS];
static gw_ring_t s_can1_ring, s_can2_ring, s_spi_ring, s_cap_ring;
static gw_can_t s_can1, s_can2;
static gw_spi_slave_t s_spi;
static uint8_t s_peer_online;

static uint8_t mode(void) { return s_spi.mirror_valid ? GW_MODE_SAFE_LISTEN : GW_MODE_SAFE_UNCONFIGURED; }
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
  st->tx_frames = s_can1.tx + s_can2.tx; /* always 0: no TX path on MCU2 */
  st->hw_lost = s_can1.hw_lost + s_can2.hw_lost;
}

static const gw_mgmt_hooks_t s_hooks = {fill_status, NULL, cfg_image, mode, NULL};

static void drain(gw_ring_t *r, uint32_t now_ms)
{
  gw_can_frame_t f;
  for (int i = 0; i < DRAIN_BURST && GwRing_Pop(r, &f) == 0; i++)
  {
    GwBoard_LedActivity(now_ms);
    (void)GwSpiSlave_Offer(&s_spi, &f); /* selective filter; consumed by the SPI exchange */
    GwMgmt_Capture(&f);
  }
}

int main(void)
{
  GwBoard_Init();
  GwRing_Init(&s_can1_ring, s_can1_store, GW_CAN_RING_SLOTS);
  GwRing_Init(&s_can2_ring, s_can2_store, GW_CAN_RING_SLOTS);
  GwRing_Init(&s_spi_ring, s_spi_store, GW_SPI_RING_SLOTS);
  GwRing_Init(&s_cap_ring, s_cap_store, GW_USB_RING_SLOTS);
  if (GwCan_Init(&s_can1, FDCAN1, GW_PORT_CAN1, 1U, &s_can1_ring) != 0) Error_Handler();
  if (GwCan_Init(&s_can2, FDCAN2, GW_PORT_CAN2, 1U, &s_can2_ring) != 0) Error_Handler();

  GwSpiSlave_Init(&s_spi, &s_spi_ring);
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
    drain(&s_can1_ring, now_ms);
    GwSpiLink_SlaveService();
    drain(&s_can2_ring, now_ms);
    GwSpiLink_SlaveService();
    GwCan_Service(&s_can1, now_ms);
    GwCan_Service(&s_can2, now_ms);
    GwBoard_LedService(now_ms, s_peer_online, mode(), (uint8_t)(s_can1.bus_off || s_can2.bus_off));
    GwMgmt_Process();
    GwSpiLink_SlaveService();
  }
}
