/* MCU2 collector (Phase 1): CAN3 (FDCAN1) + CAN4 (FDCAN2) car ports in hardware bus monitoring,
 * SPI1 slave DMA to MCU1, RAM-only Config v3 mirror via CFG_SYNC + CFG_ACK, local USB CDC
 * identity / status / capture / OTA. No Flash writes, no TX. */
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

static gw_can_frame_t s_can3_store[GW_CAN_RING_SLOTS], s_can4_store[GW_CAN_RING_SLOTS];
static gw_can_frame_t s_spi_store[GW_CAN_RING_SLOTS], s_cap_store[GW_USB_RING_SLOTS];
static gw_ring_t s_can3_ring, s_can4_ring, s_spi_ring, s_cap_ring;
static gw_can_t s_can3, s_can4;
static gw_spi_slave_t s_spi;

static uint8_t mode(void) { return s_spi.mirror_valid ? GW_MODE_SAFE_LISTEN : GW_MODE_SAFE_UNCONFIGURED; }
static const uint8_t *cfg_image(void) { return s_spi.mirror_valid ? s_spi.mirror_image : NULL; }

static void fill_status(gw_status_t *st)
{
  st->mode = mode();
  st->line_state = 0U; /* line identification runs on MCU1 */
  st->config_hash = s_spi.mirror_valid ? s_spi.mirror_hash : 0U;
  st->map_epoch = s_spi.master_map_epoch;
  st->rx_frames[2] = s_can3.rx;
  st->rx_frames[3] = s_can4.rx;
  st->drops = s_can3_ring.drops + s_can4_ring.drops + s_spi_ring.drops;
  st->bus_off_mask = (uint8_t)((s_can3.bus_off ? 0x08U : 0U) | (s_can4.bus_off ? 0x10U : 0U));
  st->passive_mask = (uint8_t)((s_can3.passive ? 0x08U : 0U) | (s_can4.passive ? 0x10U : 0U));
  st->spi_ok = s_spi.rx_ok;
  st->spi_err = s_spi.rx_err;
  st->peer_seen = s_spi.rx_ok ? 1U : 0U;
  st->peer_cfg_synced = s_spi.mirror_valid;
  st->tx_frames = s_can3.tx + s_can4.tx; /* Phase 1: always 0 */
  st->hw_lost = s_can3.hw_lost + s_can4.hw_lost;
}

static const gw_mgmt_hooks_t s_hooks = {fill_status, NULL, cfg_image, mode};

static void drain(gw_ring_t *r)
{
  gw_can_frame_t f;
  for (int i = 0; i < 64 && GwRing_Pop(r, &f) == 0; i++)
  {
    (void)GwRing_Push(&s_spi_ring, &f); /* to MCU1; consumed by the SPI DMA ISR */
    GwMgmt_Capture(&f);
  }
}

int main(void)
{
  GwBoard_Init();
  GwRing_Init(&s_can3_ring, s_can3_store, GW_CAN_RING_SLOTS);
  GwRing_Init(&s_can4_ring, s_can4_store, GW_CAN_RING_SLOTS);
  GwRing_Init(&s_spi_ring, s_spi_store, GW_CAN_RING_SLOTS);
  GwRing_Init(&s_cap_ring, s_cap_store, GW_USB_RING_SLOTS);
  if (GwCan_Init(&s_can3, FDCAN1, GW_PORT_CAN3, 1U, &s_can3_ring) != 0) Error_Handler();
  if (GwCan_Init(&s_can4, FDCAN2, GW_PORT_CAN4, 1U, &s_can4_ring) != 0) Error_Handler();

  GwSpiSlave_Init(&s_spi, &s_spi_ring);
  GwSpiLink_Init(0U);
  GwSpiLink_SlaveStart(&s_spi);

  GwOta_ReleaseUsbDplus();
  GwMgmt_Init(&s_hooks, &s_cap_ring);
  MX_USB_Device_Init();

  for (;;)
  {
    drain(&s_can3_ring);
    drain(&s_can4_ring);
    s_spi.mode = mode();
    s_spi.drops = s_can3_ring.drops + s_can4_ring.drops;
    s_spi.health = (uint8_t)((s_can3.bus_off ? GW_HEALTH_BUSOFF_A : 0U) | (s_can4.bus_off ? GW_HEALTH_BUSOFF_B : 0U) |
                             (s_can3.passive ? GW_HEALTH_PASSIVE_A : 0U) | (s_can4.passive ? GW_HEALTH_PASSIVE_B : 0U));
    GwSpiLink_SlaveService();
    GwMgmt_Process();
  }
}
