/* MCU1 gateway (Phase 1): CAN1 = fixed C3 bus1 (FDCAN1, normal mode, no application TX),
 * CAN2 = car port (FDCAN2, hardware bus monitoring), SPI1 master to MCU2 (CAN3/CAN4),
 * Config v3 A/B Flash store, passive 3-bus line identification, USB CDC management + capture. */
#include "gw_board.h"
#include "gw_can.h"
#include "gw_flash_stm32.h"
#include "gw_line_id.h"
#include "gw_mgmt.h"
#include "gw_ota.h"
#include "gw_spi_link.h"
#include "usb_device.h"
#include <string.h>

#if GW_MCU_ROLE != 1
#error "mcu1_gateway must be built with GW_MCU_ROLE=1"
#endif

static gw_can_frame_t s_can1_store[GW_CAN_RING_SLOTS], s_can2_store[GW_CAN_RING_SLOTS];
static gw_can_frame_t s_spi_store[GW_CAN_RING_SLOTS], s_cap_store[GW_USB_RING_SLOTS];
static gw_ring_t s_can1_ring, s_can2_ring, s_spi_ring, s_cap_ring;
static gw_can_t s_can1, s_can2;
static gw_spi_master_t s_spi;
static gw_flash_store_t s_store;
static gw_config_t s_cfg;
static uint8_t s_image[GW_CFG_IMAGE_SIZE];
static uint8_t s_have_cfg;
static gw_line_id_t s_line;
static uint32_t s_map_epoch;
static uint32_t s_rx_remote[2]; /* CAN3/CAN4 frames received via SPI */

static uint8_t mode(void) { return s_have_cfg ? GW_MODE_SAFE_LISTEN : GW_MODE_SAFE_UNCONFIGURED; }
static const uint8_t *cfg_image(void) { return s_have_cfg ? s_image : NULL; }

static void apply_config(void)
{
  GwLineId_Init(&s_line, s_have_cfg ? &s_cfg : NULL, HAL_GetTick());
  s_spi.cfg_image = s_have_cfg ? s_image : NULL;
  s_spi.cfg_hash = s_have_cfg ? GwConfig_ImageHash(s_image) : 0U;
}

static int cfg_commit(const uint8_t *image, uint32_t *hash)
{
  if (GwConfig_Parse(image, GW_CFG_IMAGE_SIZE, &s_cfg) != GW_CFG_OK) return GW_ST_CFG_INVALID;
  if (GwFlashStore_Save(&s_store, image) != GW_STORE_OK)
  {
    /* Keep running on whatever the store now considers active (fail closed if none). */
    s_have_cfg = GwFlashStore_Load(&s_store, &g_gw_flash_stm32_ops, &s_cfg, s_image) == GW_STORE_OK;
    apply_config();
    return GW_ST_FLASH_ERROR;
  }
  memcpy(s_image, image, GW_CFG_IMAGE_SIZE);
  s_have_cfg = 1U;
  apply_config();
  *hash = GwConfig_ImageHash(s_image);
  return GW_ST_OK;
}

static void fill_status(gw_status_t *st)
{
  st->mode = mode();
  st->line_state = s_line.state;
  memcpy(st->port_of_bus, s_line.port_of_bus, 3);
  st->config_hash = s_have_cfg ? GwConfig_ImageHash(s_image) : 0U;
  st->map_epoch = s_map_epoch;
  st->rx_frames[0] = s_can1.rx;
  st->rx_frames[1] = s_can2.rx;
  st->rx_frames[2] = s_rx_remote[0];
  st->rx_frames[3] = s_rx_remote[1];
  st->drops = s_can1_ring.drops + s_can2_ring.drops + s_spi_ring.drops + s_spi.slave_drops;
  st->bus_off_mask = (uint8_t)((s_can1.bus_off ? 0x02U : 0U) | (s_can2.bus_off ? 0x04U : 0U) |
                               ((s_spi.slave_health & GW_HEALTH_BUSOFF_A) ? 0x08U : 0U) |
                               ((s_spi.slave_health & GW_HEALTH_BUSOFF_B) ? 0x10U : 0U));
  st->passive_mask = (uint8_t)((s_can1.passive ? 0x02U : 0U) | (s_can2.passive ? 0x04U : 0U) |
                               ((s_spi.slave_health & GW_HEALTH_PASSIVE_A) ? 0x08U : 0U) |
                               ((s_spi.slave_health & GW_HEALTH_PASSIVE_B) ? 0x10U : 0U));
  st->spi_ok = s_spi.rx_ok;
  st->spi_err = s_spi.rx_err;
  st->peer_seen = s_spi.slave_seen;
  st->peer_cfg_synced = (uint8_t)GwSpiMaster_CfgSynced(&s_spi);
  st->tx_frames = s_can1.tx + s_can2.tx; /* Phase 1: always 0 */
  st->hw_lost = s_can1.hw_lost + s_can2.hw_lost;
}

static const gw_mgmt_hooks_t s_hooks = {fill_status, cfg_commit, cfg_image, mode};

static void drain(gw_ring_t *r, int observe)
{
  gw_can_frame_t f;
  for (int i = 0; i < 64 && GwRing_Pop(r, &f) == 0; i++)
  {
    if (observe) GwLineId_Observe(&s_line, &f);
    if (f.port == GW_PORT_CAN3) s_rx_remote[0]++;
    if (f.port == GW_PORT_CAN4) s_rx_remote[1]++;
    GwMgmt_Capture(&f);
  }
}

int main(void)
{
  GwBoard_Init();
  GwRing_Init(&s_can1_ring, s_can1_store, GW_CAN_RING_SLOTS);
  GwRing_Init(&s_can2_ring, s_can2_store, GW_CAN_RING_SLOTS);
  GwRing_Init(&s_spi_ring, s_spi_store, GW_CAN_RING_SLOTS);
  GwRing_Init(&s_cap_ring, s_cap_store, GW_USB_RING_SLOTS);
  /* CAN first: listening within a few ms of reset (cold boot target < 150 ms). */
  if (GwCan_Init(&s_can1, FDCAN1, GW_PORT_CAN1, 0U, &s_can1_ring) != 0) Error_Handler();
  if (GwCan_Init(&s_can2, FDCAN2, GW_PORT_CAN2, 1U, &s_can2_ring) != 0) Error_Handler();

  GwSpiMaster_Init(&s_spi);
  s_have_cfg = GwFlashStore_Load(&s_store, &g_gw_flash_stm32_ops, &s_cfg, s_image) == GW_STORE_OK;
  apply_config(); /* both slots empty/corrupt -> SAFE_UNCONFIGURED */
  GwSpiLink_Init(1U);

  GwOta_ReleaseUsbDplus(); /* finish the board-hub D+ hold, CAN already receiving */
  GwMgmt_Init(&s_hooks, &s_cap_ring);
  MX_USB_Device_Init();

  uint32_t last_xfer_us = GwBoard_Micros(), interval_us = 1000U;
  uint8_t xfer_active = 0U;
  for (;;)
  {
    uint32_t now_ms = HAL_GetTick(), now_us = GwBoard_Micros();
    drain(&s_can1_ring, 0);
    drain(&s_can2_ring, 1);
    drain(&s_spi_ring, 1);

    int done = xfer_active ? GwSpiLink_MasterDone(now_ms) : 0;
    if (done)
    {
      xfer_active = 0U;
      if (done > 0) (void)GwSpiMaster_Receive(&s_spi, g_spi_rx, &s_spi_ring);
      interval_us = (s_spi.slave_health & GW_HEALTH_BACKLOG) ? 500U : 1000U;
    }
    if (!xfer_active && (uint32_t)(now_us - last_xfer_us) >= interval_us)
    {
      s_spi.mode = mode();
      s_spi.map_epoch = s_map_epoch;
      s_spi.drops = s_can1_ring.drops + s_can2_ring.drops + s_spi_ring.drops;
      s_spi.health = (uint8_t)((s_can1.bus_off ? GW_HEALTH_BUSOFF_A : 0U) | (s_can2.bus_off ? GW_HEALTH_BUSOFF_B : 0U) |
                               (s_have_cfg ? GW_HEALTH_CFG_VALID : 0U));
      GwSpiMaster_Build(&s_spi, g_spi_tx, now_us);
      if (GwSpiLink_MasterStart() == 0) xfer_active = 1U;
      last_xfer_us = now_us;
    }

    uint8_t prev = s_line.state;
    uint8_t st = GwLineId_Tick(&s_line, now_ms);
    if (st == GW_LINE_IDENTIFIED && prev != GW_LINE_IDENTIFIED) s_map_epoch++;
    if (st == GW_LINE_INCOMPLETE) GwLineId_Restart(&s_line, now_ms); /* bus asleep: keep listening */

    GwCan_Service(&s_can1, now_ms);
    GwMgmt_Process();
  }
}
