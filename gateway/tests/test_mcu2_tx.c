/* Exercise the actual collector TX pass with simulated CAN FIFO and SPI completion. */
#define main collector_main
#include "../firmware/mcu2_collector/main.c"
#undef main

#include <assert.h>
#include <string.h>

static const char *inject;
static int link_healthy = 1;
static unsigned sent, aborted, switches;
static uint8_t sent_tag;
static uint32_t map_epoch = 1;

static void receive(uint8_t mode, int bad_crc)
{
  uint8_t packet[GW_SPI_XFER_SIZE];
  const uint8_t ports[] = {GW_PORT_CAN1, GW_PORT_CAN2, GW_PORT_CAN3};
  gw_spi_hdr_t h = {.msg_type = GW_SPI_MSG_DATA, .role = GW_ROLE_MCU1, .mode = mode,
    .config_hash = s_spi.mirror_hash, .map_epoch = map_epoch, .aux = GwSpi_PackMap(ports), .tx_time_us = 1000U};
  uint8_t payload[GW_SPI_REV_HDR + GW_FRAME_RECORD_SIZE] = {1U};
  if (!bad_crc && inject && strcmp(inject, "crc-rev") == 0)
  {
    const gw_can_frame_t fresh = {.id = 0x120, .dlc = 4, .port = GW_PORT_CAN2, .ts_us = 1000U, .data = {42}};
    h.msg_type = GW_SPI_MSG_REV_TX;
    h.count = 1U;
    GwFrame_Encode(payload + GW_SPI_REV_HDR, &fresh);
  }
  GwSpi_Encode(packet, &h, payload, h.count ? sizeof(payload) : 0);
  if (bad_crc) packet[GW_SPI_CRC_OFFSET] ^= 1U;
  GwSpiSlave_Receive(&s_spi, packet, 1000U);
}

void GwSpiLink_SlaveService(void)
{
  if (!inject) return;
  if (strcmp(inject, "epoch") == 0) { map_epoch++; receive(GW_MODE_BIDIR_ACTIVE, 0); }
  else if (strcmp(inject, "withdraw") == 0) receive(GW_MODE_SAFE_LISTEN, 0);
  else if (strcmp(inject, "dma") == 0) link_healthy = 0;
  else if (strcmp(inject, "rapid-valid") == 0)
  {
    receive(GW_MODE_SAFE_LISTEN, 0);
    receive(GW_MODE_BIDIR_ACTIVE, 0);
  }
  else if (strcmp(inject, "rapid-map") == 0)
  {
    map_epoch++;
    receive(GW_MODE_BIDIR_ACTIVE, 0);
    map_epoch--;
    receive(GW_MODE_BIDIR_ACTIVE, 0);
  }
  else if (strcmp(inject, "rapid-dma") == 0)
  {
    GwSpiSlave_TransportError(&s_spi);
    receive(GW_MODE_BIDIR_ACTIVE, 0);
  }
  else
  {
    receive(GW_MODE_BIDIR_ACTIVE, 1);
    if (strcmp(inject, "rapid") == 0 || strcmp(inject, "crc-rev") == 0) receive(GW_MODE_BIDIR_ACTIVE, 0);
  }
  inject = NULL;
}

int GwSpiLink_SlaveHealthy(void) { return link_healthy; }
int GwCan_SetCarTxMode(gw_can_t *c, uint8_t enable)
{
  if (c->monitoring == !enable) return 0;
  switches++;
  c->monitoring = !enable;
  return 0;
}
uint32_t GwCan_TxAbort(gw_can_t *c) { (void)c; aborted++; return 0; }
uint32_t GwCan_ServiceTxQueue(gw_can_t *c, gw_ring_t *q, gw_tx_watch_t *w, uint8_t mode, uint32_t now_ms,
                             uint32_t now_us, uint32_t stall_ms, uint32_t max_age_us)
{
  (void)w; (void)now_ms; (void)now_us; (void)stall_ms; (void)max_age_us;
  gw_can_frame_t frame;
  while (GwRing_Pop(q, &frame) == 0)
    if (!c->monitoring && mode == GW_MODE_BIDIR_ACTIVE) { sent++; sent_tag = frame.data[0]; }
  return 0;
}

/* Unused board entry point dependencies. */
uint32_t HAL_GetTick(void) { return 1U; }
void GwBoard_Init(void) {}
uint32_t GwBoard_Micros(void) { return 1000U; }
void Error_Handler(void) { assert(0); }
void GwBoard_LedService(uint32_t ms, uint8_t peer, uint8_t mode, uint8_t fault)
{ (void)ms; (void)peer; (void)mode; (void)fault; }
int GwCan_Init(gw_can_t *c, FDCAN_GlobalTypeDef *inst, uint8_t port, uint8_t monitoring, gw_ring_t *ring)
{ (void)c; (void)inst; (void)port; (void)monitoring; (void)ring; return 0; }
void GwCan_Service(gw_can_t *c, uint32_t ms) { (void)c; (void)ms; }
void GwSpiLink_Init(uint8_t master) { (void)master; }
void GwSpiLink_SlaveStart(gw_spi_slave_t *s) { (void)s; }
int GwOta_ReleaseUsbDplus(uint32_t start_ms, uint32_t now_ms) { (void)start_ms; (void)now_ms; return 1; }
void GwMgmt_Init(const gw_mgmt_hooks_t *hooks, gw_ring_t *ring) { (void)hooks; (void)ring; }
void GwMgmt_Process(void) {}
void GwMgmt_Capture(const gw_can_frame_t *f) { (void)f; }
void MX_USB_Device_Init(void) {}

int main(int argc, char **argv)
{
  assert(argc == 2);
  GwRing_Init(&s_rev_rx_ring, s_rev_rx_store, GW_REV_RING_SLOTS);
  GwRing_Init(&s_txq1, s_txq1_store, GW_REV_RING_SLOTS);
  GwRing_Init(&s_txq2, s_txq2_store, GW_REV_RING_SLOTS);
  s_spi.rev_ring = &s_rev_rx_ring;
  s_can1.port = GW_PORT_CAN1; s_can2.port = GW_PORT_CAN2;
  s_spi.mirror_valid = s_peer_online = 1U;
  s_spi.mirror_hash = 42U;
  s_spi.mirror.flags = GW_CFG_FLAG_ENABLE_REVERSE_TX;
  s_spi.mirror.rule_count = 1U;
  s_spi.mirror.rules[0] = (gw_rule_t){.dir = GW_RULE_REVERSE, .src = GW_PORT_C3, .dst = GW_LOGICAL_BUS_2,
                                      .can_id = 0x120, .dlc = 4};
  receive(GW_MODE_BIDIR_ACTIVE, 0);
  service_tx(1U, 1000U);
  assert(!s_can2.monitoring);
  const gw_can_frame_t old = {.id = 0x120, .dlc = 4, .port = GW_PORT_CAN2, .ts_us = 1000U};
  assert(GwRing_Push(&s_txq2, &old) == 0);
  assert(GwRing_Push(&s_rev_rx_ring, &old) == 0);
  aborted = 0;
  inject = argv[1];
  service_tx(2U, 2000U);
  int recovered = strcmp(argv[1], "crc-rev") == 0;
  gw_status_t st = {0};
  fill_status(&st);
  assert(st.rev_drops == 2 && aborted == 2);
  if (recovered)
    assert(sent == 1 && sent_tag == 42 && s_spi.last_rev_seq == 1U);
  else
    assert(sent == 0);
  int glitch = strcmp(argv[1], "dma") == 0 || strcmp(argv[1], "crc") == 0;
  if (strcmp(argv[1], "crc-recover") == 0)
  {
    /* One bad packet, then MCU1 is back inside the hold-off: CAN2 is never re-initialised. */
    unsigned before = switches;
    receive(GW_MODE_BIDIR_ACTIVE, 0);
    service_tx(2U + CAR_TX_HOLD_MS - 1U, 2500U);
    assert(!s_can2.monitoring && switches == before && mode() == GW_MODE_BIDIR_ACTIVE);
  }
  if (strcmp(argv[1], "withdraw") == 0) assert(s_can2.monitoring); /* explicit exit: no hold-off */
  if (glitch)
  {
    /* SPI glitch: queues voided and software gate closed now, hardware kept for CAR_TX_HOLD_MS. */
    assert(!s_can2.monitoring && mode() != GW_MODE_BIDIR_ACTIVE);
    assert(GwRing_Push(&s_rev_rx_ring, &old) == 0);
    service_tx(2U + CAR_TX_HOLD_MS - 1U, 2500U);
    assert(!s_can2.monitoring && sent == 0 && GwRing_Count(&s_rev_rx_ring) == 0);
    service_tx(2U + CAR_TX_HOLD_MS, 2600U);
    assert(s_can2.monitoring && sent == 0);
  }

  link_healthy = 1;
  receive(GW_MODE_BIDIR_ACTIVE, 0);
  service_tx(300U, 3000U);
  assert(GwRing_Push(&s_rev_rx_ring, &old) == 0);
  service_tx(400U, 4000U);
  assert(sent == (recovered ? 2U : 1U) && sent_tag == 0 && !s_can2.monitoring);
}
