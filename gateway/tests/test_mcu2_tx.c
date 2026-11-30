/* Exercise the actual collector TX pass with simulated CAN FIFO and SPI completion. */
#define main collector_main
#include "../firmware/mcu2_collector/main.c"
#undef main

#include <assert.h>
#include <string.h>

static const char *inject;
static int link_healthy = 1;
static unsigned sent, aborted, direct_tx_n, switches;
static int fifo_busy;
static gw_can_frame_t direct_tx[16];
static uint8_t sent_tag, previous_sent_tag;
static uint32_t map_epoch = 1;
static uint8_t can1_pending;
static uint8_t hw_pending; /* model CAN2 TXBRP for frames already submitted */
static gw_feature_settings_t sim_feat;

static void receive(uint8_t mode, int bad_crc)
{
  uint8_t packet[GW_SPI_XFER_SIZE];
  const uint8_t ports[] = {GW_PORT_CAN1, GW_PORT_CAN2, GW_PORT_CAN3};
  gw_spi_hdr_t h = {.msg_type = GW_SPI_MSG_DATA, .role = GW_ROLE_MCU1, .mode = mode,
    .config_hash = s_spi.mirror_hash, .map_epoch = map_epoch, .aux = GwSpi_PackMap(ports), .tx_time_us = 1000U};
  uint8_t payload[GW_SPI_PAYLOAD_SIZE];
  memset(payload, 0, sizeof(payload));
  payload[0] = 1U;
  size_t plen = 0;
  if (!bad_crc && inject && strcmp(inject, "crc-rev") == 0)
  {
    const gw_can_frame_t fresh = {.id = 0x120, .dlc = 4, .port = GW_PORT_CAN2, .ts_us = 1000U, .data = {42}};
    h.msg_type = GW_SPI_MSG_REV_TX;
    h.count = 1U;
    GwFrame_Encode(payload + GW_SPI_REV_HDR, &fresh);
    plen = GW_SPI_REV_HDR + GW_FRAME_RECORD_SIZE;
  }
  if (sim_feat.enabled_mask || sim_feat.target_c)
  {
    h.flags |= GW_SPI_FLAG_FEAT_SETTINGS;
    gw_put_u16(payload + GW_SPI_FEAT_OFFSET, sim_feat.enabled_mask);
    payload[GW_SPI_FEAT_OFFSET + 2U] = sim_feat.target_c;
    plen = GW_SPI_PAYLOAD_SIZE;
  }
  GwSpi_Encode(packet, &h, payload, plen);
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
int GwCan_Transmit(gw_can_t *c, const gw_can_frame_t *f, uint8_t mode)
{
  if (fifo_busy || c->monitoring || mode != GW_MODE_BIDIR_ACTIVE) return -1;
  if (c->port == GW_PORT_CAN1)
  {
    uint8_t idx = (uint8_t)(direct_tx_n % 3U);
    uint8_t slot = (uint8_t)(1U << idx);
    can1_pending |= slot;
    c->tx_id[idx] = f->id;
    if (f->tlssc_overlay) c->tlssc_slots |= slot;
    else c->tlssc_slots &= (uint8_t)~slot;
  }
  if (direct_tx_n < 16U) direct_tx[direct_tx_n++] = *f;
  return 0;
}
int GwCan_TransmitTimed(gw_can_t *c, const gw_can_frame_t *f, uint8_t mode, uint32_t rx_us)
{
  (void)rx_us;
  return GwCan_Transmit(c, f, mode);
}
uint32_t GwCan_TxAbortMask(gw_can_t *c, uint32_t mask)
{
  if (c->port == GW_PORT_CAN1) can1_pending &= (uint8_t)~mask;
  if (c->port == GW_PORT_CAN2) hw_pending &= (uint8_t)~mask;
  return 0;
}
uint32_t GwCan_TxAbort(gw_can_t *c) { if (c->port == GW_PORT_CAN2) hw_pending = 0; aborted++; return 0; }
uint32_t GwCan_ServiceTxQueue(gw_can_t *c, gw_ring_t *q, gw_tx_watch_t *w, uint8_t mode, uint32_t now_ms,
                             uint32_t now_us, uint32_t stall_ms, uint32_t max_age_us)
{
  (void)w; (void)now_ms; (void)now_us; (void)stall_ms; (void)max_age_us;
  gw_can_frame_t frame;
  while (GwRing_Pop(q, &frame) == 0)
    if (!c->monitoring && mode == GW_MODE_BIDIR_ACTIVE) { sent++; previous_sent_tag = sent_tag; sent_tag = frame.data[0]; }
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
  uint8_t report[40];
  assert(diag(GW_CMD_GET_CAN1_ERRORS, NULL, 0, report) == 2 && report[1] == 0);
  s_can1.first_error[1].valid = 1;
  s_can1.first_error[1].data[18] = 7;
  assert(diag(GW_CMD_GET_CAN1_ERRORS, NULL, 0, report) == 21 && report[1] == 2 && report[20] == 7);
  s_can1.first_error[0].valid = 1;
  assert(diag(GW_CMD_GET_CAN1_ERRORS, NULL, 0, report) == 40 && report[1] == 3 && report[39] == 7);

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
  service_tx(1U);
  assert(!s_can2.monitoring);
  const gw_can_frame_t old = {.id = 0x120, .dlc = 4, .port = GW_PORT_CAN2, .ts_us = 1000U};
  assert(GwRing_Push(&s_txq2, &old) == 0);
  assert(GwRing_Push(&s_rev_rx_ring, &old) == 0);
  aborted = 0;
  inject = argv[1];
  service_tx(2U);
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
    service_tx(2U + CAR_TX_HOLD_MS - 1U);
    assert(!s_can2.monitoring && switches == before && mode() == GW_MODE_BIDIR_ACTIVE);
  }
  if (strcmp(argv[1], "withdraw") == 0) assert(s_can2.monitoring); /* explicit exit: no hold-off */
  if (glitch)
  {
    /* SPI glitch: queues voided and software gate closed now, hardware kept for CAR_TX_HOLD_MS. */
    assert(!s_can2.monitoring && mode() != GW_MODE_BIDIR_ACTIVE);
    assert(GwRing_Push(&s_rev_rx_ring, &old) == 0);
    service_tx(2U + CAR_TX_HOLD_MS - 1U);
    assert(!s_can2.monitoring && sent == 0 && GwRing_Count(&s_rev_rx_ring) == 0);
    service_tx(2U + CAR_TX_HOLD_MS);
    assert(s_can2.monitoring && sent == 0);
  }

  link_healthy = 1;
  receive(GW_MODE_BIDIR_ACTIVE, 0);
  service_tx(300U);
  assert(GwRing_Push(&s_rev_rx_ring, &old) == 0);
  service_tx(400U);
  assert(sent == (recovered ? 2U : 1U) && sent_tag == 0 && !s_can2.monitoring);

  /* Restore frame flushed from MCU2 txq1 / rev_rx_ring on sync loss must increment GW_RS_BLOCKED. */
  const gw_can_frame_t restore_f = {.id = GW_T2CAN_DAS_CONFIG_ID, .dlc = 6, .port = GW_PORT_CAN1, .ts_us = 4000U};
  uint32_t rs_blk0 = gw_restore_counts[GW_RS_BLOCKED];
  assert(GwRing_Push(&s_txq1, &restore_f) == 0);
  assert(GwRing_Push(&s_rev_rx_ring, &restore_f) == 0);
  link_healthy = 0;
  service_tx(500U);
  assert(gw_restore_counts[GW_RS_BLOCKED] - rs_blk0 == 2U);

  /* MCU2 local direct TX for all MCU2-attached T2CAN frames (zero MCU1 round-trip). */
  GwRing_Init(&s_can1_ring, s_can1_store, GW_CAN_RING_SLOTS);
  GwRing_Init(&s_can2_ring, s_can2_store, GW_CAN_RING_SLOTS);
  GwRing_Init(&s_spi_ring, s_spi_store, GW_SPI_RING_SLOTS);
  s_spi.tx_ring = &s_spi_ring;
  s_spi.mirror.rule_count = 5U;
  s_spi.mirror.rules[0] = (gw_rule_t){.dir = GW_RULE_REVERSE, .src = GW_PORT_C3, .dst = GW_LOGICAL_BUS_1,
                                      .can_id = GW_FEAT_ID_DAS_CTRL, .dlc = 8};
  s_spi.mirror.rules[1] = (gw_rule_t){.dir = GW_RULE_REVERSE, .src = GW_PORT_C3, .dst = GW_LOGICAL_BUS_1,
                                      .can_id = GW_FEAT_ID_DAS_CONFIG, .dlc = 6};
  s_spi.mirror.rules[2] = (gw_rule_t){.dir = GW_RULE_REVERSE, .src = GW_PORT_C3, .dst = GW_LOGICAL_BUS_2,
                                      .can_id = GW_FEAT_ID_SERVICE_REQ, .dlc = 8};
  s_spi.mirror.rules[3] = (gw_rule_t){.dir = GW_RULE_REVERSE, .src = GW_PORT_C3, .dst = GW_LOGICAL_BUS_2,
                                      .can_id = GW_FEAT_ID_PREHEAT_HW4, .dlc = 8};
  s_spi.mirror.rules[4] = (gw_rule_t){.dir = GW_RULE_REVERSE, .src = GW_PORT_C3, .dst = GW_LOGICAL_BUS_2,
                                      .can_id = GW_FEAT_ID_PREHEAT_STD, .dlc = 8};
  sim_feat = (gw_feature_settings_t){
    .enabled_mask = GW_FEAT_BIT_TLSSC | GW_FEAT_BIT_FSD | GW_FEAT_BIT_RESTORE |
                    GW_FEAT_BIT_HEAT | GW_FEAT_BIT_SERVICE | GW_FEAT_BIT_R79 | GW_FEAT_BIT_SUMMON_FORCE0,
    .target_c = 40
  };
  link_healthy = 1;
  receive(GW_MODE_BIDIR_ACTIVE, 0);
  reset_local_features();
  service_tx(20000U);
  assert(!s_can1.monitoring && !s_can2.monitoring);
  assert(direct_tx_n == 1U && direct_tx[0].port == GW_PORT_CAN2 && direct_tx[0].id == GW_FEAT_ID_SERVICE_REQ &&
         direct_tx[0].data[5] == 0x80U);
  s_can2.service_tx.confirmed = direct_tx[0].service_marker;
  s_latched_feat.enabled_mask &= ~GW_FEAT_BIT_SERVICE;
  local_car_tick(20001U, 1000U);
  assert(direct_tx_n == 2 && direct_tx[1].data[5] == 0);
  local_car_tick(20250U, 1000U);
  assert(direct_tx_n == 2);
  local_car_tick(20251U, 1000U);
  assert(direct_tx_n == 3 && direct_tx[2].service_marker == direct_tx[1].service_marker);
  s_can2.service_tx.confirmed = direct_tx[2].service_marker;
  local_car_tick(20501U, 1000U);
  assert(direct_tx_n == 3);
  s_latched_feat = sim_feat;
  local_car_tick(20502U, 1000U);
  assert(direct_tx_n == 4 && direct_tx[3].data[5] == 0x80U);
  s_can2.service_tx.confirmed = direct_tx[3].service_marker;
  direct_tx_n = 0U;
  /* Identical DAS_control IDs are present on more than one physical bus. */
  gw_can_frame_t cruise = {.port = GW_PORT_CAN2, .id = GW_FEAT_ID_ACC_STATUS, .dlc = 8,
                           .ts_us = 1000U, .data = {0, 0x40}};
  local_car_rx(&cruise, 20000U, 1000U);
  assert(!s_feat_state.acc_active);
  cruise.port = GW_PORT_CAN1;
  local_car_rx(&cruise, 20000U, GW_REV_MAX_AGE_US + 1001U);
  assert(!s_feat_state.acc_active);
  local_car_rx(&cruise, 20000U, 1000U);
  assert(s_feat_state.acc_active);
  cruise.data[1] = 0;
  local_car_rx(&cruise, 20000U, 1000U);
  assert(!s_feat_state.acc_active);
  const gw_can_frame_t c1_in[] = {
    {.port = GW_PORT_CAN1, .id = 0x399U, .dlc = 8, .ts_us = 1000U, .data = {3}},
    {.port = GW_PORT_CAN1, .id = GW_FEAT_ID_DAS_CTRL, .dlc = 8, .ts_us = 1000U, .data = {0}},
    {.port = GW_PORT_CAN1, .id = GW_FEAT_ID_DAS_CTRL, .dlc = 8, .ts_us = 1000U, .data = {1, 0, 0x0C, 0, 0, 0, 0, 0}},
    {.port = GW_PORT_CAN1, .id = GW_FEAT_ID_DAS_CONFIG, .dlc = 6, .ts_us = 1000U, .data = {0xC0}},
  };
  for (unsigned i = 0; i < 4U; i++) assert(GwRing_Push(&s_can1_ring, &c1_in[i]) == 0);
  drain(&s_can1_ring, 20000U);
  /* MCU1 receives the original telemetry. Local TX must not modify the SPI copy. */
  gw_can_frame_t observed;
  assert(GwRing_Pop(&s_spi_ring, &observed) == 0 && observed.id == c1_in[1].id);
  assert(memcmp(observed.data, c1_in[1].data, sizeof(observed.data)) == 0);
  assert(GwRing_Pop(&s_spi_ring, &observed) == 0 && observed.id == c1_in[3].id);
  assert(memcmp(observed.data, c1_in[3].data, sizeof(observed.data)) == 0);
  assert(GwRing_Count(&s_spi_ring) == 0U);
  assert(direct_tx_n == 3U);
  assert(direct_tx[0].port == GW_PORT_CAN1 && direct_tx[0].id == GW_FEAT_ID_DAS_CTRL &&
         direct_tx[0].data[4] == GW_FEAT_TLSSC_MASK && direct_tx[0].data[5] == GW_FEAT_FSD_MUX0_MASK);
  assert(direct_tx[1].port == GW_PORT_CAN1 && direct_tx[1].id == GW_FEAT_ID_DAS_CTRL &&
         direct_tx[1].data[0] == 1U && direct_tx[1].data[2] == 0x00U && direct_tx[1].data[5] == GW_FEAT_HARDCORE_SUMMON_MASK);
  assert(direct_tx[2].port == GW_PORT_CAN1 && direct_tx[2].id == GW_FEAT_ID_DAS_CONFIG && direct_tx[2].data[0] == 0xDBU);

  /* ACC cancels with AP in standby, while the mixed queue is waiting for hardware. */
  gw_can_frame_t standby = c1_in[0];
  standby.data[0] = 2U;
  local_car_rx(&standby, 20000U, 1000U);
  cruise.data[1] = 4U << 4;
  local_car_rx(&cruise, 20000U, 1000U);
  fifo_busy = 1;
  local_car_rx(&c1_in[1], 20000U, 1000U);
  gw_can_frame_t unrelated = old;
  unrelated.port = GW_PORT_CAN1;
  unrelated.data[0] = 73U;
  assert(!GwRing_Push(&s_txq1, &unrelated));
  fifo_busy = 0; /* a hardware slot opens while older frames are waiting */
  unsigned direct_before = direct_tx_n;
  local_car_rx(&c1_in[2], 20000U, 1000U); /* same ID, different mux */
  assert(direct_tx_n == direct_before);
  assert(GwRing_Count(&s_txq1) == 3U);
  cruise.data[1] = 0U;
  local_car_rx(&cruise, 20001U, 1000U);
  assert(!s_feat_state.ap_active && !s_feat_state.acc_active);
  fifo_busy = 0;
  unsigned before_cancel = sent;
  service_tx(20001U);
  assert(sent == before_cancel + 2U && previous_sent_tag == 73U && sent_tag == 1U);

  /* Hardware submission: only the slot with bits asserted by TLSSC is revoked.
   * A stock assertion plus another feature in mux0 must survive. */
  cruise.data[1] = 4U << 4;
  local_car_rx(&cruise, 20002U, 1000U);
  can1_pending = 0;
  direct_tx_n = 0;
  local_car_rx(&c1_in[1], 20002U, 1000U);
  gw_can_frame_t stock_asserted = c1_in[1];
  stock_asserted.data[4] = GW_FEAT_TLSSC_MASK;
  local_car_rx(&stock_asserted, 20002U, 1000U);
  local_car_rx(&c1_in[2], 20002U, 1000U);
  assert(can1_pending == 7U && direct_tx[0].tlssc_overlay &&
         !direct_tx[1].tlssc_overlay && !direct_tx[2].tlssc_overlay);
  service_tx(20002U + GW_FEAT_ACC_FRESH_MS + 1U);
  assert(!s_feat_state.acc_active && can1_pending == 6U);

  const gw_can_frame_t c2_in[] = {
    {.port = GW_PORT_CAN2, .id = 0x212U, .dlc = 8, .ts_us = 1000U, .data = {8}},
    {.port = GW_PORT_CAN2, .id = 0x332U, .dlc = 6, .ts_us = 1000U, .data = {0, 0, 0, 0, 122}},
  };
  for (unsigned i = 0; i < 2U; i++) assert(GwRing_Push(&s_can2_ring, &c2_in[i]) == 0);
  drain(&s_can2_ring, 20000U);
  direct_tx_n = 0U;
  service_tx(20100U);
  assert(direct_tx_n == 1U && direct_tx[0].port == GW_PORT_CAN2 && direct_tx[0].id == GW_FEAT_ID_PREHEAT_HW4 &&
         direct_tx[0].data[0] == 0xAFU);

  /* With CAN2 backlogged, a revoke behind the first burst must still veto a due request. */
  direct_tx_n = 0;
  for (unsigned i = 0; i < DRAIN_BURST; i++) assert(!GwRing_Push(&s_can2_ring, &old));
  gw_can_frame_t revoke = c2_in[0];
  revoke.data[0] = 0;
  assert(!GwRing_Push(&s_can2_ring, &revoke));
  s_preheat_ms = 0;
  service_tx(20101U);
  assert(!direct_tx_n && GwRing_Count(&s_can2_ring) == 1);
  service_tx(20102U);
  assert(direct_tx_n == 0 && !s_feat_state.bms_permitted);

  /* If the hardware FIFO is busy, a later revoke cancels the pending heat request. */
  fifo_busy = 1;
  assert(!GwRing_Push(&s_can2_ring, &c2_in[0]));
  service_tx(20103U);
  assert(GwRing_Count(&s_txq2) == 0U);
  assert(!GwRing_Push(&s_can2_ring, &revoke));
  fifo_busy = 0;
  service_tx(20104U);
  assert(!direct_tx_n && !s_feat_state.bms_permitted);

  /* A queued local frame must not survive OFF/ON between service passes. C3 frames keep FIFO order. */
  fifo_busy = 1;
  assert(!GwRing_Push(&s_can1_ring, &c1_in[3]));
  drain(&s_can1_ring, 20102U);
  assert(GwRing_Count(&s_txq1) == 1U);
  gw_can_frame_t c3 = old;
  c3.port = GW_PORT_CAN1;
  for (unsigned i = 0; i < 2; i++) { c3.data[0] = (uint8_t)(80+i); assert(!GwRing_Push(&s_txq1, &c3)); }
  sim_feat.enabled_mask &= ~GW_FEAT_BIT_RESTORE;
  receive(GW_MODE_BIDIR_ACTIVE, 0);
  sim_feat.enabled_mask |= GW_FEAT_BIT_RESTORE;
  receive(GW_MODE_BIDIR_ACTIVE, 0);
  fifo_busy = 0;
  unsigned prev_sent = sent;
  service_tx(20105U);
  assert(sent == prev_sent + 2 && previous_sent_tag == 80 && sent_tag == 81);

  /* An explicit withdrawal is authoritative even if a bad packet follows before service. */
  hw_pending = 1;
  receive(GW_MODE_SAFE_LISTEN, 0);
  receive(GW_MODE_BIDIR_ACTIVE, 1);
  service_tx(20105U);
  assert(!local_feat_ok() && !hw_pending && s_can1.monitoring && s_can2.monitoring);
  receive(GW_MODE_BIDIR_ACTIVE, 0);
  service_tx(20105U);
  assert(local_feat_ok());
  hw_pending = 1;
  map_epoch++;
  receive(GW_MODE_BIDIR_ACTIVE, 0);
  service_tx(20105U);
  assert(local_feat_ok() && !hw_pending);
  sim_feat.enabled_mask &= ~GW_FEAT_BIT_SERVICE;
  s_can2.tx_id[1] = GW_FEAT_ID_SERVICE_REQ;
  s_can2.tx_id[2] = old.id;
  hw_pending = 6U;
  receive(GW_MODE_BIDIR_ACTIVE, 0);
  service_tx(20105U);
  assert(hw_pending == 4U && !(s_latched_feat.enabled_mask & GW_FEAT_BIT_SERVICE));
  /* One pending remote and one local request in different hardware slots on CAN2. */
  s_can2.tx_id[1] = GW_FEAT_ID_SERVICE_REQ;
  s_can2.tx_id[2] = old.id;
  hw_pending = 6U;

  /* Once the initial line map is confirmed, local car-side T2CAN TX stays latched across SPI dropouts,
   * while config change or local bus-off revokes the latch immediately. */
  link_healthy = 0;
  s_peer_online = 0;
  GwSpiSlave_TransportError(&s_spi);
  direct_tx_n = 0;
  assert(!GwRing_Push(&s_can1_ring, &c1_in[3]));
  assert(!GwRing_Push(&s_can1_ring, &c1_in[2]));
  service_tx(20106U);
  assert(!s_can1.monitoring && !s_can2.monitoring);
  assert(direct_tx_n == 2U && direct_tx[0].id == GW_FEAT_ID_DAS_CONFIG && direct_tx[0].data[0] == 0xDBU &&
         direct_tx[1].id == GW_FEAT_ID_DAS_CTRL && direct_tx[1].data[5] == GW_FEAT_HARDCORE_SUMMON_MASK);
  assert(hw_pending == 2U);
  /* Local bus-off revokes the latch and refuses further TX. */
  s_can1.bus_off = 1U;
  direct_tx_n = 0;
  assert(!GwRing_Push(&s_can1_ring, &c1_in[3]));
  service_tx(20107U);
  assert(direct_tx_n == 0U && s_can1.monitoring && s_can2.monitoring);
  /* Bus-off recovery re-arms anti-reboot backfill; native DAS config arrival aborts pending backfill slot. */
  s_can1.bus_off = 0U;
  link_healthy = 1;
  s_peer_online = 1;
  can1_pending = 0U;
  direct_tx_n = 0U;
  sim_feat.enabled_mask = GW_FEAT_BIT_RESTORE;
  receive(GW_MODE_BIDIR_ACTIVE, 0);
  service_tx(20200U);
  /* Service exit may also be emitted on CAN2; verify CAN1 backfill specifically. */
  unsigned restore_idx = 0U;
  while (restore_idx < direct_tx_n && direct_tx[restore_idx].id != GW_FEAT_ID_DAS_CONFIG) restore_idx++;
  assert(restore_idx < direct_tx_n && direct_tx[restore_idx].port == GW_PORT_CAN1 &&
         direct_tx[restore_idx].data[0] == 0xDBU && can1_pending == 1U && s_restore.phase == GW_RESTORE_BACKFILL);
  s_can2.service_tx.confirmed = s_can2.service_tx.requested;
  direct_tx_n = 0U;
  /* Native frame already patched (unchanged): aborts pending backfill hardware slot and backs off at once. */
  gw_can_frame_t native_ok = c1_in[3];
  native_ok.data[0] = 0xDBU;
  assert(!GwRing_Push(&s_can1_ring, &native_ok));
  service_tx(20300U);
  assert(can1_pending == 0U && direct_tx_n == 0U && s_restore.phase == GW_RESTORE_QUIET_WAIT);
  /* Silence <= 15 s stays quiet; > 15 s opens a 10 Hz backfill window capped at 600 frames. */
  service_tx(20300U + GW_FEAT_RESTORE_SILENCE_MS);
  assert(direct_tx_n == 0U);
  service_tx(20300U + GW_FEAT_RESTORE_SILENCE_MS + 1U);
  assert(direct_tx_n == 1U && direct_tx[0].id == GW_FEAT_ID_DAS_CONFIG && direct_tx[0].data[0] == 0xDBU);

  /* The offline CAN4 template still receives its explicitly forwarded non-telemetry mux. */
  s_spi.mirror.flags = GW_CFG_FLAG_BENCH_CAN4;
  s_spi.mirror.rules[0] = (gw_rule_t){.dir=GW_RULE_FORWARD,.src=GW_LOGICAL_BUS_1,.dst=GW_PORT_C3,
                                    .can_id=GW_FEAT_ID_DAS_CTRL,.dlc=8};
  s_spi.mirror_hash++;
  receive(GW_MODE_FORWARD_ACTIVE, 0);
  while (!GwRing_Pop(&s_spi_ring, &observed)) {}
  assert(!GwRing_Push(&s_can1_ring, &c1_in[2]));
  drain(&s_can1_ring, 20108U);
  assert(!GwRing_Pop(&s_spi_ring, &observed) && observed.data[0] == 1);

}
