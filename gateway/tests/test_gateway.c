/* Native unit + dual-MCU simulation tests for gateway/protocol.
 * gcc -std=gnu11 -Wall -Wextra -Werror -fsanitize=address,undefined -Igateway/protocol
 *     gateway/tests/test_gateway.c gateway/protocol/gw_*.c -o gateway/build/test_gateway */
#include "gw_config.h"
#include "gw_crc.h"
#include "gw_flash_store.h"
#include "gw_line_id.h"
#include "gw_ring.h"
#include "gw_spi_proto.h"
#include "gw_types.h"
#include "gw_usb_proto.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_checks, g_failures;
#define CHECK(c) do { g_checks++; if (!(c)) { g_failures++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_EQ(a, b) do { long long _a = (long long)(a), _b = (long long)(b); g_checks++; \
  if (_a != _b) { g_failures++; printf("FAIL %s:%d: %s == %s (%lld != %lld)\n", __FILE__, __LINE__, #a, #b, _a, _b); } } while (0)

static gw_can_frame_t mkframe(uint8_t port, uint32_t id, uint8_t dlc, uint8_t flags, uint32_t ts)
{
  gw_can_frame_t f;
  memset(&f, 0, sizeof(f));
  f.port = port; f.id = id; f.dlc = dlc; f.flags = flags; f.ts_us = ts;
  for (unsigned i = 0; i < 8; i++) f.data[i] = (uint8_t)(id + i + ts);
  return f;
}

/* ------------------------------------------------------------------ CRC / types */
static void test_crc_and_types(void)
{
  const uint8_t check[] = "123456789";
  CHECK_EQ(GwCrc8(check, 9), 0xF4);
  CHECK_EQ(GwCrc16(check, 9), 0x29B1);
  CHECK_EQ(GwCrc32(check, 9), 0xCBF43926UL);

  char sn[13];
  GwSerial_Format(0x10000000UL, 0x4B4B1234UL, 0x106C387FUL, sn);
  CHECK(strcmp(sn, "206C387F4B4B") == 0);
  GwSerial_Format(0x00000000UL, 0x4D4DFFFFUL, 0x2077308FUL, sn);
  CHECK(strcmp(sn, "2077308F4D4D") == 0);

  uint8_t rec[GW_FRAME_RECORD_SIZE];
  gw_can_frame_t a = mkframe(GW_PORT_CAN3, 0x1ABCDEF0UL & 0x1FFFFFFFUL, 8, GW_FRAME_FLAG_EXT, 123456), b;
  GwFrame_Encode(rec, &a);
  CHECK_EQ(GwFrame_Decode(rec, &b), 0);
  CHECK(b.id == a.id && b.flags == a.flags && b.port == a.port && b.dlc == 8 && b.ts_us == 123456 &&
        memcmp(a.data, b.data, 8) == 0);
  a = mkframe(GW_PORT_CAN2, 0x7FF, 0, GW_FRAME_FLAG_RTR, 1);
  GwFrame_Encode(rec, &a);
  CHECK_EQ(GwFrame_Decode(rec, &b), 0);
  CHECK(b.flags == GW_FRAME_FLAG_RTR && b.id == 0x7FF);
  rec[9] = 16; /* DLC > 15 */
  CHECK_EQ(GwFrame_Decode(rec, &b), -1);
  rec[9] = 8; rec[8] = 7; /* bad port */
  CHECK_EQ(GwFrame_Decode(rec, &b), -1);
}

/* ------------------------------------------------------------------ rings */
static void test_ring(void)
{
  static gw_can_frame_t store[GW_CAN_RING_SLOTS], usb_store[GW_USB_RING_SLOTS];
  gw_ring_t r, u;
  gw_can_frame_t f, g;
  CHECK_EQ(GwRing_Init(&r, store, 100), -1);
  CHECK_EQ(GwRing_Init(&r, store, GW_CAN_RING_SLOTS), 0);
  CHECK_EQ(GwRing_Init(&u, usb_store, GW_USB_RING_SLOTS), 0);
  CHECK_EQ(GwRing_Free(&u), 512);
  CHECK_EQ(GwRing_Pop(&r, &g), -1);
  for (uint32_t i = 0; i < GW_CAN_RING_SLOTS; i++) { f = mkframe(2, i, 8, 0, i); CHECK_EQ(GwRing_Push(&r, &f), 0); }
  f = mkframe(2, 999, 8, 0, 0);
  CHECK_EQ(GwRing_Push(&r, &f), -1);
  CHECK_EQ(r.drops, 1);
  CHECK_EQ(GwRing_Count(&r), 256);
  for (uint32_t i = 0; i < GW_CAN_RING_SLOTS; i++) { CHECK_EQ(GwRing_Pop(&r, &g), 0); CHECK_EQ(g.id, i); }
  CHECK_EQ(GwRing_Count(&r), 0);
  /* free-running index wrap-around */
  r.head = r.tail = 0xFFFFFFF0UL;
  for (uint32_t i = 0; i < 40; i++) { f = mkframe(3, i, 1, 0, i); CHECK_EQ(GwRing_Push(&r, &f), 0); }
  CHECK_EQ(GwRing_Count(&r), 40);
  for (uint32_t i = 0; i < 40; i++) { CHECK_EQ(GwRing_Pop(&r, &g), 0); CHECK_EQ(g.id, i); }
}

/* ------------------------------------------------------------------ config helpers */
static gw_config_t base_config(void)
{
  gw_config_t c;
  memset(&c, 0, sizeof(c));
  c.revision = 7;
  c.fp_count = 3;
  c.fps[0] = (gw_fingerprint_t){GW_LOGICAL_BUS_1, 8, 0x101};
  c.fps[1] = (gw_fingerprint_t){GW_LOGICAL_BUS_2, 8, 0x202};
  c.fps[2] = (gw_fingerprint_t){GW_LOGICAL_BUS_3, 4, 0x303};
  c.rule_count = 3;
  c.rules[0] = (gw_rule_t){GW_RULE_FORWARD, GW_LOGICAL_BUS_1, GW_PORT_CAN1, 0, 0x120};
  c.rules[1] = (gw_rule_t){GW_RULE_FORWARD, GW_LOGICAL_BUS_2, GW_PORT_CAN1, 8, 0x121};
  c.rules[2] = (gw_rule_t){GW_RULE_REVERSE, GW_PORT_CAN1, GW_LOGICAL_BUS_3, 8, 0x500};
  return c;
}

static void test_config(void)
{
  static uint8_t img[GW_CFG_IMAGE_SIZE], img2[GW_CFG_IMAGE_SIZE];
  static gw_config_t parsed;
  gw_config_t c = base_config();
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_OK);
  uint32_t h1 = GwConfig_Serialize(&c, img);
  CHECK_EQ(GwConfig_Serialize(&c, img2), h1);
  CHECK(memcmp(img, img2, sizeof(img)) == 0);
  CHECK_EQ(GwConfig_ImageHash(img), h1);
  CHECK_EQ(h1, 0x6ADE1448UL); /* golden value shared with test_host_tools.py (Python encoder) */
  CHECK_EQ(GwConfig_Parse(img, sizeof(img), &parsed), GW_CFG_OK);
  CHECK(parsed.rule_count == 3 && parsed.fp_count == 3 && parsed.rules[2].can_id == 0x500 && parsed.revision == 7);
  c.revision = 8;
  CHECK(GwConfig_Serialize(&c, img2) != h1);

  /* image-level rejections */
  CHECK_EQ(GwConfig_Parse(img, sizeof(img) - 1, &parsed), GW_CFG_E_LEN);
  memcpy(img2, img, sizeof(img)); img2[0] ^= 1;
  CHECK_EQ(GwConfig_Parse(img2, sizeof(img2), &parsed), GW_CFG_E_MAGIC);
  memcpy(img2, img, sizeof(img)); img2[500] ^= 1;
  CHECK_EQ(GwConfig_Parse(img2, sizeof(img2), &parsed), GW_CFG_E_CRC);
  memcpy(img2, img, sizeof(img)); img2[20 + 50 * 8] = 1; /* garbage in unused rule slot */
  gw_put_u32(img2 + 980, GwCrc32(img2, 980));
  CHECK_EQ(GwConfig_Parse(img2, sizeof(img2), &parsed), GW_CFG_E_RESERVED);

  /* static validator */
#define REJECT(code, ...) do { gw_config_t x = base_config(); __VA_ARGS__; CHECK_EQ(GwConfig_Validate(&x), code); } while (0)
  REJECT(GW_CFG_E_FWD_CONFLICT, x.rules[3] = (gw_rule_t){GW_RULE_FORWARD, GW_LOGICAL_BUS_3, GW_PORT_CAN1, 0, 0x120}; x.rule_count = 4);
  REJECT(GW_CFG_E_FWD_CONFLICT, x.rules[3] = (gw_rule_t){GW_RULE_FORWARD, GW_LOGICAL_BUS_1, GW_PORT_CAN1, 8, 0x120}; x.rule_count = 4);
  REJECT(GW_CFG_E_REV_MULTI_EXIT, x.rules[3] = (gw_rule_t){GW_RULE_REVERSE, GW_PORT_CAN1, GW_LOGICAL_BUS_1, 8, 0x500}; x.rule_count = 4);
  REJECT(GW_CFG_E_LOOP, x.rules[3] = (gw_rule_t){GW_RULE_REVERSE, GW_PORT_CAN1, GW_LOGICAL_BUS_1, 8, 0x120}; x.rule_count = 4);
  REJECT(GW_CFG_E_RULE_DLC, x.rules[2].dlc = 0);
  REJECT(GW_CFG_E_RULE_DLC, x.rules[2].dlc = 9);
  REJECT(GW_CFG_E_RULE_DLC, x.rules[0].dlc = 9);
  REJECT(GW_CFG_E_RULE_BUS, x.rules[0].src = GW_PORT_CAN2); /* physical car ports are not rule endpoints */
  REJECT(GW_CFG_E_RULE_BUS, x.rules[0].dst = GW_LOGICAL_BUS_2);
  REJECT(GW_CFG_E_RULE_BUS, x.rules[2].dst = 0x14);
  REJECT(GW_CFG_E_RULE_DIR, x.rules[0].dir = 3);
  REJECT(GW_CFG_E_RULE_ID, x.rules[0].can_id = 0x800);
  REJECT(GW_CFG_E_COUNT, x.rule_count = 97);
  REJECT(GW_CFG_E_FP_DLC, x.fps[0].dlc = 0);
  REJECT(GW_CFG_E_FP_BUS, x.fps[0].logical_bus = GW_PORT_CAN2);
  REJECT(GW_CFG_E_FP_CONFLICT, x.fps[1].can_id = 0x101);
  REJECT(GW_CFG_E_FP_ID, x.fps[0].can_id = 0x1000);
  REJECT(GW_CFG_E_PORT_MAP, x.expected_port_map[0] = GW_PORT_CAN1);
  REJECT(GW_CFG_E_PORT_MAP, (x.expected_port_map[0] = GW_PORT_CAN2, x.expected_port_map[1] = GW_PORT_CAN2));
  REJECT(GW_CFG_E_RESERVED, x.flags = 1);

  /* staged session */
  gw_cfg_session_t s;
  memset(&s, 0, sizeof(s));
  CHECK_EQ(GwCfgSession_Begin(&s, 100), GW_CFG_E_LEN);
  CHECK_EQ(GwCfgSession_Begin(&s, GW_CFG_IMAGE_SIZE), GW_CFG_OK);
  CHECK_EQ(GwCfgSession_Write(&s, 256, img, 256), GW_CFG_E_LEN); /* out of order */
  for (uint16_t off = 0; off < GW_CFG_IMAGE_SIZE; off = (uint16_t)(off + 256))
  {
    uint16_t n = (uint16_t)(GW_CFG_IMAGE_SIZE - off < 256 ? GW_CFG_IMAGE_SIZE - off : 256);
    CHECK_EQ(GwCfgSession_Write(&s, off, img + off, n), GW_CFG_OK);
  }
  CHECK_EQ(GwCfgSession_Commit(&s, &parsed), GW_CFG_OK);
  CHECK_EQ(GwCfgSession_Commit(&s, &parsed), GW_CFG_E_LEN); /* session consumed */

  /* Phase 1 TX gate: no port, no mode */
  for (uint8_t mode = 0; mode < 4; mode++)
    for (uint8_t port = 0; port <= 5; port++) CHECK_EQ(GwTxGate_Allowed(1, mode, port), 0);
  CHECK_EQ(GwTxGate_Allowed(2, GW_MODE_SAFE_LISTEN, GW_PORT_CAN2), 0);
  CHECK_EQ(GwTxGate_Allowed(2, GW_MODE_SAFE_UNCONFIGURED, GW_PORT_CAN1), 0);
}

/* ------------------------------------------------------------------ line id */
static void feed_fp(gw_line_id_t *li, uint8_t port, const gw_fingerprint_t *fp, int times)
{
  for (int i = 0; i < times; i++)
  {
    gw_can_frame_t f = mkframe(port, fp->can_id, fp->dlc, 0, (uint32_t)i);
    GwLineId_Observe(li, &f);
  }
}

static void test_line_id(void)
{
  static gw_line_id_t li;
  gw_config_t c = base_config();
  static const uint8_t perms[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};

  for (unsigned p = 0; p < 6; p++)
  {
    GwLineId_Init(&li, &c, 1000);
    for (unsigned port = 0; port < 3; port++) feed_fp(&li, (uint8_t)(GW_PORT_CAN2 + port), &c.fps[perms[p][port]], 3);
    CHECK_EQ(GwLineId_Tick(&li, 1000 + 1999), GW_LINE_PENDING);
    CHECK_EQ(GwLineId_Tick(&li, 1000 + 2007), GW_LINE_IDENTIFIED); /* skipped exact 2000 ms tick */
    for (unsigned port = 0; port < 3; port++) CHECK_EQ(li.port_of_bus[perms[p][port]], GW_PORT_CAN2 + port);
  }

  /* 32-bit millisecond wrap-around */
  GwLineId_Init(&li, &c, 0xFFFFFF00UL);
  for (unsigned port = 0; port < 3; port++) feed_fp(&li, (uint8_t)(GW_PORT_CAN2 + port), &c.fps[port], 1);
  CHECK_EQ(GwLineId_Tick(&li, 0x00000500UL), GW_LINE_PENDING);  /* 1536 ms */
  CHECK_EQ(GwLineId_Tick(&li, 0x00000800UL), GW_LINE_IDENTIFIED); /* 2304 ms */

  /* ext / rtr / dlc 0 / dlc > 8 / wrong dlc / CAN1 never count */
  GwLineId_Init(&li, &c, 0);
  gw_can_frame_t f = mkframe(GW_PORT_CAN2, 0x101, 8, GW_FRAME_FLAG_EXT, 0); GwLineId_Observe(&li, &f);
  f = mkframe(GW_PORT_CAN2, 0x101, 8, GW_FRAME_FLAG_RTR, 0); GwLineId_Observe(&li, &f);
  f = mkframe(GW_PORT_CAN2, 0x101, 0, 0, 0); GwLineId_Observe(&li, &f);
  f = mkframe(GW_PORT_CAN2, 0x101, 9, 0, 0); GwLineId_Observe(&li, &f);
  f = mkframe(GW_PORT_CAN2, 0x101, 7, 0, 0); GwLineId_Observe(&li, &f);
  f = mkframe(GW_PORT_CAN1, 0x101, 8, 0, 0); GwLineId_Observe(&li, &f);
  CHECK_EQ(li.ignored, 5);
  feed_fp(&li, GW_PORT_CAN3, &c.fps[1], 1);
  feed_fp(&li, GW_PORT_CAN4, &c.fps[2], 1);
  CHECK_EQ(GwLineId_Tick(&li, 2500), GW_LINE_INCOMPLETE);

  /* cross-bus hit on one port -> AMBIGUOUS */
  GwLineId_Init(&li, &c, 0);
  feed_fp(&li, GW_PORT_CAN2, &c.fps[0], 10);
  feed_fp(&li, GW_PORT_CAN2, &c.fps[1], 1);
  feed_fp(&li, GW_PORT_CAN3, &c.fps[1], 1);
  feed_fp(&li, GW_PORT_CAN4, &c.fps[2], 1);
  CHECK_EQ(GwLineId_Tick(&li, 2000), GW_LINE_AMBIGUOUS);
  CHECK_EQ(li.port_of_bus[0], 0);

  /* two ports claim the same logical bus -> AMBIGUOUS (no bijection) */
  GwLineId_Init(&li, &c, 0);
  feed_fp(&li, GW_PORT_CAN2, &c.fps[0], 1);
  feed_fp(&li, GW_PORT_CAN3, &c.fps[0], 1);
  feed_fp(&li, GW_PORT_CAN4, &c.fps[2], 1);
  CHECK_EQ(GwLineId_Tick(&li, 5000), GW_LINE_AMBIGUOUS);
  /* latched: further frames and ticks do not change the fail-closed result */
  feed_fp(&li, GW_PORT_CAN3, &c.fps[1], 5);
  CHECK_EQ(GwLineId_Tick(&li, 9000), GW_LINE_AMBIGUOUS);

  /* expected_port_map mismatch */
  c.expected_port_map[0] = GW_PORT_CAN3;
  GwLineId_Init(&li, &c, 0);
  for (unsigned port = 0; port < 3; port++) feed_fp(&li, (uint8_t)(GW_PORT_CAN2 + port), &c.fps[port], 1);
  CHECK_EQ(GwLineId_Tick(&li, 2000), GW_LINE_MISMATCH);
  c.expected_port_map[0] = GW_PORT_CAN2;
  GwLineId_Init(&li, &c, 0);
  for (unsigned port = 0; port < 3; port++) feed_fp(&li, (uint8_t)(GW_PORT_CAN2 + port), &c.fps[port], 1);
  CHECK_EQ(GwLineId_Tick(&li, 2000), GW_LINE_IDENTIFIED);

  /* empty (default) table never identifies */
  GwLineId_Init(&li, NULL, 0);
  feed_fp(&li, GW_PORT_CAN2, &c.fps[0], 1);
  CHECK_EQ(GwLineId_Tick(&li, 100000), GW_LINE_UNCONFIGURED);
}

/* ------------------------------------------------------------------ SPI dual-MCU simulation */
typedef struct
{
  gw_can_frame_t mcu2_store[GW_CAN_RING_SLOTS], mcu1_store[GW_CAN_RING_SLOTS];
  gw_ring_t mcu2_tx, mcu1_rx;
  gw_spi_slave_t slave;
  gw_spi_master_t master;
  uint8_t m_out[GW_SPI_XFER_SIZE], s_out[GW_SPI_XFER_SIZE], m_in[GW_SPI_XFER_SIZE], s_in[GW_SPI_XFER_SIZE];
} spi_sim_t;

static void sim_init(spi_sim_t *sim)
{
  memset(sim, 0, sizeof(*sim));
  GwRing_Init(&sim->mcu2_tx, sim->mcu2_store, GW_CAN_RING_SLOTS);
  GwRing_Init(&sim->mcu1_rx, sim->mcu1_store, GW_CAN_RING_SLOTS);
  GwSpiSlave_Init(&sim->slave, &sim->mcu2_tx);
  GwSpiMaster_Init(&sim->master);
  GwSpiSlave_Build(&sim->slave, sim->s_out, 0); /* slave pre-arms its first TX buffer */
}

/* One full-duplex 256-byte transfer; corrupt bit flips in either direction. */
static void sim_transfer(spi_sim_t *sim, uint32_t now_us, int corrupt_m2s, int corrupt_s2m)
{
  GwSpiMaster_Build(&sim->master, sim->m_out, now_us);
  memcpy(sim->s_in, sim->m_out, GW_SPI_XFER_SIZE);
  memcpy(sim->m_in, sim->s_out, GW_SPI_XFER_SIZE);
  if (corrupt_m2s) sim->s_in[100] ^= 0x10;
  if (corrupt_s2m) sim->m_in[77] ^= 0x01;
  (void)GwSpiMaster_Receive(&sim->master, sim->m_in, &sim->mcu1_rx);
  GwSpiSlave_Receive(&sim->slave, sim->s_in, now_us + 140);
  GwSpiSlave_Build(&sim->slave, sim->s_out, now_us + 150);
}

static void test_spi(void)
{
  static spi_sim_t sim;
  uint8_t buf[GW_SPI_XFER_SIZE];
  gw_spi_hdr_t h = {0}, d;
  h.msg_type = GW_SPI_MSG_DATA; h.role = GW_ROLE_MCU2; h.seq = 0xBEEF; h.config_hash = 0x12345678; h.count = 0;
  GwSpi_Encode(buf, &h, NULL, 0);
  CHECK_EQ(GwSpi_Decode(buf, &d), GW_SPI_OK);
  CHECK(d.seq == 0xBEEF && d.config_hash == 0x12345678 && d.role == GW_ROLE_MCU2);
  buf[40] ^= 0x80;
  CHECK_EQ(GwSpi_Decode(buf, &d), GW_SPI_E_CRC);
  buf[40] ^= 0x80; buf[0] = 0;
  CHECK_EQ(GwSpi_Decode(buf, &d), GW_SPI_E_MAGIC);
  h.count = 13; GwSpi_Encode(buf, &h, NULL, 0);
  CHECK_EQ(GwSpi_Decode(buf, &d), GW_SPI_E_FORMAT);

  /* 2 s at 4,500 fps (CAN3 + CAN4), 1 kHz transfers, ~1% corrupted transfers in both directions,
   * plus MCU1 consumer stalls (ring back-pressure). Expect: every frame delivered once, in order. */
  sim_init(&sim);
  uint32_t produced = 0, consumed = 0, transfers = 0, order_errors = 0;
  uint32_t next_id[2] = {0, 0};
  for (uint32_t ms = 0; ms < 2000; ms++)
  {
    for (uint32_t k = 0; k < 4U + (ms % 2U); k++) /* 4.5 frames/ms */
    {
      uint8_t port = (uint8_t)(GW_PORT_CAN3 + (produced & 1U));
      gw_can_frame_t f = mkframe(port, next_id[port - GW_PORT_CAN3]++ & 0x7FF, 8, 0, ms * 1000U);
      f.data[0] = (uint8_t)produced; f.data[1] = (uint8_t)(produced >> 8); f.data[2] = (uint8_t)(produced >> 16);
      CHECK_EQ(GwRing_Push(&sim.mcu2_tx, &f), 0);
      produced++;
    }
    sim_transfer(&sim, ms * 1000U, (ms % 97) == 13, (ms % 89) == 7);
    transfers++;
    if (sim.master.slave_health & GW_HEALTH_BACKLOG) { sim_transfer(&sim, ms * 1000U + 300U, 0, 0); transfers++; }
    if (ms % 400 < 300 || ms > 1900) /* consumer stalls 100 ms of every 400 */
    {
      gw_can_frame_t g;
      while (GwRing_Pop(&sim.mcu1_rx, &g) == 0)
      {
        uint32_t n = g.data[0] | ((uint32_t)g.data[1] << 8) | ((uint32_t)g.data[2] << 16);
        if (n != consumed) order_errors++;
        consumed++;
      }
    }
  }
  for (int i = 0; i < 200; i++) /* drain */
  {
    sim_transfer(&sim, 2000000U + (uint32_t)i * 1000U, 0, 0);
    gw_can_frame_t g;
    while (GwRing_Pop(&sim.mcu1_rx, &g) == 0)
    {
      uint32_t n = g.data[0] | ((uint32_t)g.data[1] << 8) | ((uint32_t)g.data[2] << 16);
      if (n != consumed) order_errors++;
      consumed++;
    }
  }
  printf("  spi sim: produced=%u consumed=%u transfers=%u crc_err(m)=%u crc_err(s)=%u dup=%u bp=%u rewinds=%u\n",
         produced, consumed, transfers, sim.master.rx_err, sim.slave.rx_err, sim.master.rx_dup,
         sim.master.rx_backpressure, sim.slave.rewinds);
  CHECK(produced >= 8000); /* >= 4,000 fps sustained for 2 s */
  CHECK_EQ(consumed, produced);
  CHECK_EQ(order_errors, 0);
  CHECK_EQ(sim.mcu2_tx.drops, 0);
  CHECK_EQ(sim.mcu1_rx.drops, 0);
  CHECK(sim.master.rx_err > 0 && sim.slave.rx_err > 0 && sim.master.rx_backpressure > 0);

  /* Peak link capacity: 12 frames per transfer with backlog polling, no errors. */
  sim_init(&sim);
  uint32_t peak = 0;
  for (uint32_t t = 0; t < 1000; t++)
  {
    while (GwRing_Free(&sim.mcu2_tx) > 0) { gw_can_frame_t f = mkframe(3, 0x10, 8, 0, 0); GwRing_Push(&sim.mcu2_tx, &f); }
    sim_transfer(&sim, t * 250U, 0, 0); /* 4 kHz transfers when backlog flag set */
    gw_can_frame_t g;
    while (GwRing_Pop(&sim.mcu1_rx, &g) == 0) peak++;
  }
  printf("  spi peak: %u frames in 250 ms simulated (%u fps)\n", peak, peak * 4U);
  CHECK(peak * 4U >= 40000U);

  /* MCU2 reboot mid-stream: master resyncs, stream resumes. */
  sim_init(&sim);
  for (uint32_t t = 0; t < 50; t++) { gw_can_frame_t f = mkframe(4, t, 8, 0, 0); GwRing_Push(&sim.mcu2_tx, &f); sim_transfer(&sim, t * 1000U, 0, 0); }
  GwSpiSlave_Init(&sim.slave, &sim.mcu2_tx);
  GwSpiSlave_Build(&sim.slave, sim.s_out, 0);
  uint32_t before = sim.master.frames_rx;
  for (uint32_t t = 0; t < 100; t++) { gw_can_frame_t f = mkframe(4, t, 8, 0, 0); GwRing_Push(&sim.mcu2_tx, &f); sim_transfer(&sim, t * 1000U, 0, 0); }
  CHECK(sim.master.frames_rx - before >= 70);

  /* CFG_SYNC MCU1 -> MCU2 with corrupted chunks, then CFG_ACK(config_hash). */
  static uint8_t img[GW_CFG_IMAGE_SIZE];
  gw_config_t c = base_config();
  uint32_t hash = GwConfig_Serialize(&c, img);
  sim_init(&sim);
  sim.master.cfg_image = img;
  sim.master.cfg_hash = hash;
  int synced_at = -1, saw_ack = 0;
  for (int t = 0; t < 40 && synced_at < 0; t++)
  {
    sim_transfer(&sim, (uint32_t)t * 1000U, (t % 3) == 1, 0);
    gw_spi_hdr_t sh;
    if (GwSpi_Decode(sim.s_out, &sh) == GW_SPI_OK && sh.msg_type == GW_SPI_MSG_CFG_ACK && sh.config_hash == hash) saw_ack = 1;
    if (GwSpiMaster_CfgSynced(&sim.master)) synced_at = t;
  }
  CHECK(synced_at > 0);
  CHECK(saw_ack);
  CHECK(sim.slave.mirror_valid && sim.slave.mirror_hash == hash);
  CHECK(memcmp(sim.slave.mirror_image, img, sizeof(img)) == 0);
  /* config change: MCU2 re-syncs to the new hash */
  c.revision = 99;
  hash = GwConfig_Serialize(&c, img);
  sim.master.cfg_hash = hash;
  for (int t = 0; t < 40 && !GwSpiMaster_CfgSynced(&sim.master); t++) sim_transfer(&sim, (uint32_t)t * 1000U, 0, 0);
  CHECK(GwSpiMaster_CfgSynced(&sim.master) && sim.slave.mirror.revision == 99);

  /* mid-sync config supersession: MCU1 switches hash after MCU2 already staged 208 B */
  c.revision = 100;
  uint32_t hash100 = GwConfig_Serialize(&c, img);
  sim.master.cfg_hash = hash100;
  for (int t = 0; t < 4 && !sim.slave.cfg_rx.active; t++) sim_transfer(&sim, (uint32_t)t * 1000U, 0, 0);
  CHECK(sim.slave.cfg_rx.active && sim.slave.cfg_rx.received > 0U && sim.slave.cfg_rx.received < GW_CFG_IMAGE_SIZE);
  c.revision = 101;
  uint32_t hash101 = GwConfig_Serialize(&c, img);
  sim.master.cfg_hash = hash101;
  for (int t = 0; t < 40 && !GwSpiMaster_CfgSynced(&sim.master); t++) sim_transfer(&sim, (uint32_t)t * 1000U, 0, 0);
  CHECK(GwSpiMaster_CfgSynced(&sim.master) && sim.slave.mirror_hash == hash101 && sim.slave.mirror.revision == 101);
}

/* ------------------------------------------------------------------ flash store (mock) */
static uint8_t g_flash[256 * 1024];
static int g_fail_program_after; /* bytes; < 0 = never */
static int g_illegal_access;

static uint8_t *flash_ptr(uint32_t addr) { return &g_flash[addr - GW_FLASH_BASE]; }

static int mock_erase(void *ctx, uint32_t addr)
{
  (void)ctx;
  if (!GwFlash_RangeWritable(addr, GW_FLASH_PAGE_SIZE) || (addr % GW_FLASH_PAGE_SIZE)) { g_illegal_access++; return -1; }
  memset(flash_ptr(addr), 0xFF, GW_FLASH_PAGE_SIZE);
  return 0;
}

static int mock_program(void *ctx, uint32_t addr, const uint8_t *data, uint32_t len)
{
  (void)ctx;
  if (!GwFlash_RangeWritable(addr, len) || (len % 8U)) { g_illegal_access++; return -1; }
  for (uint32_t i = 0; i < len; i += 8)
  {
    if (g_fail_program_after >= 0 && (int)i >= g_fail_program_after) return -1; /* power loss: torn write */
    memcpy(flash_ptr(addr + i), data + i, 8);
  }
  return 0;
}

static int mock_read(void *ctx, uint32_t addr, uint8_t *data, uint32_t len)
{
  (void)ctx;
  if (addr < GW_FLASH_BASE || addr + len > GW_FLASH_END) return -1;
  memcpy(data, flash_ptr(addr), len);
  return 0;
}

static void test_flash_store(void)
{
  static const gw_flash_ops_t ops = {mock_erase, mock_program, mock_read, NULL};
  static gw_flash_store_t st;
  static gw_config_t cfg;
  static uint8_t img[GW_CFG_IMAGE_SIZE], out[GW_CFG_IMAGE_SIZE];

  /* Flash bounds guard */
  CHECK(GwFlash_RangeWritable(0x0801A000UL, 2048));
  CHECK(GwFlash_RangeWritable(0x0801B800UL, 2048));
  CHECK(!GwFlash_RangeWritable(0x0801B800UL, 2049));      /* would touch factory 0x0801C000 */
  CHECK(!GwFlash_RangeWritable(0x0801C000UL, 8));
  CHECK(!GwFlash_RangeWritable(0x08019FF8UL, 8));         /* application */
  CHECK(!GwFlash_RangeWritable(0x08000000UL, 8));
  CHECK(!GwFlash_RangeWritable(0x0801B000UL, 0));
  CHECK(!GwFlash_RangeWritable(0x0801B000UL, 0xFFFFFFFFUL)); /* overflow */
  CHECK(!GwFlash_RangeWritable(0x0803F800UL, 2048));

  memset(g_flash, 0xFF, sizeof(g_flash));
  for (uint32_t i = 0; i < 0x24000; i++) g_flash[0x1C000 + i] = (uint8_t)(i * 31U + 7U); /* factory data */
  uint32_t factory_crc = GwCrc32(&g_flash[0x1C000], 0x24000);
  g_fail_program_after = -1;

  /* both slots erased -> fail closed */
  CHECK_EQ(GwFlashStore_Load(&st, &ops, &cfg, out), GW_STORE_EMPTY);
  CHECK_EQ(st.active_slot, -1);

  gw_config_t c = base_config();
  uint32_t h1 = GwConfig_Serialize(&c, img);
  CHECK_EQ(GwFlashStore_Save(&st, img), GW_STORE_OK);
  CHECK_EQ(st.active_slot, 0);
  CHECK_EQ(GwFlashStore_Load(&st, &ops, &cfg, out), GW_STORE_OK);
  CHECK_EQ(GwConfig_ImageHash(out), h1);
  CHECK_EQ(st.generation, 1);

  c.revision = 2;
  uint32_t h2 = GwConfig_Serialize(&c, img);
  CHECK_EQ(GwFlashStore_Save(&st, img), GW_STORE_OK);
  CHECK_EQ(st.active_slot, 1);
  CHECK_EQ(GwFlashStore_Load(&st, &ops, &cfg, out), GW_STORE_OK);
  CHECK_EQ(GwConfig_ImageHash(out), h2);
  CHECK_EQ(st.generation, 2);

  /* torn write into the inactive slot (A): previous config (B, rev 2) survives */
  c.revision = 3;
  GwConfig_Serialize(&c, img);
  g_fail_program_after = 512;
  CHECK_EQ(GwFlashStore_Save(&st, img), GW_STORE_E_IO);
  g_fail_program_after = -1;
  CHECK_EQ(GwFlashStore_Load(&st, &ops, &cfg, out), GW_STORE_OK);
  CHECK_EQ(GwConfig_ImageHash(out), h2);
  CHECK_EQ(cfg.revision, 2);
  CHECK_EQ(st.active_slot, 1);

  /* torn write that wrote everything except the trailing CRC */
  g_fail_program_after = GW_SLOT_SIZE - 8;
  CHECK(GwFlashStore_Save(&st, img) != GW_STORE_OK);
  g_fail_program_after = -1;
  CHECK_EQ(GwFlashStore_Load(&st, &ops, &cfg, out), GW_STORE_OK);
  CHECK_EQ(cfg.revision, 2);

  /* invalid configs are never persisted */
  img[100] ^= 1;
  CHECK_EQ(GwFlashStore_Save(&st, img), GW_STORE_E_CONFIG);

  /* corrupt both slots -> SAFE_UNCONFIGURED */
  g_flash[0x1B000 + 300] ^= 0x55;
  g_flash[0x1B800 + 300] ^= 0x55;
  CHECK_EQ(GwFlashStore_Load(&st, &ops, &cfg, out), GW_STORE_EMPTY);

  CHECK_EQ(g_illegal_access, 0);
  CHECK_EQ(GwCrc32(&g_flash[0x1C000], 0x24000), factory_crc); /* factory area byte-identical */
  for (uint32_t i = 0; i < 0x1A000; i++) if (g_flash[i] != 0xFF) { CHECK(!"application area written"); break; }
}

/* ------------------------------------------------------------------ USB protocol */
static int feed_all(gw_usb_parser_t *p, const uint8_t *data, size_t len, gw_usb_msg_t *msg, int *events, int max)
{
  int n = 0;
  for (size_t i = 0; i < len; i++)
  {
    int ev = GwUsbParser_Feed(p, data[i], msg);
    if (ev != GW_USB_EV_NONE && n < max) events[n++] = ev;
  }
  return n;
}

static void test_usb(void)
{
  static gw_usb_parser_t p;
  gw_usb_msg_t msg;
  int ev[8];
  GwUsbParser_Init(&p);
  CHECK_EQ(feed_all(&p, (const uint8_t *)"AT+VER\r\n", 8, &msg, ev, 8), 1);
  CHECK_EQ(ev[0], GW_USB_EV_AT_VER);
  CHECK_EQ(feed_all(&p, (const uint8_t *)"AT+OTA\r\n", 8, &msg, ev, 8), 1);
  CHECK_EQ(ev[0], GW_USB_EV_AT_OTA);
  CHECK_EQ(feed_all(&p, (const uint8_t *)"AT+OTAX\r\n", 9, &msg, ev, 8), 1);
  CHECK_EQ(ev[0], GW_USB_EV_AT_UNKNOWN);
  CHECK_EQ(feed_all(&p, (const uint8_t *)"AAAAAAAAAAAAAAAAAAAAAAAA", 24, &msg, ev, 8), 1); /* overlong line */
  CHECK_EQ(ev[0], GW_USB_EV_AT_UNKNOWN);
  GwUsbParser_Init(&p);

  uint8_t frame[GW_USB_MAX_FRAME], payload[3] = {GW_OTA_MAGIC0, GW_OTA_MAGIC1, GW_ROLE_MCU2};
  size_t n = GwUsb_Encode(frame, sizeof(frame), GW_CMD_ENTER_OTA, 42, payload, 3);
  CHECK_EQ(n, 11);
  CHECK_EQ(feed_all(&p, frame, n, &msg, ev, 8), 1);
  CHECK_EQ(ev[0], GW_USB_EV_FRAME);
  CHECK(msg.type == GW_CMD_ENTER_OTA && msg.seq == 42 && msg.len == 3);
  CHECK_EQ(GwUsb_CheckEnterOta(msg.payload, msg.len, GW_ROLE_MCU2), GW_ST_OK);
  CHECK_EQ(GwUsb_CheckEnterOta(msg.payload, msg.len, GW_ROLE_MCU1), GW_ST_WRONG_ROLE);
  payload[0] = 0x00;
  CHECK_EQ(GwUsb_CheckEnterOta(payload, 3, GW_ROLE_MCU2), GW_ST_BAD_MAGIC);
  CHECK_EQ(GwUsb_CheckEnterOta(payload, 2, GW_ROLE_MCU2), GW_ST_BAD_LEN);

  /* text and binary interleaved; corrupted CRC; junk before SOF */
  uint8_t stream[64];
  size_t a = GwUsb_Encode(stream, sizeof(stream), GW_CMD_GET_STATUS, 1, NULL, 0);
  memcpy(stream + a, "AT+VER\r\n", 8);
  size_t b = GwUsb_Encode(stream + a + 8, sizeof(stream) - a - 8, GW_CMD_GET_IDENTITY, 2, NULL, 0);
  stream[a + 8 + b - 1] ^= 0xFF;
  CHECK_EQ(feed_all(&p, (const uint8_t *)"\x00\x13", 2, &msg, ev, 8), 0);
  CHECK_EQ(feed_all(&p, stream, a + 8 + b, &msg, ev, 8), 3);
  CHECK(ev[0] == GW_USB_EV_FRAME && ev[1] == GW_USB_EV_AT_VER && ev[2] == GW_USB_EV_BAD_FRAME);
  /* oversize declared length */
  const uint8_t big[] = {0xAA, 0x55, 0x02, 0x00, 0xFF, 0xFF};
  CHECK_EQ(feed_all(&p, big, sizeof(big), &msg, ev, 8), 1);
  CHECK_EQ(ev[0], GW_USB_EV_BAD_FRAME);
  CHECK_EQ(GwUsb_Encode(frame, sizeof(frame), 1, 0, frame, GW_USB_MAX_PAYLOAD + 1), 0);
  CHECK_EQ(GwUsb_Encode(frame, 10, 1, 0, frame, 3), 0);

  /* OTA gate: reset only 100 ms after the ACK IN transfer completed */
  gw_ota_gate_t g = {0};
  CHECK_EQ(GwOtaGate_Poll(&g, 0, 0), 0);
  GwOtaGate_Request(&g, 1000, 5000);
  CHECK_EQ(GwOtaGate_Poll(&g, 1050, 4990), 0);
  CHECK_EQ(GwOtaGate_Poll(&g, 1400, 4999), 0); /* 400 ms later, ACK still not sent: no reset */
  CHECK_EQ(GwOtaGate_Poll(&g, 1410, 5000), 0); /* ACK completed: countdown starts now */
  CHECK_EQ(GwOtaGate_Poll(&g, 1509, 5000), 0);
  CHECK_EQ(GwOtaGate_Poll(&g, 1510, 5000), 1);
  /* fallback when host disconnects and the IN transfer never completes */
  gw_ota_gate_t g2 = {0};
  GwOtaGate_Request(&g2, 0xFFFFFF00UL, 10);
  CHECK_EQ(GwOtaGate_Poll(&g2, (uint32_t)(0xFFFFFF00UL + GW_OTA_FALLBACK_MS - 1U), 0), 0);
  CHECK_EQ(GwOtaGate_Poll(&g2, (uint32_t)(0xFFFFFF00UL + GW_OTA_FALLBACK_MS), 0), 1);
}

int main(void)
{
  printf("test_gateway: protocol unit + dual-MCU simulation\n");
  test_crc_and_types();
  test_ring();
  test_config();
  test_line_id();
  test_spi();
  test_flash_store();
  test_usb();
  printf("%d checks, %d failures\n", g_checks, g_failures);
  return g_failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
