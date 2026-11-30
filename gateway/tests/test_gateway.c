/* Native unit + dual-MCU simulation tests for gateway/protocol.
 * gcc -std=gnu11 -Wall -Wextra -Werror -fsanitize=address,undefined -Igateway/protocol
 *     gateway/tests/test_gateway.c gateway/protocol/gw_*.c -o gateway/build/test_gateway */
#include "gw_blackbox.h"
#include "gw_config.h"
#include "gw_crc.h"
#include "gw_fault_store.h"
#include "gw_feature_rewrite.h"
#include "gw_flash_store.h"
#include "gw_line_id.h"
#include "gw_ring.h"
#include "gw_router.h"
#include "gw_spi_proto.h"
#include "gw_telemetry.h"
#include "gw_t2can.h"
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
  a = mkframe(GW_PORT_CAN3, 0x123, 4, GW_FRAME_FLAG_TX, 9); /* bit 29 = gateway TX direction tag */
  GwFrame_Encode(rec, &a);
  CHECK_EQ(gw_get_u32(rec + 4), 0x20000123UL);
  CHECK_EQ(GwFrame_Decode(rec, &b), 0);
  CHECK(b.flags == GW_FRAME_FLAG_TX && b.id == 0x123);
  a = mkframe(GW_PORT_CAN3, 0x1FFFFFFFUL, 8, GW_FRAME_FLAG_EXT | GW_FRAME_FLAG_TX, 9);
  GwFrame_Encode(rec, &a);
  CHECK_EQ(GwFrame_Decode(rec, &b), 0);
  CHECK(b.flags == (GW_FRAME_FLAG_EXT | GW_FRAME_FLAG_TX) && b.id == 0x1FFFFFFFUL);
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
  c.rules[0] = (gw_rule_t){GW_RULE_FORWARD, GW_LOGICAL_BUS_1, GW_PORT_C3, 0, 0x120, 0};
  c.rules[1] = (gw_rule_t){GW_RULE_FORWARD, GW_LOGICAL_BUS_2, GW_PORT_C3, 8, 0x121, 0};
  c.rules[2] = (gw_rule_t){GW_RULE_REVERSE, GW_PORT_C3, GW_LOGICAL_BUS_3, 8, 0x500, 0};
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
  CHECK_EQ(h1, 0x43EB6368UL); /* golden value shared with test_host_tools.py (Python encoder) */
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
  REJECT(GW_CFG_E_FWD_OUT_COLLISION, x.rules[3] = (gw_rule_t){GW_RULE_FORWARD, GW_LOGICAL_BUS_3, GW_PORT_C3, 0, 0x120, 0}; x.rule_count = 4);
  REJECT(GW_CFG_E_FWD_CONFLICT, x.rules[3] = (gw_rule_t){GW_RULE_FORWARD, GW_LOGICAL_BUS_1, GW_PORT_C3, 8, 0x120, 0x620}; x.rule_count = 4);
  REJECT(GW_CFG_E_REV_MULTI_EXIT, x.rules[3] = (gw_rule_t){GW_RULE_REVERSE, GW_PORT_C3, GW_LOGICAL_BUS_1, 8, 0x500, 0}; x.rule_count = 4);
  REJECT(GW_CFG_E_LOOP, x.rules[3] = (gw_rule_t){GW_RULE_REVERSE, GW_PORT_C3, GW_LOGICAL_BUS_2, 8, 0x120, 0}; x.rule_count = 4);
  REJECT(GW_CFG_OK, x.rules[3] = (gw_rule_t){GW_RULE_REVERSE, GW_PORT_C3, GW_LOGICAL_BUS_1, 8, 0x120, 0}; x.rule_count = 4);
  REJECT(GW_CFG_E_RULE_ID, x.rules[2].can_id = 0); /* reverse exit ID 1..0x7FF */
  REJECT(GW_CFG_E_RULE_ID, x.rules[2].can_id = 0x800);
  REJECT(GW_CFG_E_REMAP_ID, x.rules[2].remap_id = 0x800);
  REJECT(GW_CFG_E_RULE_BUS, x.rules[0].dst = GW_PORT_CAN1); /* forward only ever targets CAN4 (C3) */
  REJECT(GW_CFG_E_RULE_BUS, x.rules[2].src = GW_PORT_CAN3);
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
  REJECT(GW_CFG_E_PORT_MAP, x.expected_port_map[0] = GW_PORT_CAN4); /* C3 is never a car port */
  REJECT(GW_CFG_E_PORT_MAP, x.expected_port_map[0] = 0x05);
  REJECT(GW_CFG_E_PORT_MAP, (x.expected_port_map[0] = GW_PORT_CAN2, x.expected_port_map[1] = GW_PORT_CAN2));
  REJECT(GW_CFG_OK, (x.expected_port_map[0] = GW_PORT_CAN3, x.expected_port_map[1] = GW_PORT_CAN1));
  REJECT(GW_CFG_OK, x.flags = GW_CFG_FLAG_ENABLE_REVERSE_TX);
  REJECT(GW_CFG_E_RESERVED, x.flags = 3);
  REJECT(GW_CFG_E_RESERVED, x.flags = 0x8001);
  {
    gw_config_t x = base_config();
    x.flags = GW_CFG_FLAG_ENABLE_REVERSE_TX;
    GwConfig_Serialize(&x, img2);
    CHECK_EQ(gw_get_u16(img2 + 12), 1);
    CHECK_EQ(GwConfig_Parse(img2, sizeof(img2), &parsed), GW_CFG_OK);
    CHECK_EQ(parsed.flags, GW_CFG_FLAG_ENABLE_REVERSE_TX);
    gw_put_u16(img2 + 12, 4); /* unknown flag bit, valid CRC */
    gw_put_u32(img2 + 980, GwCrc32(img2, 980));
    CHECK_EQ(GwConfig_Parse(img2, sizeof(img2), &parsed), GW_CFG_E_RESERVED);
  }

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

  /* TX gate: Phase 1 nothing; Phase 2 only CAN4 (C3) in FORWARD_ACTIVE; Phase 3 adds car ports in BIDIR_ACTIVE */
  for (uint8_t phase = 0; phase <= 1; phase++)
    for (uint8_t mode = 0; mode < 6; mode++)
      for (uint8_t port = 0; port <= 5; port++) CHECK_EQ(GwTxGate_Allowed(phase, mode, port), 0);
  for (uint8_t mode = 0; mode < 6; mode++)
    for (uint8_t port = 0; port <= 5; port++)
      CHECK_EQ(GwTxGate_Allowed(2, mode, port), mode == GW_MODE_FORWARD_ACTIVE && port == GW_PORT_C3);
  for (uint8_t phase = 3; phase <= 4; phase++)
    for (uint8_t mode = 0; mode < 6; mode++)
      for (uint8_t port = 0; port <= 5; port++)
      {
        int want = port == GW_PORT_C3 ? (mode == GW_MODE_FORWARD_ACTIVE || mode == GW_MODE_BIDIR_ACTIVE)
                                      : (GW_IS_CAR_PORT(port) && mode == GW_MODE_BIDIR_ACTIVE);
        CHECK_EQ(GwTxGate_Allowed(phase, mode, port), want);
      }
}

/* ------------------------------------------------------------------ line id */
static void feed_fp(gw_line_id_t *li, uint8_t port, const gw_fingerprint_t *fp, int times)
{
  for (int i = 0; i < times; i++)
  {
    gw_can_frame_t f = mkframe(port, fp->can_id, fp->dlc, 0, (uint32_t)i);
    GwLineId_Observe(li, &f, li->started_ms);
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
    for (unsigned port = 0; port < 3; port++) feed_fp(&li, (uint8_t)(GW_PORT_CAN1 + port), &c.fps[perms[p][port]], 3);
    CHECK_EQ(GwLineId_Tick(&li, 1000 + 1999), GW_LINE_PENDING);
    CHECK_EQ(GwLineId_Tick(&li, 1000 + 2007), GW_LINE_IDENTIFIED); /* skipped exact 2000 ms tick */
    for (unsigned port = 0; port < 3; port++)
    {
      CHECK_EQ(li.port_of_bus[perms[p][port]], GW_PORT_CAN1 + port);
      CHECK_EQ(li.bus_of_port[port], GW_LOGICAL_BUS_1 + perms[p][port]);
    }
  }

  /* 32-bit millisecond wrap-around */
  GwLineId_Init(&li, &c, 0xFFFFFF00UL);
  for (unsigned port = 0; port < 3; port++) feed_fp(&li, (uint8_t)(GW_PORT_CAN1 + port), &c.fps[port], 1);
  CHECK_EQ(GwLineId_Tick(&li, 0x00000500UL), GW_LINE_PENDING);  /* 1536 ms */
  CHECK_EQ(GwLineId_Tick(&li, 0x00000800UL), GW_LINE_IDENTIFIED); /* 2304 ms */

  /* ext / rtr / dlc 0 / dlc > 8 / wrong dlc / CAN4 (C3) never count */
  GwLineId_Init(&li, &c, 0);
  gw_can_frame_t f = mkframe(GW_PORT_CAN1, 0x101, 8, GW_FRAME_FLAG_EXT, 0); GwLineId_Observe(&li, &f, li.started_ms);
  f = mkframe(GW_PORT_CAN1, 0x101, 8, GW_FRAME_FLAG_RTR, 0); GwLineId_Observe(&li, &f, li.started_ms);
  f = mkframe(GW_PORT_CAN1, 0x101, 0, 0, 0); GwLineId_Observe(&li, &f, li.started_ms);
  f = mkframe(GW_PORT_CAN1, 0x101, 9, 0, 0); GwLineId_Observe(&li, &f, li.started_ms);
  f = mkframe(GW_PORT_CAN1, 0x101, 7, 0, 0); GwLineId_Observe(&li, &f, li.started_ms);
  f = mkframe(GW_PORT_C3, 0x101, 8, 0, 0); GwLineId_Observe(&li, &f, li.started_ms);
  CHECK_EQ(li.ignored, 5);
  feed_fp(&li, GW_PORT_CAN2, &c.fps[1], 1);
  feed_fp(&li, GW_PORT_CAN3, &c.fps[2], 1);
  CHECK_EQ(GwLineId_Tick(&li, 2500), GW_LINE_INCOMPLETE);

  /* cross-bus hit on one port -> AMBIGUOUS */
  GwLineId_Init(&li, &c, 0);
  feed_fp(&li, GW_PORT_CAN1, &c.fps[0], 10);
  feed_fp(&li, GW_PORT_CAN1, &c.fps[1], 1);
  feed_fp(&li, GW_PORT_CAN2, &c.fps[1], 1);
  feed_fp(&li, GW_PORT_CAN3, &c.fps[2], 1);
  CHECK_EQ(GwLineId_Tick(&li, 2000), GW_LINE_AMBIGUOUS);
  CHECK_EQ(li.port_of_bus[0], 0);

  /* two ports claim the same logical bus -> AMBIGUOUS (no bijection) */
  GwLineId_Init(&li, &c, 0);
  feed_fp(&li, GW_PORT_CAN1, &c.fps[0], 1);
  feed_fp(&li, GW_PORT_CAN2, &c.fps[0], 1);
  feed_fp(&li, GW_PORT_CAN3, &c.fps[2], 1);
  CHECK_EQ(GwLineId_Tick(&li, 5000), GW_LINE_AMBIGUOUS);
  /* latched: further frames and ticks do not change the fail-closed result */
  feed_fp(&li, GW_PORT_CAN2, &c.fps[1], 5);
  CHECK_EQ(GwLineId_Tick(&li, 9000), GW_LINE_AMBIGUOUS);

  /* expected_port_map mismatch */
  c.expected_port_map[0] = GW_PORT_CAN3;
  GwLineId_Init(&li, &c, 0);
  for (unsigned port = 0; port < 3; port++) feed_fp(&li, (uint8_t)(GW_PORT_CAN1 + port), &c.fps[port], 1);
  CHECK_EQ(GwLineId_Tick(&li, 2000), GW_LINE_MISMATCH);
  c.expected_port_map[0] = GW_PORT_CAN1;
  GwLineId_Init(&li, &c, 0);
  for (unsigned port = 0; port < 3; port++) feed_fp(&li, (uint8_t)(GW_PORT_CAN1 + port), &c.fps[port], 1);
  CHECK_EQ(GwLineId_Tick(&li, 2000), GW_LINE_IDENTIFIED);

  /* Swapped live wires can expose contradictory fingerprints without Bus-Off. */
  CHECK_EQ(GwLineId_Tick(&li, 100000), GW_LINE_IDENTIFIED); /* a sleeping car is silent */
  f = mkframe(GW_PORT_CAN1, c.fps[1].can_id, c.fps[1].dlc, GW_FRAME_FLAG_TX, 0);
  GwLineId_Observe(&li, &f, 100100);
  CHECK_EQ(li.state, GW_LINE_IDENTIFIED);
  f.flags = 0;
  GwLineId_Observe(&li, &f, 100100);
  CHECK_EQ(li.state, GW_LINE_PENDING);
  CHECK_EQ(li.port_of_bus[0], 0);

  feed_fp(&li, GW_PORT_CAN2, &c.fps[0], 1);
  feed_fp(&li, GW_PORT_CAN3, &c.fps[2], 1);
  CHECK_EQ(GwLineId_Tick(&li, 102100), GW_LINE_MISMATCH);
  CHECK_EQ(GwLineId_Tick(&li, 104100), GW_LINE_MISMATCH); /* remains closed during sleep */
  for (unsigned port = 0; port < 3; port++) feed_fp(&li, (uint8_t)(GW_PORT_CAN1 + port), &c.fps[port], 1);
  CHECK_EQ(GwLineId_Tick(&li, 106100), GW_LINE_IDENTIFIED);

  /* empty (default) table never identifies */
  GwLineId_Init(&li, NULL, 0);
  feed_fp(&li, GW_PORT_CAN1, &c.fps[0], 1);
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

  /* 2 s at 4,500 fps (CAN1 + CAN2), 1 kHz transfers, ~1% corrupted transfers in both directions,
   * plus MCU1 consumer stalls (ring back-pressure). Expect: every frame delivered once, in order. */
  sim_init(&sim);
  uint32_t produced = 0, consumed = 0, transfers = 0, order_errors = 0;
  uint32_t next_id[2] = {0, 0};
  for (uint32_t ms = 0; ms < 2000; ms++)
  {
    for (uint32_t k = 0; k < 4U + (ms % 2U); k++) /* 4.5 frames/ms */
    {
      uint8_t port = (uint8_t)(GW_PORT_CAN1 + (produced & 1U));
      gw_can_frame_t f = mkframe(port, next_id[port - GW_PORT_CAN1]++ & 0x7FF, 8, 0, ms * 1000U);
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
  /* DMA start error / timeout, no RX bytes to decode: tolerated like a CRC error (shared streak). */
  uint32_t err0 = sim.master.rx_err;
  GwSpiMaster_TransportError(&sim.master);
  CHECK(sim.master.slave_seen && GwSpiMaster_CfgSynced(&sim.master) && sim.master.rx_err == err0 + 1U);
  sim_transfer(&sim, 41000U, 0, 0);
  CHECK(GwSpiMaster_CfgSynced(&sim.master) && sim.master.err_streak == 0);
  for (unsigned i = 0; i + 1U < GW_SPI_ERR_STREAK_MAX; i++) GwSpiMaster_TransportError(&sim.master);
  CHECK(GwSpiMaster_CfgSynced(&sim.master)); /* 99 in a row: still trusted */
  GwSpiMaster_TransportError(&sim.master);
  CHECK(!sim.master.slave_seen && !GwSpiMaster_CfgSynced(&sim.master) && sim.master.slave_flags == 0);
  sim_transfer(&sim, 42000U, 0, 0);
  CHECK(GwSpiMaster_CfgSynced(&sim.master));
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


/* ------------------------------------------------------------------ Phase 2: Config v4 remap_id */
#define FWD(bus, dlc, id, remap) ((gw_rule_t){GW_RULE_FORWARD, (bus), GW_PORT_C3, (dlc), (id), (remap)})
#define REV(bus, dlc, id, remap) ((gw_rule_t){GW_RULE_REVERSE, GW_PORT_C3, (bus), (dlc), (id), (remap)})

static gw_config_t rules_config(const gw_rule_t *rules, unsigned n)
{
  gw_config_t c = base_config();
  c.rule_count = (uint8_t)n;
  memset(c.rules, 0, sizeof(c.rules));
  memcpy(c.rules, rules, n * sizeof(*rules));
  return c;
}

static void test_config_v4_remap(void)
{
  static uint8_t img[GW_CFG_IMAGE_SIZE];
  static gw_config_t parsed;
  /* Real cross-bus collision on the car: same ID, different bus and DLC, remapped apart on C3. */
  const gw_rule_t ok[] = {FWD(GW_LOGICAL_BUS_1, 8, 0x24A, 0), FWD(GW_LOGICAL_BUS_2, 1, 0x24A, 0x64A),
                          FWD(GW_LOGICAL_BUS_1, 8, 0x399, 0), FWD(GW_LOGICAL_BUS_2, 3, 0x399, 0x699)};
  gw_config_t c = rules_config(ok, 4);
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_OK);
  GwConfig_Serialize(&c, img);
  CHECK_EQ(gw_get_u16(img + 20 + 8 + 6), 0x64A); /* remap_id lives in rule bytes 6..7 */
  CHECK_EQ(GwConfig_Parse(img, sizeof(img), &parsed), GW_CFG_OK);
  CHECK(parsed.rules[1].remap_id == 0x64A && parsed.rules[3].remap_id == 0x699 && parsed.rules[0].remap_id == 0);
  CHECK_EQ(gw_get_u32(img), GW_CFG_MAGIC);
  CHECK_EQ(gw_get_u16(img + 4), 4);

  /* same bus + same car ID: only with distinct exact DLCs (and distinct C3 IDs) */
  const gw_rule_t dlc_split[] = {FWD(GW_LOGICAL_BUS_1, 8, 0x200, 0), FWD(GW_LOGICAL_BUS_1, 3, 0x200, 0x600)};
  c = rules_config(dlc_split, 2);
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_OK);
  c.rules[1].dlc = 8;
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_E_FWD_CONFLICT);
  c.rules[1].dlc = 0;
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_E_FWD_CONFLICT);
  c.rules[1].dlc = 3;
  c.rules[1].remap_id = 0;
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_E_FWD_OUT_COLLISION);

  /* cross-bus same car ID without a remap collides on C3 */
  const gw_rule_t collide[] = {FWD(GW_LOGICAL_BUS_1, 8, 0x24A, 0), FWD(GW_LOGICAL_BUS_2, 1, 0x24A, 0)};
  c = rules_config(collide, 2);
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_E_FWD_OUT_COLLISION);
  /* remap onto another rule's car ID also collides */
  const gw_rule_t collide2[] = {FWD(GW_LOGICAL_BUS_1, 8, 0x24A, 0), FWD(GW_LOGICAL_BUS_3, 5, 0x32B, 0x24A)};
  c = rules_config(collide2, 2);
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_E_FWD_OUT_COLLISION);
  c.rules[1].remap_id = 0x800;
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_E_REMAP_ID);

  /* reverse: one C3 ID, one exit (plain and remapped) */
  const gw_rule_t rev_multi[] = {REV(GW_LOGICAL_BUS_1, 8, 0x100, 0x700), REV(GW_LOGICAL_BUS_2, 8, 0x700, 0)};
  c = rules_config(rev_multi, 2);
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_E_REV_MULTI_EXIT);
  const gw_rule_t rev_ok[] = {REV(GW_LOGICAL_BUS_1, 8, 0x100, 0x700), REV(GW_LOGICAL_BUS_2, 8, 0x100, 0x701)};
  c = rules_config(rev_ok, 2);
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_OK);

  /* Phase 3 same-bus bidirectional pair: same C3 ID, same car bus, same car ID -> allowed (no self-RX) */
  const gw_rule_t pair1[] = {FWD(GW_LOGICAL_BUS_1, 8, 0x24A, 0), REV(GW_LOGICAL_BUS_1, 8, 0x24A, 0)};
  c = rules_config(pair1, 2);
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_OK);
  const gw_rule_t pair2[] = {REV(GW_LOGICAL_BUS_2, 4, 0x24A, 0x64A), FWD(GW_LOGICAL_BUS_2, 0, 0x24A, 0x64A)};
  c = rules_config(pair2, 2);
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_OK); /* order independent, remapped pair */
  /* echo loop: a C3 ID both forwarded onto C3 and reversed from C3 onto another bus or car ID */
  const gw_rule_t loop1[] = {FWD(GW_LOGICAL_BUS_1, 8, 0x24A, 0), REV(GW_LOGICAL_BUS_2, 8, 0x24A, 0)};
  c = rules_config(loop1, 2);
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_E_LOOP);
  const gw_rule_t loop4[] = {FWD(GW_LOGICAL_BUS_1, 8, 0x24B, 0x64A), REV(GW_LOGICAL_BUS_1, 8, 0x24A, 0x64A)};
  c = rules_config(loop4, 2);
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_E_LOOP);
  /* two reverse rules still may not share a C3 ID even when one pairs with a forward rule */
  const gw_rule_t multi[] = {REV(GW_LOGICAL_BUS_1, 8, 0x24A, 0), REV(GW_LOGICAL_BUS_3, 8, 0x111, 0x24A),
                             FWD(GW_LOGICAL_BUS_1, 8, 0x24A, 0)};
  c = rules_config(multi, 3);
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_E_REV_MULTI_EXIT);
  const gw_rule_t loop2[] = {FWD(GW_LOGICAL_BUS_2, 1, 0x24A, 0x64A), REV(GW_LOGICAL_BUS_1, 8, 0x24A, 0x64A)};
  c = rules_config(loop2, 2);
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_E_LOOP);
  const gw_rule_t loop3[] = {REV(GW_LOGICAL_BUS_1, 8, 0x100, 0x555), FWD(GW_LOGICAL_BUS_3, 8, 0x555, 0)};
  c = rules_config(loop3, 2);
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_E_LOOP); /* order independent */
  /* forward car 0x24A as C3 0x24A + reverse C3 0x64A -> car 0x24A: distinct C3 IDs, allowed */
  const gw_rule_t no_loop[] = {FWD(GW_LOGICAL_BUS_1, 8, 0x24A, 0), REV(GW_LOGICAL_BUS_1, 8, 0x24A, 0x64A)};
  c = rules_config(no_loop, 2);
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_OK);

  /* ID filter: fingerprints + forward car IDs only (not reverse, not ext, not remap targets) */
  static uint8_t bm[GW_ID_FILTER_BYTES];
  const gw_rule_t mix[] = {FWD(GW_LOGICAL_BUS_2, 1, 0x24A, 0x64A), REV(GW_LOGICAL_BUS_1, 8, 0x111, 0x711)};
  c = rules_config(mix, 2);
  GwConfig_BuildIdFilter(&c, bm);
  gw_can_frame_t f = mkframe(GW_PORT_CAN1, 0x24A, 1, 0, 0);
  CHECK(GwIdFilter_Has(bm, &f));
  f.id = 0x101; CHECK(GwIdFilter_Has(bm, &f));  /* fingerprint */
  f.id = 0x64A; CHECK(!GwIdFilter_Has(bm, &f)); /* remap target is a C3 ID */
  f.id = 0x111; CHECK(!GwIdFilter_Has(bm, &f)); /* reverse rule */
  f.id = 0x24A; f.flags = GW_FRAME_FLAG_EXT; CHECK(!GwIdFilter_Has(bm, &f));
}

/* Verified 2024 HW4 Model Y exclusive fingerprints (8 per logical bus), mirrored from
 * gateway/host/hw4_modely_2024_config.json. */
static const gw_fingerprint_t k_hw4_fps[24] = {
  {GW_LOGICAL_BUS_1, 8, 0x3FE}, {GW_LOGICAL_BUS_1, 8, 0x28E}, {GW_LOGICAL_BUS_1, 8, 0x28F}, {GW_LOGICAL_BUS_1, 8, 0x239},
  {GW_LOGICAL_BUS_1, 8, 0x247}, {GW_LOGICAL_BUS_1, 8, 0x258}, {GW_LOGICAL_BUS_1, 8, 0x259}, {GW_LOGICAL_BUS_1, 6, 0x2B5},
  {GW_LOGICAL_BUS_2, 6, 0x132}, {GW_LOGICAL_BUS_2, 8, 0x243}, {GW_LOGICAL_BUS_2, 8, 0x2C1}, {GW_LOGICAL_BUS_2, 8, 0x201},
  {GW_LOGICAL_BUS_2, 8, 0x142}, {GW_LOGICAL_BUS_2, 8, 0x22B}, {GW_LOGICAL_BUS_2, 8, 0x3A1}, {GW_LOGICAL_BUS_2, 3, 0x229},
  {GW_LOGICAL_BUS_3, 6, 0x38E}, {GW_LOGICAL_BUS_3, 8, 0x299}, {GW_LOGICAL_BUS_3, 6, 0x38F}, {GW_LOGICAL_BUS_3, 1, 0x11B},
  {GW_LOGICAL_BUS_3, 8, 0x30A}, {GW_LOGICAL_BUS_3, 7, 0x104}, {GW_LOGICAL_BUS_3, 8, 0x222}, {GW_LOGICAL_BUS_3, 3, 0x248},
};

static gw_config_t hw4_config(void)
{
  gw_config_t c;
  memset(&c, 0, sizeof(c));
  c.revision = 1;
  c.fp_count = 24;
  memcpy(c.fps, k_hw4_fps, sizeof(k_hw4_fps));
  const gw_rule_t rules[] = {FWD(GW_LOGICAL_BUS_1, 8, 0x24A, 0), FWD(GW_LOGICAL_BUS_2, 1, 0x24A, 0x64A),
                             FWD(GW_LOGICAL_BUS_1, 8, 0x399, 0), FWD(GW_LOGICAL_BUS_2, 3, 0x399, 0x699),
                             FWD(GW_LOGICAL_BUS_1, 8, 0x239, 0), FWD(GW_LOGICAL_BUS_2, 3, 0x229, 0)};
  c.rule_count = (uint8_t)(sizeof(rules) / sizeof(rules[0]));
  memcpy(c.rules, rules, sizeof(rules));
  return c;
}

/* Every fingerprint of each logical bus, `times` times, on its port (interleaved like real traffic). */
static void feed_bus(gw_line_id_t *li, const gw_config_t *c, uint8_t port, uint8_t bus, int times)
{
  for (int t = 0; t < times; t++)
    for (unsigned i = 0; i < c->fp_count; i++)
      if (c->fps[i].logical_bus == bus) feed_fp(li, port, &c->fps[i], 1);
}

static int identify_all_perms(const gw_config_t *c)
{
  static gw_line_id_t li;
  static const uint8_t perms[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
  int ok = 0;
  for (unsigned p = 0; p < 6; p++)
  {
    GwLineId_Init(&li, c, 0);
    for (unsigned port = 0; port < 3; port++)
      feed_bus(&li, c, (uint8_t)(GW_PORT_CAN1 + port), (uint8_t)(GW_LOGICAL_BUS_1 + perms[p][port]), 2);
    int good = GwLineId_Tick(&li, 2000) == GW_LINE_IDENTIFIED;
    for (unsigned port = 0; port < 3; port++)
      good &= li.port_of_bus[perms[p][port]] == GW_PORT_CAN1 + port && li.bus_of_port[port] == GW_LOGICAL_BUS_1 + perms[p][port];
    ok += good;
  }
  return ok;
}

static void test_line_id_hw4(void)
{
  static gw_line_id_t li;
  gw_config_t c = hw4_config();
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_OK);
  CHECK_EQ(identify_all_perms(&c), 6);

  /* single stray frame: CAN3 saw just one frame of one Party fingerprint -> not qualified */
  GwLineId_Init(&li, &c, 0);
  feed_bus(&li, &c, GW_PORT_CAN1, GW_LOGICAL_BUS_1, 5);
  feed_bus(&li, &c, GW_PORT_CAN2, GW_LOGICAL_BUS_2, 5);
  feed_fp(&li, GW_PORT_CAN3, &c.fps[16], 1);
  CHECK_EQ(GwLineId_Tick(&li, 2000), GW_LINE_INCOMPLETE);
  /* three fingerprints once each: still below 2 frames per fingerprint */
  GwLineId_Init(&li, &c, 0);
  feed_bus(&li, &c, GW_PORT_CAN1, GW_LOGICAL_BUS_1, 5);
  feed_bus(&li, &c, GW_PORT_CAN2, GW_LOGICAL_BUS_2, 5);
  for (unsigned i = 16; i < 19; i++) feed_fp(&li, GW_PORT_CAN3, &c.fps[i], 1);
  CHECK_EQ(GwLineId_Tick(&li, 2000), GW_LINE_INCOMPLETE);
  /* two fingerprints many times: still below 3 distinct fingerprints */
  GwLineId_Init(&li, &c, 0);
  feed_bus(&li, &c, GW_PORT_CAN1, GW_LOGICAL_BUS_1, 5);
  feed_bus(&li, &c, GW_PORT_CAN2, GW_LOGICAL_BUS_2, 5);
  for (unsigned i = 16; i < 18; i++) feed_fp(&li, GW_PORT_CAN3, &c.fps[i], 50);
  CHECK_EQ(GwLineId_Tick(&li, 2000), GW_LINE_INCOMPLETE);
  /* exactly three fingerprints twice: qualifies */
  GwLineId_Init(&li, &c, 0);
  feed_bus(&li, &c, GW_PORT_CAN1, GW_LOGICAL_BUS_1, 5);
  feed_bus(&li, &c, GW_PORT_CAN2, GW_LOGICAL_BUS_2, 5);
  for (unsigned i = 16; i < 19; i++) feed_fp(&li, GW_PORT_CAN3, &c.fps[i], 2);
  CHECK_EQ(GwLineId_Tick(&li, 2000), GW_LINE_IDENTIFIED);
  CHECK(li.port_of_bus[0] == GW_PORT_CAN1 && li.port_of_bus[1] == GW_PORT_CAN2 && li.port_of_bus[2] == GW_PORT_CAN3);
  GwLineId_IsolatePort(&li, GW_PORT_CAN1, 2100);
  CHECK_EQ(GwLineId_Tick(&li, 4100), GW_LINE_PORT_ISOLATED);
  CHECK_EQ(li.isolated_port, GW_PORT_CAN1);
  CHECK_EQ(li.bus_of_port[1], GW_LOGICAL_BUS_2);
  CHECK_EQ(li.bus_of_port[2], GW_LOGICAL_BUS_3);
  feed_bus(&li, &c, GW_PORT_CAN1, GW_LOGICAL_BUS_1, 2);
  CHECK_EQ(GwLineId_Tick(&li, 6099), GW_LINE_PORT_ISOLATED);
  CHECK_EQ(GwLineId_Tick(&li, 6100), GW_LINE_IDENTIFIED);
  GwLineId_IsolatePort(&li, GW_PORT_CAN2, 6150);
  CHECK_EQ(li.state, GW_LINE_PORT_ISOLATED);
  CHECK_EQ(li.isolated_port, GW_PORT_CAN2);
  feed_bus(&li, &c, GW_PORT_CAN2, GW_LOGICAL_BUS_2, 2);
  CHECK_EQ(GwLineId_Tick(&li, 8149), GW_LINE_PORT_ISOLATED);
  CHECK_EQ(GwLineId_Tick(&li, 8150), GW_LINE_IDENTIFIED);
  GwLineId_IsolatePort(&li, GW_PORT_CAN1, 8200);
  feed_fp(&li, GW_PORT_CAN2, &c.fps[0], 1);
  CHECK_EQ(li.state, GW_LINE_PENDING);
  CHECK_EQ(li.port_of_bus[0], GW_PORT_NONE);
  /* one stray cross-bus frame on an otherwise strong port: strict exclusivity -> AMBIGUOUS */
  GwLineId_Init(&li, &c, 0);
  feed_bus(&li, &c, GW_PORT_CAN1, GW_LOGICAL_BUS_1, 5);
  feed_bus(&li, &c, GW_PORT_CAN2, GW_LOGICAL_BUS_2, 5);
  feed_bus(&li, &c, GW_PORT_CAN3, GW_LOGICAL_BUS_3, 5);
  feed_fp(&li, GW_PORT_CAN1, &c.fps[8], 1);
  CHECK_EQ(GwLineId_Tick(&li, 2000), GW_LINE_AMBIGUOUS);
  /* duplicate claim is reported even when the third port is silent (not masked as INCOMPLETE) */
  GwLineId_Init(&li, &c, 0);
  feed_bus(&li, &c, GW_PORT_CAN1, GW_LOGICAL_BUS_1, 5);
  feed_bus(&li, &c, GW_PORT_CAN2, GW_LOGICAL_BUS_1, 5);
  CHECK_EQ(GwLineId_Tick(&li, 2000), GW_LINE_AMBIGUOUS);
  /* per-fingerprint counters saturate at 255 */
  GwLineId_Init(&li, &c, 0);
  feed_fp(&li, GW_PORT_CAN1, &c.fps[0], 300);
  CHECK_EQ(li.fp_hits[0][0], 255);
  CHECK_EQ(li.hits[0][0], 300);
  /* expected_port_map pins the physical wiring */
  c.expected_port_map[0] = GW_PORT_CAN3;
  GwLineId_Init(&li, &c, 0);
  for (unsigned port = 0; port < 3; port++) feed_bus(&li, &c, (uint8_t)(GW_PORT_CAN1 + port), (uint8_t)(GW_LOGICAL_BUS_1 + port), 2);
  CHECK_EQ(GwLineId_Tick(&li, 2000), GW_LINE_MISMATCH);
}

/* ------------------------------------------------------------------ Phase 2: router */
static void test_router(void)
{
  static gw_line_id_t li;
  gw_config_t c = hw4_config();
  gw_router_stats_t st;
  memset(&st, 0, sizeof(st));
  gw_can_frame_t in, out;
  /* car wiring: CAN1 = Vehicle (bus 2), CAN2 = Party (bus 3), CAN3 = Chassis (bus 1) */
  GwLineId_Init(&li, &c, 0);
  feed_bus(&li, &c, GW_PORT_CAN1, GW_LOGICAL_BUS_2, 2);
  feed_bus(&li, &c, GW_PORT_CAN2, GW_LOGICAL_BUS_3, 2);
  feed_bus(&li, &c, GW_PORT_CAN3, GW_LOGICAL_BUS_1, 2);
  CHECK_EQ(GwLineId_Tick(&li, 2000), GW_LINE_IDENTIFIED);

  in = mkframe(GW_PORT_CAN3, 0x24A, 8, 0, 77); /* Chassis 0x24A/8 -> C3 0x24A */
  CHECK_EQ(GwRouter_Forward(&c, li.bus_of_port, &in, &out, &st), 0);
  CHECK(out.port == GW_PORT_CAN4 && out.id == 0x24A && out.dlc == 8 && out.ts_us == 77 && out.flags == 0);
  CHECK(memcmp(out.data, in.data, 8) == 0);
  in = mkframe(GW_PORT_CAN1, 0x24A, 1, 0, 78); /* Vehicle 0x24A/1 -> C3 0x64A */
  CHECK_EQ(GwRouter_Forward(&c, li.bus_of_port, &in, &out, &st), 1);
  CHECK(out.port == GW_PORT_C3 && out.id == 0x64A && out.dlc == 1 && memcmp(out.data, in.data, 8) == 0);
  in = mkframe(GW_PORT_CAN1, 0x399, 3, 0, 0);
  CHECK_EQ(GwRouter_Forward(&c, li.bus_of_port, &in, &out, &st), 3);
  CHECK_EQ(out.id, 0x699);
  CHECK_EQ(st.forwarded, 3);
  CHECK_EQ(st.remapped, 2);

  /* no match: wrong DLC for an exact rule, wrong bus, unknown ID, ext / RTR / DLC 0 / DLC 9 / C3 port */
  in = mkframe(GW_PORT_CAN1, 0x24A, 8, 0, 0); CHECK_EQ(GwRouter_Forward(&c, li.bus_of_port, &in, &out, &st), -1);
  in = mkframe(GW_PORT_CAN2, 0x24A, 8, 0, 0); CHECK_EQ(GwRouter_Forward(&c, li.bus_of_port, &in, &out, &st), -1);
  in = mkframe(GW_PORT_CAN3, 0x123, 8, 0, 0); CHECK_EQ(GwRouter_Forward(&c, li.bus_of_port, &in, &out, &st), -1);
  in = mkframe(GW_PORT_CAN3, 0x24A, 8, GW_FRAME_FLAG_EXT, 0); CHECK_EQ(GwRouter_Forward(&c, li.bus_of_port, &in, &out, &st), -1);
  in = mkframe(GW_PORT_CAN3, 0x24A, 8, GW_FRAME_FLAG_RTR, 0); CHECK_EQ(GwRouter_Forward(&c, li.bus_of_port, &in, &out, &st), -1);
  in = mkframe(GW_PORT_CAN3, 0x24A, 0, 0, 0); CHECK_EQ(GwRouter_Forward(&c, li.bus_of_port, &in, &out, &st), -1);
  in = mkframe(GW_PORT_CAN3, 0x24A, 9, 0, 0); CHECK_EQ(GwRouter_Forward(&c, li.bus_of_port, &in, &out, &st), -1);
  in = mkframe(GW_PORT_CAN4, 0x24A, 8, 0, 0); CHECK_EQ(GwRouter_Forward(&c, li.bus_of_port, &in, &out, &st), -1);
  const uint8_t unknown[3] = {0, 0, 0};
  in = mkframe(GW_PORT_CAN3, 0x24A, 8, 0, 0); CHECK_EQ(GwRouter_Forward(&c, unknown, &in, &out, &st), -1);
  CHECK_EQ(st.forwarded, 3);

  /* dlc 0 = any classic DLC 1..8 */
  const gw_rule_t any[] = {FWD(GW_LOGICAL_BUS_3, 0, 0x32B, 0)};
  gw_config_t a = rules_config(any, 1);
  for (uint8_t d = 1; d <= 8; d++) { in = mkframe(GW_PORT_CAN2, 0x32B, d, 0, 0); CHECK_EQ(GwRouter_Forward(&a, li.bus_of_port, &in, &out, &st), 0); }

  /* reverse matcher: C3 0x64A -> car 0x24A on Chassis (CAN3) */
  const gw_rule_t rv[] = {FWD(GW_LOGICAL_BUS_1, 8, 0x24A, 0), REV(GW_LOGICAL_BUS_1, 8, 0x24A, 0x64A)};
  gw_config_t r = rules_config(rv, 2);
  CHECK_EQ(GwConfig_Validate(&r), GW_CFG_OK);
  in = mkframe(GW_PORT_C3, 0x64A, 8, 0, 5);
  memset(&out, 0, sizeof(out));
  CHECK_EQ(GwRouter_MatchReverse(&r, li.port_of_bus, &in, &out, 2, GW_MODE_FORWARD_ACTIVE), GW_REV_REFUSED);
  CHECK(out.port == GW_PORT_CAN3 && out.id == 0x24A && out.dlc == 8 && out.ts_us == 5 && memcmp(out.data, in.data, 8) == 0);
  for (uint8_t phase = 2; phase <= 3; phase++) /* reverse TX not enabled in the config: refused in every mode */
    for (uint8_t mode = 0; mode < 6; mode++)
      CHECK_EQ(GwRouter_MatchReverse(&r, li.port_of_bus, &in, &out, phase, mode), GW_REV_REFUSED);
  r.flags = GW_CFG_FLAG_ENABLE_REVERSE_TX;
  for (uint8_t mode = 0; mode < 6; mode++)
  {
    CHECK_EQ(GwRouter_MatchReverse(&r, li.port_of_bus, &in, &out, 2, mode), GW_REV_REFUSED); /* Phase 2: never */
    CHECK_EQ(GwRouter_MatchReverse(&r, li.port_of_bus, &in, &out, 3, mode), mode == GW_MODE_BIDIR_ACTIVE ? 1 : GW_REV_REFUSED);
  }
  r.expected_port_map[0] = GW_PORT_CAN1; /* identified map disagrees with the pinned harness */
  CHECK_EQ(GwRouter_MatchReverse(&r, li.port_of_bus, &in, &out, 3, GW_MODE_BIDIR_ACTIVE), GW_REV_REFUSED);
  r.expected_port_map[0] = GW_PORT_CAN3;
  CHECK_EQ(GwRouter_MatchReverse(&r, li.port_of_bus, &in, &out, 3, GW_MODE_BIDIR_ACTIVE), 1);
  in.flags = GW_FRAME_FLAG_EXT; CHECK_EQ(GwRouter_MatchReverse(&r, li.port_of_bus, &in, &out, 3, GW_MODE_BIDIR_ACTIVE), -1);
  in.flags = GW_FRAME_FLAG_RTR; CHECK_EQ(GwRouter_MatchReverse(&r, li.port_of_bus, &in, &out, 3, GW_MODE_BIDIR_ACTIVE), -1);
  in.flags = 0;
  in = mkframe(GW_PORT_C3, 0x64A, 7, 0, 5); /* reverse needs the exact DLC */
  CHECK_EQ(GwRouter_MatchReverse(&r, li.port_of_bus, &in, &out, 2, GW_MODE_FORWARD_ACTIVE), -1);
  in = mkframe(GW_PORT_C3, 0x24A, 8, 0, 5); /* forward output ID is not a reverse input */
  CHECK_EQ(GwRouter_MatchReverse(&r, li.port_of_bus, &in, &out, 2, GW_MODE_FORWARD_ACTIVE), -1);
  in = mkframe(GW_PORT_CAN3, 0x64A, 8, 0, 5); /* only C3 frames are reverse candidates */
  CHECK_EQ(GwRouter_MatchReverse(&r, li.port_of_bus, &in, &out, 2, GW_MODE_FORWARD_ACTIVE), -1);
  in = mkframe(GW_PORT_C3, 0x64A, 8, 0, 5);
  CHECK_EQ(GwRouter_MatchReverse(&r, unknown, &in, &out, 2, GW_MODE_FORWARD_ACTIVE), -1);
}

/* ------------------------------------------------------------------ Phase 3: controlled reverse TX */
static gw_config_t rev_config(void)
{
  /* Vehicle (bus 2) same-bus pair 0x2A1/7, Chassis (bus 1) remapped exit C3 0x611 -> car 0x111/8 */
  const gw_rule_t rules[] = {FWD(GW_LOGICAL_BUS_2, 7, 0x2A1, 0), REV(GW_LOGICAL_BUS_2, 7, 0x2A1, 0),
                             REV(GW_LOGICAL_BUS_1, 8, 0x111, 0x611)};
  gw_config_t c = rules_config(rules, 3);
  c.flags = GW_CFG_FLAG_ENABLE_REVERSE_TX;
  return c;
}

static void test_reverse_gates(void)
{
  gw_config_t c = rev_config();
  CHECK_EQ(GwConfig_Validate(&c), GW_CFG_OK);
  const uint8_t map[3] = {GW_PORT_CAN3, GW_PORT_CAN1, GW_PORT_CAN2}; /* bus1->CAN3, bus2->CAN1, bus3->CAN2 */
  const uint8_t dup[3] = {GW_PORT_CAN3, GW_PORT_CAN3, GW_PORT_CAN2}, none[3] = {0, 0, 0};
  const uint8_t c3map[3] = {GW_PORT_CAN4, GW_PORT_CAN1, GW_PORT_CAN2};
  gw_can_frame_t f, out;

  /* port map validity */
  CHECK_EQ(GwRouter_ValidPortMap(&c, map), 1);
  CHECK_EQ(GwRouter_ValidPortMap(&c, dup), 0);
  CHECK_EQ(GwRouter_ValidPortMap(&c, none), 0);
  CHECK_EQ(GwRouter_ValidPortMap(&c, c3map), 0);

  /* MCU1 match: C3 0x2A1/7 -> CAN1 0x2A1 (pair), C3 0x611/8 -> CAN3 0x111 (remapped) */
  f = mkframe(GW_PORT_C3, 0x2A1, 7, 0, 1234);
  CHECK_EQ(GwRouter_MatchReverse(&c, map, &f, &out, 3, GW_MODE_BIDIR_ACTIVE), 1);
  CHECK(out.port == GW_PORT_CAN1 && out.id == 0x2A1 && out.dlc == 7 && out.ts_us == 1234 && memcmp(out.data, f.data, 8) == 0);
  f = mkframe(GW_PORT_C3, 0x611, 8, 0, 1);
  CHECK_EQ(GwRouter_MatchReverse(&c, map, &f, &out, 3, GW_MODE_BIDIR_ACTIVE), 2);
  CHECK(out.port == GW_PORT_CAN3 && out.id == 0x111);
  f = mkframe(GW_PORT_C3, 0x111, 8, 0, 1); /* the car-side ID is not a C3 input */
  CHECK_EQ(GwRouter_MatchReverse(&c, map, &f, &out, 3, GW_MODE_BIDIR_ACTIVE), GW_REV_NO_MATCH);
  f = mkframe(GW_PORT_C3, 0x611, 7, 0, 1); /* exact DLC */
  CHECK_EQ(GwRouter_MatchReverse(&c, map, &f, &out, 3, GW_MODE_BIDIR_ACTIVE), GW_REV_NO_MATCH);
  f = mkframe(GW_PORT_C3, 0x611, 8, 0, 1);
  CHECK_EQ(GwRouter_MatchReverse(&c, dup, &f, &out, 3, GW_MODE_BIDIR_ACTIVE), GW_REV_REFUSED);

  /* MCU2 zero-trust verification of the translated car frame */
#define VERIFY(port, id, dlc, flags, phase, mode) \
  (f = mkframe((port), (id), (dlc), (flags), 0), GwRouter_VerifyCarTx(&c, map, &f, (phase), (mode)))
  CHECK_EQ(VERIFY(GW_PORT_CAN1, 0x2A1, 7, 0, 3, GW_MODE_BIDIR_ACTIVE), 1);
  CHECK_EQ(VERIFY(GW_PORT_CAN3, 0x111, 8, 0, 3, GW_MODE_BIDIR_ACTIVE), 1);
  CHECK_EQ(VERIFY(GW_PORT_CAN1, 0x2A1, 7, GW_FRAME_FLAG_TX, 3, GW_MODE_BIDIR_ACTIVE), 1);
  CHECK_EQ(VERIFY(GW_PORT_CAN3, 0x611, 8, 0, 3, GW_MODE_BIDIR_ACTIVE), 0); /* untranslated C3 ID */
  CHECK_EQ(VERIFY(GW_PORT_CAN1, 0x2A1, 8, 0, 3, GW_MODE_BIDIR_ACTIVE), 0); /* DLC */
  CHECK_EQ(VERIFY(GW_PORT_CAN1, 0x2A2, 7, 0, 3, GW_MODE_BIDIR_ACTIVE), 0); /* ID */
  CHECK_EQ(VERIFY(GW_PORT_CAN2, 0x2A1, 7, 0, 3, GW_MODE_BIDIR_ACTIVE), 0); /* wrong exit (bus 3) */
  CHECK_EQ(VERIFY(GW_PORT_CAN3, 0x2A1, 7, 0, 3, GW_MODE_BIDIR_ACTIVE), 0); /* wrong exit (bus 1) */
  CHECK_EQ(VERIFY(GW_PORT_CAN4, 0x2A1, 7, 0, 3, GW_MODE_BIDIR_ACTIVE), 0); /* C3 is not a car exit */
  CHECK_EQ(VERIFY(GW_PORT_CAN1, 0x2A1, 7, GW_FRAME_FLAG_EXT, 3, GW_MODE_BIDIR_ACTIVE), 0);
  CHECK_EQ(VERIFY(GW_PORT_CAN1, 0x2A1, 7, GW_FRAME_FLAG_RTR, 3, GW_MODE_BIDIR_ACTIVE), 0);
  CHECK_EQ(VERIFY(GW_PORT_CAN1, 0x2A1, 7, 0, 3, GW_MODE_FORWARD_ACTIVE), 0);
  CHECK_EQ(VERIFY(GW_PORT_CAN1, 0x2A1, 7, 0, 2, GW_MODE_BIDIR_ACTIVE), 0);
  CHECK_EQ(VERIFY(GW_PORT_CAN1, 0x2A1, 7, 0, 1, GW_MODE_BIDIR_ACTIVE), 0);
  f = mkframe(GW_PORT_CAN1, 0x2A1, 7, 0, 0);
  CHECK_EQ(GwRouter_VerifyCarTx(&c, dup, &f, 3, GW_MODE_BIDIR_ACTIVE), 0);
  CHECK_EQ(GwRouter_VerifyCarTx(&c, none, &f, 3, GW_MODE_BIDIR_ACTIVE), 0);
  c.expected_port_map[1] = GW_PORT_CAN2; /* pinned harness disagrees with the identified map */
  CHECK_EQ(GwRouter_VerifyCarTx(&c, map, &f, 3, GW_MODE_BIDIR_ACTIVE), 0);
  CHECK_EQ(GwRouter_CarTxNeededMask(&c, map, GW_MODE_BIDIR_ACTIVE), 0);
  c.expected_port_map[1] = GW_PORT_CAN1; /* agrees */
  CHECK_EQ(GwRouter_VerifyCarTx(&c, map, &f, 3, GW_MODE_BIDIR_ACTIVE), 1);
  c.expected_port_map[1] = GW_PORT_NONE;
  c.flags = 0;
  CHECK_EQ(GwRouter_VerifyCarTx(&c, map, &f, 3, GW_MODE_BIDIR_ACTIVE), 0);
  CHECK_EQ(GwRouter_CarTxNeededMask(&c, map, GW_MODE_BIDIR_ACTIVE), 0);
  c.flags = GW_CFG_FLAG_ENABLE_REVERSE_TX;
#undef VERIFY

  /* least privilege: only the reverse exits (CAN1 = bus 2, CAN3 = bus 1) leave bus monitoring */
  CHECK_EQ(GwRouter_CarTxNeededMask(&c, map, GW_MODE_BIDIR_ACTIVE), (1U << GW_PORT_CAN1) | (1U << GW_PORT_CAN3));
  const uint8_t map2[3] = {GW_PORT_CAN2, GW_PORT_CAN3, GW_PORT_CAN1};
  CHECK_EQ(GwRouter_CarTxNeededMask(&c, map2, GW_MODE_BIDIR_ACTIVE), (1U << GW_PORT_CAN2) | (1U << GW_PORT_CAN3));
  for (uint8_t mode = 0; mode < 6; mode++)
    if (mode != GW_MODE_BIDIR_ACTIVE) CHECK_EQ(GwRouter_CarTxNeededMask(&c, map, mode), 0);
  CHECK_EQ(GwRouter_CarTxNeededMask(&c, dup, GW_MODE_BIDIR_ACTIVE), 0);
  CHECK_EQ(GwRouter_CarTxNeededMask(&c, none, GW_MODE_BIDIR_ACTIVE), 0);

  /* 100 ms expiry, wrap-safe */
  CHECK_EQ(GwRouter_IsExpired(100000U, 0U), 0);
  CHECK_EQ(GwRouter_IsExpired(100001U, 0U), 1);
  CHECK_EQ(GwRouter_IsExpired(0x10U, 0xFFFFFFF0UL), 0);
  CHECK_EQ(GwRouter_IsExpired(0x20000U, 0xFFFFFFF0UL), 1);

  /* <= 100 Hz per reverse rule, wrap-safe, rules independent */
  static gw_rev_limiter_t lim;
  GwRevLimiter_Reset(&lim);
  CHECK_EQ(GwRevLimiter_Allow(&lim, 1, 0xFFFFF000UL), 1);
  CHECK_EQ(GwRevLimiter_Allow(&lim, 1, 0x00001000UL), 0); /* 8,192 us later */
  CHECK_EQ(GwRevLimiter_Allow(&lim, 2, 0x00001000UL), 1);
  CHECK_EQ(GwRevLimiter_Allow(&lim, 1, (uint32_t)(0xFFFFF000UL + GW_REV_MIN_INTERVAL_US)), 1);
  CHECK_EQ(GwRevLimiter_Allow(&lim, GW_CFG_MAX_RULES, 0), 0);
  uint32_t allowed = 0;
  for (uint32_t t = 0; t < 1000000U; t += 1000U) allowed += (uint32_t)GwRevLimiter_Allow(&lim, 5, t); /* 1 kHz in */
  CHECK_EQ(allowed, 100); /* 100 Hz out */
  GwRevLimiter_Reset(&lim);
  CHECK_EQ(GwRevLimiter_Allow(&lim, 1, 0x00001000UL), 1);

  /* status tail */
  gw_status_t st;
  uint8_t out_st[GW_STATUS_SIZE];
  memset(&st, 0, sizeof(st));
  st.tx_drops = 33; st.rev_forwarded = 44; st.rev_remapped = 55; st.rev_drops = 66; st.rev_rejected = 77;
  st.car_tx_mask = 0x0A;
  GwStatus_Encode(&st, out_st);
  CHECK_EQ(GW_STATUS_SIZE, 148);
  CHECK(gw_get_u32(out_st + 67) == 33 && gw_get_u32(out_st + 71) == 44 && gw_get_u32(out_st + 75) == 55 &&
        gw_get_u32(out_st + 79) == 66 && gw_get_u32(out_st + 83) == 77 && out_st[87] == 0x0A);
}

static uint32_t rev_payload_n(const gw_can_frame_t *f) { return f->data[0] | ((uint32_t)f->data[1] << 8); }

static void test_spi_feature_settings(void)
{
  static spi_sim_t sim;
  static uint8_t image[GW_CFG_IMAGE_SIZE];
  gw_can_frame_t tx_store[16], rx_store[16];
  gw_ring_t tx, rx;
  sim_init(&sim);
  GwRing_Init(&tx, tx_store, 16);
  GwRing_Init(&rx, rx_store, 16);
  sim.master.rev_ring = &tx;
  sim.slave.rev_ring = &rx;
  sim.master.feat_settings = (gw_feature_settings_t){0x7858U, 40U};
  gw_config_t cfg = base_config();
  sim.master.cfg_hash = GwConfig_Serialize(&cfg, image);
  sim.master.cfg_image = image;

  const uint8_t types[] = {GW_SPI_MSG_DATA, GW_SPI_MSG_CFG_SYNC, GW_SPI_MSG_REV_TX};
  for (unsigned i = 0; i < sizeof(types); i++)
  {
    if (types[i] == GW_SPI_MSG_CFG_SYNC) sim.master.slave_seen = 1U;
    if (types[i] == GW_SPI_MSG_REV_TX)
    {
      sim.master.slave_hash = sim.master.cfg_hash;
      sim.master.mode = GW_MODE_BIDIR_ACTIVE;
      for (unsigned n = 0; n < GW_SPI_MAX_FRAMES; n++)
      {
        gw_can_frame_t f = mkframe(GW_PORT_CAN2, 0x123, 8, 0, 123U);
        f.data[7] = (uint8_t)n;
        CHECK_EQ(GwRing_Push(&tx, &f), 0);
      }
    }

    uint8_t packet[GW_SPI_XFER_SIZE];
    gw_spi_hdr_t h;
    GwSpiMaster_Build(&sim.master, packet, 123U);
    CHECK_EQ(GwSpi_Decode(packet, &h), GW_SPI_OK);
    CHECK(h.msg_type == types[i] && (h.flags & GW_SPI_FLAG_FEAT_SETTINGS));
    uint8_t *settings = packet + GW_SPI_HDR_SIZE + GW_SPI_FEAT_OFFSET;
    CHECK(settings[0] == 0x58 && settings[1] == 0x78 && settings[2] == 40);
    for (unsigned n = 0; n < 3U; n++)
    {
      settings[n] ^= 1U;
      CHECK_EQ(GwSpi_Decode(packet, &h), GW_SPI_E_CRC);
      GwSpiSlave_Receive(&sim.slave, packet, 123U);
      CHECK(sim.slave.link_fault && !sim.slave.feat_settings.enabled_mask && !GwRing_Count(&rx));
      settings[n] ^= 1U;
    }
    GwSpiSlave_Receive(&sim.slave, packet, 123U);
    CHECK(!sim.slave.link_fault && sim.slave.feat_settings.enabled_mask == 0x7858U &&
          sim.slave.feat_settings.target_c == 40U);
    if (types[i] == GW_SPI_MSG_CFG_SYNC)
      CHECK(sim.slave.cfg_rx.received == GW_SPI_CFG_CHUNK &&
            !memcmp(sim.slave.cfg_rx.buf, image, GW_SPI_CFG_CHUNK));
    if (types[i] == GW_SPI_MSG_REV_TX)
    {
      CHECK(h.count == GW_SPI_MAX_FRAMES && GwRing_Count(&rx) == GW_SPI_MAX_FRAMES);
      for (unsigned n = 0; n < GW_SPI_MAX_FRAMES; n++)
      {
        gw_can_frame_t f;
        CHECK(!GwRing_Pop(&rx, &f) && f.id == 0x123 && f.dlc == 8 && f.data[7] == n);
      }
    }
  }

  /* Cached DAS config frame syncs on DATA packets and survives CFG_SYNC / REV_TX transfers. */
  const uint8_t cached[GW_DAS_CFG_DLC] = {0xD7, 0x11, 0x22, 0x33, 0x44, 0x55};
  sim.master.das_cfg.valid = 1U;
  memcpy(sim.master.das_cfg.data, cached, GW_DAS_CFG_DLC);
  sim.master.rev_seq = 0U;
  uint8_t pkt[GW_SPI_XFER_SIZE];
  gw_spi_hdr_t dh;
  GwSpiMaster_Build(&sim.master, pkt, 200U);
  CHECK_EQ(GwSpi_Decode(pkt, &dh), GW_SPI_OK);
  CHECK(dh.msg_type == GW_SPI_MSG_DATA && (dh.flags & GW_SPI_FLAG_DAS_CFG_CACHE));
  GwSpiSlave_Receive(&sim.slave, pkt, 200U);
  CHECK(sim.slave.das_cfg.valid && !memcmp(sim.slave.das_cfg.data, cached, GW_DAS_CFG_DLC));
  /* A subsequent REV_TX does not clear slave.das_cfg. */
  gw_can_frame_t rf = mkframe(GW_PORT_CAN2, 0x123, 8, 0, 200U);
  CHECK_EQ(GwRing_Push(&tx, &rf), 0);
  GwSpiMaster_Build(&sim.master, pkt, 200U);
  CHECK_EQ(GwSpi_Decode(pkt, &dh), GW_SPI_OK);
  CHECK(dh.msg_type == GW_SPI_MSG_REV_TX && !(dh.flags & GW_SPI_FLAG_DAS_CFG_CACHE));
  GwSpiSlave_Receive(&sim.slave, pkt, 200U);
  CHECK(sim.slave.das_cfg.valid && !memcmp(sim.slave.das_cfg.data, cached, GW_DAS_CFG_DLC));
  /* DATA without the flag clears slave.das_cfg. */
  sim.master.rev_seq = 0U;
  sim.master.das_cfg.valid = 0U;
  GwSpiMaster_Build(&sim.master, pkt, 201U);
  CHECK_EQ(GwSpi_Decode(pkt, &dh), GW_SPI_OK);
  CHECK(dh.msg_type == GW_SPI_MSG_DATA && !(dh.flags & GW_SPI_FLAG_DAS_CFG_CACHE));
  GwSpiSlave_Receive(&sim.slave, pkt, 201U);
  CHECK(!sim.slave.das_cfg.valid);
}

static void test_spi_rev_tx(void)
{
  static spi_sim_t sim;
  static gw_can_frame_t mrev_store[GW_REV_RING_SLOTS], srev_store[64];
  gw_ring_t mrev, srev;
  gw_can_frame_t f;
  uint8_t buf[GW_SPI_XFER_SIZE];
  gw_spi_hdr_t h, d;
  const uint8_t map[3] = {GW_PORT_CAN3, GW_PORT_CAN1, GW_PORT_CAN2};

  /* map_ports packing (header byte 31, master -> slave) */
  uint8_t back[3];
  CHECK_EQ(GwSpi_PackMap(map), 0x27);
  GwSpi_UnpackMap(0x27, back);
  CHECK(memcmp(back, map, 3) == 0);

  /* REV_TX is master-only and carries 1..12 frames */
  memset(&h, 0, sizeof(h));
  h.msg_type = GW_SPI_MSG_REV_TX; h.role = GW_ROLE_MCU1; h.count = 0;
  GwSpi_Encode(buf, &h, NULL, 0);
  CHECK_EQ(GwSpi_Decode(buf, &d), GW_SPI_E_FORMAT);
  h.count = 1; h.aux = 0x5A;
  GwSpi_Encode(buf, &h, NULL, 0);
  CHECK_EQ(GwSpi_Decode(buf, &d), GW_SPI_OK);
  CHECK_EQ(d.aux, 0x5A);
  sim_init(&sim);
  h.role = GW_ROLE_MCU2;
  GwSpi_Encode(buf, &h, NULL, 0);
  CHECK_EQ(GwSpiMaster_Receive(&sim.master, buf, &sim.mcu1_rx), GW_SPI_E_FORMAT);

  /* stop-and-wait, at-most-once delivery under ~1/3 MOSI and ~1/5 MISO corruption */
  sim_init(&sim);
  GwRing_Init(&mrev, mrev_store, GW_REV_RING_SLOTS);
  GwRing_Init(&srev, srev_store, 64);
  sim.master.rev_ring = &mrev;
  sim.slave.rev_ring = &srev;
  sim.master.mode = GW_MODE_BIDIR_ACTIVE;
  memcpy(sim.master.port_of_bus, map, 3);
  sim.slave.slave_flags = GW_SPI_SLAVE_FLAG_TX_A;
  sim_transfer(&sim, 0, 0, 0);
  sim_transfer(&sim, 1000, 0, 0);
  CHECK(memcmp(sim.slave.master_port_of_bus, map, 3) == 0 && sim.slave.master_mode == GW_MODE_BIDIR_ACTIVE);
  CHECK_EQ(sim.master.slave_flags, GW_SPI_SLAVE_FLAG_TX_A);
  uint32_t t = 2000, pushed = 0, got = 0, order_err = 0;
  for (int k = 0; k < 60; k++, t += 1000U)
  {
    if (k < 30) /* 1 kHz C3 reverse traffic for 30 ms */
    {
      f = mkframe(GW_PORT_CAN1, 0x2A1, 7, 0, t);
      f.data[0] = (uint8_t)pushed; f.data[1] = (uint8_t)(pushed >> 8);
      CHECK_EQ(GwRing_Push(&mrev, &f), 0);
      pushed++;
    }
    sim_transfer(&sim, t, (k % 3) == 1, (k % 5) == 2);
    while (GwRing_Pop(&srev, &f) == 0)
    {
      if (rev_payload_n(&f) != got) order_err++;
      CHECK(f.port == GW_PORT_CAN1 && f.id == 0x2A1 && f.dlc == 7);
      got++;
    }
  }
  printf("  spi rev_tx: pushed=%u delivered=%u batches=%u retries=%u acked=%u crc_err(s)=%u\n", pushed, got,
         sim.master.rev_batches, sim.master.rev_retries, sim.master.rev_acked, sim.slave.rx_err);
  CHECK_EQ(got, pushed);
  CHECK_EQ(order_err, 0);
  CHECK_EQ(sim.master.rev_acked, pushed);
  CHECK(sim.master.rev_retries > 0 && sim.slave.rx_err > 0 && sim.master.rx_err > 0);
  CHECK_EQ(sim.master.rev_seq, 0);
  CHECK_EQ(sim.slave.rev_rejected, 0);

  /* frames already older than 100 ms are never sent */
  uint32_t delivered = sim.slave.rev_rx, expired = sim.master.rev_expired;
  for (int k = 0; k < 5; k++) { f = mkframe(GW_PORT_CAN1, 0x2A1, 7, 0, t - 150000U); GwRing_Push(&mrev, &f); }
  sim_transfer(&sim, t, 0, 0);
  CHECK_EQ(sim.master.rev_expired - expired, 5);
  CHECK_EQ(GwRing_Count(&mrev), 0);
  /* in-flight batch that cannot be delivered within 100 ms is dropped, not delivered late */
  for (int k = 0; k < 2; k++) { f = mkframe(GW_PORT_CAN1, 0x2A1, 7, 0, t); GwRing_Push(&mrev, &f); }
  for (int k = 0; k < 4; k++) sim_transfer(&sim, t + (uint32_t)k * 40000U, 1, 0); /* MOSI corrupt: never arrives */
  CHECK_EQ(sim.master.rev_expired - expired, 7);
  CHECK_EQ(sim.master.rev_seq, 0);
  for (int k = 0; k < 3; k++) sim_transfer(&sim, t + 200000U + (uint32_t)k * 1000U, 0, 0);
  CHECK_EQ(sim.slave.rev_rx, delivered);
  t += 300000U;

  /* leaving BIDIR_ACTIVE flushes queue and in-flight batch */
  for (int k = 0; k < 3; k++) { f = mkframe(GW_PORT_CAN1, 0x2A1, 7, 0, t); GwRing_Push(&mrev, &f); }
  sim.master.mode = GW_MODE_FORWARD_ACTIVE;
  sim_transfer(&sim, t, 0, 0);
  sim_transfer(&sim, t + 1000U, 0, 0);
  CHECK_EQ(sim.master.rev_flushed, 3);
  CHECK_EQ(sim.slave.rev_rx, delivered);

  /* slave: duplicate rev_seq never re-queued; REV_TX outside BIDIR_ACTIVE rejected but acked */
  uint8_t pl[GW_SPI_REV_HDR + GW_FRAME_RECORD_SIZE];
  f = mkframe(GW_PORT_CAN1, 0x2A1, 7, 0, t);
  GwFrame_Encode(pl + GW_SPI_REV_HDR, &f);
  memset(&h, 0, sizeof(h));
  h.msg_type = GW_SPI_MSG_REV_TX; h.role = GW_ROLE_MCU1; h.count = 1; h.mode = GW_MODE_FORWARD_ACTIVE;
  pl[0] = 77; pl[1] = 0;
  GwSpi_Encode(buf, &h, pl, sizeof(pl));
  GwSpiSlave_Receive(&sim.slave, buf, t);
  CHECK(sim.slave.last_rev_seq == 77 && sim.slave.rev_rejected == 1 && sim.slave.rev_rx == delivered);
  h.mode = GW_MODE_BIDIR_ACTIVE;
  GwSpi_Encode(buf, &h, pl, sizeof(pl));
  GwSpiSlave_Receive(&sim.slave, buf, t); /* same seq: duplicate */
  CHECK_EQ(sim.slave.rev_rx, delivered);
  pl[0] = 0; /* seq 0 is never valid */
  GwSpi_Encode(buf, &h, pl, sizeof(pl));
  GwSpiSlave_Receive(&sim.slave, buf, t);
  CHECK_EQ(sim.slave.rev_rx, delivered);
  pl[0] = 78;
  GwSpi_Encode(buf, &h, pl, sizeof(pl));
  GwSpiSlave_Receive(&sim.slave, buf, t);
  CHECK_EQ(sim.slave.rev_rx, delivered + 1);
  GwSpiSlave_Build(&sim.slave, buf, t);
  CHECK_EQ(GwSpi_Decode(buf, &d), GW_SPI_OK);
  CHECK(d.aux == 78 && d.flags == GW_SPI_SLAVE_FLAG_TX_A);
  while (GwRing_Pop(&srev, &f) == 0) {}

  /* rev_seq wraps 255 -> 1 (0 skipped) and skips slave_rev_ack so lagging ACKs never retire new batches */
  sim.slave.last_rev_seq = 255;
  sim.master.rev_next_seq = 255;
  sim.master.mode = GW_MODE_BIDIR_ACTIVE;
  sim_transfer(&sim, t + 2000U, 0, 0);
  sim_transfer(&sim, t + 3000U, 0, 0);
  CHECK_EQ(sim.master.slave_rev_ack, 255);
  f = mkframe(GW_PORT_CAN1, 0x2A1, 7, 0, t + 3500U);
  GwRing_Push(&mrev, &f);
  for (int k = 0; k < 3; k++) sim_transfer(&sim, t + 4000U + (uint32_t)k * 1000U, 0, 0);
  CHECK_EQ(sim.slave.last_rev_seq, 1);
  CHECK_EQ(GwRing_Count(&srev), 1);
  while (GwRing_Pop(&srev, &f) == 0) {}

  /* slight negative clock skew (ts_us ahead of now_us by 50 us) is never falsely expired */
  CHECK_EQ(GwRouter_IsExpired(1000U, 1050U), 0);
  CHECK_EQ(GwRouter_IsExpired(0x00000010U, 0xFFFFFFF0U), 0);
  CHECK_EQ(GwRouter_IsExpired(100001U, 0U), 1);

  /* map_epoch change invalidates an in-flight REV_TX batch immediately */
  f = mkframe(GW_PORT_CAN1, 0x2A1, 7, 0, t + 8000U);
  GwRing_Push(&mrev, &f);
  sim_transfer(&sim, t + 8500U, 1, 0); /* slave CRC fail -> batch stays in flight */
  CHECK(sim.master.rev_seq != 0);
  sim.master.map_epoch++;
  uint32_t flushed0 = sim.master.rev_flushed;
  sim_transfer(&sim, t + 9500U, 0, 0);
  CHECK_EQ(sim.master.rev_seq, 0);
  CHECK_EQ(sim.master.rev_flushed, flushed0 + 1U);
  CHECK_EQ(GwRing_Count(&srev), 0);

  /* Restore-frame drop accounting across SPI batch expiry and master flush */
  uint32_t rs_exp0 = gw_restore_counts[GW_RS_EXPIRED];
  uint32_t rs_unc0 = gw_restore_counts[GW_RS_SPI_UNCONFIRMED];
  uint32_t rs_blk0 = gw_restore_counts[GW_RS_BLOCKED];
  f = mkframe(GW_PORT_CAN1, GW_T2CAN_DAS_CONFIG_ID, 6, 0, t + 20000U);
  GwRing_Push(&mrev, &f);
  for (int k = 0; k < 4; k++) sim_transfer(&sim, t + 20000U + (uint32_t)k * 40000U, 1, 0);
  CHECK_EQ(gw_restore_counts[GW_RS_EXPIRED] - rs_exp0, 0U);
  CHECK_EQ(gw_restore_counts[GW_RS_SPI_UNCONFIRMED] - rs_unc0, 1U);
  CHECK_EQ(sim.master.rev_restore_count, 0);
  f = mkframe(GW_PORT_CAN1, GW_T2CAN_DAS_CONFIG_ID, 6, 0, t + 200000U);
  GwRing_Push(&mrev, &f);
  sim_transfer(&sim, t + 200500U, 1, 0);
  CHECK_EQ(sim.master.rev_restore_count, 1);
  GwSpiMaster_FlushRev(&sim.master);
  CHECK_EQ(gw_restore_counts[GW_RS_BLOCKED] - rs_blk0, 0U);
  CHECK_EQ(gw_restore_counts[GW_RS_SPI_UNCONFIRMED] - rs_unc0, 2U);
  CHECK_EQ(sim.master.rev_restore_count, 0);
}

/* ------------------------------------------------------------------ Phase 2: SPI selective filter */
static void test_spi_filter(void)
{
  static spi_sim_t sim;
  static uint8_t img[GW_CFG_IMAGE_SIZE];
  gw_config_t c = hw4_config();
  uint32_t hash = GwConfig_Serialize(&c, img);
  gw_can_frame_t f, g;

  sim_init(&sim);
  /* no mirror yet: every frame crosses SPI */
  f = mkframe(GW_PORT_CAN1, 0x123, 8, 0, 0);
  CHECK_EQ(GwSpiSlave_Offer(&sim.slave, &f), 1);
  CHECK_EQ(GwRing_Pop(&sim.mcu2_tx, &g), 0);

  sim.master.cfg_image = img;
  sim.master.cfg_hash = hash;
  for (int t = 0; t < 40 && !GwSpiMaster_CfgSynced(&sim.master); t++) sim_transfer(&sim, (uint32_t)t * 1000U, 0, 0);
  CHECK(GwSpiMaster_CfgSynced(&sim.master));
  CHECK_EQ(sim.slave.capture_all, 0);

  /* capture OFF: only fingerprint / forward-rule IDs */
  const uint16_t keep[] = {0x3FE, 0x132, 0x248, 0x24A, 0x399}, drop[] = {0x123, 0x64A, 0x700, 0x7FF};
  for (unsigned i = 0; i < 5; i++) { f = mkframe(GW_PORT_CAN2, keep[i], 8, 0, 0); CHECK_EQ(GwSpiSlave_Offer(&sim.slave, &f), 1); }
  for (unsigned i = 0; i < 4; i++) { f = mkframe(GW_PORT_CAN2, drop[i], 8, 0, 0); CHECK_EQ(GwSpiSlave_Offer(&sim.slave, &f), 0); }
  f = mkframe(GW_PORT_CAN1, 0x3FE, 8, GW_FRAME_FLAG_EXT, 0);
  CHECK_EQ(GwSpiSlave_Offer(&sim.slave, &f), 0);
  CHECK_EQ(GwRing_Count(&sim.mcu2_tx), 5);
  CHECK_EQ(sim.slave.filtered, 5);
  while (GwRing_Pop(&sim.mcu2_tx, &g) == 0) {}

  /* Mac capture of CAN1/CAN2 on MCU1 -> CAPTURE_ALL -> everything crosses SPI */
  sim.master.capture_all = 1U;
  sim_transfer(&sim, 100000U, 0, 0);
  CHECK_EQ(sim.slave.capture_all, 1);
  for (unsigned i = 0; i < 4; i++) { f = mkframe(GW_PORT_CAN1, drop[i], 8, 0, 0); CHECK_EQ(GwSpiSlave_Offer(&sim.slave, &f), 1); }
  sim.master.capture_all = 0U;
  sim_transfer(&sim, 101000U, 0, 0);
  CHECK_EQ(sim.slave.capture_all, 0);
  f = mkframe(GW_PORT_CAN1, 0x123, 8, 0, 0);
  CHECK_EQ(GwSpiSlave_Offer(&sim.slave, &f), 0);

  /* Steady-state load: 1,038 + 2,255 fps of which only interesting IDs cross SPI. */
  sim_init(&sim);
  sim.master.cfg_image = img;
  sim.master.cfg_hash = hash;
  for (int t = 0; t < 40 && !GwSpiMaster_CfgSynced(&sim.master); t++) sim_transfer(&sim, (uint32_t)t * 1000U, 0, 0);
  uint32_t offered = 0, queued = 0;
  for (uint32_t i = 0; i < 3293; i++)
  {
    uint16_t id = (i % 7U == 0U) ? k_hw4_fps[i % 24U].can_id : (uint16_t)(0x400U + (i % 0x300U));
    f = mkframe((uint8_t)(GW_PORT_CAN1 + (i & 1U)), id, 8, 0, i);
    offered++;
    if (GwSpiSlave_Offer(&sim.slave, &f) == 1) queued++;
    while (GwRing_Pop(&sim.mcu2_tx, &g) == 0) {}
  }
  printf("  spi filter: offered=%u queued=%u (%.1f%%)\n", offered, queued, 100.0 * queued / offered);
  CHECK(queued * 5U < offered);
}

/* ------------------------------------------------------------------ R1-R4 telemetry, R5 blackbox */
static void test_telemetry_blackbox(void)
{
  static gw_telemetry_t t;
  static gw_blackbox_t bb;
  static uint8_t out[GW_USB_MAX_PAYLOAD];
  gw_config_t c = hw4_config();
  GwTelemetry_Init(&t, &c);
  CHECK_EQ(t.count, 6);
  gw_can_frame_t f = mkframe(GW_PORT_CAN3, 0x24A, 8, 0, 0);
  GwTelemetry_Observe(&t, GW_LOGICAL_BUS_1, &f, 1234);
  GwTelemetry_Observe(&t, GW_LOGICAL_BUS_1, &f, 1250);
  f = mkframe(GW_PORT_CAN1, 0x24A, 1, 0, 9);
  GwTelemetry_Observe(&t, GW_LOGICAL_BUS_2, &f, 1300);
  f = mkframe(GW_PORT_CAN1, 0x24A, 2, 0, 9); /* wrong DLC for the exact rule */
  GwTelemetry_Observe(&t, GW_LOGICAL_BUS_2, &f, 1400);
  CHECK(t.e[0].rx_count == 2 && t.e[0].last_seen_ms == 1250 && t.e[0].dlc == 8);
  CHECK(t.e[1].rx_count == 1 && t.e[1].last_seen_ms == 1300 && t.e[1].dlc == 1 && t.e[1].data[0] == f.data[0]);
  uint16_t n = GwTelemetry_EncodePage(&t, 0, 5000, out);
  CHECK_EQ(n, 8 + 6 * GW_TELEM_ENTRY_SIZE);
  CHECK(out[0] == 0 && out[1] == 6 && out[2] == 0 && out[3] == 6 && gw_get_u32(out + 4) == 5000);
  CHECK(out[8] == GW_LOGICAL_BUS_1 && out[9] == 8 && gw_get_u16(out + 10) == 0x24A && gw_get_u32(out + 8 + 16) == 2);
  /* capped at 24 entries, config order, reverse rules ignored, paged by 16 */
  gw_config_t big = base_config();
  big.rule_count = 40;
  for (unsigned i = 0; i < 40; i++) big.rules[i] = FWD(GW_LOGICAL_BUS_1, 8, (uint16_t)(0x100 + i), 0);
  big.rules[0] = REV(GW_LOGICAL_BUS_1, 8, 0x100, 0x700);
  GwTelemetry_Init(&t, &big);
  CHECK_EQ(t.count, 24);
  CHECK_EQ(t.e[0].can_id, 0x101);
  CHECK_EQ(GwTelemetry_EncodePage(&t, 16, 0, out), 8 + 8 * GW_TELEM_ENTRY_SIZE);
  CHECK_EQ(out[3], 8);
  CHECK_EQ(GwTelemetry_EncodePage(&t, 30, 0, out), 8);
  GwTelemetry_Init(&t, NULL);
  CHECK_EQ(t.count, 0);

  /* blackbox ring */
  GwBlackbox_Clear(&bb);
  CHECK_EQ(GwBlackbox_Count(&bb), 0);
  for (uint32_t i = 0; i < 600; i++) { f = mkframe(GW_PORT_CAN1, i & 0x7FF, 8, 0, i); GwBlackbox_Record(&bb, &f); }
  CHECK_EQ(GwBlackbox_Count(&bb), 512);
  gw_can_frame_t g;
  CHECK_EQ(GwBlackbox_Get(&bb, 0, &g), 0); CHECK_EQ(g.ts_us, 88);
  CHECK_EQ(GwBlackbox_Get(&bb, 511, &g), 0); CHECK_EQ(g.ts_us, 599);
  CHECK_EQ(GwBlackbox_Get(&bb, 512, &g), -1);
  GwBlackbox_Freeze(&bb, GW_FAULT_BUS_OFF);
  GwBlackbox_Freeze(&bb, GW_FAULT_LINE_AMBIGUOUS); /* first reason sticks */
  f = mkframe(GW_PORT_CAN1, 1, 8, 0, 9999); GwBlackbox_Record(&bb, &f);
  CHECK_EQ(GwBlackbox_Get(&bb, 511, &g), 0); CHECK_EQ(g.ts_us, 599);
  CHECK_EQ(GwBlackbox_EncodeState(&bb, out), 5);
  CHECK(out[1] == 1 && out[2] == GW_FAULT_BUS_OFF && gw_get_u16(out + 3) == 512);
  /* chunked readback reassembles the ring oldest-first */
  uint32_t got = 0, order_ok = 1;
  for (uint16_t start = 0; ; )
  {
    n = GwBlackbox_EncodePage(&bb, start, out);
    CHECK(n <= GW_USB_MAX_PAYLOAD);
    if (out[7] == 0) break;
    for (unsigned i = 0; i < out[7]; i++)
    {
      CHECK_EQ(GwFrame_Decode(out + 8 + i * GW_FRAME_RECORD_SIZE, &g), 0);
      if (g.ts_us != 88U + got) order_ok = 0;
      got++;
    }
    start = (uint16_t)(start + out[7]);
  }
  CHECK_EQ(got, 512);
  CHECK(order_ok);
  GwBlackbox_Resume(&bb);
  CHECK(!bb.frozen && bb.reason == GW_FAULT_NONE);
  f = mkframe(GW_PORT_CAN1, 1, 8, 0, 600); GwBlackbox_Record(&bb, &f);
  CHECK_EQ(GwBlackbox_Get(&bb, 511, &g), 0); CHECK_EQ(g.ts_us, 600);
  GwBlackbox_Clear(&bb);
  CHECK_EQ(GwBlackbox_Count(&bb), 0);

  /* status v2 tail */
  gw_status_t st;
  memset(&st, 0, sizeof(st));
  st.forwarded = 11; st.remapped = 22; st.tx_drops = 33;
  GwStatus_Encode(&st, out);
  CHECK(gw_get_u32(out + 59) == 11 && gw_get_u32(out + 63) == 22 && gw_get_u32(out + 67) == 33);
}

/* ------------------------------------------------------------------ flash store (mock) */
static uint8_t g_flash[256 * 1024];
static int g_fail_program_after; /* bytes; < 0 = never */
static int g_illegal_access;
static uint32_t g_ecc_fail_addr; /* reads touching this address fail like an AN4894 ECCD NMI */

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
  if (g_ecc_fail_addr && g_ecc_fail_addr >= addr && g_ecc_fail_addr < addr + len) return -1;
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

  /* Old firmware leaves the trailer erased. Reboot loads the legacy image and defaults. */
  memset(flash_ptr(GW_FLASH_CFG_SLOT_A + GW_SLOT_SIZE), 0xff, GW_SLOT_EXT_V2_SIZE);
  CHECK_EQ(GwFlashStore_Load(&st, &ops, &cfg, out), GW_STORE_OK);
  CHECK(st.settings.enabled_mask == 0 && st.settings.target_c == 40);
  gw_feature_settings_t selected = {0x0355U, 45};
  g_fail_program_after = 512;
  CHECK_EQ(GwFlashStore_SaveSettings(&st, img, selected), GW_STORE_E_IO);
  g_fail_program_after = -1;
  CHECK_EQ(GwFlashStore_Load(&st, &ops, &cfg, out), GW_STORE_OK);
  CHECK(st.settings.enabled_mask == 0 && st.active_slot == 0);
  CHECK_EQ(GwFlashStore_SaveSettings(&st, img, selected), GW_STORE_OK);
  memset(&st, 0, sizeof(st));
  CHECK_EQ(GwFlashStore_Load(&st, &ops, &cfg, out), GW_STORE_OK);
  CHECK(st.settings.enabled_mask == 0x0355U && st.settings.target_c == 45 && !memcmp(img,out,sizeof(img)));
  CHECK_EQ(GwFlashStore_SaveSettings(&st, img, selected), GW_STORE_OK);
  CHECK(st.generation == 2 && st.active_slot == 1);
  /* An invalid trailer cannot displace the old slot. */
  flash_ptr(GW_FLASH_CFG_SLOT_B + GW_SLOT_SIZE)[3] ^= 1;
  CHECK_EQ(GwFlashStore_Load(&st, &ops, &cfg, out), GW_STORE_OK);
  CHECK(st.active_slot == 0 && st.settings.enabled_mask == 0);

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

  /* RAM-first settings: live at once, persisted only by FlushSettings; a failed flush keeps RAM live
   * and is not retried until the settings change again. */
  {
    static gw_flash_store_t peek;
    static gw_config_t pc;
    static uint8_t pimg[GW_CFG_IMAGE_SIZE];
    c.revision = 2;
    GwConfig_Serialize(&c, img);
    uint32_t gen = st.generation;
    CHECK_EQ(GwFlashStore_SetSettings(&st, (gw_feature_settings_t){0x8000, 33}), GW_STORE_E_CONFIG);
    CHECK_EQ(GwFlashStore_SetSettings(&st, (gw_feature_settings_t){0x01, 51}), GW_STORE_E_CONFIG);
    CHECK_EQ(GwFlashStore_SetSettings(&st, (gw_feature_settings_t){0x21, 33}), GW_STORE_OK);
    CHECK(st.settings_dirty && st.settings.enabled_mask == 0x21 && st.settings.target_c == 33 && st.generation == gen);
    CHECK_EQ(GwFlashStore_Load(&peek, &ops, &pc, pimg), GW_STORE_OK);
    CHECK(peek.settings.enabled_mask != 0x21 && peek.generation == gen); /* nothing written yet */
    g_fail_program_after = 512;
    CHECK_EQ(GwFlashStore_FlushSettings(&st, img), GW_STORE_E_IO);
    g_fail_program_after = -1;
    CHECK(!st.settings_dirty && st.settings.enabled_mask == 0x21 && st.generation == gen);
    CHECK_EQ(GwFlashStore_FlushSettings(&st, img), GW_STORE_OK); /* clean: no Flash access */
    CHECK_EQ(st.generation, gen);
    CHECK_EQ(GwFlashStore_SetSettings(&st, (gw_feature_settings_t){0x22, 33}), GW_STORE_OK);
    CHECK_EQ(GwFlashStore_FlushSettings(&st, img), GW_STORE_OK);
    CHECK(!st.settings_dirty && st.generation == gen + 1U);
    CHECK_EQ(GwFlashStore_Load(&peek, &ops, &pc, pimg), GW_STORE_OK);
    CHECK(peek.settings.enabled_mask == 0x22 && peek.settings.target_c == 33 && peek.generation == gen + 1U);
    /* a config commit persists the live settings and clears the dirty flag */
    CHECK_EQ(GwFlashStore_SetSettings(&st, (gw_feature_settings_t){0x23, 34}), GW_STORE_OK);
    CHECK_EQ(GwFlashStore_Save(&st, img), GW_STORE_OK);
    CHECK(!st.settings_dirty);
    CHECK_EQ(GwFlashStore_Load(&peek, &ops, &pc, pimg), GW_STORE_OK);
    CHECK(peek.settings.enabled_mask == 0x23 && peek.settings.target_c == 34);
    /* SaveSettings with a value equal to dirty RAM still writes */
    CHECK_EQ(GwFlashStore_SetSettings(&st, (gw_feature_settings_t){0x24, 34}), GW_STORE_OK);
    CHECK_EQ(GwFlashStore_SaveSettings(&st, img, (gw_feature_settings_t){0x24, 34}), GW_STORE_OK);
    CHECK_EQ(GwFlashStore_Load(&peek, &ops, &pc, pimg), GW_STORE_OK);
    CHECK_EQ(peek.settings.enabled_mask, 0x24);
    CHECK_EQ(GwFlashStore_Load(&st, &ops, &cfg, out), GW_STORE_OK);

    /* The car's 0x5302 slot (16-bit mask 0x3858, 40 C) round-trips and reloads as-is: no migration. */
    CHECK_EQ(GwFlashStore_SetSettings(&st, (gw_feature_settings_t){0x3858U, 40}), GW_STORE_OK);
    CHECK_EQ(GwFlashStore_FlushSettings(&st, img), GW_STORE_OK);
    uint32_t active = st.active_slot ? GW_FLASH_CFG_SLOT_B : GW_FLASH_CFG_SLOT_A;
    uint8_t *ext = flash_ptr(active + GW_SLOT_SIZE);
    CHECK(gw_get_u16(ext) == 0x5302U && gw_get_u16(ext + 2) == 0x3858U && ext[4] == 40U);
    memset(&peek, 0, sizeof(peek));
    CHECK_EQ(GwFlashStore_Load(&peek, &ops, &pc, pimg), GW_STORE_OK);
    CHECK(peek.settings.enabled_mask == 0x3858U && peek.settings.target_c == 40U && !peek.settings_dirty &&
          peek.generation == st.generation && peek.active_slot == st.active_slot);
    CHECK_EQ(GwFlashStore_SetSettings(&peek, (gw_feature_settings_t){0x3858U, 40}), GW_STORE_OK);
    CHECK(!peek.settings_dirty); /* identical to Flash: nothing to persist */

    /* A 0x5301 slot from the 7-bit firmware (8-byte trailer, rest erased) still loads its settings. */
    memset(ext, 0xFF, GW_SLOT_EXT_V2_SIZE);
    gw_put_u16(ext, 0x5301U);
    ext[2] = 0x58U;
    ext[3] = 35U;
    gw_put_u32(ext + 4, GwCrc32(flash_ptr(active), GW_SLOT_SIZE + 4U));
    CHECK_EQ(GwFlashStore_Load(&st, &ops, &cfg, out), GW_STORE_OK);
    CHECK(st.settings.enabled_mask == 0x58U && st.settings.target_c == 35U && !st.settings_dirty);
    CHECK_EQ(GwFlashStore_SetSettings(&st, (gw_feature_settings_t){0x3858U, 40}), GW_STORE_OK);
    CHECK_EQ(GwFlashStore_FlushSettings(&st, img), GW_STORE_OK);
    CHECK_EQ(GwFlashStore_Load(&peek, &ops, &pc, pimg), GW_STORE_OK);
    CHECK(peek.settings.enabled_mask == 0x3858U && peek.settings.target_c == 40U);
    uint32_t newer = st.active_slot ? GW_FLASH_CFG_SLOT_B : GW_FLASH_CFG_SLOT_A;
    uint8_t *bad = flash_ptr(newer + GW_SLOT_SIZE);
    CHECK_EQ(gw_get_u16(bad), 0x5302);
    const uint8_t invalid[][4] = {{0, 0x80, 40, 0}, {0x58, 0x38, 19, 0},
                                  {0x58, 0x38, 51, 0}, {0x58, 0x38, 40, 1}};
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++)
    {
      memcpy(bad + 2, invalid[i], 3);
      gw_put_u32(bad + 12, GwCrc32(flash_ptr(newer), GW_SLOT_SIZE + 12U));
      bad[12] ^= invalid[i][3];
      CHECK_EQ(GwFlashStore_Load(&peek, &ops, &pc, pimg), GW_STORE_OK);
      CHECK(peek.active_slot != st.active_slot && peek.settings.enabled_mask == 0x58U &&
            peek.settings.target_c == 35U && !peek.settings_dirty);
    }
    gw_put_u32(bad + 12, GwCrc32(flash_ptr(newer), GW_SLOT_SIZE + 12U));
    CHECK_EQ(GwFlashStore_Load(&st, &ops, &cfg, out), GW_STORE_OK);

    /* Single-shot NVS cache for real vehicle DAS config frame inside the 0x5302 extension. */
    CHECK(!st.das_cfg.valid);
    const uint8_t real1[GW_DAS_CFG_DLC] = {0xD7, 0x12, 0x34, 0x56, 0x78, 0x9A};
    const uint8_t real2[GW_DAS_CFG_DLC] = {0x40, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE};
    CHECK_EQ(GwFlashStore_CacheDasConfig(&st, real1), GW_STORE_OK);
    CHECK(st.das_cfg.valid && st.settings_dirty && !memcmp(st.das_cfg.data, real1, GW_DAS_CFG_DLC));
    CHECK_EQ(GwFlashStore_FlushSettings(&st, img), GW_STORE_OK);
    CHECK(!st.settings_dirty);
    /* Second capture is a no-op: original cached frame stays and Flash is not dirtied again. */
    CHECK_EQ(GwFlashStore_CacheDasConfig(&st, real2), GW_STORE_OK);
    CHECK(!st.settings_dirty && !memcmp(st.das_cfg.data, real1, GW_DAS_CFG_DLC));
    memset(&peek, 0, sizeof(peek));
    CHECK_EQ(GwFlashStore_Load(&peek, &ops, &pc, pimg), GW_STORE_OK);
    CHECK(peek.das_cfg.valid && !memcmp(peek.das_cfg.data, real1, GW_DAS_CFG_DLC) && !peek.settings_dirty);
    /* Survives subsequent config Save and SaveSettings. */
    CHECK_EQ(GwFlashStore_Save(&st, img), GW_STORE_OK);
    CHECK_EQ(GwFlashStore_Load(&peek, &ops, &pc, pimg), GW_STORE_OK);
    CHECK(peek.das_cfg.valid && !memcmp(peek.das_cfg.data, real1, GW_DAS_CFG_DLC));
    /* Rollback-safe layout: the 0x5302 extension stays byte-identical to what older firmware
     * accepts (bytes 5..11 zero); the cache lives in its own record after GW_SLOT_RECORD_SIZE. */
    uint32_t cur = st.active_slot ? GW_FLASH_CFG_SLOT_B : GW_FLASH_CFG_SLOT_A;
    uint8_t *cext = flash_ptr(cur + GW_SLOT_SIZE);
    for (unsigned i = 5U; i < 12U; i++) CHECK_EQ(cext[i], 0);
    uint8_t *crec = flash_ptr(cur + GW_SLOT_RECORD_SIZE);
    CHECK(gw_get_u16(crec) == 0x5331U && !memcmp(crec + 2, real1, GW_DAS_CFG_DLC));
    /* A corrupt cache record drops only the cache, never the slot. */
    crec[3] ^= 0x01U;
    CHECK_EQ(GwFlashStore_Load(&peek, &ops, &pc, pimg), GW_STORE_OK);
    CHECK(peek.active_slot == st.active_slot && !peek.das_cfg.valid);
    crec[3] ^= 0x01U;
    /* Slots written by 98c0bc3 (cache inside ext bytes 5..11) still load with their cache. */
    memset(crec, 0xFF, GW_SLOT_DAS_SIZE);
    cext[5] = 1U;
    memcpy(cext + 6, real2, GW_DAS_CFG_DLC);
    gw_put_u32(cext + 12, GwCrc32(flash_ptr(cur), GW_SLOT_SIZE + 12U));
    CHECK_EQ(GwFlashStore_Load(&peek, &ops, &pc, pimg), GW_STORE_OK);
    CHECK(peek.active_slot == st.active_slot && peek.das_cfg.valid && !memcmp(peek.das_cfg.data, real2, GW_DAS_CFG_DLC));
    cext[5] = 2U;
    gw_put_u32(cext + 12, GwCrc32(flash_ptr(cur), GW_SLOT_SIZE + 12U));
    CHECK_EQ(GwFlashStore_Load(&peek, &ops, &pc, pimg), GW_STORE_OK);
    CHECK(peek.active_slot != st.active_slot);
    memset(cext + 5, 0, 7);
    gw_put_u32(cext + 12, GwCrc32(flash_ptr(cur), GW_SLOT_SIZE + 12U));
    CHECK_EQ(GwFlashStore_Load(&st, &ops, &cfg, out), GW_STORE_OK);
  }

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

static int g_erase_count;
static int counting_erase(void *ctx, uint32_t addr) { g_erase_count++; return mock_erase(ctx, addr); }
static int failing_erase(void *ctx, uint32_t addr) { (void)ctx; (void)addr; g_erase_count++; return -1; }

static void test_fault_store(void)
{
  static const gw_flash_ops_t ops = {counting_erase, mock_program, mock_read, NULL};
  static const gw_flash_ops_t bad_ops = {failing_erase, mock_program, mock_read, NULL};
  static gw_fault_store_t fs;
  static gw_fault_record_t rec, back;
  static gw_blackbox_t bb;
  static uint8_t out[GW_USB_MAX_PAYLOAD], cfg_before[0x1000];

  memset(g_flash, 0xFF, sizeof(g_flash));
  for (uint32_t i = 0; i < 0x24000; i++) g_flash[0x1C000 + i] = (uint8_t)(i * 13U + 1U);
  for (uint32_t i = 0; i < 0x1000; i++) g_flash[0x1B000 + i] = (uint8_t)(i * 7U); /* config slots */
  memcpy(cfg_before, &g_flash[0x1B000], sizeof(cfg_before));
  uint32_t factory_crc = GwCrc32(&g_flash[0x1C000], 0x24000);
  g_fail_program_after = -1;
  g_illegal_access = 0;
  g_erase_count = 0;
  g_ecc_fail_addr = 0;

  CHECK_EQ(GwFaultStore_Init(&fs, &ops), 0);
  CHECK_EQ(fs.active_slot, -1);
  CHECK_EQ(GwFaultStore_EncodeReport(&fs, out), 4 + 2 * GW_FAULT_RECORD_SIZE);
  CHECK_EQ(out[1], 0);

  GwBlackbox_Clear(&bb);
  for (uint32_t i = 0; i < 20; i++) { gw_can_frame_t f = mkframe(GW_PORT_CAN3, 0x200 + i, 8, 0, i); GwBlackbox_Record(&bb, &f); }
  memset(&rec, 0, sizeof(rec));
  rec.reason = GW_FAULT_BUS_OFF; rec.line_state = 2; rec.bus_off_mask = 0x08; rec.uptime_ms = 1000;
  rec.map_epoch = 3; rec.spi_err = 4; rec.drops = 5; rec.hw_lost = 6;
  GwFaultRecord_FromBlackbox(&rec, &bb);
  CHECK_EQ(rec.n_frames, 8);
  CHECK_EQ(rec.frames[0].ts_us, 12);
  CHECK_EQ(rec.frames[7].ts_us, 19);
  CHECK_EQ(GwFaultStore_Save(&fs, &rec, 1000), GW_STORE_OK);
  CHECK(fs.active_slot == 0 && fs.generation == 1);
  /* rate limit: no Flash activity at all inside 60 s */
  int erases = g_erase_count;
  rec.uptime_ms = 30000;
  CHECK_EQ(GwFaultStore_Save(&fs, &rec, 30000), GW_FAULT_E_RATE);
  CHECK_EQ(GwFaultStore_Save(&fs, &rec, 60999), GW_FAULT_E_RATE);
  CHECK_EQ(g_erase_count, erases);
  CHECK_EQ(fs.suppressed, 2);
  rec.reason = GW_FAULT_LINE_MISMATCH; rec.uptime_ms = 61000;
  CHECK_EQ(GwFaultStore_Save(&fs, &rec, 61000), GW_STORE_OK);
  CHECK(fs.active_slot == 1 && fs.generation == 2);

  /* reboot: newest generation wins, report newest first */
  CHECK_EQ(GwFaultStore_Init(&fs, &ops), 2);
  CHECK(fs.active_slot == 1 && fs.generation == 2 && fs.written == 0);
  GwFaultStore_EncodeReport(&fs, out);
  CHECK_EQ(out[1], 2);
  CHECK_EQ(GwFaultRecord_Decode(out + 4, &back), 0);
  CHECK(back.generation == 2 && back.reason == GW_FAULT_LINE_MISMATCH && back.uptime_ms == 61000);
  CHECK_EQ(GwFaultRecord_Decode(out + 4 + GW_FAULT_RECORD_SIZE, &back), 0);
  CHECK(back.generation == 1 && back.reason == GW_FAULT_BUS_OFF && back.map_epoch == 3 && back.spi_err == 4 &&
        back.drops == 5 && back.hw_lost == 6 && back.bus_off_mask == 0x08 && back.n_frames == 8);
  CHECK(back.frames[7].id == 0x213 && memcmp(back.frames[7].data, rec.frames[7].data, 8) == 0);

  /* ECC double error on the newest slot (AN4894 NMI -> read fails): fall back to the other slot */
  g_ecc_fail_addr = GW_FLASH_FAULT_SLOT_B + 40U;
  CHECK_EQ(GwFaultStore_Init(&fs, &ops), 1);
  CHECK(fs.active_slot == 0 && fs.generation == 1);
  g_ecc_fail_addr = 0;
  /* corrupted CRC on slot A: B still valid */
  g_flash[0x1A000 + 50] ^= 0x40;
  CHECK_EQ(GwFaultStore_Init(&fs, &ops), 1);
  CHECK(fs.active_slot == 1 && fs.generation == 2);
  /* a failed erase still arms the rate limit (no tight retry loop) */
  CHECK_EQ(GwFaultStore_Init(&fs, &bad_ops), 1);
  erases = g_erase_count;
  CHECK_EQ(GwFaultStore_Save(&fs, &rec, 5000), GW_STORE_E_IO);
  CHECK_EQ(GwFaultStore_Save(&fs, &rec, 5001), GW_FAULT_E_RATE);
  CHECK_EQ(g_erase_count, erases + 1);
  /* torn program: previous newest snapshot survives */
  CHECK_EQ(GwFaultStore_Init(&fs, &ops), 1);
  g_fail_program_after = 64;
  CHECK_EQ(GwFaultStore_Save(&fs, &rec, 0), GW_STORE_E_IO);
  g_fail_program_after = -1;
  CHECK_EQ(GwFaultStore_Init(&fs, &ops), 1);
  CHECK(fs.active_slot == 1 && fs.generation == 2);
  /* wrap-safe rate limit */
  fs.written = 1; fs.last_write_ms = 0xFFFFF000UL;
  CHECK_EQ(GwFaultStore_Save(&fs, &rec, 0x00001000UL), GW_FAULT_E_RATE);
  CHECK_EQ(GwFaultStore_Save(&fs, &rec, (uint32_t)(0xFFFFF000UL + GW_FAULT_MIN_INTERVAL_MS)), GW_STORE_OK);

  /* record decode rejects junk */
  GwFaultRecord_Encode(&rec, out);
  out[32] = 9;
  CHECK_EQ(GwFaultRecord_Decode(out, &back), -1);

  /* bounds: only 0x0801A000..0x0801AFFF touched; config slots, app and factory untouched */
  CHECK_EQ(g_illegal_access, 0);
  CHECK(memcmp(cfg_before, &g_flash[0x1B000], sizeof(cfg_before)) == 0);
  CHECK_EQ(GwCrc32(&g_flash[0x1C000], 0x24000), factory_crc);
  for (uint32_t i = 0; i < 0x1A000; i++) if (g_flash[i] != 0xFF) { CHECK(!"application area written"); break; }
}

static void test_t2can(const gw_config_t *cfg, const uint8_t *img)
{
  static spi_sim_t sim;
  gw_t2can_t ctx = {0};
  uint8_t reply[GW_T2CAN_STATUS_SIZE], filter[GW_ID_FILTER_BYTES];
  const uint8_t buses[] = {GW_LOGICAL_BUS_1, GW_LOGICAL_BUS_2, GW_LOGICAL_BUS_3};
  const gw_can_frame_t inputs[] = {
    {.port = GW_PORT_CAN1, .id = 0x24AU, .dlc = 8, .data = {[7] = 0xBE}},
    {.port = GW_PORT_CAN1, .id = 0x3FDU, .dlc = 8, .data = {[5] = 0x40}},
    {.port = GW_PORT_CAN1, .id = GW_T2CAN_DAS_CONFIG_ID, .dlc = 6, .data = {0xD7}},
    {.port = GW_PORT_CAN1, .id = 0x2F8U, .dlc = 8, .data = {15, 0, 0x20, 0, 0x32, 0, 0x40}},
    {.port = GW_PORT_CAN2, .id = 0x332U, .dlc = 6, .data = {[4] = 128}},
  };
  const uint32_t raw[] = {2, 1, 0x17, 0x32002000, 128};
  sim_init(&sim);
  sim.master.cfg_image = img;
  sim.master.cfg_hash = GwConfig_ImageHash(img);
  for (uint32_t t = 0; t < 40 && !GwSpiMaster_CfgSynced(&sim.master); t++) sim_transfer(&sim, t * 1000U, 0, 0);
  CHECK(GwSpiMaster_CfgSynced(&sim.master));
  GwConfig_BuildIdFilter(cfg, filter);
  for (unsigned i = 0; i < GW_T2CAN_SIGNALS; i++)
  {
    gw_can_frame_t f = inputs[i];
    f.ts_us = 99000U;
    CHECK(GwT2can_Wants(&f, 0));
    CHECK_EQ(GwSpiSlave_Offer(&sim.slave, &f), 1);
    f.port = f.port == GW_PORT_CAN1 ? GW_PORT_CAN2 : GW_PORT_CAN1;
    CHECK(!GwT2can_Wants(&f, 0));
    f = inputs[i]; f.dlc--;
    CHECK(!GwT2can_Wants(&f, 0));
    f = inputs[i]; f.flags = GW_FRAME_FLAG_EXT;
    CHECK(!GwT2can_Wants(&f, 0));
    f.flags = GW_FRAME_FLAG_RTR;
    CHECK(!GwT2can_Wants(&f, 0));
    f.flags = GW_FRAME_FLAG_TX;
    CHECK(!GwT2can_Wants(&f, 0));
  }
  gw_can_frame_t f = inputs[1], out;
  f.data[0] = 1;
  CHECK_EQ(GwSpiSlave_Offer(&sim.slave, &f), 0); /* wrong visualization mux */
  f = inputs[4]; f.data[0] = 1;
  CHECK(!GwT2can_Wants(&f, 0)); /* still eligible for the independent Config v4 route */
  f = inputs[2]; f.port = GW_PORT_CAN2;
  CHECK_EQ(GwSpiSlave_Offer(&sim.slave, &f), 0); /* wrong bus, internal-only ID */
  for (uint32_t t = 100000; t < 110000; t += 1000) sim_transfer(&sim, t, 0, 0);
  unsigned n = 0;
  while (GwRing_Pop(&sim.mcu1_rx, &f) == 0)
  {
    int routed = GwRouter_Forward(cfg, buses, &f, &out, NULL);
    if (f.id == inputs[0].id || f.id == inputs[4].id)
    {
      CHECK(routed >= 0 && out.port == GW_PORT_CAN4 && out.id == f.id && out.dlc == f.dlc);
    }
    else
    {
      CHECK(!GwIdFilter_Has(filter, &f));
      CHECK_EQ(routed, -1); /* internal-only frames stay off CAN4 */
    }
    GwT2can_Observe(&ctx, &f, 110U, 110000U);
    n++;
  }
  CHECK_EQ(n, GW_T2CAN_SIGNALS);
  GwT2can_Encode(&ctx, 110U, 1, reply);
  CHECK(reply[0] == GW_ST_OK && reply[1] == 1 && reply[2] == 1);
  for (unsigned i = 0; i < GW_T2CAN_SIGNALS; i++)
  {
    const uint8_t *p = reply + 3 + i * 8;
    CHECK(gw_get_u16(p) <= 20U);
    CHECK_EQ(gw_get_u32(p + 2), raw[i]);
  }
  CHECK_EQ(gw_get_u16(reply + 3 + 3 * 8 + 6), 0x400F);
  f = inputs[0]; f.ts_us = 98000; f.data[7] = 0;
  GwT2can_Observe(&ctx, &f, 110U, 110000U);
  CHECK_EQ(ctx.samples[0].raw, 2); /* older frame cannot replace newer observation */
  GwT2can_Tick(&ctx, 2110U, 1);
  CHECK(!ctx.samples[0].valid);
  GwT2can_Observe(&ctx, &f, 2110U, 2110000U);
  CHECK(!ctx.samples[0].valid); /* stale input */
  f.ts_us = 2110000U;
  GwT2can_Observe(&ctx, &f, 2110U, 2110000U);
  CHECK(ctx.samples[0].valid);
  const gw_can_frame_t thermal[] = {
    {.port = GW_PORT_CAN2, .id = 0x212, .dlc = 8, .data = {8}},
    {.port = GW_PORT_CAN2, .id = 0x2E1, .dlc = 8, .data = {[7] = 128}},
    {.port = GW_PORT_CAN2, .id = 0x252, .dlc = 8, .data = {[4] = 0x22, 0x03}},
    {.port = GW_PORT_CAN2, .id = 0x241, .dlc = 7, .data = {42, 1}},
    {.port = GW_PORT_CAN2, .id = 0x2E5, .dlc = 8, .data = {[4] = 10}},
    {.port = GW_PORT_CAN2, .id = 0x266, .dlc = 8, .data = {[4] = 20}},
  };
  const uint32_t expected[] = {1, 1, 8020, 298, 800, 1600};
  uint8_t obs[4 + GW_THERMAL_SIGNALS * 8], enable = 1, disable = 0, bad = 2;
  CHECK_EQ(GwT2can_Thermal(&ctx, &bad, 1, 2110, 1, obs), 1);
  CHECK_EQ(obs[0], GW_ST_BAD_LEN);
  CHECK(!GwT2can_Wants(&thermal[2], ctx.thermal_enabled));
  CHECK_EQ(GwSpiSlave_Offer(&sim.slave, &thermal[2]), 0);
  CHECK_EQ(GwT2can_Thermal(&ctx, &enable, 1, 2110, 1, obs), sizeof(obs));
  sim.master.thermal_enabled = ctx.thermal_enabled;
  for (uint32_t t = 2110000; t < 2114000; t += 1000) sim_transfer(&sim, t, 0, 0);
  CHECK(sim.slave.thermal_enabled);
  for (unsigned i = 0; i < GW_THERMAL_SIGNALS; i++)
  {
    f = thermal[i];
    f.ts_us = 2114000;
    CHECK(GwT2can_Wants(&f, ctx.thermal_enabled));
    CHECK_EQ(GwSpiSlave_Offer(&sim.slave, &f), 1);
    int route = GwRouter_Forward(cfg, buses, &f, &out, NULL);
    if (i == 0) CHECK(route >= 0 && out.id == f.id && out.port == GW_PORT_C3);
    else CHECK_EQ(route, -1);
    f.flags = GW_FRAME_FLAG_TX;
    CHECK(!GwT2can_Wants(&f, 1));
    f = thermal[i]; f.port = GW_PORT_CAN1;
    CHECK(!GwT2can_Wants(&f, 1));
  }
  f = thermal[1]; f.data[0] = 1;
  CHECK(!GwT2can_Wants(&f, 1));
  for (uint32_t t = 2114000; t < 2120000; t += 1000) sim_transfer(&sim, t, 0, 0);
  while (GwRing_Pop(&sim.mcu1_rx, &f) == 0) GwT2can_Observe(&ctx, &f, 2120, 2120000);
  GwT2can_Thermal(&ctx, NULL, 0, 2120, 1, obs);
  CHECK(obs[0] == GW_ST_OK && obs[2] == 1 && obs[3] == 1);
  for (unsigned i = 0; i < GW_THERMAL_SIGNALS; i++)
  {
    CHECK_EQ(gw_get_u16(obs + 4 + i * 8), 6);
    CHECK_EQ(gw_get_u32(obs + 6 + i * 8), expected[i]);
  }
  GwT2can_Thermal(&ctx, NULL, 0, 4114, 1, obs);
  CHECK_EQ(gw_get_u16(obs + 4), UINT16_MAX);
  GwT2can_Thermal(&ctx, &disable, 1, 2121, 1, obs);
  CHECK(obs[3] == 0 && gw_get_u16(obs + 4) == UINT16_MAX);
  GwT2can_Thermal(&ctx, &enable, 1, 2122, 1, obs);
  CHECK_EQ(gw_get_u16(obs + 4), UINT16_MAX);

  for (unsigned i = 0; i < GW_SPI_ERR_STREAK_MAX; i++) GwSpiMaster_TransportError(&sim.master);
  CHECK(!GwSpiMaster_CfgSynced(&sim.master));
  GwT2can_Tick(&ctx, 2110U, GwSpiMaster_CfgSynced(&sim.master));
  GwT2can_Encode(&ctx, 2110U, 0, reply);
  CHECK(!reply[2] && gw_get_u16(reply + 3) == UINT16_MAX);
  for (uint32_t t = 2111000; t < 2116000; t += 1000) sim_transfer(&sim, t, 0, 0);
  CHECK(GwSpiMaster_CfgSynced(&sim.master));
  GwT2can_Encode(&ctx, 2116U, 1, reply);
  CHECK(reply[2] && gw_get_u16(reply + 3) == UINT16_MAX);
}

/* ------------------------------------------------------------------ hot-path equivalence */
/* O(1) forward index + telemetry-by-rule must equal the linear reference for every (port, ID, DLC). */
static void check_forward_index(const gw_config_t *cfg)
{
  static gw_fwd_index_t ix;
  static gw_telemetry_t lin, by_rule;
  GwRouter_BuildForwardIndex(cfg, &ix);
  GwTelemetry_Init(&lin, cfg);
  GwTelemetry_Init(&by_rule, cfg);
  const uint8_t maps[2][GW_CAR_PORT_COUNT] = {{GW_LOGICAL_BUS_1, GW_LOGICAL_BUS_2, GW_LOGICAL_BUS_3},
                                              {GW_LOGICAL_BUS_3, GW_LOGICAL_BUS_1, GW_LOGICAL_BUS_2}};
  unsigned mismatches = 0, hits = 0;
  for (unsigned m = 0; m < 2; m++)
    for (uint8_t port = GW_PORT_CAN1; port <= GW_PORT_C3; port++)
      for (uint32_t id = 0; id <= 0x800U; id++)
        for (uint8_t dlc = 0; dlc <= 9; dlc++)
        {
          gw_can_frame_t f = mkframe(port, id, dlc, (id & 0x3FFU) == 0x155U ? GW_FRAME_FLAG_RTR : 0, id);
          gw_can_frame_t a, b;
          memset(&a, 0, sizeof(a));
          memset(&b, 0, sizeof(b));
          int ref = GwRouter_Forward(cfg, maps[m], &f, &a, NULL);
          int fast = GwRouter_LookupForward(cfg, &ix, maps[m], &f);
          if (fast >= 0) GwRouter_ApplyForward(cfg, fast, &f, &b, NULL);
          if (ref != fast || memcmp(&a, &b, sizeof(a)) != 0) mismatches++;
          hits += ref >= 0;
          if (GW_IS_CAR_PORT(port))
          {
            GwTelemetry_Observe(&lin, maps[m][port - GW_PORT_CAN1], &f, id);
            GwTelemetry_ObserveRule(&by_rule, fast, &f, id);
          }
        }
  CHECK_EQ(mismatches, 0);
  CHECK(hits > 0 || !cfg->rule_count);
  CHECK(memcmp(lin.e, by_rule.e, sizeof(lin.e)) == 0 && lin.count == by_rule.count);
}

static void test_hot_paths(void)
{
  /* Router index: same-key DLC chains (config order), remaps, 24-entry telemetry cap, rule 95. */
  check_forward_index(&(gw_config_t){0});
  gw_config_t c = base_config();
  check_forward_index(&c);
  c = hw4_config();
  check_forward_index(&c);
  gw_config_t big = base_config();
  big.rule_count = GW_CFG_MAX_RULES;
  for (unsigned i = 0; i < GW_CFG_MAX_RULES; i++)
    big.rules[i] = FWD((uint8_t)(GW_LOGICAL_BUS_1 + i % 3U), (uint8_t)(1U + i % 8U), (uint16_t)(0x700U + i / 6U),
                       (uint16_t)(0x100U + i));
  big.rules[GW_CFG_MAX_RULES - 1U] = FWD(GW_LOGICAL_BUS_2, 0, 0x7FF, 0);
  big.rules[10] = REV(GW_LOGICAL_BUS_1, 8, 0x123, 0x7F0);
  check_forward_index(&big);
  static gw_fwd_index_t ix;
  GwRouter_BuildForwardIndex(&big, &ix);
  const uint8_t buses[] = {GW_LOGICAL_BUS_1, GW_LOGICAL_BUS_2, GW_LOGICAL_BUS_3};
  gw_can_frame_t f = mkframe(GW_PORT_CAN2, 0x7FF, 5, 0, 0);
  CHECK_EQ(GwRouter_LookupForward(&big, &ix, buses, &f), GW_CFG_MAX_RULES - 1U);
  f = mkframe(GW_PORT_CAN1, 0x7FF, 5, GW_FRAME_FLAG_EXT, 0);
  CHECK_EQ(GwRouter_LookupForward(&big, &ix, buses, &f), -1);
  f = mkframe(GW_PORT_CAN1, 0x1700, 5, 0, 0); /* > 11 bit without EXT: never indexes past the table */
  CHECK_EQ(GwRouter_LookupForward(&big, &ix, buses, &f), -1);

  /* Go-back-N duplicates inside [expect - WINDOW, expect) never force a resync (no re-delivery). */
  static spi_sim_t sim;
  sim_init(&sim);
  for (uint32_t t = 0; t < 8; t++)
  {
    gw_can_frame_t g = mkframe(GW_PORT_CAN1, 0x100 + t, 8, 0, t);
    GwRing_Push(&sim.mcu2_tx, &g);
    sim_transfer(&sim, t * 1000U, 0, 0);
  }
  uint8_t pkt[GW_SPI_XFER_SIZE];
  gw_spi_hdr_t h = {.msg_type = GW_SPI_MSG_DATA, .role = GW_ROLE_MCU2, .count = 1};
  uint8_t rec[GW_FRAME_RECORD_SIZE];
  gw_can_frame_t g = mkframe(GW_PORT_CAN1, 0x55, 8, 0, 0);
  GwFrame_Encode(rec, &g);
  uint32_t frames = sim.master.frames_rx, dup = sim.master.rx_dup;
  for (unsigned i = 0; i < 64; i++)
  {
    h.seq = (uint16_t)(sim.master.expect_seq - 1U - (i % GW_SPI_WINDOW));
    GwSpi_Encode(pkt, &h, rec, sizeof(rec));
    CHECK_EQ(GwSpiMaster_Receive(&sim.master, pkt, &sim.mcu1_rx), 0);
  }
  CHECK(sim.master.synced && sim.master.ooo_run == 0 && sim.master.frames_rx == frames &&
        sim.master.rx_dup == dup + 64U);
  for (unsigned i = 0; i < 16; i++) /* outside the window (MCU2 reboot): resync after 16 */
  {
    h.seq = (uint16_t)(sim.master.expect_seq + 1000U);
    GwSpi_Encode(pkt, &h, rec, sizeof(rec));
    (void)GwSpiMaster_Receive(&sim.master, pkt, &sim.mcu1_rx);
  }
  CHECK(!sim.master.synced);

  /* Slave link fault latch (MCU2 CAN TX hold-off input): set by a bad packet, cleared by a valid one. */
  sim_init(&sim);
  sim_transfer(&sim, 0, 0, 0);
  CHECK(!sim.slave.link_fault);
  sim_transfer(&sim, 1000, 1, 0);
  CHECK(sim.slave.link_fault && sim.slave.master_mode == GW_MODE_SAFE_LISTEN);
  sim_transfer(&sim, 2000, 0, 0);
  CHECK(!sim.slave.link_fault);

  /* Bus-quiet window: due only after GW_QUIET_MS without activity, once per window. */
  gw_quiet_t q = {0};
  CHECK(!GwQuiet_Due(&q, 5, 100));
  CHECK(!GwQuiet_Due(&q, 5, 100 + GW_QUIET_MS - 1U));
  CHECK(GwQuiet_Due(&q, 5, 100 + GW_QUIET_MS));
  CHECK(!GwQuiet_Due(&q, 5, 100 + GW_QUIET_MS + 1U));
  CHECK(!GwQuiet_Due(&q, 6, 100 + 2U * GW_QUIET_MS));     /* traffic restarts the window */
  CHECK(!GwQuiet_Due(&q, 6, 100 + 3U * GW_QUIET_MS - 1U));
  CHECK(GwQuiet_Due(&q, 6, 100 + 3U * GW_QUIET_MS));
  q = (gw_quiet_t){7, UINT32_MAX - 10U};                 /* tick wrap */
  CHECK(!GwQuiet_Due(&q, 7, 5));
  CHECK(GwQuiet_Due(&q, 7, GW_QUIET_MS - 11U));

  /* T2CAN tick: idle no-op, throttled age sweep, immediate invalidation on loss of availability. */
  gw_t2can_t t2 = {0};
  gw_can_frame_t beh = {.port = GW_PORT_CAN1, .id = 0x24A, .dlc = 8, .ts_us = 1000000U, .data = {[7] = 2}};
  GwT2can_Tick(&t2, 50U, 1);
  CHECK(!t2.live && t2.swept_ms == 0);
  GwT2can_Observe(&t2, &beh, 1000U, 1000000U);
  CHECK(t2.live && t2.samples[0].valid);
  GwT2can_Tick(&t2, 1000U, 1);
  CHECK(t2.samples[0].valid && t2.swept_ms == 1000U);
  GwT2can_Tick(&t2, 3000U, 1); /* 2 s old and the last sweep was 2 s ago: cleared */
  CHECK(!t2.samples[0].valid && !t2.live);
  GwT2can_Observe(&t2, &beh, 1000U, 1000000U);
  GwT2can_Tick(&t2, 1100U, 1);
  CHECK(t2.samples[0].valid && t2.swept_ms == 1100U);
  GwT2can_Tick(&t2, 1100U + GW_T2CAN_SWEEP_MS - 1U, 1);
  CHECK(t2.swept_ms == 1100U);
  GwT2can_Tick(&t2, 1101U, 0); /* falling edge: immediate, not throttled */
  CHECK(!t2.samples[0].valid && !t2.live);
  /* A valid sample left from > 24.8 days ago (signed wrap) cannot block a fresh observation. */
  t2 = (gw_t2can_t){0};
  GwT2can_Observe(&t2, &beh, 1000U, 1000000U);
  beh.ts_us = 5000000U;
  beh.data[7] = 1;
  GwT2can_Observe(&t2, &beh, 1000U + 0x80000000U, 5000000U);
  CHECK(t2.samples[0].valid && t2.samples[0].raw == 1 && t2.samples[0].at_ms == 1000U + 0x80000000U);
}

/* Image produced by the Python host encoder from hw4_modely_2024_config.json (test_host_tools.py). */
static int run_real_config(const char *path)
{
  static uint8_t img[GW_CFG_IMAGE_SIZE + 1];
  static gw_config_t cfg;
  FILE *fp = fopen(path, "rb");
  if (!fp) { printf("FAIL cannot open %s\n", path); return 1; }
  size_t n = fread(img, 1, sizeof(img), fp);
  fclose(fp);
  int rc = GwConfig_Parse(img, n, &cfg);
  CHECK_EQ(rc, GW_CFG_OK);
  if (rc != GW_CFG_OK) return 1;
  unsigned fwd = 0, rev = 0, remap = 0;
  for (unsigned i = 0; i < cfg.rule_count; i++)
  {
    fwd += cfg.rules[i].dir == GW_RULE_FORWARD;
    rev += cfg.rules[i].dir == GW_RULE_REVERSE;
    remap += cfg.rules[i].remap_id != 0U;
  }
  CHECK_EQ(fwd + rev, cfg.rule_count);
  int pinned = cfg.expected_port_map[0] && cfg.expected_port_map[1] && cfg.expected_port_map[2];
  CHECK_EQ(identify_all_perms(&cfg), pinned ? 1 : 6); /* a pinned harness identifies exactly one wiring */
  CHECK(memcmp(cfg.fps, k_hw4_fps, sizeof(k_hw4_fps)) == 0 && cfg.fp_count == 24);
  uint8_t need = GwRouter_CarTxNeededMask(&cfg, cfg.expected_port_map, GW_MODE_BIDIR_ACTIVE);
  /* every reverse rule exit verifies on MCU2 and is the only TX-capable car port set */
  unsigned verified = 0;
  for (unsigned i = 0; i < cfg.rule_count; i++)
  {
    const gw_rule_t *r = &cfg.rules[i];
    if (r->dir != GW_RULE_REVERSE) continue;
    gw_can_frame_t in = mkframe(GW_PORT_C3, GwRule_C3Id(r), r->dlc, 0, 0), out;
    int ri = GwRouter_MatchReverse(&cfg, cfg.expected_port_map, &in, &out, GW_PHASE, GW_MODE_BIDIR_ACTIVE);
    CHECK_EQ(ri, (int)i);
    verified += (unsigned)GwRouter_VerifyCarTx(&cfg, cfg.expected_port_map, &out, GW_PHASE, GW_MODE_BIDIR_ACTIVE);
    CHECK(need & (1U << out.port));
  }
  CHECK_EQ(verified, rev);
  /* rev 4 HW4 Chassis-only read-only diagnostics: exact bus/DLC, unchanged ID/payload, never reversed.
   * Needs a pinned map (indexing by expected_port_map - CAN1 is UB for GW_PORT_NONE); rev <= 3 predates them. */
  unsigned diag_checked = 0;
  if (cfg.revision >= 4U && pinned)
  {
    CHECK_EQ(need, 0x04); /* rev 4 diagnostics add no car TX port */
    uint8_t bus_of_expected[GW_CAR_PORT_COUNT];
    for (unsigned b = 0; b < GW_LOGICAL_BUS_COUNT; b++)
      bus_of_expected[cfg.expected_port_map[b] - GW_PORT_CAN1] = (uint8_t)(GW_LOGICAL_BUS_1 + b);
    static const uint32_t diag_ids[] = {0x5D9U, 0x389U, 0x5E9U};
    for (unsigned i = 0; i < 3; i++)
    {
      gw_can_frame_t in, out;
      for (uint8_t bus = GW_LOGICAL_BUS_1; bus <= GW_LOGICAL_BUS_3; bus++)
      {
        uint8_t port = cfg.expected_port_map[bus - GW_LOGICAL_BUS_1];
        in = mkframe(port, diag_ids[i], 8, 0, 0);
        memset(&out, 0, sizeof(out));
        int routed = GwRouter_Forward(&cfg, bus_of_expected, &in, &out, NULL);
        if (bus == GW_LOGICAL_BUS_1)
        {
          CHECK(routed >= 0 && cfg.rules[routed].remap_id == 0U);
          CHECK(out.port == GW_PORT_C3 && out.id == in.id && out.dlc == 8 && memcmp(out.data, in.data, 8) == 0);
        }
        else
        {
          CHECK_EQ(routed, -1); /* Vehicle/Party copy (incl. Party 0x389) never duplicates onto C3 */
        }
        for (uint8_t dlc = 1; dlc < 8; dlc++)
        {
          in = mkframe(port, diag_ids[i], dlc, 0, 0);
          CHECK_EQ(GwRouter_Forward(&cfg, bus_of_expected, &in, &out, NULL), -1);
        }
        in = mkframe(port, diag_ids[i], 8, 0, 0);
        CHECK(!GwRouter_VerifyCarTx(&cfg, cfg.expected_port_map, &in, GW_PHASE, GW_MODE_BIDIR_ACTIVE));
      }
      for (uint8_t dlc = 1; dlc <= 8; dlc++)
      {
        in = mkframe(GW_PORT_C3, diag_ids[i], dlc, 0, 0);
        CHECK_EQ(GwRouter_MatchReverse(&cfg, cfg.expected_port_map, &in, &out, GW_PHASE, GW_MODE_BIDIR_ACTIVE),
                 GW_REV_NO_MATCH);
        CHECK_EQ(GwRouter_Forward(&cfg, bus_of_expected, &in, &out, NULL), -1);
      }
      diag_checked++;
    }
    CHECK_EQ(GwRouter_CarTxNeededMask(&cfg, cfg.expected_port_map, GW_MODE_BIDIR_ACTIVE), 0x04);
    printf("real config: rev4 diagnostics checked=%u\n", diag_checked);
  }
  test_t2can(&cfg, img);
  check_forward_index(&cfg);
  printf("real config: OK rules=%u forward=%u reverse=%u remapped=%u fps=%u reverse_tx=%u car_tx_mask=0x%02X hash=0x%08X\n",
         cfg.rule_count, fwd, rev, remap, cfg.fp_count, (unsigned)(cfg.flags & GW_CFG_FLAG_ENABLE_REVERSE_TX),
         (unsigned)need, (unsigned)GwConfig_ImageHash(img));
  return 0;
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
  CHECK_EQ(GwOtaGate_Poll(&g, 0, 0, 0), 0);
  GwOtaGate_Request(&g, 1000, 5000);
  CHECK_EQ(GwOtaGate_Poll(&g, 1050, 4990, 0), 0);
  CHECK_EQ(GwOtaGate_Poll(&g, 1400, 4999, 0), 0); /* 400 ms later, ACK still not sent: no reset */
  CHECK_EQ(GwOtaGate_Poll(&g, 1410, 5000, 0), 0); /* ACK completed: countdown starts now */
  CHECK_EQ(GwOtaGate_Poll(&g, 1509, 5000, 0), 0);
  CHECK_EQ(GwOtaGate_Poll(&g, 1510, 5000, 0), 1);
  /* fallback when host disconnects and the IN transfer never completes */
  gw_ota_gate_t g2 = {0};
  GwOtaGate_Request(&g2, 0xFFFFFF00UL, 10);
  CHECK_EQ(GwOtaGate_Poll(&g2, (uint32_t)(0xFFFFFF00UL + GW_OTA_FALLBACK_MS - 1U), 0, 1), 0);
  CHECK_EQ(GwOtaGate_Poll(&g2, (uint32_t)(0xFFFFFF00UL + GW_OTA_FALLBACK_MS), 0, 1), 1);
}


/* ------------------------------------------------------------------ feature rewrite */
/* Byte-for-byte expectations for the seven switches: only the listed data bytes may move and
 * every other byte must survive untouched (none of these frames carries a counter/checksum). */
static void test_feature_rewrite(void)
{
  gw_feature_state_t st;
  gw_feature_settings_t s;
  gw_can_frame_t f;
  uint8_t pay[8];

  s.enabled_mask = 0;
  s.target_c = 40;
  GwFeat_StateInit(&st);
  CHECK_EQ(st.das_state, 0xFF);
  CHECK_EQ(st.trip_id_known, 1); /* HW4 template: 0x347 assumed until 0x082 is seen */
  CHECK_EQ(st.trip_hw4, 1);
  CHECK_EQ(st.ap_active, 0);

  const uint8_t mux0[8] = {0x00, 0x00, 0x00, 0x3C, 0x20, 0x01, 0x01, 0x80};
  const uint8_t mux2[8] = {0x02, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x80};

  /* FSD visualisation, mux 0: 0x3FD data[5] bit 6 only */
  f = mkframe(GW_PORT_C3, GW_FEAT_ID_DAS_CTRL, 8, 0, 0);
  memcpy(f.data, mux0, 8);
  s.enabled_mask = GW_FEAT_BIT_FSD;
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[5], 0x41);
  CHECK_EQ(f.data[4], mux0[4]); /* TLSSC bits untouched while that switch is clear */
  CHECK_EQ(f.data[0], mux0[0]);

  /* switch off: the frame is forwarded byte-for-byte */
  f = mkframe(GW_PORT_C3, GW_FEAT_ID_DAS_CTRL, 8, 0, 0);
  memcpy(f.data, mux0, 8);
  s.enabled_mask = 0;
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK(!memcmp(f.data, mux0, 8));

  /* FSD visualisation, mux 2: 0x3FD data[7] bits 4..6 -> 1 (Normal) */
  f = mkframe(GW_PORT_C3, GW_FEAT_ID_DAS_CTRL, 8, 0, 0);
  memcpy(f.data, mux2, 8);
  s.enabled_mask = GW_FEAT_BIT_FSD;
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[7], 0x90);

  /* FSD visualisation with AP auto-pause: paused when DAS unknown or AP active, active when non-AP */
  s.enabled_mask = (uint16_t)(GW_FEAT_BIT_FSD | GW_FEAT_BIT_FSD_AP_PAUSE);
  f = mkframe(GW_PORT_C3, GW_FEAT_ID_DAS_CTRL, 8, 0, 0);
  memcpy(f.data, mux0, 8);
  GwFeat_RewriteFrame(&f, &s, &st); /* das_state == 0xFF -> paused */
  CHECK_EQ(f.data[5], mux0[5]);
  gw_can_frame_t das_nonap = mkframe(GW_PORT_CAN1, 0x399, 8, 0, 0);
  das_nonap.data[0] = 2; /* available, not active */
  GwFeat_ObserveState(&st, &das_nonap, 500);
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[5], 0x41);
  das_nonap.data[0] = 3; /* AP active -> paused */
  GwFeat_ObserveState(&st, &das_nonap, 600);
  memcpy(f.data, mux0, 8);
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[5], mux0[5]);
  memcpy(f.data, mux2, 8);
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[7], mux2[7]);

  /* R79 / EU Unlock + Summon on 0x3FD mux 1 (r79_fixed_policy_pure.h) */
  const uint8_t mux1[8] = {0x01, 0x11, 0xFF, 0x22, 0x33, 0x05, 0x44, 0x55};
  f = mkframe(GW_PORT_C3, GW_FEAT_ID_DAS_CTRL, 8, 0, 0);
  memcpy(f.data, mux1, 8);
  s.enabled_mask = GW_FEAT_BIT_R79;
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[2], (uint8_t)(0xFF & ~0x08)); /* bit 19 cleared, bit 18 preserved */
  CHECK_EQ(f.data[5], (uint8_t)(0x05 | 0x80));  /* bit 47 set */
  CHECK_EQ(f.data[0], mux1[0]);
  CHECK_EQ(f.data[7], mux1[7]);
  memcpy(f.data, mux1, 8);
  s.enabled_mask = (uint16_t)(GW_FEAT_BIT_R79 | GW_FEAT_BIT_SUMMON_FORCE0);
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[2], (uint8_t)(0xFF & ~(0x08 | 0x04))); /* bit 19 and bit 18 cleared */
  CHECK_EQ(f.data[5], (uint8_t)(0x05 | 0x80));
  s.enabled_mask = GW_FEAT_BIT_FSD;

  /* A physical car-port output is never modified. */
  f.port = GW_PORT_CAN2;
  memcpy(f.data, mux2, 8);
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK(!memcmp(f.data, mux2, 8));

  /* only classic data frames are rewritten */
  f = mkframe(GW_PORT_C3, GW_FEAT_ID_DAS_CTRL, 8, GW_FRAME_FLAG_EXT, 0);
  memcpy(f.data, mux0, 8);
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK(!memcmp(f.data, mux0, 8));
  f = mkframe(GW_PORT_C3, GW_FEAT_ID_DAS_CTRL, 7, 0, 0);
  memcpy(f.data, mux0, 8);
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[5], mux0[5]);

  /* TLSSC overlay: 0x3FD mux0 data[4] bits 6/7, requires fresh AP or ACC engagement */
  GwFeat_StateInit(&st);
  gw_can_frame_t das = mkframe(GW_PORT_CAN1, 0x399, 8, 0, 0);
  das.data[0] = 5; /* ACTIVE_NAV: AP active and NOA active */
  GwFeat_ObserveState(&st, &das, 1000);
  CHECK_EQ(st.ap_active, 1);
  CHECK_EQ(st.noa_active, 1);
  das.data[0] = 2; /* not AP */
  GwFeat_ObserveState(&st, &das, 1100);
  CHECK_EQ(st.ap_active, 0);
  das.data[0] = 5;
  GwFeat_ObserveState(&st, &das, 1200);

  f = mkframe(GW_PORT_C3, GW_FEAT_ID_DAS_CTRL, 8, 0, 0);
  memcpy(f.data, mux0, 8);
  s.enabled_mask = GW_FEAT_BIT_TLSSC;
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[4], (uint8_t)(mux0[4] | 0xC0));

  /* already asserted: idempotent */
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[4], (uint8_t)(mux0[4] | 0xC0));
  /* Each incoming stock frame is independent, even after an earlier overlay. */
  s.enabled_mask = 0;
  f.data[4] = 0x40;
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[4], 0x40);

  /* a stock assertion is never stomped when this gateway never owned it */
  f = mkframe(GW_PORT_C3, GW_FEAT_ID_DAS_CTRL, 8, 0, 0);
  memcpy(f.data, mux0, 8);
  f.data[4] = (uint8_t)(mux0[4] | 0xC0);
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[4], (uint8_t)(mux0[4] | 0xC0));

  /* NOA pause veto: TLSSC requested, NOA active, pause bit set -> no assertion */
  f = mkframe(GW_PORT_C3, GW_FEAT_ID_DAS_CTRL, 8, 0, 0);
  memcpy(f.data, mux0, 8);
  s.enabled_mask = (uint8_t)(GW_FEAT_BIT_TLSSC | GW_FEAT_BIT_NOA);
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[4], mux0[4]);
  /* same switches with NOA inactive -> asserted */
  das.data[0] = 3; /* ACTIVE: AP without NOA */
  GwFeat_ObserveState(&st, &das, 1300);
  CHECK_EQ(st.ap_active, 1);
  CHECK_EQ(st.noa_active, 0);
  f = mkframe(GW_PORT_C3, GW_FEAT_ID_DAS_CTRL, 8, 0, 0);
  memcpy(f.data, mux0, 8);
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[4], (uint8_t)(mux0[4] | 0xC0));

  GwFeat_ExpireState(&st, 1300 + GW_FEAT_DAS_FRESH_MS + 1);
  CHECK_EQ(st.ap_active, 0);
  CHECK_EQ(st.noa_active, 0);
  f.data[4] = 0;
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[4], 0); /* neither AP nor ACC confirmed */

  GwFeat_StateInit(&st);
  das.data[0] = 2; /* AP available, not engaged */
  GwFeat_ObserveState(&st, &das, 3000);
  gw_can_frame_t acc = mkframe(GW_PORT_CAN1, 0x2B9, 8, 0, 0);
  for (unsigned raw = 0; raw < 16; raw++)
  {
    acc.data[1] = (uint8_t)(raw << 4);
    GwFeat_ObserveState(&st, &acc, 3000);
    f.data[4] = 0;
    GwFeat_RewriteFrame(&f, &s, &st);
    CHECK_EQ(f.data[4], raw == 3 || raw == 4 ? GW_FEAT_TLSSC_MASK : 0);
  }
  acc.data[1] = 4U << 4;
  GwFeat_ObserveState(&st, &acc, 3000);
  GwFeat_ExpireState(&st, 3101);
  f.data[4] = 0;
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[4], 0); /* stale ACC and standby AP */
  GwFeat_StateInit(&st);
  GwFeat_ObserveState(&st, &acc, 3200);
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[4], 0); /* pause-in-NOA requires known DAS status */
  s.enabled_mask = GW_FEAT_BIT_TLSSC;
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[4], GW_FEAT_TLSSC_MASK);

  /* highway pause: 0x238 needs gpsRoadMatch + two consecutive controlledAccess frames */
  gw_feature_state_t hw;
  GwFeat_StateInit(&hw);
  gw_can_frame_t road = mkframe(GW_PORT_CAN2, 0x238, 8, 0, 0);
  road.data[3] = 0x10; /* gpsRoadMatch trusted */
  road.data[4] = 0x20; /* controlledAccess */
  GwFeat_ObserveState(&hw, &road, 2000);
  CHECK_EQ(hw.highway_confirmed, 0);
  GwFeat_ObserveState(&hw, &road, 2100);
  CHECK_EQ(hw.highway_confirmed, 1);
  road.data[3] = 0x00; /* untrusted frame resets the hysteresis outright */
  GwFeat_ObserveState(&hw, &road, 2200);
  CHECK_EQ(hw.highway_confirmed, 0);
  road.data[3] = 0x10;
  GwFeat_ObserveState(&hw, &road, 2300);
  GwFeat_ObserveState(&hw, &road, 2400);
  CHECK_EQ(hw.highway_confirmed, 1);
  s.enabled_mask = (uint8_t)(GW_FEAT_BIT_TLSSC | GW_FEAT_BIT_HIGHWAY);
  hw.ap_active = 1;
  f = mkframe(GW_PORT_C3, GW_FEAT_ID_DAS_CTRL, 8, 0, 0);
  memcpy(f.data, mux0, 8);
  GwFeat_RewriteFrame(&f, &s, &hw);
  CHECK_EQ(f.data[4], mux0[4]);
  /* stale road context fails open: the overlay is asserted again */
  GwFeat_ExpireState(&hw, 2400 + GW_FEAT_ROAD_FRESH_MS + 1);
  CHECK_EQ(hw.highway_confirmed, 0);
  das.data[0] = 3;
  GwFeat_ObserveState(&hw, &das, 2400 + GW_FEAT_ROAD_FRESH_MS + 1);
  GwFeat_RewriteFrame(&f, &s, &hw);
  CHECK_EQ(f.data[4], (uint8_t)(mux0[4] | 0xC0));

  /* TLSSC Restore: byte0 high two bits kept, low six bits forced to 0x1B, other bytes verbatim */
  const uint8_t cfg331[6] = {0x24, 0x00, 0x00, 0x00, 0x00, 0x00};
  f = mkframe(GW_PORT_C3, GW_FEAT_ID_DAS_CONFIG, 6, 0, 0);
  memcpy(f.data, cfg331, 6);
  s.enabled_mask = 0;
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[0], 0x24);
  s.enabled_mask = GW_FEAT_BIT_RESTORE;
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[0], 0x1B);
  f = mkframe(GW_PORT_C3, GW_FEAT_ID_DAS_CONFIG, 6, 0, 0);
  memcpy(f.data, cfg331, 6);
  f.data[0] = 0xE4; /* high bits 0xC0 preserved */
  GwFeat_RewriteFrame(&f, &s, &st);
  CHECK_EQ(f.data[0], 0xDB);
  CHECK(!memcmp(f.data + 1, cfg331 + 1, 5));

  /* Four stock lane-change features: 0x293 Auto Lane Change Enable (+checksum) & 0x3F8 compositor. */
  GwFeat_StateInit(&st);
  const uint8_t stock293[8] = {0x01, 0x0C, 0x15, 0x90, 0x55, 0x15, 0x5F, 0x10};
  const uint8_t stock3f8[8] = {0x03, 0x08, 0x88, 0x00, 0x19, 0x3D, 0xDC, 0x24};
  s.enabled_mask = (uint16_t)(GW_FEAT_BIT_ALC_ENABLE | GW_FEAT_BIT_CONFIRM_FREE |
                              GW_FEAT_BIT_OFF_HWY_ALC | (3U << GW_FEAT_BLIND_SPOT_SHIFT));
  /* AP inactive: neither 0x293 nor 0x3F8 is modified. */
  f = mkframe(GW_PORT_CAN1, GW_FEAT_ID_CHASSIS_CTRL, 8, 0, 0);
  memcpy(f.data, stock293, 8);
  CHECK_EQ(GwFeat_RewriteCarFrame(&f, GW_PORT_CAN1, &s, &st), 0);
  CHECK(!memcmp(f.data, stock293, 8));
  f = mkframe(GW_PORT_CAN1, GW_FEAT_ID_ASSIST_CTRL, 8, 0, 0);
  memcpy(f.data, stock3f8, 8);
  CHECK_EQ(GwFeat_RewriteCarFrame(&f, GW_PORT_CAN1, &s, &st), 0);
  CHECK(!memcmp(f.data, stock3f8, 8));
  /* AP active: 0x293 bits 24..25 -> 1 + 8-bit sum checksum; 0x3F8 clears bit1, sets bit56, bits52..53 -> 2 (Mad Max). */
  das.data[0] = 3;
  GwFeat_ObserveState(&st, &das, 3000);
  f = mkframe(GW_PORT_CAN1, GW_FEAT_ID_CHASSIS_CTRL, 8, 0, 0);
  memcpy(f.data, stock293, 8);
  CHECK_EQ(GwFeat_RewriteCarFrame(&f, GW_PORT_CAN1, &s, &st), 1);
  CHECK_EQ(f.data[3], 0x91);
  CHECK_EQ(f.data[7], 0x11); /* 0x10 + 1 */
  f = mkframe(GW_PORT_CAN1, GW_FEAT_ID_ASSIST_CTRL, 8, 0, 0);
  memcpy(f.data, stock3f8, 8);
  CHECK_EQ(GwFeat_RewriteCarFrame(&f, GW_PORT_CAN1, &s, &st), 1);
  CHECK_EQ(f.data[0], 0x01); /* bit 1 cleared */
  CHECK_EQ(f.data[6], 0xEC); /* bits 52..53: 1 -> 2 (Mad Max) */
  CHECK_EQ(f.data[7], 0x25); /* bit 56 set */

  /* injected payloads are the reference constants, verbatim */
  const uint8_t hw4[8] = {0xAF, 0x24, 0x9D, 0x1D, 0xFF, 0x03, 0xF2, 0x07};
  const uint8_t std[8] = {0xAB, 0x50, 0xC8, 0x13, 0xFF, 0x03, 0x8E, 0x14};
  GwFeat_PreheatPayload(pay, 1);
  CHECK(!memcmp(pay, hw4, 8));
  GwFeat_PreheatPayload(pay, 0);
  CHECK(!memcmp(pay, std, 8));
  GwFeat_ServicePayload(pay, 1);
  CHECK_EQ(pay[5], 0x80);
  CHECK_EQ(pay[0], 0);
  CHECK_EQ(pay[7], 0);
  GwFeat_ServicePayload(pay, 0);
  uint8_t zero[8] = {0};
  CHECK(!memcmp(pay, zero, 8));

  /* preheat scheduler: 15 s boot delay, 100 ms period, 0x212 BMS interlock, auto-off at target */
  GwFeat_StateInit(&st);
  s.enabled_mask = GW_FEAT_BIT_HEAT;
  CHECK_EQ(GwFeat_PreheatDue(1000, 0, 0, &s, &st), 0);
  CHECK_EQ(GwFeat_PreheatDue(15000, 0, 0, &s, &st), 0);
  st.pack_temp_valid = 1;
  st.pack_temp_ms = 15000;
  CHECK_EQ(GwFeat_PreheatDue(15000, 0, 0, &s, &st), 0); /* BMS 0x212 not yet seen: fail-closed */
  gw_can_frame_t bms = mkframe(GW_PORT_CAN2, 0x212, 8, 0, 0);
  bms.data[0] = 0x00; /* BMS denies preheat */
  GwFeat_ObserveState(&st, &bms, 15000);
  CHECK_EQ(GwFeat_PreheatDue(15000, 0, 0, &s, &st), 0);
  bms.data[0] = 0x08; /* BMS permits preheat */
  GwFeat_ObserveState(&st, &bms, 15000);
  CHECK_EQ(GwFeat_PreheatDue(15000, 0, 0, &s, &st), 1);
  CHECK_EQ(GwFeat_PreheatDue(15100, 0, 15050, &s, &st), 0);
  CHECK_EQ(GwFeat_PreheatDue(15150, 0, 15050, &s, &st), 1);
  gw_can_frame_t pt = mkframe(GW_PORT_CAN2, 0x332, 6, 0, 0);
  pt.data[0] = 0x20; /* mux 0 */
  pt.data[4] = 0x7A; /* 122 * 0.5 - 40 = 21 C */
  GwFeat_ObserveState(&st, &pt, 20000);
  GwFeat_ObserveState(&st, &bms, 20000);
  CHECK_EQ(st.pack_temp_valid, 1);
  CHECK_EQ(GwFeat_PreheatDue(20100, 0, 0, &s, &st), 1);
  pt.data[4] = 160; /* 40 C: the configured target */
  GwFeat_ObserveState(&st, &pt, 20200);
  CHECK_EQ(GwFeat_PreheatDue(20300, 0, 0, &s, &st), 0);
  GwFeat_ExpireState(&st, 20200 + GW_FEAT_PACK_TEMP_FRESH_MS + 1);
  CHECK_EQ(st.pack_temp_valid, 0);
  CHECK_EQ(st.bms_valid, 0);
  CHECK_EQ(st.bms_permitted, 0);
  CHECK_EQ(GwFeat_PreheatDue(20200 + GW_FEAT_PACK_TEMP_FRESH_MS + 2, 0, 0, &s, &st), 0);
  s.enabled_mask = 0;
  CHECK_EQ(GwFeat_PreheatDue(30000, 0, 0, &s, &st), 0);

  /* the car's own request latch: 0x082 wins outright over the HW4 0x347 default */
  GwFeat_StateInit(&st);
  st.trip_id_known = 0;
  st.trip_hw4 = 0;
  s.enabled_mask = GW_FEAT_BIT_HEAT;
  CHECK_EQ(GwFeat_PreheatDue(20000, 0, 0, &s, &st), 0);
  gw_can_frame_t trip = mkframe(GW_PORT_CAN2, GW_FEAT_ID_PREHEAT_STD, 8, 0, 0);
  GwFeat_ObserveState(&st, &trip, 20000);
  CHECK_EQ(st.trip_id_known, 1);
  CHECK_EQ(st.trip_hw4, 0);
  pt.data[4] = 122;
  GwFeat_ObserveState(&st, &pt, 20000);
  GwFeat_ObserveState(&st, &bms, 20000);
  CHECK_EQ(GwFeat_PreheatDue(20000, 0, 0, &s, &st), 1);

  /* TLSSC anti-reboot backfill FSM (power-on, bus recovery, >15 s silence, 10 Hz / 60 s / 600 frames, backoff). */
  gw_restore_backfill_t bf;
  gw_das_cfg_cache_t cache = {0};
  gw_can_frame_t out_f = {.port = GW_PORT_CAN1, .ts_us = 999U};
  GwFeat_RestoreInit(&bf);
  s.enabled_mask = GW_FEAT_BIT_RESTORE;
  CHECK_EQ(GwFeat_RestoreDue(&bf, &s, &cache, 1000U, &out_f), 0); /* uncached: never fabricate */
  cache.valid = 1U;
  const uint8_t raw_das[GW_DAS_CFG_DLC] = {0xD7, 0x11, 0x22, 0x33, 0x44, 0x55};
  memcpy(cache.data, raw_das, GW_DAS_CFG_DLC);
  /* Restore disabled: never emits. */
  s.enabled_mask = 0U;
  CHECK_EQ(GwFeat_RestoreDue(&bf, &s, &cache, 1000U, &out_f), 0);
  /* Power-on trigger: emits immediately at 10 Hz, patched to 0x1B while preserving bits 7..6 and bytes 1..5. */
  s.enabled_mask = GW_FEAT_BIT_RESTORE;
  CHECK_EQ(GwFeat_RestoreDue(&bf, &s, &cache, 2000U, &out_f), 1);
  CHECK(out_f.port == GW_PORT_CAN1 && out_f.ts_us == 999U && out_f.id == GW_FEAT_ID_DAS_CONFIG &&
        out_f.dlc == 6U && out_f.flags == 0U && out_f.data[0] == 0xDBU &&
        !memcmp(out_f.data + 1, raw_das + 1, 5));
  GwFeat_RestoreOnTx(&bf, 2000U);
  CHECK_EQ(GwFeat_RestoreDue(&bf, &s, &cache, 2099U, &out_f), 0);
  CHECK_EQ(GwFeat_RestoreDue(&bf, &s, &cache, 2100U, &out_f), 1);
  GwFeat_RestoreOnTx(&bf, 2100U);
  /* Native vehicle frame recovers mid-backfill -> immediate backoff. */
  GwFeat_RestoreOnCarRx(&bf, 2150U);
  CHECK_EQ(bf.phase, GW_RESTORE_QUIET_WAIT);
  CHECK_EQ(GwFeat_RestoreDue(&bf, &s, &cache, 2200U, &out_f), 0);
  /* Car silence <= 15 s stays quiet; > 15 s opens a 600-frame / 60 s window and exhausts cleanly. */
  CHECK_EQ(GwFeat_RestoreDue(&bf, &s, &cache, 2150U + GW_FEAT_RESTORE_SILENCE_MS, &out_f), 0);
  unsigned emitted = 0;
  uint32_t t_ms = 2150U + GW_FEAT_RESTORE_SILENCE_MS + 1U;
  for (unsigned step = 0; step < 700U; step++)
  {
    if (GwFeat_RestoreDue(&bf, &s, &cache, t_ms, &out_f))
    {
      GwFeat_RestoreOnTx(&bf, t_ms);
      emitted++;
    }
    t_ms += GW_FEAT_RESTORE_PERIOD_MS;
  }
  CHECK_EQ(emitted, GW_FEAT_RESTORE_MAX_FRAMES);
  CHECK_EQ(bf.phase, GW_RESTORE_EXHAUSTED);
  /* Stays quiet after exhaustion even if silence continues indefinitely. */
  CHECK_EQ(GwFeat_RestoreDue(&bf, &s, &cache, t_ms + 30000U, &out_f), 0);
  /* Native frame resumes -> silence cycle re-arms for a future reboot; time cap at 60 s also bounds sparse TX. */
  GwFeat_RestoreOnCarRx(&bf, t_ms + 31000U);
  CHECK_EQ(GwFeat_RestoreDue(&bf, &s, &cache, t_ms + 31000U + GW_FEAT_RESTORE_SILENCE_MS + 1U, &out_f), 1);
  GwFeat_RestoreOnTx(&bf, t_ms + 31000U + GW_FEAT_RESTORE_SILENCE_MS + 1U);
  CHECK_EQ(GwFeat_RestoreDue(&bf, &s, &cache, t_ms + 31000U + GW_FEAT_RESTORE_SILENCE_MS + 1U + GW_FEAT_RESTORE_MAX_MS,
                             &out_f), 0);
  CHECK_EQ(bf.phase, GW_RESTORE_EXHAUSTED);
  /* Bus recovery (RestoreInit) re-arms from exhausted, and uint32 wrap-around stays safe. */
  GwFeat_RestoreInit(&bf);
  GwFeat_RestoreOnCarRx(&bf, UINT32_MAX - 5000U);
  CHECK_EQ(GwFeat_RestoreDue(&bf, &s, &cache, 9999U, &out_f), 0); /* 15000 ms elapsed */
  CHECK_EQ(GwFeat_RestoreDue(&bf, &s, &cache, 10000U, &out_f), 1); /* 15001 ms elapsed */
  GwFeat_RestoreOnTx(&bf, 10000U);
  /* Disabling Restore mid-backfill stops immediately. */
  s.enabled_mask = 0U;
  CHECK_EQ(GwFeat_RestoreDue(&bf, &s, &cache, 10100U, &out_f), 0);
  /* Re-enabling resumes the same window: one silence never exceeds 600 frames / 60 s in total. */
  s.enabled_mask = GW_FEAT_BIT_RESTORE;
  emitted = 1U;
  for (t_ms = 10200U; t_ms < 10000U + 2U * GW_FEAT_RESTORE_MAX_MS; t_ms += GW_FEAT_RESTORE_PERIOD_MS)
  {
    if (t_ms == 30000U) s.enabled_mask = 0U;
    if (t_ms == 30100U) s.enabled_mask = GW_FEAT_BIT_RESTORE;
    if (GwFeat_RestoreDue(&bf, &s, &cache, t_ms, &out_f))
    {
      GwFeat_RestoreOnTx(&bf, t_ms);
      emitted++;
    }
  }
  CHECK(emitted <= GW_FEAT_RESTORE_MAX_FRAMES);
  CHECK_EQ(bf.phase, GW_RESTORE_EXHAUSTED);
}

int main(int argc, char **argv)
{
  printf("test_gateway: protocol unit + dual-MCU simulation\n");
  if (argc > 1)
  {
    run_real_config(argv[1]);
    printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? EXIT_FAILURE : EXIT_SUCCESS;
  }
  test_crc_and_types();
  test_ring();
  test_config();
  test_line_id();
  test_spi();
  test_config_v4_remap();
  test_line_id_hw4();
  test_router();
  test_spi_filter();
  test_reverse_gates();
  test_spi_rev_tx();
  test_spi_feature_settings();
  test_telemetry_blackbox();
  test_flash_store();
  test_fault_store();
  test_usb();
  test_feature_rewrite();
  test_hot_paths();
  printf("%d checks, %d failures\n", g_checks, g_failures);
  return g_failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
