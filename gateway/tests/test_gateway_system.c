/* Superloop and protocol integration test. SPI, Flash, clocks and CAN hardware are simulated. */
#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gw_crc.h"

#if GW_MCU_ROLE == 2
#include "main_2.inc"

void collector_attach(gw_can_t **a, gw_can_t **b) { *a = &s_can1; *b = &s_can2; }
gw_spi_slave_t *collector_spi(void) { return &s_spi; }
gw_ring_t *collector_tx(void) { return &s_txq2; }
uint8_t collector_online(void) { return s_peer_online; }
uint32_t collector_hold_ms(void) { return s_hold_ms; }

#else
#include "main_1.inc"

void init_2(void);
void step_2(void);
void collector_attach(gw_can_t **a, gw_can_t **b);
gw_spi_slave_t *collector_spi(void);
gw_ring_t *collector_tx(void);
uint8_t collector_online(void);
uint32_t collector_hold_ms(void);

static unsigned checks;
#define CHECK(expr) do { checks++; assert(expr); } while (0)

enum { SPI_US = 274, EXPECTED_SPI_GAP_US = 500, RX_DEPTH = 3, TX_DEPTH = 3, STEP_US = 10, LOAD_COUNT = 8800 };
enum fault { GOOD, CRC, DMA, MIXED, MOSI, NO_LINK };
static enum fault fault;
static unsigned roles, exchanges, min_gap = UINT32_MAX, max_gap, usb_init[3], dplus_checks[3];
static uint64_t elapsed, spi_start, spi_done;
static uint32_t us_base, ms_base, frame_us = 222;
static uint8_t active, pending, master_only;
uint8_t g_spi_tx[GW_SPI_XFER_SIZE], g_spi_rx[GW_SPI_XFER_SIZE];
static uint8_t armed_packet[GW_SPI_XFER_SIZE], next_mosi[GW_SPI_XFER_SIZE];
static gw_can_t *ports[GW_CAR_PORT_COUNT + 2];
static FDCAN_GlobalTypeDef regs[GW_CAR_PORT_COUNT + 2];
static struct {
  uint32_t MODER, OTYPER;
} gpio[3];
#define GPIOA (&gpio[roles])
#define GPIO_MODER_MODE12 (3U << 24)
#define GPIO_PIN_12 (1U << 12)
#define MODIFY_REG(reg, clear, set) ((reg) = ((reg) & ~(clear)) | (set))
/* gw_can.c's GwCan_ServiceTxQueue submits through its static transmit_frame(): route to the simulated FIFO. */
static int transmit_frame(gw_can_t *c, const gw_can_frame_t *f, uint8_t m, uint32_t rx_us, uint8_t has_rx_us)
{
  (void)rx_us;
  (void)has_rx_us;
  return GwCan_Transmit(c, f, m);
}
#include "services.inc"

typedef struct {
  gw_can_frame_t rx[RX_DEPTH], tx[TX_DEPTH], last_tx;
  unsigned nr, nt, tx_max, resets, aborted, delivered;
  uint64_t tx_due, backlog_idle_us;
  unsigned backlog_empty;
} simulated_can_t;
static simulated_can_t can[GW_CAR_PORT_COUNT + 2];
static unsigned capture_count[GW_CAR_PORT_COUNT + 2], max_drained;
static unsigned receive_count, latency[LOAD_COUNT], preheat;
static uint8_t unique[LOAD_COUNT + 1];
static uint64_t load_start;
static int measure;
static uint8_t flash[4 * GW_FLASH_PAGE_SIZE];
static unsigned erases, programs;
static int flash_fail;

static uint8_t *flash_ptr(uint32_t addr, uint32_t len)
{
  assert(GwFlash_RangeWritable(addr, len));
  return flash + (addr - GW_FLASH_FAULT_SLOT_A);
}
static int flash_erase(void *ctx, uint32_t addr)
{
  (void)ctx;
  erases++;
  memset(flash_ptr(addr, GW_FLASH_PAGE_SIZE), 0xFF, GW_FLASH_PAGE_SIZE);
  return 0;
}
static int flash_program(void *ctx, uint32_t addr, const uint8_t *src, uint32_t len)
{
  (void)ctx;
  programs++;
  uint8_t *dst = flash_ptr(addr, len);
  if (flash_fail) { if (len) dst[0] &= src[0]; return -1; }
  for (uint32_t i = 0; i < len; i++)
  {
    assert((dst[i] & src[i]) == src[i]);
    dst[i] &= src[i];
  }
  return 0;
}
static int flash_read(void *ctx, uint32_t addr, uint8_t *dst, uint32_t len)
{
  (void)ctx;
  memcpy(dst, flash_ptr(addr, len), len);
  return 0;
}
const gw_flash_ops_t g_gw_flash_stm32_ops = {flash_erase, flash_program, flash_read, NULL};

uint32_t HAL_GetTick(void) { return ms_base + (uint32_t)(elapsed / 1000U); }
uint32_t GwBoard_Micros(void) { return us_base + (uint32_t)elapsed; }
void GwBoard_Init(void) { gpio[roles].OTYPER = GPIO_PIN_12; gpio[roles].MODER = 1U << 24; }
void Error_Handler(void) { abort(); }
void GwBoard_LedService(uint32_t ms, uint8_t peer, uint8_t m, uint8_t f) { (void)ms; (void)peer; (void)m; (void)f; }
int HAL_FDCAN_GetTxEvent(FDCAN_HandleTypeDef *h, FDCAN_TxEventFifoTypeDef *e) { (void)h; (void)e; abort(); }
void MX_USB_Device_Init(void)
{
  CHECK((gpio[roles].MODER & GPIO_MODER_MODE12) == GPIO_MODER_MODE12);
  CHECK((gpio[roles].OTYPER & GPIO_PIN_12) == 0);
  CHECK(elapsed == 200000);
  usb_init[roles]++;
}
void GwMgmt_Init(const gw_mgmt_hooks_t *h, gw_ring_t *r) { (void)h; (void)r; }
void GwMgmt_Process(void) {}
uint8_t GwMgmt_CaptureMask(void) { return 0; }
void GwMgmt_Capture(const gw_can_frame_t *f) { capture_count[f->port]++; }

int GwCan_Init(gw_can_t *c, FDCAN_GlobalTypeDef *inst, uint8_t port, uint8_t monitoring, gw_ring_t *ring)
{
  (void)inst;
  ports[port] = c;
  c->h.Instance = &regs[port];
  c->port = port;
  c->monitoring = monitoring;
  c->ring = ring;
  return 0;
}
int GwCan_SetCarTxMode(gw_can_t *c, uint8_t normal)
{
  if (c->monitoring == normal)
  {
    can[c->port].resets++;
    (void)GwCan_TxAbort(c);
    c->monitoring = !normal;
  }
  return 0;
}
void GwCan_Service(gw_can_t *c, uint32_t ms) { (void)c; (void)ms; }
uint32_t GwCan_TxPending(const gw_can_t *c) { return (1U << can[c->port].nt) - 1U; }
uint32_t GwCan_TxFree(gw_can_t *c, uint8_t m) { return tx_possible(c, m) ? TX_DEPTH - can[c->port].nt : 0; }
uint32_t GwCan_TxAbort(gw_can_t *c)
{
  simulated_can_t *bus = &can[c->port];
  unsigned n = bus->nt;
  bus->aborted += n;
  bus->nt = 0;
  return n;
}
int GwCan_Transmit(gw_can_t *c, const gw_can_frame_t *f, uint8_t m)
{
  assert(tx_possible(c, m));
  simulated_can_t *bus = &can[c->port];
  assert(bus->nt < TX_DEPTH);
  if (!bus->nt) bus->tx_due = elapsed + frame_us;
  c->tx_id[bus->nt] = f->id;
  bus->tx[bus->nt++] = *f;
  if (bus->nt > bus->tx_max) bus->tx_max = bus->nt;
  c->tx++;
  return 0;
}
int GwCan_TransmitTimed(gw_can_t *c, const gw_can_frame_t *f, uint8_t m, uint32_t rx_us)
{
  (void)rx_us;
  return GwCan_Transmit(c, f, m);
}
/* Slot i of the simulated FIFO is bus->tx[i]; aborted slots leave, the rest keep their order. */
uint32_t GwCan_TxAbortMask(gw_can_t *c, uint32_t mask)
{
  simulated_can_t *bus = &can[c->port];
  unsigned kept = 0, n = 0;
  for (unsigned i = 0; i < bus->nt; i++)
    if (mask & (1U << i)) n++;
    else
    {
      c->tx_id[kept] = bus->tx[i].id;
      bus->tx[kept++] = bus->tx[i];
    }
  bus->nt = kept;
  bus->aborted += n;
  return n;
}

static void hardware_can(void)
{
  for (unsigned p = GW_PORT_CAN1; p <= GW_PORT_C3; p++)
  {
    simulated_can_t *bus = &can[p];
    gw_can_t *c = ports[p];
    for (unsigned i = 0; i < bus->nr; i++)
    {
      c->rx++;
      (void)GwRing_Push(c->ring, &bus->rx[i]);
    }
    bus->nr = 0;
    if (!bus->nt || elapsed < bus->tx_due) continue;
    const gw_can_frame_t f = bus->tx[0];
    bus->last_tx = f;
    bus->delivered++;
    bus->nt--;
    memmove(bus->tx, bus->tx + 1, bus->nt * sizeof(f));
    memmove(c->tx_id, c->tx_id + 1, bus->nt * sizeof(c->tx_id[0]));
    if (bus->nt) bus->tx_due += frame_us;
    else if (p == GW_PORT_C3 && measure && GwRing_Count(&s_tx_ring))
    {
      bus->backlog_empty++;
      bus->backlog_idle_us += elapsed - bus->tx_due;
    }
    if (p != GW_PORT_C3) continue;
    if (f.id == GW_FEAT_ID_PREHEAT_HW4 || f.id == GW_FEAT_ID_PREHEAT_STD) preheat++;
    if (!measure) continue;
    const unsigned tag = gw_get_u32(f.data);
    CHECK(tag >= 1 && tag <= LOAD_COUNT && !unique[tag]);
    unique[tag] = 1;
    latency[receive_count++] = (unsigned)(elapsed - (load_start + (uint64_t)(tag - 1U) * 1000000U / 4400U));
  }
}
static void frame_in(uint8_t port, uint32_t id, uint8_t dlc, uint32_t tag)
{
  simulated_can_t *bus = &can[port];
  if (bus->nr == RX_DEPTH) { ports[port]->hw_lost++; return; }
  gw_can_frame_t *f = &bus->rx[bus->nr++];
  *f = (gw_can_frame_t){.id = id, .port = port, .dlc = dlc, .ts_us = GwBoard_Micros()};
  gw_put_u32(f->data, tag);
}

void GwSpiLink_Init(uint8_t m) { (void)m; }
void GwSpiLink_SlaveStart(gw_spi_slave_t *s) { GwSpiSlave_Build(s, armed_packet, GwBoard_Micros()); }
int GwSpiLink_SlaveHealthy(void) { return 1; }
void GwSpiLink_SlaveService(void)
{
  if (!pending) return;
  pending = 0;
  gw_spi_slave_t *s = collector_spi();
  if (!master_only && (fault == DMA || (fault == MIXED && exchanges % 2U))) GwSpiSlave_TransportError(s);
  else GwSpiSlave_Receive(s, next_mosi, GwBoard_Micros());
  GwSpiSlave_Build(s, armed_packet, GwBoard_Micros());
}
int GwSpiLink_MasterStart(void)
{
  assert(!active);
  active = 1;
  if (exchanges)
  {
    unsigned gap = (unsigned)(elapsed - spi_done);
    CHECK(gap >= EXPECTED_SPI_GAP_US);
    if (gap < min_gap) min_gap = gap;
    if (gap > max_gap) max_gap = gap;
  }
  spi_start = elapsed;
  return 0;
}
int GwSpiLink_MasterDone(uint32_t now_ms)
{
  (void)now_ms;
  assert(active);
  if (elapsed - spi_start < SPI_US) return 0;
  active = 0;
  spi_done = elapsed;
  exchanges++;
  memcpy(next_mosi, g_spi_tx, sizeof(next_mosi));
  memcpy(g_spi_rx, armed_packet, sizeof(g_spi_rx));
  if (fault == MOSI || fault == NO_LINK) next_mosi[GW_SPI_CRC_OFFSET] ^= 1U;
  if (fault != NO_LINK) pending = 1;
  if (fault == CRC || fault == MIXED || fault == NO_LINK) g_spi_rx[GW_SPI_CRC_OFFSET] ^= 1U;
  return fault == DMA || (fault == MIXED && exchanges % 2U) ? -1 : 1;
}

static void cycle(void)
{
  hardware_can();
  roles = 1;
  unsigned before = capture_count[GW_PORT_CAN3];
  step_1();
  unsigned drained = capture_count[GW_PORT_CAN3] - before;
  if (drained > max_drained) max_drained = drained;
  roles = 2;
  step_2();
  if (elapsed < 200000)
    for (unsigned i = 1; i <= 2; i++)
    {
      assert(usb_init[i] == 0 && gpio[i].OTYPER == GPIO_PIN_12 && gpio[i].MODER == (1U << 24));
      dplus_checks[i]++;
    }
}
static void run_until(uint64_t until)
{
  for (; elapsed < until; elapsed += STEP_US) cycle();
}
static void run_for(uint64_t delta) { run_until(elapsed + delta); }

static void read_image(const char *path, uint8_t *out)
{
  FILE *file = fopen(path, "rb");
  assert(file && fread(out, 1, GW_CFG_IMAGE_SIZE, file) == GW_CFG_IMAGE_SIZE);
  assert(fclose(file) == 0);
}
static void boot(const uint8_t *image, uint32_t ms, uint32_t us)
{
  ms_base = ms;
  us_base = us;
  memset(flash, 0xFF, sizeof(flash));
  roles = 1;
  init_1();
  roles = 2;
  init_2();
  gw_can_t *a, *b;
  collector_attach(&a, &b);
  assert(a == ports[GW_PORT_CAN1] && b == ports[GW_PORT_CAN2]);
  uint32_t hash = 0;
  CHECK(cfg_commit(image, &hash) == GW_ST_OK);
  CHECK(hash == GwConfig_ImageHash(image));
}
static void identify(void)
{
  for (unsigned i = 0; i < s_cfg.fp_count; i++)
  {
    const gw_fingerprint_t *fp = &s_cfg.fps[i];
    const unsigned bus = fp->logical_bus - GW_LOGICAL_BUS_1;
    const uint8_t port = s_cfg.expected_port_map[bus] ? s_cfg.expected_port_map[bus] : (uint8_t)(bus + GW_PORT_CAN1);
    for (unsigned repeat = 0; repeat < 2; repeat++)
    {
      frame_in(port, fp->can_id, fp->dlc, 0);
      run_for(1000);
    }
  }
  run_for(GW_LINE_DETECT_MS * 1000U + 10000U);
  CHECK(s_line.state == GW_LINE_IDENTIFIED && GwSpiMaster_CfgSynced(&s_spi));
  CHECK(usb_init[1] == 1 && usb_init[2] == 1);
}
static void send_master_header(uint8_t m, uint32_t epoch, uint32_t hash, int reverse)
{
  gw_spi_hdr_t h = {.role = GW_ROLE_MCU1, .msg_type = GW_SPI_MSG_DATA, .mode = m,
                    .map_epoch = epoch, .config_hash = hash, .aux = GwSpi_PackMap(s_spi.port_of_bus),
                    .tx_time_us = GwBoard_Micros()};
  uint8_t rec[GW_SPI_REV_HDR + GW_FRAME_RECORD_SIZE] = {99};
  if (reverse)
  {
    h.msg_type = GW_SPI_MSG_REV_TX;
    h.count = 1;
    const gw_can_frame_t f = {.id = 0x123, .port = GW_PORT_CAN2, .dlc = 4, .ts_us = GwBoard_Micros()};
    GwFrame_Encode(rec + GW_SPI_REV_HDR, &f);
  }
  GwSpi_Encode(next_mosi, &h, rec, reverse ? sizeof(rec) : 0);
  if (fault == MOSI) next_mosi[GW_SPI_CRC_OFFSET] ^= 1U;
  pending = 1;
  roles = 2;
  step_2();
}
static int hold(const char *scenario, const uint8_t *image)
{
  boot(image, UINT32_MAX - 2070U, UINT32_MAX - 1000U);
  identify();
  gw_can_t *can2 = ports[GW_PORT_CAN2];
  CHECK(mode() == GW_MODE_BIDIR_ACTIVE && !can2->monitoring);
  unsigned switches = can[GW_PORT_CAN2].resets;
  const gw_can_frame_t old = {.id = 0x123, .ts_us = GwBoard_Micros(), .port = GW_PORT_CAN2, .dlc = 4};
  CHECK(!GwRing_Push(collector_tx(), &old) && !GwRing_Push(collector_spi()->rev_ring, &old));
  roles = 2;
  CHECK(GwCan_Transmit(can2, &old, GW_MODE_BIDIR_ACTIVE) == 0);
  if (!strcmp(scenario, "offline"))
  {
    CHECK(GwRing_Pop(collector_tx(), &(gw_can_frame_t){0}) == 0);
    CHECK(GwRing_Pop(collector_spi()->rev_ring, &(gw_can_frame_t){0}) == 0);
    (void)GwCan_TxAbort(can2);
    fault = NO_LINK;
    run_for(240000);
    CHECK(collector_online() && !can2->monitoring);
  }
  fault = !strcmp(scenario, "dma") ? DMA : MOSI;
  if (!strcmp(scenario, "offline")) fault = NO_LINK;
  /* Fault arrival occurs ahead of the collector's authorization snapshot. */
  if (fault == NO_LINK)
  {
    GwSpiSlave_TransportError(collector_spi());
    step_2();
  }
  else send_master_header(GW_MODE_BIDIR_ACTIVE, s_map_epoch, s_spi.cfg_hash, 0);
  CHECK(collector_online() && !can2->monitoring && collector_spi()->link_fault);
  CHECK(GwRing_Count(collector_tx()) == 0 && GwRing_Count(collector_spi()->rev_ring) == 0);
  CHECK(can[GW_PORT_CAN2].aborted >= 1 && can[GW_PORT_CAN2].delivered == 0);
  uint32_t started = collector_hold_ms();
  if (!strcmp(scenario, "withdraw") || !strcmp(scenario, "epoch") || !strcmp(scenario, "epoch-zero") ||
      !strcmp(scenario, "hash"))
  {
    elapsed += 10000;
    fault = GOOD;
    uint32_t next_epoch = !strcmp(scenario, "epoch-zero") ? 0U : (s_map_epoch + (unsigned)!strcmp(scenario, "epoch"));
    send_master_header(!strcmp(scenario, "withdraw") ? GW_MODE_FORWARD_ACTIVE : GW_MODE_BIDIR_ACTIVE,
                     next_epoch, s_spi.cfg_hash ^ (unsigned)!strcmp(scenario, "hash"), 0);
    if (!strcmp(scenario, "epoch"))
    {
      /* Valid BIDIR_ACTIVE on a newer positive epoch keeps CAN2 normal while flushing prior-epoch queues. */
      CHECK(!can2->monitoring && can[GW_PORT_CAN2].resets == switches &&
            collector_spi()->master_map_epoch == s_map_epoch + 1U &&
            GwRing_Count(collector_tx()) == 0 && can[GW_PORT_CAN2].nt == 0);
    }
    else
      CHECK(can2->monitoring && can[GW_PORT_CAN2].resets == switches + 1U);
  }
  else if (!strcmp(scenario, "offline"))
  {
    unsigned waited = 0;
    while (collector_online() && waited++ < 15000) run_for(STEP_US);
    CHECK(!collector_online() && can2->monitoring && (uint32_t)(HAL_GetTick() - started) < 80U);
  }
  else
  {
    unsigned stop = !strcmp(scenario, "crc") || !strcmp(scenario, "dma") ? 1U : 79U;
    if (!strcmp(scenario, "rev-during-hold"))
    {
      CHECK(!GwRing_Push(collector_spi()->rev_ring, &old));
      step_2();
      CHECK(!GwRing_Count(collector_spi()->rev_ring) && !can[GW_PORT_CAN2].nt);
      send_master_header(GW_MODE_BIDIR_ACTIVE, s_map_epoch, s_spi.cfg_hash, 1);
    }
    while ((uint32_t)(HAL_GetTick() - started) < stop)
    {
      CHECK(!can2->monitoring && can[GW_PORT_CAN2].delivered == 0);
      run_for(STEP_US);
    }
    if (!strcmp(scenario, "rev-during-hold")) CHECK(can[GW_PORT_CAN2].delivered == 0);
    if (!strcmp(scenario, "timeout"))
    {
      CHECK(!can2->monitoring && can[GW_PORT_CAN2].resets == switches);
      while ((uint32_t)(HAL_GetTick() - started) < 80U) run_for(STEP_US);
      cycle();
      CHECK(can2->monitoring && (uint32_t)(HAL_GetTick() - started) == 80U);
    }
    else if (strcmp(scenario, "rev-during-hold"))
    {
      fault = GOOD;
      /* 79 ms plus one transfer (780 us max) still falls inside the 80 ms window. */
      do { cycle(); if (!collector_spi()->link_fault) break; elapsed += STEP_US; }
      while ((uint32_t)(HAL_GetTick() - started) < 80U);
      CHECK(!can2->monitoring && can[GW_PORT_CAN2].resets == switches && !collector_spi()->link_fault);
      CHECK(can[GW_PORT_CAN2].delivered == 0);
    }
  }
  printf("hold %-15s ms=%" PRIu32 " switches=%u aborted=%u CAN2 sent=%u\n", scenario,
         HAL_GetTick() - started, can[GW_PORT_CAN2].resets - switches,
         can[GW_PORT_CAN2].aborted, can[GW_PORT_CAN2].delivered);
  return 0;
}

static void master_errors(const char *scenario, const uint8_t *image)
{
  boot(image, 0, UINT32_MAX - 1000U);
  identify();
  CHECK(mode() == GW_MODE_BIDIR_ACTIVE);
  /* A reverse frame enters through the production CAN4 reverse matcher. MISO errors hide the
   * ACK from MCU1 while MOSI still reaches the collector. */
  frame_in(GW_PORT_C3, 0x123, 4, 1);
  unsigned first = exchanges;
  fault = !strcmp(scenario, "crc") ? CRC : !strcmp(scenario, "dma") ? DMA : MIXED;
  master_only = 1;
  for (unsigned n = 1; n <= 99; n++)
  {
    while (exchanges < first + n) run_for(STEP_US);
    CHECK(s_spi.err_streak == n && s_spi.slave_seen && mode() == GW_MODE_BIDIR_ACTIVE);
  }
  CHECK(can[GW_PORT_CAN2].delivered == 1 && collector_spi()->rev_rx == 1 && s_spi.rev_retries > 70);
  while (exchanges < first + 100U) run_for(STEP_US);
  CHECK(s_spi.err_streak == 100 && !s_spi.slave_seen && !s_spi.synced);
  CHECK(mode() == GW_MODE_FORWARD_ACTIVE && s_spi.rev_seq == 0 && GwRing_Count(&s_rev_spi_ring) == 0);
  fault = GOOD;
  run_for(5000);
  CHECK(s_spi.err_streak == 0 && mode() == GW_MODE_BIDIR_ACTIVE);
  CHECK(can[GW_PORT_CAN2].delivered == 1);

  gw_spi_master_t m = {.mode = GW_MODE_BIDIR_ACTIVE, .rev_ring = &s_rev_spi_ring};
  gw_can_frame_t f = {.port = GW_PORT_CAN2, .id = 0x123, .dlc = 4, .ts_us = UINT32_MAX - 300};
  CHECK(!GwRing_Push(m.rev_ring, &f));
  uint8_t pkt[GW_SPI_XFER_SIZE];
  GwSpiMaster_Build(&m, pkt, f.ts_us);
  for (unsigned n = 0; n < 99; n++) GwSpiMaster_TransportError(&m);
  GwSpiMaster_Build(&m, pkt, f.ts_us + 100000U);
  CHECK(pkt[3] == GW_SPI_MSG_REV_TX && m.rev_expired == 0);
  GwSpiMaster_Build(&m, pkt, f.ts_us + 100001U);
  CHECK(pkt[3] == GW_SPI_MSG_DATA && m.rev_expired == 1);
  printf("master %-5s 99 retained, 100 forgotten, CAN2 delivered=%u retries=%" PRIu32
         " age=100000/100001 us\n", scenario, can[GW_PORT_CAN2].delivered, s_spi.rev_retries);
}

static void sequence_packet(uint8_t *pkt, uint16_t seq, unsigned tag)
{
  const gw_spi_hdr_t h = {.role = GW_ROLE_MCU2, .msg_type = GW_SPI_MSG_DATA, .seq = seq, .count = 1};
  gw_can_frame_t f = {.port = GW_PORT_CAN1, .id = 0x120, .dlc = 8, .ts_us = GwBoard_Micros()};
  uint8_t rec[GW_FRAME_RECORD_SIZE];
  gw_put_u32(f.data, tag);
  GwFrame_Encode(rec, &f);
  GwSpi_Encode(pkt, &h, rec, sizeof(rec));
}
static int gbn(const char *scenario, const uint8_t *image)
{
  boot(image, 0, 0);
  identify();
  uint8_t pkt[GW_SPI_XFER_SIZE], replay[GW_SPI_WINDOW][GW_SPI_XFER_SIZE];
  gw_spi_master_t m = {0};
  gw_can_frame_t f;
  if (!strcmp(scenario, "gbn-replay"))
  {
    for (unsigned seq = 0; seq <= GW_SPI_WINDOW; seq++)
    {
      sequence_packet(pkt, (uint16_t)seq, seq);
      if (seq == 0) memcpy(replay[0], pkt, sizeof(pkt));
      CHECK(GwSpiMaster_Receive(&m, pkt, &s_spi_ring) == 1);
    }
    drain(&s_spi_ring, HAL_GetTick());
    feed_c3(mode(), HAL_GetTick(), GwBoard_Micros());
    while (GwRing_Count(&s_tx_ring) || can[GW_PORT_C3].nt)
    {
      run_for(1000);
      CHECK(elapsed < 3000000);
    }
    const unsigned before = can[GW_PORT_C3].delivered;
    for (unsigned i = 0; i < 17; i++) (void)GwSpiMaster_Receive(&m, replay[0], &s_spi_ring);
    run_for(2000);
    if (can[GW_PORT_C3].delivered > before)
    {
      printf("REPRO gbn-replay: captured seq=0, expect=5, copies=17, duplicate CAN4=%u\n",
             can[GW_PORT_C3].delivered - before);
      return 2;
    }
    CHECK(can[GW_PORT_C3].delivered == before);
    return 0;
  }

  gw_can_frame_t stack[32];
  gw_ring_t rx;
  CHECK(!GwRing_Init(&rx, stack, 32));
  if (!strcmp(scenario, "restart-overlap"))
  {
    m.synced = 1;
    m.expect_seq = GW_SPI_WINDOW;
    gw_spi_slave_t restarted;
    gw_ring_t outgoing;
    gw_can_frame_t out[32];
    CHECK(GwRing_Init(&outgoing, out, 32) == 0);
    GwSpiSlave_Init(&restarted, &outgoing);
    for (unsigned seq = 0; seq <= GW_SPI_WINDOW; seq++)
    {
      uint8_t mosi[GW_SPI_XFER_SIZE];
      f = (gw_can_frame_t){.port = GW_PORT_CAN1, .id = 0x120, .dlc = 8};
      f.data[0] = (uint8_t)(seq + 1U);
      CHECK(GwRing_Push(&outgoing, &f) == 0);
      GwSpiSlave_Build(&restarted, pkt, 1000U);
      GwSpiMaster_Build(&m, mosi, 1000U);
      (void)GwSpiMaster_Receive(&m, pkt, &rx);
      GwSpiSlave_Receive(&restarted, mosi, 1000U);
    }
    if (GwRing_Count(&rx) == 1 && GwRing_Pop(&rx, &f) == 0 && f.data[0] == 5)
    {
      puts("REPRO restart-overlap: reset at expect=4; fresh seq 0..3 lost; seq 4 received");
      return 2;
    }
    CHECK(GwRing_Count(&rx) == 5);
    return 0;
  }

  const uint16_t exits[] = {5, 8, 15, 16, 17, 255, 256, 32767, 32768, 65534, 65535, 0, 1, 2, 3, 4};
  unsigned floods = 0, resets = 0;
  for (unsigned t = 0; t < sizeof(exits) / sizeof(exits[0]); t++)
  {
    GwSpiMaster_Init(&m);
    for (unsigned i = 0; i < GW_SPI_WINDOW; i++)
    {
      uint16_t seq = (uint16_t)(exits[t] - GW_SPI_WINDOW + i);
      sequence_packet(replay[i], seq, i + 1U);
      CHECK(GwSpiMaster_Receive(&m, replay[i], &rx) == 1);
      CHECK(!GwRing_Pop(&rx, &f) && gw_get_u32(f.data) == i + 1U);
    }
    for (unsigned i = 0; i < 1024; i++)
    {
      CHECK(GwSpiMaster_Receive(&m, replay[i % GW_SPI_WINDOW], &rx) == 0);
      CHECK(m.synced && m.expect_seq == exits[t] && m.ooo_run == 0);
      floods++;
    }
    CHECK(GwRing_Count(&rx) == 0);
    /* Startup packet at seq 0 is ambiguous at expect 0..4. The separate overlap case
     * covers that ambiguity. Force the other side of the boundary here. */
    uint16_t restart = exits[t] <= GW_SPI_WINDOW ? 500U : 0U;
    sequence_packet(pkt, restart, 77);
    for (unsigned i = 0; i < 16; i++)
    {
      CHECK(GwSpiMaster_Receive(&m, pkt, &rx) == 0);
      CHECK(m.synced == (i < 15U));
    }
    CHECK(GwSpiMaster_Receive(&m, pkt, &rx) == 1);
    CHECK(!GwRing_Pop(&rx, &f) && gw_get_u32(f.data) == 77);
    resets++;
  }

  /* Check the 16th mismatch decision at every possible master cursor when a reboot starts at zero. */
  sequence_packet(pkt, 0, 88);
  for (uint32_t expected = 0; expected <= UINT16_MAX; expected++)
  {
    m.synced = 1;
    m.ooo_run = 15;
    m.expect_seq = (uint16_t)expected;
    int received = GwSpiMaster_Receive(&m, pkt, &rx);
    CHECK(m.synced == (expected <= GW_SPI_WINDOW) && received == (expected == 0));
    if (received) CHECK(GwRing_Pop(&rx, &f) == 0);
  }

  /* Physical MOSI loss exercises the slave retransmission window as well as the receiver filter. */
  const unsigned base = can[GW_PORT_C3].delivered;
  fault = MOSI;
  for (unsigned i = 0; i < 35; i++)
  {
    frame_in(GW_PORT_CAN1, 0x120, 8, i + 1U);
    run_for(800);
  }
  CHECK(s_spi.synced && s_spi.rx_dup > 0);
  fault = GOOD;
  run_for(30000);
  CHECK(can[GW_PORT_C3].delivered - base == 35);
  printf("gbn repeats=%u duplicate deliveries=0 resync after 16 mismatches=%u cursors=65536 MOSI-loss CAN4=%u\n",
         floods, resets, can[GW_PORT_C3].delivered - base);
  return 0;
}

static int compare_unsigned(const void *a, const void *b)
{
  const unsigned x = *(const unsigned *)a, y = *(const unsigned *)b;
  return (x > y) - (x < y);
}
static void load(const uint8_t *image, unsigned duration)
{
  boot(image, UINT32_MAX - 100U, UINT32_MAX - 1000U);
  /* Stimulus throughout the D+ hold, with all three car buses in use. */
  for (unsigned i = 0; i < 880; i++)
  {
    run_until((uint64_t)i * 1000000U / 4400U);
    frame_in((uint8_t)(GW_PORT_CAN1 + i % 3U), 0x700, 8, i + 1U);
  }
  run_until(200010);
  CHECK(usb_init[1] == 1 && usb_init[2] == 1);
  CHECK(ports[GW_PORT_CAN1]->rx + ports[GW_PORT_CAN2]->rx + ports[GW_PORT_CAN3]->rx == 880U);
  CHECK(!(s_spi.slave_health & GW_HEALTH_DROPPED));
  for (unsigned p = GW_PORT_CAN1; p <= GW_PORT_CAN3; p++)
    CHECK(!GwRing_Count(ports[p]->ring) && !ports[p]->ring->drops && !ports[p]->hw_lost);
  printf("D+ wrap release=200 ms roles=2 PA12 checks=%u frames=880 dropped health=0\n",
         dplus_checks[1] + dplus_checks[2]);
  identify();
  /* Preload one software ring as if the ISR had run while the loop was delayed. */
  for (unsigned i = 0; i < 17; i++)
  {
    gw_can_frame_t f = {.port = GW_PORT_CAN3, .id = 0x122, .dlc = 8, .ts_us = GwBoard_Micros()};
    CHECK(GwRing_Push(&s_can3_ring, &f) == 0);
  }
  cycle();
  elapsed += STEP_US;
  CHECK(max_drained == 16 && GwRing_Count(&s_can3_ring) == 1);
  run_for(10000);
  CHECK(can[GW_PORT_C3].nt == 0 && !GwRing_Count(&s_tx_ring));

  frame_us = duration;
  measure = 1;
  load_start = elapsed;
  const uint32_t base = s_router.forwarded, base_remote = s_spi.frames_rx;
  for (unsigned i = 0; i < LOAD_COUNT; i++)
  {
    const unsigned bus = i % 3U;
    run_until(load_start + (uint64_t)i * 1000000U / 4400U);
    frame_in((uint8_t)(GW_PORT_CAN1 + bus), 0x120 + bus, 8, i + 1U);
  }
  run_until(load_start + 2000000U);
  const unsigned delivered_at_2s = receive_count;
  run_for(100000);
  unsigned hw_lost = 0;
  for (unsigned p = GW_PORT_CAN1; p <= GW_PORT_C3; p++) hw_lost += ports[p]->hw_lost;
  CHECK(s_spi.frames_rx - base_remote == 5867 && s_router.forwarded - base == LOAD_COUNT);
  CHECK(total_drops() == 0 && hw_lost == 0 && can[GW_PORT_C3].tx_max == TX_DEPTH);
  CHECK(receive_count + s_router.tx_drops == LOAD_COUNT);
  CHECK(can[GW_PORT_C3].backlog_empty == 0);
  CHECK(min_gap == EXPECTED_SPI_GAP_US && max_gap == EXPECTED_SPI_GAP_US);
  if (duration == 222U) CHECK(receive_count == LOAD_COUNT);
  if (duration == 250U) CHECK(s_router.tx_drops > 0);
  qsort(latency, receive_count, sizeof(latency[0]), compare_unsigned);
  printf("load CAN4 %u us: input=%u delivered=%u in 2 s=%u (%.1f fps) lost=%" PRIu32
         " hw_lost=%u FIFO peak=%u empty with backlog=%u (%" PRIu64 " us)"
         " latency us min/p50/p95/p99/max=%u/%u/%u/%u/%u gaps=%u..%u us drain=%u\n",
         duration, LOAD_COUNT, receive_count, delivered_at_2s, delivered_at_2s / 2.0,
         s_router.tx_drops, hw_lost, can[GW_PORT_C3].tx_max, can[GW_PORT_C3].backlog_empty,
         can[GW_PORT_C3].backlog_idle_us,
         latency[0], latency[receive_count / 2U], latency[receive_count * 95U / 100U],
         latency[receive_count * 99U / 100U], latency[receive_count - 1U], min_gap, max_gap, max_drained);
}

static void set_feature(uint8_t key, uint8_t value)
{
  uint8_t p[] = {key, value}, reply[64];
  CHECK(diag(GW_CMD_FEATURE_SETTINGS, p, sizeof(p), reply) == 8 && reply[0] == GW_ST_OK);
  CHECK(key ? !!(reply[1] & key) == value : reply[2] == value);
}
static uint8_t reboot_target(void)
{
  gw_flash_store_t reloaded;
  uint8_t image[GW_CFG_IMAGE_SIZE];
  gw_config_t cfg;
  CHECK(GwFlashStore_Load(&reloaded, &g_gw_flash_stm32_ops, &cfg, image) == GW_STORE_OK);
  return reloaded.settings.target_c;
}
/* The car's existing 0x5302 slot (16-bit mask 0x3858, 40 C) loads as-is after a firmware update: no
 * migration write, the mask reaches MCU2 over SPI, and 16-bit edits still wait for the quiet window. */
static int car_slot(const uint8_t *image, const char *scenario, int car_profile)
{
  memset(flash, 0xFF, sizeof(flash));
  static gw_config_t parsed;
  static uint8_t scratch[GW_CFG_IMAGE_SIZE];
  uint8_t *slot = flash_ptr(GW_FLASH_CFG_SLOT_A, GW_SLOT_RECORD_SIZE);
  const uint8_t ext[] = {0x02, 0x53, 0x58, 0x38, 40, 0, 0, 0, 0, 0, 0, 0};
  memset(slot, 0, GW_SLOT_RECORD_SIZE);
  gw_put_u32(slot, GW_SLOT_MAGIC);
  gw_put_u32(slot + 4, 7U);
  memcpy(slot + 8, image, GW_CFG_IMAGE_SIZE);
  gw_put_u32(slot + GW_SLOT_SIZE - 4, GwCrc32(slot, GW_SLOT_SIZE - 4));
  memcpy(slot + GW_SLOT_SIZE, ext, sizeof(ext));
  gw_put_u32(slot + GW_SLOT_SIZE + sizeof(ext), GwCrc32(slot, GW_SLOT_SIZE + sizeof(ext)));
  const unsigned base = erases, programmed = programs;
  roles = 1;
  init_1();
  roles = 2;
  init_2();
  CHECK(s_have_cfg && !s_store.settings_dirty && s_store.settings.enabled_mask == 0x3858U &&
        s_store.settings.target_c == 40U && s_store.generation == 7U && s_store.active_slot == 0 &&
        !memcmp(s_image, image, sizeof(s_image)) && erases == base && programs == programmed);
  identify();
  const gw_spi_slave_t *peer = collector_spi();
  CHECK(peer->feat_settings.enabled_mask == 0x3858U && peer->feat_settings.target_c == 40U);
  CHECK(erases == base && programs == programmed);

  if (!strcmp(scenario, "can3-features"))
  {
    const unsigned base_tx = can[GW_PORT_CAN3].delivered;
    frame_in(GW_PORT_CAN3, 0x399, 8, 3);
    frame_in(GW_PORT_CAN3, GW_FEAT_ID_DAS_CTRL, 8, 0);
    run_for(1000);
    CHECK(can[GW_PORT_CAN3].delivered == base_tx + 1); /* AP status is admitted by the CAN3 exception. */
    for (unsigned i = 0; i < 2; i++)
    {
      frame_in(GW_PORT_CAN2, 0x238, 8, 0x10000000);
      can[GW_PORT_CAN2].rx[0].data[4] = 0x20;
      run_for(3000);
    }
    frame_in(GW_PORT_CAN3, GW_FEAT_ID_DAS_CTRL, 8, 0);
    run_for(1000);
    CHECK(can[GW_PORT_CAN3].delivered == base_tx + 1); /* Unlisted road state crossed SPI and inhibited TLSSC. */
    frame_in(GW_PORT_CAN3, GW_FEAT_ID_ASSIST_CTRL, 8, GW_FEAT_CONFIRM_FREE_MASK);
    run_for(1000);
    if (can[GW_PORT_CAN3].delivered == base_tx + 1)
    {
      puts("REPRO can3-features: AP and road inputs pass; reverse-only assist frame is filtered before car rewrite");
      return 2;
    }
    CHECK(can[GW_PORT_CAN3].delivered == base_tx + 2);
    return 0;
  }

  if (!strcmp(scenario, "isolate-pending"))
  {
    gw_can_t *can1 = ports[GW_PORT_CAN1], *can2 = ports[GW_PORT_CAN2];
    CHECK(!can1->monitoring && !can2->monitoring && peer->master_mode == GW_MODE_BIDIR_ACTIVE);
    set_feature(GW_FEAT_BIT_SERVICE, 1U);
    for (unsigned i = 0; i < 400 && !can[GW_PORT_CAN2].nt; i++) run_for(STEP_US);
    CHECK(can[GW_PORT_CAN2].nt == 1 && can[GW_PORT_CAN2].tx[0].id == GW_FEAT_ID_SERVICE_REQ);
    roles = 2;
    can1->bus_off = 1;
    step_2();
    const unsigned pending_at_bus_off = can[GW_PORT_CAN2].nt;
    run_for(frame_us + STEP_US);
    if (pending_at_bus_off && can[GW_PORT_CAN2].delivered)
    {
      printf("REPRO isolate-pending: CAN1 bus-off, CAN2 pending=%u delivered=%u before withdrawal\n",
             pending_at_bus_off, can[GW_PORT_CAN2].delivered);
      return 2;
    }
    CHECK(!pending_at_bus_off && !can[GW_PORT_CAN2].delivered);
    return 0;
  }

  /* 16-bit command: Blind Spot mode 1 -> 3 (bits 13..14), reply carries the high byte. */
  uint8_t cmd[3] = {0, 0, 3U}, reply[64];
  gw_put_u16(cmd, GW_FEAT_BLIND_SPOT_MASK);
  CHECK(diag(GW_CMD_FEATURE_SETTINGS, cmd, sizeof(cmd), reply) == 8 && reply[0] == GW_ST_OK);
  CHECK((uint16_t)(reply[1] | reply[7] << 8) == 0x7858U && reply[2] == 40U);
  CHECK(s_store.settings_dirty && erases == base);
  run_for(100000U);
  CHECK(peer->feat_settings.enabled_mask == 0x7858U && erases == base); /* live on MCU2 before Flash */
  const uint32_t filtered = peer->filtered;
  const unsigned local_delivered = can[GW_PORT_CAN1].delivered;
  if (!strcmp(scenario, "quiet-link-loss")) fault = NO_LINK;
  for (unsigned i = 0; i < 400; i++)
  {
    frame_in(GW_PORT_CAN2, 0x700, 8, i);
    if (car_profile)
      frame_in(GW_PORT_CAN1, GW_FEAT_ID_DAS_CONFIG, 6, 0xC0);
    run_for(10000U);
    if (fault == GOOD) CHECK(erases == base && programs == programmed);
  }
  CHECK(peer->filtered - filtered == 400);
  if (car_profile) CHECK(can[GW_PORT_CAN1].delivered - local_delivered == 400);
  if (fault == NO_LINK && erases > base)
  {
    printf("REPRO quiet-link-loss: SPI offline, filtered CAN2 RX=400 at 100 fps, CAN1 TX=%u, erases=%u\n",
           can[GW_PORT_CAN1].delivered - local_delivered, erases - base);
    return 2;
  }
  CHECK(erases == base && programs == programmed);
  fault = GOOD;
  run_for(50000U); /* allow SPI link recovery and queued remote frames to drain */
  const uint32_t last_activity = s_quiet.since_ms;
  while ((uint32_t)(HAL_GetTick() - last_activity) < GW_QUIET_MS - 1U) run_for(1000U);
  CHECK(erases == base && programs == programmed);
  run_for(2000U);
  /* ext + base record, plus the DAS config cache record once a native frame was captured. */
  CHECK(erases == base + 1U && programs == programmed + 2U + (s_store.das_cfg.valid ? 1U : 0U) &&
        !s_store.settings_dirty);
  static gw_flash_store_t reloaded;
  CHECK(GwFlashStore_Load(&reloaded, &g_gw_flash_stm32_ops, &parsed, scratch) == GW_STORE_OK);
  CHECK(reloaded.settings.enabled_mask == 0x7858U && reloaded.settings.target_c == 40U);
  printf("car-slot 0x5302 0x3858 40C: boot erases=0 programs=0, filtered RX=400 local TX=%u;"
         " 0x7858 persisted with one erase after 3000 ms quiet\n", can[GW_PORT_CAN1].delivered - local_delivered);
  return 0;
}

static int settings(const char *scenario, const uint8_t *image, const char *bench_path)
{
  boot(image, UINT32_MAX - 2500U, 0);
  identify();
  unsigned base = erases;
  set_feature(0, 41);
  if (!strcmp(scenario, "commit-fails"))
  {
    uint32_t hash;
    flash_fail = 1;
    CHECK(cfg_commit(image, &hash) == GW_ST_FLASH_ERROR);
    if (s_store.settings.target_c == 40 && !s_store.settings_dirty)
    {
      puts("REPRO commit-fails: failed install rolls back live unsaved target 41 to 40");
      return 2;
    }
    CHECK(s_store.settings.target_c == 41 && s_store.settings_dirty);
    return 0;
  }
  if (!strcmp(scenario, "quiet-remote"))
  {
    const uint32_t filtered = collector_spi()->filtered, remote_rx = s_spi.frames_rx;
    for (unsigned i = 0; i < 400; i++)
    {
      frame_in(GW_PORT_CAN2, 0x700, 8, i);
      run_for(10000U);
    }
    CHECK(collector_spi()->filtered - filtered == 400 && s_spi.frames_rx == remote_rx);
    if (erases > base)
    {
      printf("REPRO quiet-remote: filtered CAN2 frames=400 at 100 fps, SPI frames=0, erases=%u\n", erases - base);
      return 2;
    }
    CHECK(erases == base);
    return 0;
  }
  for (unsigned i = 0; i < 400; i++)
  {
    frame_in(i % 2U ? GW_PORT_CAN2 : GW_PORT_CAN3, i % 2U ? 0x121 : 0x122, 8, i);
    run_for(10000);
    CHECK(erases == base);
    if (i == 200) set_feature(0, 42);
  }
  CHECK(s_store.settings_dirty && s_store.settings.target_c == 42 && reboot_target() == 40);
  const uint32_t last_activity = s_quiet.since_ms;
  while ((uint32_t)(HAL_GetTick() - last_activity) < 2999U) run_for(1000);
  CHECK(erases == base);
  run_for(2000);
  CHECK(erases == base + 1U && !s_store.settings_dirty && reboot_target() == 42);

  flash_fail = 1;
  set_feature(0, 43);
  run_for(10000000U);
  CHECK(erases == base + 2U && !s_store.settings_dirty && s_store.settings.target_c == 43 && reboot_target() == 42);
  flash_fail = 0;
  set_feature(0, 44);
  uint32_t hash;
  CHECK(cfg_commit(image, &hash) == GW_ST_OK);
  CHECK(erases == base + 3U && !s_store.settings_dirty && reboot_target() == 44);

  uint8_t bench_image[GW_CFG_IMAGE_SIZE];
  read_image(bench_path, bench_image);
  CHECK(cfg_commit(bench_image, &hash) == GW_ST_OK && s_cfg.flags == GW_CFG_FLAG_BENCH_CAN4);
  identify();
  base = erases;
  set_feature(GW_FEAT_BIT_HEAT, 1);
  /* Pack temperature plus BMS permission keep preheat authorized. Space inputs farther apart than 3 s and check
   * actual CAN4 preheat transmissions land between them. */
  const unsigned heat_start = preheat;
  for (unsigned i = 0; i < 3; i++)
  {
    frame_in(GW_PORT_CAN2, 0x212, 8, 0x08); /* BMS permits preheat (data[0] bit 3): fail-closed interlock */
    frame_in(GW_PORT_CAN2, 0x332, 6, 0);
    run_for(4000000U);
    CHECK(preheat > heat_start + i && erases == base);
  }
  printf("settings live=42 quiet erase=1 reboot=42 failure attempts=1 over 10 s"
         " commit persisted=44; bench preheat=%u erases=0\n", preheat - heat_start);
  return 0;
}

static void signals(int count, char **paths)
{
  const uint8_t buses[] = {GW_LOGICAL_BUS_1, GW_LOGICAL_BUS_2, GW_LOGICAL_BUS_3};
  static gw_fwd_index_t ix;
  const gw_can_frame_t t2_inputs[] = {
    {.port = GW_PORT_CAN1, .id = 0x24A, .dlc = 8},
    {.port = GW_PORT_CAN1, .id = 0x3FD, .dlc = 8},
    {.port = GW_PORT_CAN1, .id = GW_T2CAN_DAS_CONFIG_ID, .dlc = 6},
    {.port = GW_PORT_CAN1, .id = 0x2F8, .dlc = 8},
    {.port = GW_PORT_CAN2, .id = 0x332, .dlc = 6},
    {.port = GW_PORT_CAN2, .id = 0x212, .dlc = 8},
    {.port = GW_PORT_CAN2, .id = 0x2E1, .dlc = 8},
    {.port = GW_PORT_CAN2, .id = 0x252, .dlc = 8},
    {.port = GW_PORT_CAN2, .id = 0x241, .dlc = 7},
    {.port = GW_PORT_CAN2, .id = 0x2E5, .dlc = 8},
    {.port = GW_PORT_CAN2, .id = 0x266, .dlc = 8},
  };
  unsigned fps = 0;
  for (int n = 0; n < count; n++)
  {
    uint8_t image[GW_CFG_IMAGE_SIZE];
    gw_spi_slave_t peer;
    gw_ring_t tx;
    gw_can_frame_t entries[32], out;
    read_image(paths[n], image);
    GwSpiSlave_Init(&peer, &tx);
    CHECK(!GwRing_Init(&tx, entries, 32));
    CHECK(GwConfig_Parse(image, sizeof(image), &peer.mirror) == GW_CFG_OK);
    peer.mirror_hash = GwConfig_ImageHash(image);
    peer.mirror_valid = 1;
    uint8_t filter[GW_ID_FILTER_BYTES];
    GwConfig_BuildIdFilter(&peer.mirror, filter);
    GwRouter_BuildForwardIndex(&peer.mirror, &ix);
    for (unsigned i = 0; i < peer.mirror.fp_count; i++)
    {
      const gw_fingerprint_t *fp = &peer.mirror.fps[i];
      gw_can_frame_t in = {.id = fp->can_id, .dlc = fp->dlc, .port = GW_PORT_CAN1};
      CHECK(GwIdFilter_Has(filter, &in) && GwSpiSlave_Offer(&peer, &in) == 1 && !GwRing_Pop(&tx, &out));
      fps++;
    }
    for (unsigned enabled = 0; enabled <= 1; enabled++)
    {
      peer.thermal_enabled = (uint8_t)enabled;
      for (unsigned i = 0; i < sizeof(t2_inputs) / sizeof(t2_inputs[0]); i++)
      {
        const gw_can_frame_t *f = &t2_inputs[i];
        int wants = enabled || i < GW_T2CAN_SIGNALS;
        CHECK(GwT2can_Wants(f, peer.thermal_enabled) == wants);
        int offer = GwSpiSlave_Offer(&peer, f);
        CHECK(offer == (wants || GwIdFilter_Has(filter, f)));
        if (offer) CHECK(!GwRing_Pop(&tx, &out) && out.id == f->id);
      }
    }
    for (unsigned p = GW_PORT_CAN1; p <= GW_PORT_CAN3; p++)
      for (unsigned id = 0; id <= 0x801U; id++)
        for (unsigned dlc = 0; dlc < 16; dlc++)
        {
          const gw_can_frame_t in = {.id = id, .dlc = (uint8_t)dlc, .port = (uint8_t)p};
          int k = GwRouter_LookupForward(&peer.mirror, &ix, buses, &in);
          CHECK(k == GwRouter_LookupForward(&peer.mirror, NULL, buses, &in));
          if (id >= 2048) CHECK(k < 0 && !GwIdFilter_Has(filter, &in));
        }
  }

  gw_config_t overlap = {.rule_count = 3, .rules = {
    {.dir = GW_RULE_FORWARD, .src = GW_LOGICAL_BUS_2, .can_id = 0x7FF, .dlc = 8},
    {.dir = GW_RULE_FORWARD, .src = GW_LOGICAL_BUS_2, .can_id = 0x7FF, .dlc = 0},
    {.dir = GW_RULE_FORWARD, .src = GW_LOGICAL_BUS_2, .can_id = 0x7FF, .dlc = 6},
  }};
  GwRouter_BuildForwardIndex(&overlap, &ix);
  gw_can_frame_t in = {.port = GW_PORT_CAN2, .id = 0x7FF, .dlc = 8};
  CHECK(GwRouter_LookupForward(&overlap, &ix, buses, &in) == 0);
  in.dlc = 6;
  CHECK(GwRouter_LookupForward(&overlap, &ix, buses, &in) == 1);
  in.flags = GW_FRAME_FLAG_EXT;
  CHECK(GwRouter_LookupForward(&overlap, &ix, buses, &in) < 0);

  const uint32_t clock[] = {0U, 0x7FFFFFF0U, 0xFFFFFFF0U};
  for (unsigned i = 0; i < sizeof(clock) / sizeof(clock[0]); i++)
  {
    const uint32_t at = clock[i], us = UINT32_MAX - 800U;
    uint8_t out[64], thermal = 1;
    gw_t2can_t t = {0};
    (void)GwT2can_Thermal(&t, &thermal, 1, at, 1, out);
    CHECK(out[3] == 1 && GwT2can_Wants(&t2_inputs[5], t.thermal_enabled));
    gw_can_frame_t f = t2_inputs[0], heat = t2_inputs[5];
    f.ts_us = heat.ts_us = us;
    f.data[7] = 2;
    heat.data[0] = 8;
    GwT2can_Observe(&t, &f, at, us);
    GwT2can_Observe(&t, &heat, at, us);
    f.ts_us--;
    f.data[7] = 3;
    GwT2can_Observe(&t, &f, at + 1U, us + 1999U); /* delayed sample dated before the latest */
    GwT2can_Observe(&t, &f, at + 1999U, us + 1999999U); /* exactly 2 s old on arrival */
    GwT2can_Tick(&t, at + 1999U, 1);
    GwT2can_Encode(&t, at + 1999U, 1, out);
    CHECK(gw_get_u16(out + 3) == 1999 && gw_get_u32(out + 5) == 2);
    GwT2can_Tick(&t, at + 2000U, 1);
    GwT2can_Encode(&t, at + 2000U, 1, out);
    CHECK(gw_get_u16(out + 3) == UINT16_MAX);
    f.ts_us = us + 2000000U;
    GwT2can_Observe(&t, &f, at + 2000U, f.ts_us);
    f.data[7] = 1;
    const uint32_t late = at + 2000U + 0x80000000U;
    GwT2can_Observe(&t, &f, late, f.ts_us);
    GwT2can_Encode(&t, late, 1, out);
    CHECK(gw_get_u16(out + 3) == 0 && gw_get_u32(out + 5) == 1);
    GwT2can_Tick(&t, late + 1U, 0);
    GwT2can_Encode(&t, late + 2U, 1, out);
    CHECK(!t.live && gw_get_u16(out + 3) == UINT16_MAX);
    thermal = 0;
    (void)GwT2can_Thermal(&t, &thermal, 1, at + 500U, 1, out);
    CHECK(out[3] == 0 && !GwT2can_Wants(&heat, t.thermal_enabled));
    thermal = 1;
    (void)GwT2can_Thermal(&t, &thermal, 1, at + 501U, 1, out);
    CHECK(out[3] == 1 && gw_get_u16(out + 4) == UINT16_MAX);
  }
  printf("signals configs=%d fingerprints=%u T2CAN IDs=11 clocks=3\n", count, fps);
}

static void advance_ms(uint32_t delta_ms)
{
  /* Step in <=90 ms chunks so MCU2's 250 ms SPI peer timeout stays healthy while running fast. */
  while (delta_ms)
  {
    uint32_t chunk = delta_ms > 90U ? 90U : delta_ms;
    while (active) run_for(STEP_US);
    if (chunk > 2U) elapsed += (uint64_t)(chunk - 2U) * 1000U;
    run_for((uint64_t)(chunk > 2U ? 2U : chunk) * 1000U);
    delta_ms -= chunk;
  }
}

/* End-to-end TLSSC anti-reboot (DAS config): single-shot NVS cache, cold-boot 10 Hz backfill,
 * immediate backoff on native RX, >15 s silence trigger capped at 600 frames / 60 s, bus-off recovery. */
static int restore_reboot(const uint8_t *image)
{
  boot(image, 1000U, 0U);
  set_feature(GW_FEAT_BIT_RESTORE, 1U);
  identify();
  CHECK(!s_store.das_cfg.valid && !collector_spi()->das_cfg.valid);
  /* Uncached at boot: zero backfill frames emitted. */
  const unsigned tx0 = can[GW_PORT_CAN1].delivered;
  advance_ms(500U);
  CHECK(can[GW_PORT_CAN1].delivered == tx0);

  /* First native real vehicle DAS config frame arrives -> echoed, cached in RAM, flushed once to NVS. */
  const uint8_t real1[GW_DAS_CFG_DLC] = {0xD7, 0x11, 0x22, 0x33, 0x44, 0x55};
  const uint8_t real2[GW_DAS_CFG_DLC] = {0x40, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE};
  frame_in(GW_PORT_CAN1, GW_FEAT_ID_DAS_CONFIG, GW_DAS_CFG_DLC, 0U);
  memcpy(can[GW_PORT_CAN1].rx[0].data, real1, GW_DAS_CFG_DLC);
  run_for(10000U);
  CHECK(can[GW_PORT_CAN1].delivered == tx0 + 1U && can[GW_PORT_CAN1].last_tx.id == GW_FEAT_ID_DAS_CONFIG &&
        can[GW_PORT_CAN1].last_tx.data[0] == 0xDBU && !memcmp(can[GW_PORT_CAN1].last_tx.data + 1, real1 + 1, 5));
  CHECK(s_store.das_cfg.valid && !memcmp(s_store.das_cfg.data, real1, GW_DAS_CFG_DLC));
  /* Wait past quiet window (3 s < 15 s silence threshold) so NVS flushes once. */
  const unsigned e0 = erases;
  advance_ms(GW_QUIET_MS + 200U);
  CHECK(erases == e0 + 1U && !s_store.settings_dirty);
  /* Second differing native frame must NOT overwrite NVS or trigger another Flash erase. */
  frame_in(GW_PORT_CAN1, GW_FEAT_ID_DAS_CONFIG, GW_DAS_CFG_DLC, 0U);
  memcpy(can[GW_PORT_CAN1].rx[0].data, real2, GW_DAS_CFG_DLC);
  run_for(10000U);
  CHECK(!memcmp(s_store.das_cfg.data, real1, GW_DAS_CFG_DLC) && !s_store.settings_dirty);
  advance_ms(GW_QUIET_MS + 200U);
  CHECK(erases == e0 + 1U);

  /* Reboot both MCUs preserving Flash: NVS cache reloads, syncs over SPI, and triggers power-on 10 Hz backfill. */
  memset(can, 0, sizeof(can));
  elapsed = spi_start = spi_done = 0U;
  exchanges = active = pending = 0U;
  usb_init[1] = usb_init[2] = 0U;
  roles = 1;
  init_1();
  roles = 2;
  init_2();
  CHECK(s_store.das_cfg.valid && !memcmp(s_store.das_cfg.data, real1, GW_DAS_CFG_DLC) && !s_store.settings_dirty);
  identify();
  CHECK(collector_spi()->das_cfg.valid && !memcmp(collector_spi()->das_cfg.data, real1, GW_DAS_CFG_DLC));
  CHECK(can[GW_PORT_CAN1].delivered >= 1U && can[GW_PORT_CAN1].last_tx.id == GW_FEAT_ID_DAS_CONFIG &&
        can[GW_PORT_CAN1].last_tx.data[0] == 0xDBU && !memcmp(can[GW_PORT_CAN1].last_tx.data + 1, real1 + 1, 5));
  const unsigned boot_tx = can[GW_PORT_CAN1].delivered;
  run_for(500000U); /* 500 ms continuous superloop -> 5 frames at 10 Hz */
  CHECK(can[GW_PORT_CAN1].delivered >= boot_tx + 4U && can[GW_PORT_CAN1].delivered <= boot_tx + 6U);

  /* Native vehicle frame recovers (already patched -> no echo) -> immediate backoff. */
  const uint32_t rx_ms = HAL_GetTick();
  frame_in(GW_PORT_CAN1, GW_FEAT_ID_DAS_CONFIG, GW_DAS_CFG_DLC, 0U);
  memcpy(can[GW_PORT_CAN1].rx[0].data, real1, GW_DAS_CFG_DLC);
  can[GW_PORT_CAN1].rx[0].data[0] = 0xDBU;
  run_for(10000U);
  const unsigned backed_off_tx = can[GW_PORT_CAN1].delivered;
  /* Stay silent up to 15.000 s -> zero backfill frames. */
  while ((uint32_t)(HAL_GetTick() - rx_ms) < GW_FEAT_RESTORE_SILENCE_MS - 50U) advance_ms(50U);
  CHECK(can[GW_PORT_CAN1].delivered == backed_off_tx);
  /* Cross >15 s silence -> automatic 10 Hz backfill, capped at 600 frames / 60 s, then stops. */
  advance_ms(60U);
  CHECK(can[GW_PORT_CAN1].delivered == backed_off_tx + 1U);
  for (unsigned step = 0; step < 650U; step++)
  {
    while (active) run_for(STEP_US);
    elapsed += 98000U;
    run_for(2000U);
  }
  const unsigned total_silence_tx = can[GW_PORT_CAN1].delivered - backed_off_tx;
  CHECK(total_silence_tx == GW_FEAT_RESTORE_MAX_FRAMES);
  /* Stays quiet after exhaustion (no re-trigger). */
  advance_ms(5000U);
  CHECK(can[GW_PORT_CAN1].delivered - backed_off_tx == GW_FEAT_RESTORE_MAX_FRAMES);

  /* CAN1 bus-off -> isolation -> recovery -> immediately opens bus-recovery backfill, then backs off on native RX. */
  gw_can_t *can1 = ports[GW_PORT_CAN1];
  roles = 2;
  can1->bus_off = 1U;
  run_for(5000U);
  CHECK(s_line.state == GW_LINE_PORT_ISOLATED && can1->monitoring);
  can1->bus_off = 0U;
  run_for(5000U);               /* let SPI report bus-off clear and arm the isolation timer */
  advance_ms(TX_STALL_MS + 20U); /* wait out the 50 ms post-bus-off settle before injecting fingerprints */
  const unsigned pre_rec_tx = can[GW_PORT_CAN1].delivered;
  for (unsigned i = 0; i < s_cfg.fp_count; i++)
  {
    const gw_fingerprint_t *fp = &s_cfg.fps[i];
    if (fp->logical_bus != GW_LOGICAL_BUS_1) continue;
    for (unsigned r = 0; r < 2; r++)
    {
      frame_in(GW_PORT_CAN1, fp->can_id, fp->dlc, 0U);
      run_for(1000U);
    }
  }
  advance_ms(GW_LINE_DETECT_MS + 100U);
  CHECK(s_line.state == GW_LINE_IDENTIFIED && !can1->monitoring);
  CHECK(can[GW_PORT_CAN1].delivered > pre_rec_tx && can[GW_PORT_CAN1].last_tx.id == GW_FEAT_ID_DAS_CONFIG &&
        can[GW_PORT_CAN1].last_tx.data[0] == 0xDBU);
  /* Native frame resumes -> immediate backoff after bus recovery. */
  frame_in(GW_PORT_CAN1, GW_FEAT_ID_DAS_CONFIG, GW_DAS_CFG_DLC, 0U);
  memcpy(can[GW_PORT_CAN1].rx[0].data, real1, GW_DAS_CFG_DLC);
  can[GW_PORT_CAN1].rx[0].data[0] = 0xDBU;
  run_for(10000U);
  const unsigned post_rec_tx = can[GW_PORT_CAN1].delivered;
  advance_ms(1000U);
  CHECK(can[GW_PORT_CAN1].delivered == post_rec_tx);

  /* Reboot while the car is already awake: a native frame seen before line-ID suppresses the boot backfill. */
  memset(can, 0, sizeof(can));
  elapsed = spi_start = spi_done = 0U;
  exchanges = active = pending = 0U;
  usb_init[1] = usb_init[2] = 0U;
  roles = 1;
  init_1();
  roles = 2;
  init_2();
  CHECK(s_store.das_cfg.valid);
  frame_in(GW_PORT_CAN1, GW_FEAT_ID_DAS_CONFIG, GW_DAS_CFG_DLC, 0U);
  memcpy(can[GW_PORT_CAN1].rx[0].data, real1, GW_DAS_CFG_DLC);
  can[GW_PORT_CAN1].rx[0].data[0] = 0xDBU;
  run_for(10000U);
  identify();
  advance_ms(1000U);
  CHECK(can[GW_PORT_CAN1].delivered == 0U);

  /* DAS config seen only on the non-chassis port (CAN2) before line-ID does not back off the CAN1 backfill. */
  memset(can, 0, sizeof(can));
  elapsed = spi_start = spi_done = 0U;
  exchanges = active = pending = 0U;
  usb_init[1] = usb_init[2] = 0U;
  roles = 1;
  init_1();
  roles = 2;
  init_2();
  frame_in(GW_PORT_CAN2, GW_FEAT_ID_DAS_CONFIG, GW_DAS_CFG_DLC, 0U);
  memcpy(can[GW_PORT_CAN2].rx[0].data, real1, GW_DAS_CFG_DLC);
  can[GW_PORT_CAN2].rx[0].data[0] = 0xDBU;
  run_for(10000U);
  identify();
  CHECK(can[GW_PORT_CAN1].delivered >= 1U && can[GW_PORT_CAN1].last_tx.id == GW_FEAT_ID_DAS_CONFIG &&
        can[GW_PORT_CAN1].last_tx.data[0] == 0xDBU);
  printf("restore-reboot: single-shot NVS cached, boot/silence/bus-recovery backfill=600 cap, immediate backoff OK\n");
  return 0;
}

int main(int argc, char **argv)
{
  assert(argc >= 3);
  uint8_t image[GW_CFG_IMAGE_SIZE];
  read_image(argv[1], image);
  const char *scenario = argv[2];
  int result = 0;
  if (!strcmp(scenario, "master")) { assert(argc == 4); master_errors(argv[3], image); }
  else if (!strcmp(scenario, "load")) { assert(argc == 4); load(image, (unsigned)strtoul(argv[3], NULL, 10)); }
  else if (!strcmp(scenario, "signals")) signals(argc - 3, argv + 3);
  else if (!strcmp(scenario, "restore-reboot")) result = restore_reboot(image);
  else if (!strcmp(scenario, "gbn") || !strcmp(scenario, "gbn-replay") || !strcmp(scenario, "restart-overlap"))
    result = gbn(scenario, image);
  else if (!strcmp(scenario, "settings") || !strcmp(scenario, "quiet-remote") || !strcmp(scenario, "commit-fails"))
    result = settings(scenario, image, argc > 3 ? argv[3] : NULL);
  else if (!strcmp(scenario, "car-slot") || !strcmp(scenario, "quiet-link-loss") ||
           !strcmp(scenario, "isolate-pending") || !strcmp(scenario, "can3-features"))
    result = car_slot(image, scenario, argc == 4 && !strcmp(argv[3], "car"));
  else result = hold(scenario, image);
  printf("%s: %u checked assertions\n", scenario, checks);
  return result;
}
#endif
