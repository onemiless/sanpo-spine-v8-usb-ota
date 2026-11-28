#include "gw_crc.h"
#include "gw_ring.h"
#include "gw_t2can.h"
#include "gw_usb_proto.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

#define CRC_CR_POLYSIZE_0 (1U << 3)
#define CRC_CR_RESET 1U

static unsigned stage, words, word_writes, bytes, sessions;
static uint32_t seed, dr, poly;
static void crc_write(const char *reg, unsigned bits, uint32_t val)
{
  if (!strcmp(reg, "INIT")) { assert(stage == 0 && bits == 32); seed = val; stage++; return; }
  if (!strcmp(reg, "POL")) { assert(stage == 1 && bits == 32 && val == 0x1021); poly = val; stage++; return; }
  if (!strcmp(reg, "CR"))
  {
    assert(stage == 2 && bits == 32 && val == 0x09);
    dr = seed;
    stage++;
    sessions++;
    return;
  }
  assert(!strcmp(reg, "DR") && stage == 3 && (bits == 8 || bits == 32));
  if (bits == 8) bytes++;
  else { assert(words > 0); words--; word_writes++; bytes += 4; }
  for (unsigned i = bits; i > 0; i--)
  {
    unsigned top = ((dr >> 15) ^ (val >> (i - 1U))) & 1U;
    dr = (dr << 1) & UINT16_MAX;
    if (top) dr ^= poly;
  }
}
static uint32_t crc_read(void)
{
  assert(stage == 3);
  stage = 0;
  return dr | 0xCAFE0000U;
}
static __attribute__((noinline)) void read_word(uint32_t *out, const void *in, size_t len)
{
  assert(len == 4 && ((uintptr_t)in & 3U) == 0 && stage == 3);
  memcpy(out, in, len);
  words++;
}
#include "crc.inc"

static uint16_t verify_crc(uint16_t init, const uint8_t *data, size_t len)
{
  bytes = word_writes = 0;
  uint16_t got = hw_update(init, data, len);
  const size_t prefix = (0U - (uintptr_t)data) & 3U;
  assert(word_writes == (len > prefix ? (len - prefix) / 4U : 0));
  assert(!stage && !words && bytes == len && got == GwCrc16_Update(init, data, len));
  return got;
}
static void test_crc(void)
{
  static _Alignas(4) uint8_t data[304];
  for (unsigned i = 0; i < sizeof(data); ++i) data[i] = (uint8_t)(i * 73U + i / 5U);
  assert(verify_crc(0xABCD, NULL, 0) == 0xABCD);
  const uint16_t seeds[] = {0x0000, 0xACE1, 0xFFFF};
  for (unsigned offset = 0; offset < 4; offset++)
    for (unsigned len = 0; len <= 300; len++)
      for (unsigned s = 0; s < 3; s++)
      {
        const uint8_t *p = data + offset;
        uint16_t direct = verify_crc(seeds[s], p, len);
        unsigned cut = (len * 7U) / 11U;
        uint16_t partial = verify_crc(seeds[s], p, cut);
        assert(verify_crc(partial, p + cut, len - cut) == direct);
      }
  printf("CRC transactions=%u, 4 offsets x 301 lengths x 3 seeds, direct and segmented\n", sessions);
}

#define GW_SPI_XFER_SIZE 256U
#define GPIO_PIN_4 16U
#define DMA_CCR_EN 1U
#define HAL_OK 0
#define HAL_SPI_STATE_RESET 0
enum { READY = 1, BUSY, ERROR, DMA1_Channel1_IRQn = 9, DMA1_Channel2_3_IRQn = 10, SPI1_IRQn = 25 };
#define SPI_IRQ_MASK ((1U << DMA1_Channel1_IRQn) | (1U << DMA1_Channel2_3_IRQn) | (1U << SPI1_IRQn))
typedef struct { int State; } SPI_HandleTypeDef;
typedef struct { uint32_t CCR; } channel_t;
typedef struct { channel_t *Instance; int State; } DMA_HandleTypeDef;
static struct { uint32_t BRR, BSRR; } spi_gpio;
#define GPIOA (&spi_gpio)
static channel_t rx_channel, tx_channel;
static DMA_HandleTypeDef s_dma_rx = {&rx_channel, READY}, s_dma_tx = {&tx_channel, READY};
static SPI_HandleTypeDef s_spi = {READY};
static uint8_t g_spi_tx[GW_SPI_XFER_SIZE], g_spi_rx[GW_SPI_XFER_SIZE];
static uint8_t s_master = 1;
static volatile uint8_t s_busy, s_done, s_rx_ready, s_resync;
static uint32_t s_start_ms, s_stuck_polls, tick, irq_mask = SPI_IRQ_MASK;
typedef struct { unsigned builds; } gw_spi_slave_t;
static gw_spi_slave_t slave, *s_slave = &slave;
static unsigned fail_dma_tx, spi_resets, reset_stage;
static uint32_t HAL_GetTick(void) { return tick; }
static int HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *h, const uint8_t *tx, uint8_t *rx, uint16_t len)
{
  assert(tx == g_spi_tx && rx == g_spi_rx && len == sizeof(g_spi_rx));
  if (h->State != READY) return BUSY;
  /* Vendor HAL sets BUSY_TX_RX before starting the channels and leaves it on DMA start failure. */
  h->State = BUSY;
  s_dma_rx.State = BUSY;
  rx_channel.CCR = DMA_CCR_EN;
  if (fail_dma_tx) { fail_dma_tx--; return ERROR; }
  s_dma_tx.State = BUSY;
  tx_channel.CCR = DMA_CCR_EN;
  return HAL_OK;
}
static void HAL_NVIC_DisableIRQ(unsigned n) { irq_mask &= ~(1U << n); }
static int HAL_DMA_Abort(DMA_HandleTypeDef *h)
{
  assert(!irq_mask && reset_stage++ == (h == &s_dma_rx ? 0U : 1U));
  if (h->State != BUSY) return ERROR; /* HAL leaves the CCR unchanged in this branch. */
  h->State = READY;
  h->Instance->CCR &= ~DMA_CCR_EN;
  return HAL_OK;
}
#define CLEAR_BIT(reg, bit) ((reg) &= ~(bit))
static void __HAL_RCC_SPI1_FORCE_RESET(void)
{
  assert(reset_stage++ == 2 && !(rx_channel.CCR & DMA_CCR_EN) && !(tx_channel.CCR & DMA_CCR_EN));
  spi_resets++;
}
static void __HAL_RCC_SPI1_RELEASE_RESET(void) { assert(reset_stage++ == 3); }
static void GwSpiLink_Init(uint8_t master)
{
  assert(reset_stage == 4 && s_spi.State == HAL_SPI_STATE_RESET);
  reset_stage = 0;
  s_master = master;
  s_spi.State = READY;
  irq_mask = SPI_IRQ_MASK;
}
static void GwSpiSlave_Build(gw_spi_slave_t *s, uint8_t *data, uint32_t now)
{
  assert(!s_master && !s_rx_ready && !s_resync && !s_stuck_polls && data == g_spi_tx && now == 1234);
  s->builds++;
}
#include "spi.inc"

static int test_spi(int fail_start)
{
  tick = UINT32_MAX - 1;
  if (fail_start)
  {
    fail_dma_tx = 1;
    assert(GwSpiLink_MasterStart() == -1 && !(rx_channel.CCR & DMA_CCR_EN) && spi_resets == 1 && !s_busy);
    unsigned failed = 1;
    for (unsigned n = 0; n < 100; n++)
    {
      if (GwSpiLink_MasterStart() != 0) failed++;
      else
      {
        s_spi.State = s_dma_rx.State = s_dma_tx.State = READY;
        rx_channel.CCR = tx_channel.CCR = 0;
        HAL_SPI_TxRxCpltCallback(&s_spi);
        assert(GwSpiLink_MasterDone(tick) == 1);
      }
    }
    assert(failed == 1 && spi_resets == 1);
    puts("SPI master start failure recovered via reset; 100 subsequent starts succeeded");
    return 0;
  }

  assert(GwSpiLink_MasterStart() == 0);
  /* Emulate a READY channel whose EN bit remains asserted and requires the forced clear. */
  s_dma_tx.State = READY;
  assert(GwSpiLink_MasterDone(2) == 0 && spi_resets == 0);
  assert(GwSpiLink_MasterDone(3) == -1 && spi_resets == 1 && irq_mask == SPI_IRQ_MASK);
  assert(GwSpiLink_MasterStart() == 0);
  HAL_SPI_ErrorCallback(&s_spi);
  assert(GwSpiLink_MasterDone(4) == -1 && spi_resets == 2);
  assert(GwSpiLink_MasterStart() == 0);
  HAL_SPI_TxRxCpltCallback(&s_spi);
  assert(GwSpiLink_MasterDone(4) == 1 && spi_resets == 2);
  s_rx_ready = s_resync = 1;
  s_stuck_polls = 1000;
  slave_reset_and_arm(1234);
  assert(spi_resets == 3 && slave.builds == 1 && irq_mask == SPI_IRQ_MASK);
  assert(s_dma_rx.State == BUSY && s_dma_tx.State == BUSY && !s_resync);
  puts("SPI master timeout/error resets=2; slave reset/re-arm=1; timer wrapped");
  return 0;
}

typedef struct { uint32_t IR, IE, CCCR, PSR, TXBRP, TXBTO, TXBCF, TXBCR; } FDCAN_GlobalTypeDef;
typedef struct {
  FDCAN_GlobalTypeDef *Instance;
  struct { uint8_t Mode, AutoRetransmission; } Init;
  uint32_t ErrorCode;
} FDCAN_HandleTypeDef;
typedef struct { uint32_t Identifier, IdType, RxFrameType, DataLength; } FDCAN_RxHeaderTypeDef;
typedef struct
{
  FDCAN_HandleTypeDef h;
  gw_ring_t *ring;
  uint8_t port, monitoring, passive, bus_off, bus_off_armed;
  unsigned hw_lost, rx;
} gw_can_t;
enum { FDCAN_IT_RX_FIFO0_MESSAGE_LOST = 8U, FDCAN_RX_FIFO0 = 0U, FDCAN_EXTENDED_ID = 1U, FDCAN_REMOTE_FRAME = 1U };
static gw_can_t *s_can[2];
static uint8_t dlc, left;
static unsigned calls[2], nvics = UINT32_MAX, fn_steps, fail_init, deferred_reset;
enum { USB_UCPD1_2_IRQn = 8U, TIM16_FDCAN_IT0_IRQn = 21U };
void GwUsbLink_OnReset(void);
static uint32_t NVIC_GetEnableIRQ(unsigned irq) { return (nvics >> irq) & 1U; }
static void NVIC_DisableIRQ(unsigned irq)
{
  if (deferred_reset && irq == USB_UCPD1_2_IRQn) { GwUsbLink_OnReset(); deferred_reset = 0; }
  nvics &= ~(1U << irq);
}
static void NVIC_EnableIRQ(unsigned irq) { nvics |= 1U << irq; }
#define SET_BIT(reg, bit) ((reg) |= (bit))
enum {
  FDCAN_CCCR_MON = 32U, FDCAN_CCCR_INIT = 1U, FDCAN_PSR_EP = 32U, FDCAN_PSR_BO = 128U,
  FDCAN_MODE_NORMAL = 0U, FDCAN_MODE_BUS_MONITORING = 1U, ENABLE = 1U, DISABLE = 0U,
  FDCAN_ACCEPT_IN_RX_FIFO0 = 0U, FDCAN_FILTER_REMOTE = 1U,
  FDCAN_IT_RX_FIFO0_NEW_MESSAGE = 1U, FDCAN_IT_BUS_OFF = 1U << 25, FDCAN_IT_ERROR_PASSIVE = 1U << 23,
  FDCAN_IT_TX_EVT_FIFO_NEW_DATA = 1U << 10, FDCAN_IT_ARB_PROTOCOL_ERROR = 1U << 27, HAL_FDCAN_ERROR_NONE = 0U,
};
uint32_t gw_restore_counts[GW_RS_COUNT];
static uint32_t s_restore_buffers, s_abort_requested; /* gw_can.c restore-latency bookkeeping */
static uint32_t GwCan_TxAbort(gw_can_t *c)
{
  assert(c == s_can[0] && !NVIC_GetEnableIRQ(TIM16_FDCAN_IT0_IRQn));
  fn_steps++;
  return 0;
}
static int HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h)
{
  assert(fn_steps++ == 1);
  h->Instance->CCCR |= FDCAN_CCCR_INIT;
  return HAL_OK;
}
static int HAL_FDCAN_Init(FDCAN_HandleTypeDef *h)
{
  assert(fn_steps++ == 2 && h->Instance->CCCR & FDCAN_CCCR_INIT);
  if (fail_init) return ERROR;
  h->Instance->CCCR = FDCAN_CCCR_INIT | (h->Init.Mode == FDCAN_MODE_BUS_MONITORING ? FDCAN_CCCR_MON : 0);
  return HAL_OK;
}
static int HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, unsigned std, unsigned ext, unsigned r1, unsigned r2)
{
  assert(h == &s_can[0]->h && fn_steps++ == 3 && std == 0 && ext == 0 && r1 == 1 && r2 == 1);
  return HAL_OK;
}
static int HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, unsigned mask, unsigned buffers)
{
  assert(fn_steps++ == 4 && buffers == 0);
  h->Instance->IE = mask;
  return HAL_OK;
}
static int HAL_FDCAN_Start(FDCAN_HandleTypeDef *h)
{
  assert(fn_steps++ == 5 && !NVIC_GetEnableIRQ(TIM16_FDCAN_IT0_IRQn));
  h->Instance->CCCR &= ~FDCAN_CCCR_INIT;
  return HAL_OK;
}
static uint32_t GwBoard_Micros(void) { return 1234; }
static unsigned HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h, unsigned fifo)
{
  assert(h == &s_can[0]->h && fifo == FDCAN_RX_FIFO0);
  return left;
}
static int HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, unsigned fifo, FDCAN_RxHeaderTypeDef *hdr, uint8_t *raw)
{
  assert(HAL_FDCAN_GetRxFifoFillLevel(h, fifo) == 1);
  *hdr = (FDCAN_RxHeaderTypeDef){.Identifier = 0x179, .IdType = dlc & 1U, .RxFrameType = (dlc >> 1) & 1U,
                                .DataLength = dlc};
  const uint8_t lengths[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
  memset(raw, 0xA5, lengths[dlc]);
  left = 0;
  return HAL_OK;
}
static void HAL_FDCAN_IRQHandler(FDCAN_HandleTypeDef *h) { calls[h == &s_can[1]->h]++; }
#include "can.inc"

static void test_can(void)
{
  _Static_assert(sizeof(gw_can_frame_t) == 20, "RX structure must have no padding");
  gw_can_frame_t storage[2], f;
  gw_ring_t ring;
  assert(GwRing_Init(&ring, storage, 2) == 0);
  FDCAN_GlobalTypeDef a = {.IR = 3, .IE = 2}, b = {.IR = 8, .IE = 1};
  gw_can_t ca = {.h.Instance = &a, .ring = &ring, .port = GW_PORT_CAN1}, cb = {.h.Instance = &b};
  s_can[0] = &ca;
  s_can[1] = &cb;
  TIM16_FDCAN_IT0_IRQHandler();
  assert(calls[0] == 1 && calls[1] == 0);
  b.IE |= 8;
  TIM16_FDCAN_IT0_IRQHandler();
  assert(calls[0] == 2 && calls[1] == 1);
  for (dlc = 0; dlc < 16; dlc++)
  {
    left = 1;
    HAL_FDCAN_RxFifo0Callback(&ca.h, FDCAN_IT_RX_FIFO0_MESSAGE_LOST);
    assert(GwRing_Pop(&ring, &f) == 0);
    assert(f.ts_us == 1234 && f.id == 0x179 && f.port == GW_PORT_CAN1 && f.dlc == dlc);
    assert(f.tlssc_overlay == 0 && f.service_marker == 0 && f.flags == (dlc & 3U));
    for (unsigned i = 0; i < 8; i++) assert(f.data[i] == (i < dlc ? 0xA5 : 0));
  }
  assert(ca.hw_lost == 16 && ca.rx == 16);
  assert(GwCan_SetCarTxMode(&ca, 1) == 0 && fn_steps == 0);
  s_abort_requested = s_restore_buffers = 7U;
  a.TXBCF = 3U;
  a.TXBTO = 2U; /* Slot 1 was sent despite the cancellation. */
  a.TXBRP = 4U;
  assert(GwCan_SetCarTxMode(&ca, 0) == 0 && fn_steps == 6 && ca.monitoring);
  assert(!(a.IE & FDCAN_IT_ARB_PROTOCOL_ERROR)); /* monitoring port: PEA stays disabled */
  assert(gw_restore_counts[GW_RS_HW_CANCELLED] == 1 && gw_restore_counts[GW_RS_ABORT_UNKNOWN] == 1);
  assert(!s_abort_requested && !s_restore_buffers);
  assert(NVIC_GetEnableIRQ(TIM16_FDCAN_IT0_IRQn) && NVIC_GetEnableIRQ(USB_UCPD1_2_IRQn));
  /* Monitoring port must not touch TXBCR even on PEA; ErrorCode is still cleared. */
  a.TXBRP = 5U;
  a.TXBCR = 0U;
  ca.h.ErrorCode = FDCAN_IT_ARB_PROTOCOL_ERROR;
  HAL_FDCAN_ErrorCallback(&ca.h);
  assert(a.TXBCR == 0U && ca.h.ErrorCode == HAL_FDCAN_ERROR_NONE);
  NVIC_DisableIRQ(TIM16_FDCAN_IT0_IRQn);
  fn_steps = 0;
  assert(GwCan_SetCarTxMode(&ca, 1) == 0 && fn_steps == 6 && !ca.monitoring);
  assert((a.IE & FDCAN_IT_TX_EVT_FIFO_NEW_DATA) && (a.IE & FDCAN_IT_ARB_PROTOCOL_ERROR));
  /* Normal car port: PEA immediately cancels pending TX and clears ErrorCode. */
  a.TXBRP = 5U;
  a.TXBCR = 0U;
  ca.h.ErrorCode = FDCAN_IT_ARB_PROTOCOL_ERROR;
  HAL_FDCAN_ErrorCallback(&ca.h);
  assert(a.TXBCR == 5U && ca.h.ErrorCode == HAL_FDCAN_ERROR_NONE);
  assert(!NVIC_GetEnableIRQ(TIM16_FDCAN_IT0_IRQn) && NVIC_GetEnableIRQ(USB_UCPD1_2_IRQn));
  NVIC_EnableIRQ(TIM16_FDCAN_IT0_IRQn);
  fail_init = 1;
  fn_steps = 0;
  assert(GwCan_SetCarTxMode(&ca, 0) == -1 && fn_steps == 3 && ca.monitoring && a.CCCR & FDCAN_CCCR_INIT);
  assert(NVIC_GetEnableIRQ(TIM16_FDCAN_IT0_IRQn));
  puts("FDCAN DLCs=16; IRQ gating, saved IRQ state and HAL failure checked");
}

#define GW_USB_TX_BUF 512U
#define CDC_DATA_FS_MAX_PACKET_SIZE 64U
#define USBD_OK 0
#define USBD_STATE_CONFIGURED 1
static struct { unsigned dev_state; } hUsbDeviceFS = {USBD_STATE_CONFIGURED};
static unsigned usb_tx, usb_fail;
int GwUsbLink_Configured(void);
static int USBD_CDC_ReceivePacket(void *h) { assert(h == &hUsbDeviceFS); return USBD_OK; }
static uint8_t CDC_Transmit_FS(uint8_t *data, uint16_t len)
{
  assert(!NVIC_GetEnableIRQ(USB_UCPD1_2_IRQn) && NVIC_GetEnableIRQ(TIM16_FDCAN_IT0_IRQn));
  assert(len == 1 && data[0] == 17);
  usb_tx++;
  return (uint8_t)usb_fail;
}
#include "usb.inc"

static void test_usb(void)
{
  uint8_t byte = 17, received = 0;
  const uint32_t enabled = nvics;
  GwUsbLink_OnRx(&byte, 1);
  assert(!GwUsbLink_ReadByte(&received, 0) && received == byte && nvics == enabled);
  assert(GwUsbLink_ReadByte(&received, 0) == -1 && nvics == enabled);
  deferred_reset = 1; /* USB reset between the optimistic copy and queue commit. */
  assert(GwUsbLink_Send(&byte, 1, 0) == -1 && GwUsbLink_Session() == 1 && nvics == enabled);
  assert(GwUsbLink_Send(&byte, 1, 0) == -1 && GwUsbLink_TxQueued() == 0);
  NVIC_DisableIRQ(USB_UCPD1_2_IRQn);
  assert(!GwUsbLink_Send(&byte, 1, 1) && !NVIC_GetEnableIRQ(USB_UCPD1_2_IRQn));
  usb_fail = 1;
  GwUsbLink_Poll();
  assert(usb_tx == 1 && GwUsbLink_TxSpace() == GW_USB_TX_BUF - 1 && !NVIC_GetEnableIRQ(USB_UCPD1_2_IRQn));
  NVIC_EnableIRQ(USB_UCPD1_2_IRQn);
  usb_fail = 0;
  GwUsbLink_Poll();
  assert(usb_tx == 2 && nvics == enabled && GwUsbLink_TxSpace() == GW_USB_TX_BUF);
  GwUsbLink_OnTxComplete(1);
  assert(GwUsbLink_TxCompleted() == GwUsbLink_TxQueued());
  puts("USB IRQ-only critical sections, pre-commit session reset and failed IN retry checked");
}

int main(int argc, char **argv)
{
  assert(argc == 2);
  if (!strcmp(argv[1], "crc")) test_crc();
  else if (!strcmp(argv[1], "can")) test_can();
  else if (!strcmp(argv[1], "usb")) test_usb();
  else return test_spi(!strcmp(argv[1], "spi-start"));
  return 0;
}
