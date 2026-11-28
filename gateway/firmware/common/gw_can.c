#include "gw_can.h"

#include "gw_config.h"
#include "gw_t2can.h"
#include "gw_usb_proto.h"
#include <string.h>

#define RESTORE_LAT_SLOTS 8U

static gw_can_t *s_can[2];
static uint32_t s_restore_lat_rx_us[RESTORE_LAT_SLOTS];
static uint8_t s_restore_lat_valid[RESTORE_LAT_SLOTS];
static uint8_t s_restore_lat_seq;
static uint32_t s_restore_buffers, s_abort_requested;

/* TXBCF and TXBTO can both be set if transmission won the cancellation race. */
static void read_abort_results(gw_can_t *c)
{
  if (!s_abort_requested || c->port != GW_PORT_CAN1) return;
  uint32_t finished = s_abort_requested & ~c->h.Instance->TXBRP;
  uint32_t sent = c->h.Instance->TXBTO;
  uint32_t cancelled = finished & c->h.Instance->TXBCF & ~sent;
  gw_restore_counts[GW_RS_HW_CANCELLED] += (uint32_t)__builtin_popcount(cancelled);
  s_abort_requested &= ~(cancelled | (finished & sent));
}

static uint32_t can_rx_it_mask(uint8_t port, uint8_t enable_normal)
{
  uint32_t mask = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                  FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE;
  if (GW_IS_CAR_PORT(port))
  {
    mask |= FDCAN_IT_TX_EVT_FIFO_NEW_DATA;
    if (enable_normal) mask |= FDCAN_IT_ARB_PROTOCOL_ERROR;
  }
  return mask;
}

int GwCan_Init(gw_can_t *c, FDCAN_GlobalTypeDef *instance, uint8_t port, uint8_t monitoring, gw_ring_t *ring)
{
  if (GW_IS_CAR_PORT(port) && !monitoring) return -1; /* car side always starts listen-only, no exceptions */
  memset(c, 0, sizeof(*c));
  c->ring = ring;
  c->port = port;
  c->monitoring = monitoring;
  c->h.Instance = instance;
  c->h.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  c->h.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  c->h.Init.Mode = monitoring ? FDCAN_MODE_BUS_MONITORING : FDCAN_MODE_NORMAL;
  c->h.Init.AutoRetransmission = monitoring ? DISABLE : ENABLE; /* C3 point-to-point */
  c->h.Init.TransmitPause = DISABLE;
  c->h.Init.ProtocolException = DISABLE;
  c->h.Init.NominalPrescaler = 6;     /* 60 MHz / (6 * (1 + 15 + 4)) = 500 kbit/s */
  c->h.Init.NominalSyncJumpWidth = 4;
  c->h.Init.NominalTimeSeg1 = 15;     /* sample point 80 % */
  c->h.Init.NominalTimeSeg2 = 4;
  c->h.Init.DataPrescaler = 1;
  c->h.Init.DataSyncJumpWidth = 1;
  c->h.Init.DataTimeSeg1 = 1;
  c->h.Init.DataTimeSeg2 = 1;
  c->h.Init.StdFiltersNbr = 0;
  c->h.Init.ExtFiltersNbr = 0;
  c->h.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  s_can[instance == FDCAN1 ? 0 : 1] = c;
  if (HAL_FDCAN_Init(&c->h) != HAL_OK) return -1;
  if (HAL_FDCAN_ConfigGlobalFilter(&c->h, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                   FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) return -1;
  if (HAL_FDCAN_ActivateNotification(&c->h, can_rx_it_mask(port, (uint8_t)!monitoring), 0) != HAL_OK) return -1;
  return HAL_FDCAN_Start(&c->h) == HAL_OK ? 0 : -1;
}

static int reinit_car_port(gw_can_t *c, uint8_t enable_normal, uint8_t want_mon, uint8_t hw_running)
{
  if (hw_running) HAL_FDCAN_RxFifo0Callback(&c->h, 0U); /* salvage queued RX before stop */
  (void)GwCan_TxAbort(c);
  c->monitoring = 1U; /* software TX refused immediately and stays refused on any HAL error */
  (void)HAL_FDCAN_Stop(&c->h);
  if (c->port == GW_PORT_CAN1)
  {
    read_abort_results(c);
    gw_restore_counts[GW_RS_ABORT_UNKNOWN] += (uint32_t)__builtin_popcount(s_abort_requested);
    s_abort_requested = s_restore_buffers = 0;
  }
  c->h.Init.Mode = enable_normal ? FDCAN_MODE_NORMAL : FDCAN_MODE_BUS_MONITORING;
  c->h.Init.AutoRetransmission = enable_normal ? ENABLE : DISABLE;
  if (HAL_FDCAN_Init(&c->h) != HAL_OK ||
      HAL_FDCAN_ConfigGlobalFilter(&c->h, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                   FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK ||
      HAL_FDCAN_ActivateNotification(&c->h, can_rx_it_mask(c->port, enable_normal), 0) != HAL_OK ||
      HAL_FDCAN_Start(&c->h) != HAL_OK)
  {
    SET_BIT(c->h.Instance->CCCR, FDCAN_CCCR_INIT); /* keep hardware halted; next call will retry */
    return -1;
  }
  uint32_t psr = c->h.Instance->PSR;
  c->passive = (psr & FDCAN_PSR_EP) ? 1U : 0U;
  c->bus_off = (psr & FDCAN_PSR_BO) ? 1U : 0U;
  c->bus_off_armed = 0U;
  c->monitoring = want_mon;
  return 0;
}

int GwCan_SetCarTxMode(gw_can_t *c, uint8_t enable_normal)
{
  if (!GW_IS_CAR_PORT(c->port)) return -1;
  uint8_t want_mon = (uint8_t)(enable_normal ? 0U : 1U);
  uint8_t hw_mon = (c->h.Instance->CCCR & FDCAN_CCCR_MON) ? 1U : 0U;
  uint8_t hw_running = (c->h.Instance->CCCR & FDCAN_CCCR_INIT) ? 0U : 1U;
  if (c->monitoring == want_mon && hw_mon == want_mon && hw_running) return 0;
  /* Both FDCANs share this line: keep the ISR off the RX FIFO, the SPSC ring producer side and the
   * message RAM while this port is stopped and re-initialised; restore the caller's enable state. */
  uint32_t irq_on = NVIC_GetEnableIRQ(TIM16_FDCAN_IT0_IRQn);
  NVIC_DisableIRQ(TIM16_FDCAN_IT0_IRQn);
  int rc = reinit_car_port(c, enable_normal, want_mon, hw_running);
  if (irq_on) NVIC_EnableIRQ(TIM16_FDCAN_IT0_IRQn);
  return rc;
}

static int tx_possible(const gw_can_t *c, uint8_t mode)
{
  return !c->monitoring && !c->bus_off && GwTxGate_Allowed(GW_PHASE, mode, c->port);
}

static int transmit_frame(gw_can_t *c, const gw_can_frame_t *f, uint8_t mode, uint32_t rx_us, uint8_t has_rx_us)
{
  if (!tx_possible(c, mode) || f->dlc == 0U || f->dlc > 8U || (f->flags & (GW_FRAME_FLAG_EXT | GW_FRAME_FLAG_RTR)))
    return -1;
  FDCAN_TxHeaderTypeDef hdr = {0};
  hdr.Identifier = f->id & 0x7FFU;
  hdr.IdType = FDCAN_STANDARD_ID;
  hdr.TxFrameType = FDCAN_DATA_FRAME;
  hdr.DataLength = f->dlc; /* classic CAN: DLC 1..8 == byte count */
  hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  hdr.BitRateSwitch = FDCAN_BRS_OFF;
  hdr.FDFormat = FDCAN_CLASSIC_CAN;
  int restore = (c->port == GW_PORT_CAN1) && GwT2can_IsRestoreFrame(f);
  uint8_t slot = 0U;
  if (c->port == GW_PORT_C3 && (f->flags & GW_FRAME_FLAG_TX))
  {
    hdr.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;
    hdr.MessageMarker = f->data[5] >> 7;
  }
  if (GW_IS_CAR_PORT(c->port) && f->id == GW_FEAT_ID_SERVICE_REQ)
  {
    hdr.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;
    hdr.MessageMarker = f->service_marker;
  }
  if (restore)
  {
    slot = (uint8_t)(s_restore_lat_seq++ & (RESTORE_LAT_SLOTS - 1U));
    hdr.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;
    hdr.MessageMarker = slot;
    s_restore_lat_rx_us[slot] = rx_us;
    s_restore_lat_valid[slot] = has_rx_us;
  }
  read_abort_results(c);
  if (HAL_FDCAN_AddMessageToTxFifoQ(&c->h, &hdr, (uint8_t *)f->data) != HAL_OK)
  {
    if (restore) s_restore_lat_valid[slot] = 0U;
    return -1;
  }
  uint32_t buffer = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&c->h);
  c->tx_id[__builtin_ctz(buffer)] = f->id;
  if (f->tlssc_overlay) c->tlssc_slots |= (uint8_t)buffer;
  else c->tlssc_slots &= (uint8_t)~buffer;
  if (c->port == GW_PORT_CAN1)
  {
    if (s_abort_requested & buffer)
    {
      gw_restore_counts[GW_RS_ABORT_UNKNOWN]++;
      s_abort_requested &= ~buffer;
    }
    s_restore_buffers &= ~buffer;
    if (restore) s_restore_buffers |= buffer;
  }
  if (restore) gw_restore_counts[GW_RS_HW_SUBMIT]++;
  c->tx++;
  return 0;
}

int GwCan_Transmit(gw_can_t *c, const gw_can_frame_t *f, uint8_t mode)
{
  return transmit_frame(c, f, mode, 0U, 0U);
}

int GwCan_TransmitTimed(gw_can_t *c, const gw_can_frame_t *f, uint8_t mode, uint32_t rx_us)
{
  return transmit_frame(c, f, mode, rx_us, 1U);
}

uint32_t GwCan_TxFree(gw_can_t *c, uint8_t mode)
{
  return tx_possible(c, mode) ? HAL_FDCAN_GetTxFifoFreeLevel(&c->h) : 0U;
}

uint32_t GwCan_ServiceTxQueue(gw_can_t *c, gw_ring_t *q, gw_tx_watch_t *w, uint8_t mode, uint32_t now_ms,
                              uint32_t now_us, uint32_t stall_ms, uint32_t max_age_us)
{
  gw_can_frame_t f;
  uint32_t drops = 0U;
  if (!tx_possible(c, mode))
  {
    while (GwRing_Pop(q, &f) == 0)
      if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[GW_RS_BLOCKED]++;
    (void)GwCan_TxAbort(c);
    w->prev_pending = 0U;
    w->last_progress_ms = now_ms;
    return 0U;
  }
  uint32_t pending = GwCan_TxPending(c);
  if (pending == 0U || pending != w->prev_pending)
  {
    w->last_progress_ms = now_ms;
  }
  else if ((uint32_t)(now_ms - w->last_progress_ms) >= stall_ms)
  {
    /* Bus not acknowledging: abort stalled hardware requests AND flush queued stale frames. */
    drops += GwCan_TxAbort(c);
    while (GwRing_Pop(q, &f) == 0)
    {
      if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[GW_RS_EXPIRED]++;
      drops++;
    }
    w->last_progress_ms = now_ms;
  }
  uint32_t free_slots = GwCan_TxFree(c, mode);
  while (free_slots && GwRing_Pop(q, &f) == 0)
  {
    int32_t age = (int32_t)(now_us - f.ts_us);
    if (age > (int32_t)max_age_us)
    {
      if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[GW_RS_EXPIRED]++;
      drops++;
      continue;
    }
    uint32_t age_us = age > 0 ? (uint32_t)age : 0U;
    if (transmit_frame(c, &f, mode, GwBoard_Micros() - age_us, 1U) != 0)
    {
      if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[GW_RS_BLOCKED]++;
      drops++;
    }
    else free_slots--;
  }
  w->prev_pending = GwCan_TxPending(c);
  return drops;
}

uint32_t GwCan_TxPending(const gw_can_t *c)
{
  return c->monitoring ? 0U : (c->h.Instance->TXBRP & 0x7U);
}

uint32_t GwCan_TxAbort(gw_can_t *c)
{
  return GwCan_TxAbortMask(c, 0x7U);
}

uint32_t GwCan_TxAbortMask(gw_can_t *c, uint32_t mask)
{
  read_abort_results(c);
  if (c->monitoring) return 0U;
  uint32_t pending = c->h.Instance->TXBRP & mask & 0x7U;
  if (pending && HAL_FDCAN_AbortTxRequest(&c->h, pending) == HAL_OK && c->port == GW_PORT_CAN1)
  {
    uint32_t requested = pending & s_restore_buffers & ~s_abort_requested;
    gw_restore_counts[GW_RS_ABORT_REQUESTED] += (uint32_t)__builtin_popcount(requested);
    s_abort_requested |= requested;
  }
  return (pending & 1U) + ((pending >> 1) & 1U) + ((pending >> 2) & 1U);
}

void HAL_FDCAN_TxEventFifoCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t its)
{
  gw_can_t *c = (gw_can_t *)hfdcan;
  (void)its;
  if (!GW_IS_CAR_PORT(c->port)) return;
  uint32_t done_us = GwBoard_Micros();
  FDCAN_TxEventFifoTypeDef event;
  while ((c->h.Instance->TXEFS & FDCAN_TXEFS_EFFL) && HAL_FDCAN_GetTxEvent(&c->h, &event) == HAL_OK)
    if (event.Identifier == GW_FEAT_ID_SERVICE_REQ) c->service_tx.confirmed = (uint8_t)event.MessageMarker;
    else if (c->port == GW_PORT_CAN1 && event.Identifier == GW_T2CAN_DAS_CONFIG_ID)
    {
      gw_restore_counts[GW_RS_HW_DONE]++;
      uint8_t slot = (uint8_t)(event.MessageMarker & (RESTORE_LAT_SLOTS - 1U));
      if (s_restore_lat_valid[slot])
      {
        s_restore_lat_valid[slot] = 0U;
        uint32_t lat_us = done_us - s_restore_lat_rx_us[slot];
        gw_restore_counts[GW_RS_LAT_LAST_US] = lat_us;
        if (lat_us > gw_restore_counts[GW_RS_LAT_MAX_US]) gw_restore_counts[GW_RS_LAT_MAX_US] = lat_us;
      }
    }
}

void GwCan_Service(gw_can_t *c, uint32_t now_ms)
{
  read_abort_results(c);
  if (c->bus_off && !c->bus_off_armed)
  {
    c->bus_off_ms = now_ms;
    c->bus_off_armed = 1U;
  }
  if (c->bus_off && c->bus_off_armed && (uint32_t)(now_ms - c->bus_off_ms) >= 100U)
  {
    if (c->h.Instance->PSR & FDCAN_PSR_BO)
      CLEAR_BIT(c->h.Instance->CCCR, FDCAN_CCCR_INIT); /* recover real bus-off only; never restart a halted switch */
    c->bus_off_armed = 0U;
    c->bus_off = 0U;
  }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t its)
{
  gw_can_t *c = (gw_can_t *)hfdcan;
  if (its & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) c->hw_lost++;
  FDCAN_RxHeaderTypeDef hdr;
  gw_can_frame_t f;
  uint8_t raw[64];
  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
  {
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &hdr, raw) != HAL_OK) break;
    /* Every field is written below (no per-frame memset); data bytes beyond the DLC are zero. */
    f.ts_us = GwBoard_Micros();
    f.id = hdr.Identifier;
    f.port = c->port;
    f.dlc = (uint8_t)(hdr.DataLength & 0x0FU);
    f.flags = (uint8_t)((hdr.IdType == FDCAN_EXTENDED_ID ? GW_FRAME_FLAG_EXT : 0U) |
                        (hdr.RxFrameType == FDCAN_REMOTE_FRAME ? GW_FRAME_FLAG_RTR : 0U));
    f.tlssc_overlay = 0U;
    f.service_marker = 0U;
    uint8_t copy_len = f.dlc <= 8U ? f.dlc : 8U;
    for (uint8_t i = 0; i < 8U; i++) f.data[i] = i < copy_len ? raw[i] : 0U;
    if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[GW_RS_RX]++;
    c->rx++;
    (void)GwRing_Push(c->ring, &f); /* overflow counted in ring->drops */
  }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t its)
{
  gw_can_t *c = (gw_can_t *)hfdcan;
  uint32_t psr = hfdcan->Instance->PSR;
#if GW_MCU_ROLE == 2
  if (c->port == GW_PORT_CAN1)
  {
    uint32_t events = its & (FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_BUS_OFF);
    if ((events & FDCAN_IT_ERROR_PASSIVE && psr & FDCAN_PSR_EP && !c->first_error[0].valid) ||
        (events & FDCAN_IT_BUS_OFF && psr & FDCAN_PSR_BO && !c->first_error[1].valid))
    {
      uint32_t ecr = hfdcan->Instance->ECR, pending = hfdcan->Instance->TXBRP & 7U;
      uint8_t data[19];
      gw_put_u32(data, HAL_GetTick());
      gw_put_u32(data + 4, psr);
      gw_put_u32(data + 8, ecr);
      data[12] = (uint8_t)pending;
      for (unsigned i = 0; i < 3; i++)
      {
        /* G0 HAL uses 18 words per TX element. Read the hardware ID even if the ISR
         * preempted the submitter before it updated the software slot metadata. */
        volatile uint32_t *element = (volatile uint32_t *)hfdcan->msgRam.TxFIFOQSA + 18U * i;
        gw_put_u16(data + 13 + 2 * i, pending & (1U << i) ? (uint16_t)((*element >> 18) & 0x7FFU) : 0U);
      }
      for (unsigned i = 0; i < 2; i++)
      {
        uint32_t flag = i ? FDCAN_IT_BUS_OFF : FDCAN_IT_ERROR_PASSIVE;
        uint32_t state = i ? FDCAN_PSR_BO : FDCAN_PSR_EP;
        if ((events & flag) && (psr & state) && !c->first_error[i].valid)
        {
          memcpy(c->first_error[i].data, data, sizeof(data));
          __DMB();
          c->first_error[i].valid = 1U;
        }
      }
    }
  }
#else
  (void)its;
#endif
  c->passive = (psr & FDCAN_PSR_EP) ? 1U : 0U;
  if (psr & FDCAN_PSR_BO) { c->bus_off = 1U; c->bus_off_events++; }
}

void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *hfdcan)
{
  gw_can_t *c = (gw_can_t *)hfdcan;
  uint32_t err = hfdcan->ErrorCode;
  hfdcan->ErrorCode = HAL_FDCAN_ERROR_NONE;
  /* Same-ID collision on a car bus: cancel pending TX before the next SOF so hardware never
   * retries in lockstep with the native sender. Normal arbitration loss does not set PEA. */
  if (GW_IS_CAR_PORT(c->port) && !c->monitoring && (err & FDCAN_IT_ARB_PROTOCOL_ERROR))
  {
    uint32_t pending = hfdcan->Instance->TXBRP & 0x7U;
    if (pending) hfdcan->Instance->TXBCR = pending;
  }
}

void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef *h)
{
  GPIO_InitTypeDef gpio = {0};
  RCC_PeriphCLKInitTypeDef clk = {0};
  clk.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
  clk.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&clk) != HAL_OK) Error_Handler();
  __HAL_RCC_FDCAN_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  if (h->Instance == FDCAN1) { gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9; gpio.Alternate = GPIO_AF3_FDCAN1; } /* PB8 RX, PB9 TX */
  else { gpio.Pin = GPIO_PIN_5 | GPIO_PIN_6; gpio.Alternate = GPIO_AF3_FDCAN2; }                       /* PB5 RX, PB6 TX */
  HAL_GPIO_Init(GPIOB, &gpio);
  HAL_NVIC_SetPriority(TIM16_FDCAN_IT0_IRQn, GW_IRQ_PRIO_FDCAN, 0);
  HAL_NVIC_EnableIRQ(TIM16_FDCAN_IT0_IRQn);
}

/* Shared line: skip the HAL dispatcher for the instance that has nothing pending and enabled. */
void TIM16_FDCAN_IT0_IRQHandler(void)
{
  for (unsigned i = 0; i < 2U; i++)
  {
    gw_can_t *c = s_can[i];
    if (c && (c->h.Instance->IR & c->h.Instance->IE)) HAL_FDCAN_IRQHandler(&c->h);
  }
}
