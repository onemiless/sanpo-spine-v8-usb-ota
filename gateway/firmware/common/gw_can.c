#include "gw_can.h"

#include "gw_config.h"
#include <string.h>

static gw_can_t *s_can[2];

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
  if (HAL_FDCAN_ActivateNotification(&c->h, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                                     FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE, 0) != HAL_OK) return -1;
  return HAL_FDCAN_Start(&c->h) == HAL_OK ? 0 : -1;
}

static int reinit_car_port(gw_can_t *c, uint8_t enable_normal, uint8_t want_mon, uint8_t hw_running)
{
  if (hw_running) HAL_FDCAN_RxFifo0Callback(&c->h, 0U); /* salvage queued RX before stop */
  (void)GwCan_TxAbort(c);
  c->monitoring = 1U; /* software TX refused immediately and stays refused on any HAL error */
  (void)HAL_FDCAN_Stop(&c->h);
  c->h.Init.Mode = enable_normal ? FDCAN_MODE_NORMAL : FDCAN_MODE_BUS_MONITORING;
  c->h.Init.AutoRetransmission = enable_normal ? ENABLE : DISABLE;
  if (HAL_FDCAN_Init(&c->h) != HAL_OK ||
      HAL_FDCAN_ConfigGlobalFilter(&c->h, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                   FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK ||
      HAL_FDCAN_ActivateNotification(&c->h, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                                     FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE, 0) != HAL_OK ||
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

int GwCan_Transmit(gw_can_t *c, const gw_can_frame_t *f, uint8_t mode)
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
  if (c->port == GW_PORT_C3 && (f->flags & GW_FRAME_FLAG_TX))
  {
    hdr.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;
    hdr.MessageMarker = f->data[5] >> 7;
  }
  if (HAL_FDCAN_AddMessageToTxFifoQ(&c->h, &hdr, (uint8_t *)f->data) != HAL_OK) return -1;
  c->tx++;
  return 0;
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
    while (GwRing_Pop(q, &f) == 0) {} /* TX no longer allowed: discard queue */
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
    while (GwRing_Pop(q, &f) == 0) drops++;
    w->last_progress_ms = now_ms;
  }
  uint32_t free_slots = GwCan_TxFree(c, mode);
  while (free_slots && GwRing_Pop(q, &f) == 0)
  {
    if ((int32_t)(now_us - f.ts_us) > (int32_t)max_age_us) { drops++; continue; }
    if (GwCan_Transmit(c, &f, mode) != 0) drops++;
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
  if (c->monitoring) return 0U;
  uint32_t pending = c->h.Instance->TXBRP & 0x7U;
  if (pending) (void)HAL_FDCAN_AbortTxRequest(&c->h, pending);
  return (pending & 1U) + ((pending >> 1) & 1U) + ((pending >> 2) & 1U);
}

void GwCan_Service(gw_can_t *c, uint32_t now_ms)
{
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
    f.reserved = 0U;
    uint8_t copy_len = f.dlc <= 8U ? f.dlc : 8U;
    for (uint8_t i = 0; i < 8U; i++) f.data[i] = i < copy_len ? raw[i] : 0U;
    c->rx++;
    (void)GwRing_Push(c->ring, &f); /* overflow counted in ring->drops */
  }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t its)
{
  gw_can_t *c = (gw_can_t *)hfdcan;
  (void)its;
  uint32_t psr = hfdcan->Instance->PSR;
  c->passive = (psr & FDCAN_PSR_EP) ? 1U : 0U;
  if (psr & FDCAN_PSR_BO) { c->bus_off = 1U; c->bus_off_events++; }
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
