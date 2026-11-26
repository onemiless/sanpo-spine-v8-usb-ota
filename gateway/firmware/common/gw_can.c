#include "gw_can.h"

#include "gw_config.h"
#include <string.h>

static gw_can_t *s_can[2];

int GwCan_Init(gw_can_t *c, FDCAN_GlobalTypeDef *instance, uint8_t port, uint8_t monitoring, gw_ring_t *ring)
{
  if (GW_IS_CAR_PORT(port) && !monitoring) return -1; /* car side is listen-only, no exceptions */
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

static int tx_possible(const gw_can_t *c, uint8_t mode)
{
  return c->port == GW_PORT_C3 && !c->monitoring && !c->bus_off && GwTxGate_Allowed(GW_PHASE, mode, c->port);
}

int GwCan_Transmit(gw_can_t *c, const gw_can_frame_t *f, uint8_t mode)
{
  if (!tx_possible(c, mode) || f->dlc == 0U || f->dlc > 8U || (f->flags & (GW_FRAME_FLAG_EXT | GW_FRAME_FLAG_RTR)))
    return -1;
#if GW_MCU_ROLE == 1
  FDCAN_TxHeaderTypeDef hdr = {0};
  hdr.Identifier = f->id & 0x7FFU;
  hdr.IdType = FDCAN_STANDARD_ID;
  hdr.TxFrameType = FDCAN_DATA_FRAME;
  hdr.DataLength = f->dlc; /* classic CAN: DLC 1..8 == byte count */
  hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  hdr.BitRateSwitch = FDCAN_BRS_OFF;
  hdr.FDFormat = FDCAN_CLASSIC_CAN;
  hdr.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  if (HAL_FDCAN_AddMessageToTxFifoQ(&c->h, &hdr, (uint8_t *)f->data) != HAL_OK) return -1;
  c->tx++;
  return 0;
#else
  return -1; /* MCU2 owns car ports only: no TX path is compiled in. */
#endif
}

uint32_t GwCan_TxFree(gw_can_t *c)
{
#if GW_MCU_ROLE == 1
  if (c->port == GW_PORT_C3 && !c->monitoring && !c->bus_off) return HAL_FDCAN_GetTxFifoFreeLevel(&c->h);
#else
  (void)c;
#endif
  return 0U;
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
    CLEAR_BIT(c->h.Instance->CCCR, FDCAN_CCCR_INIT); /* request bus-off recovery (128 x 11 recessive bits) */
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
    memset(&f, 0, sizeof(f));
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &hdr, raw) != HAL_OK) break;
    f.ts_us = GwBoard_Micros();
    f.id = hdr.Identifier;
    f.port = c->port;
    f.dlc = (uint8_t)(hdr.DataLength & 0x0FU);
    uint8_t copy_len = f.dlc <= 8U ? f.dlc : 8U;
    memcpy(f.data, raw, copy_len);
    f.flags = (uint8_t)((hdr.IdType == FDCAN_EXTENDED_ID ? GW_FRAME_FLAG_EXT : 0U) |
                        (hdr.RxFrameType == FDCAN_REMOTE_FRAME ? GW_FRAME_FLAG_RTR : 0U));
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

void TIM16_FDCAN_IT0_IRQHandler(void)
{
  if (s_can[0]) HAL_FDCAN_IRQHandler(&s_can[0]->h);
  if (s_can[1]) HAL_FDCAN_IRQHandler(&s_can[1]->h);
}
