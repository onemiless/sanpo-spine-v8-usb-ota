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
  c->h.Init.AutoRetransmission = DISABLE;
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

int GwCan_Transmit(gw_can_t *c, const gw_can_frame_t *f, uint8_t mode)
{
  (void)f;
  if (!GwTxGate_Allowed(GW_PHASE, mode, c->port) || c->monitoring) return -1;
  return -1; /* Phase 1 contains no TX path at all. */
}

void GwCan_Service(gw_can_t *c, uint32_t now_ms)
{
  if (c->bus_off && !c->bus_off_ms) c->bus_off_ms = now_ms ? now_ms : 1U;
  if (c->bus_off && !c->monitoring && (uint32_t)(now_ms - c->bus_off_ms) >= 100U)
  {
    CLEAR_BIT(c->h.Instance->CCCR, FDCAN_CCCR_INIT); /* request bus-off recovery (128 x 11 recessive bits) */
    c->bus_off_ms = 0U;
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
