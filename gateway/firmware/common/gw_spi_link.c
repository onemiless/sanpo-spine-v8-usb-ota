#include "gw_spi_link.h"

uint8_t g_spi_tx[GW_SPI_XFER_SIZE];
uint8_t g_spi_rx[GW_SPI_XFER_SIZE];

static SPI_HandleTypeDef s_spi;
static DMA_HandleTypeDef s_dma_rx, s_dma_tx;
static uint8_t s_master;
static volatile uint8_t s_busy, s_done, s_rx_ready, s_resync;
static uint32_t s_start_ms, s_stuck_polls;
static gw_spi_slave_t *s_slave;

#define NSS_HIGH() ((GPIOA->IDR & GPIO_PIN_4) != 0U)

void HAL_SPI_MspInit(SPI_HandleTypeDef *h)
{
  GPIO_InitTypeDef gpio = {0};
  (void)h;
  __HAL_RCC_SPI1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();
  gpio.Pin = s_master ? (GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7) : (GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7);
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = s_master ? GPIO_NOPULL : GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = GPIO_AF0_SPI1;
  HAL_GPIO_Init(GPIOA, &gpio);
  if (s_master)
  {
    GPIOA->BSRR = GPIO_PIN_4; /* CS idle high */
    gpio.Pin = GPIO_PIN_4;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Alternate = 0;
    HAL_GPIO_Init(GPIOA, &gpio);
  }

  s_dma_rx.Instance = DMA1_Channel1;
  s_dma_rx.Init.Request = DMA_REQUEST_SPI1_RX;
  s_dma_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  s_dma_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  s_dma_rx.Init.MemInc = DMA_MINC_ENABLE;
  s_dma_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  s_dma_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  s_dma_rx.Init.Mode = DMA_NORMAL;
  s_dma_rx.Init.Priority = DMA_PRIORITY_HIGH;
  if (HAL_DMA_Init(&s_dma_rx) != HAL_OK) Error_Handler();
  __HAL_LINKDMA(&s_spi, hdmarx, s_dma_rx);
  s_dma_tx.Instance = DMA1_Channel2;
  s_dma_tx.Init = s_dma_rx.Init;
  s_dma_tx.Init.Request = DMA_REQUEST_SPI1_TX;
  s_dma_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  if (HAL_DMA_Init(&s_dma_tx) != HAL_OK) Error_Handler();
  __HAL_LINKDMA(&s_spi, hdmatx, s_dma_tx);

  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, GW_IRQ_PRIO_SPI, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  HAL_NVIC_SetPriority(DMA1_Channel2_3_IRQn, GW_IRQ_PRIO_SPI, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);
  HAL_NVIC_SetPriority(SPI1_IRQn, GW_IRQ_PRIO_SPI, 0);
  HAL_NVIC_EnableIRQ(SPI1_IRQn);
}

void GwSpiLink_Init(uint8_t master)
{
  s_master = master;
  s_spi.Instance = SPI1;
  s_spi.Init.Mode = master ? SPI_MODE_MASTER : SPI_MODE_SLAVE;
  s_spi.Init.Direction = SPI_DIRECTION_2LINES;
  s_spi.Init.DataSize = SPI_DATASIZE_8BIT;
  s_spi.Init.CLKPolarity = SPI_POLARITY_LOW;
  s_spi.Init.CLKPhase = SPI_PHASE_1EDGE;
  s_spi.Init.NSS = master ? SPI_NSS_SOFT : SPI_NSS_HARD_INPUT;
  s_spi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8; /* 7.5 MHz: 256 B in ~275 us */
  s_spi.Init.FirstBit = SPI_FIRSTBIT_MSB;
  s_spi.Init.TIMode = SPI_TIMODE_DISABLE;
  s_spi.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  s_spi.Init.CRCPolynomial = 7;
  s_spi.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  s_spi.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&s_spi) != HAL_OK) Error_Handler();
}

/* Register-level abort for both roles (no HAL_SPI_Abort BSY/FTLVL wait, which can last 100 ms):
 * stop both DMA channels, then RCC force-reset flushes SPI1 FIFOs and shifter immediately.
 * The next GwSpiLink_Init() runs MspInit again, which re-enables the three IRQs. */
static void spi_hw_reset(void)
{
  HAL_NVIC_DisableIRQ(DMA1_Channel1_IRQn);
  HAL_NVIC_DisableIRQ(DMA1_Channel2_3_IRQn);
  HAL_NVIC_DisableIRQ(SPI1_IRQn);
  (void)HAL_DMA_Abort(&s_dma_rx);
  (void)HAL_DMA_Abort(&s_dma_tx);
  CLEAR_BIT(s_dma_rx.Instance->CCR, DMA_CCR_EN); /* HAL_DMA_Abort skips channels it does not see BUSY */
  CLEAR_BIT(s_dma_tx.Instance->CCR, DMA_CCR_EN);
  __HAL_RCC_SPI1_FORCE_RESET();
  __HAL_RCC_SPI1_RELEASE_RESET();
  s_spi.State = HAL_SPI_STATE_RESET;
}

static void master_reset(void)
{
  spi_hw_reset();
  GwSpiLink_Init(1U);
}

int GwSpiLink_MasterStart(void)
{
  if (s_busy) return -1;
  s_busy = 1U;
  s_done = 0U;
  s_start_ms = HAL_GetTick();
  GPIOA->BRR = GPIO_PIN_4; /* CS low for the whole 256-byte frame */
  if (HAL_SPI_TransmitReceive_DMA(&s_spi, g_spi_tx, g_spi_rx, GW_SPI_XFER_SIZE) != HAL_OK)
  {
    GPIOA->BSRR = GPIO_PIN_4;
    master_reset();
    s_busy = 0U;
    return -1;
  }
  return 0;
}

int GwSpiLink_MasterDone(uint32_t now_ms)
{
  /* Completion can interrupt this poll. Check busy first so completion is seen here or on the next poll. */
  if (s_busy && (uint32_t)(now_ms - s_start_ms) < 5U) return 0;
  if (s_done) { s_done = 0U; return 1; }
  GPIOA->BSRR = GPIO_PIN_4;
  master_reset();
  s_busy = 0U;
  return -1;
}

static void slave_arm(void)
{
  if (HAL_SPI_TransmitReceive_DMA(&s_spi, g_spi_tx, g_spi_rx, GW_SPI_XFER_SIZE) != HAL_OK) s_resync = 1U;
}

void GwSpiLink_SlaveStart(gw_spi_slave_t *slave)
{
  s_slave = slave;
  s_rx_ready = 0U;
  s_resync = 0U;
  s_stuck_polls = 0U;
  GwSpiSlave_Build(slave, g_spi_tx, GwBoard_Micros());
  slave_arm();
}

static void slave_reset_and_arm(uint32_t now_us)
{
  spi_hw_reset();
  s_rx_ready = 0U;
  s_resync = 0U;
  s_stuck_polls = 0U;
  GwSpiLink_Init(0U);
  GwSpiSlave_Build(s_slave, g_spi_tx, now_us);
  slave_arm();
}

int GwSpiLink_SlaveHealthy(void) { return !s_resync; }

void GwSpiLink_SlaveService(void)
{
  /* Wait until CS is idle high before processing/re-arming: avoids both the
   * master-CS-release race at DMA TC and any ISR/superloop race on s_slave. */
  if (!NSS_HIGH())
  {
    s_stuck_polls = 0U;
    return;
  }
  if (s_resync)
  {
    GwSpiSlave_TransportError(s_slave);
    slave_reset_and_arm(GwBoard_Micros());
    return;
  }

  if (s_rx_ready)
  {
    s_rx_ready = 0U;
    s_stuck_polls = 0U;
    uint32_t now = GwBoard_Micros();
    uint32_t prev_err = s_slave->rx_err;
    GwSpiSlave_Receive(s_slave, g_spi_rx, now);
    if (s_slave->rx_err != prev_err)
    {
      slave_reset_and_arm(now); /* magic/CRC error: flush SPI FIFOs while CS is high */
      return;
    }
    GwSpiSlave_Build(s_slave, g_spi_tx, now);
    slave_arm();
    return;
  }

  /* A transfer that started mid-frame leaves DMA partially filled while NSS is idle. */
  uint32_t left = __HAL_DMA_GET_COUNTER(&s_dma_rx);
  if (left != 0U && left != GW_SPI_XFER_SIZE) s_stuck_polls++;
  else s_stuck_polls = 0U;
  if (s_stuck_polls < 1000U) return;
  GwSpiSlave_TransportError(s_slave);
  slave_reset_and_arm(GwBoard_Micros());
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *h)
{
  (void)h;
  if (s_master)
  {
    GPIOA->BSRR = GPIO_PIN_4;
    s_busy = 0U;
    s_done = 1U;
    return;
  }
  s_rx_ready = 1U;
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *h)
{
  (void)h;
  if (s_master) { GPIOA->BSRR = GPIO_PIN_4; s_busy = 0U; }
  else s_resync = 1U;
}

void DMA1_Channel1_IRQHandler(void) { HAL_DMA_IRQHandler(&s_dma_rx); }
void DMA1_Channel2_3_IRQHandler(void) { HAL_DMA_IRQHandler(&s_dma_tx); }
void SPI1_IRQHandler(void) { HAL_SPI_IRQHandler(&s_spi); }
