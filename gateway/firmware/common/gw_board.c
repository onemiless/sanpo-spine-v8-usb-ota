#include "gw_board.h"

#include "usbd_desc.h"

static uint32_t s_reset_flags;
static volatile uint8_t s_ecc_fault;

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}

/* Matches SANPO_USB_OTA/Core/Src/main.c SystemClock_Config(): SYSCLK = PLLR = 60 MHz,
 * FDCAN kernel = PLLQ = 60 MHz, USB = HSI48 trimmed by CRS from USB SOF. */
static void SystemClock_Config(void)
{
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clk = {0};
  RCC_CRSInitTypeDef crs = {0};

  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE | RCC_OSCILLATORTYPE_HSI48;
  osc.HSEState = RCC_HSE_ON;
  osc.HSI48State = RCC_HSI48_ON;
  osc.PLL.PLLState = RCC_PLL_ON;
  osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLM = RCC_PLLM_DIV1;
  osc.PLL.PLLN = 15;
  osc.PLL.PLLP = RCC_PLLP_DIV2;
  osc.PLL.PLLQ = RCC_PLLQ_DIV2;
  osc.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

  clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
  clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) Error_Handler();

  __HAL_RCC_CRS_CLK_ENABLE();
  crs.Prescaler = RCC_CRS_SYNC_DIV1;
  crs.Source = RCC_CRS_SYNC_SOURCE_USB;
  crs.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
  crs.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000, 1000);
  crs.ErrorLimitValue = 34;
  crs.HSI48CalibrationValue = 32;
  HAL_RCCEx_CRSConfig(&crs);
}

void HAL_MspInit(void)
{
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_RCC_PWR_CLK_ENABLE();
}

void GwBoard_Init(void)
{
  s_reset_flags = RCC->CSR;
  __HAL_RCC_CLEAR_RESET_FLAGS();
  HAL_Init();
  SystemClock_Config();
  __HAL_RCC_TIM2_CLK_ENABLE();
  TIM2->PSC = (HAL_RCC_GetPCLK1Freq() / 1000000U) - 1U;
  TIM2->ARR = 0xFFFFFFFFUL;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->CR1 = TIM_CR1_CEN;

  /* LED1 = PA3, LED2 = PC5 (SANPO_USB_OTA/Core/Inc/main.h), push-pull, start off. */
  GPIO_InitTypeDef gpio = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  GPIOA->BRR = GPIO_PIN_3;
  GPIOC->BRR = GPIO_PIN_5;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Pin = GPIO_PIN_3;
  HAL_GPIO_Init(GPIOA, &gpio);
  gpio.Pin = GPIO_PIN_5;
  HAL_GPIO_Init(GPIOC, &gpio);
}

static uint32_t s_activity_ms;

void GwBoard_LedActivity(uint32_t now_ms)
{
  if ((uint32_t)(now_ms - s_activity_ms) >= 200U) s_activity_ms = now_ms; /* visible pulses, not a blur */
}

void GwBoard_LedService(uint32_t now_ms, uint8_t peer_seen, uint8_t mode, uint8_t fault)
{
  uint32_t period = mode == GW_MODE_FORWARD_ACTIVE ? 500U : 2000U;
  uint8_t led1 = (uint8_t)((now_ms % period) < period / 2U);
  if ((uint32_t)(now_ms - s_activity_ms) < 30U) led1 ^= 1U;
  uint8_t led2 = fault ? (uint8_t)((now_ms / 100U) & 1U) : (peer_seen ? 1U : (uint8_t)((now_ms / 500U) & 1U));
  GPIOA->BSRR = led1 ? GPIO_PIN_3 : (uint32_t)GPIO_PIN_3 << 16;
  GPIOC->BSRR = led2 ? GPIO_PIN_5 : (uint32_t)GPIO_PIN_5 << 16;
}

uint32_t GwBoard_Micros(void) { return TIM2->CNT; }
uint32_t GwBoard_ResetFlags(void) { return s_reset_flags; }
void GwBoard_ClearEccFault(void) { s_ecc_fault = 0U; }
uint8_t GwBoard_HadEccFault(void) { return s_ecc_fault; }

void GwBoard_Serial(char out[13])
{
  GwSerial_Format(*(const uint32_t *)DEVICE_ID1, *(const uint32_t *)DEVICE_ID2, *(const uint32_t *)DEVICE_ID3, out);
}

void NMI_Handler(void)
{
  /* Handle Flash double-ECC errors (AN4894) so a power-loss torn config slot does not
   * hang boot; GwFlashStore_Load() sees stm32_read() fail and falls back to the intact slot. */
  uint8_t handled = 0U;
  if (FLASH->ECCR & FLASH_ECCR_ECCD)
  {
    FLASH->ECCR |= FLASH_ECCR_ECCD;
    s_ecc_fault = 1U;
    handled = 1U;
  }
#ifdef FLASH_ECC2R_ECCD
  if (FLASH->ECC2R & FLASH_ECC2R_ECCD)
  {
    FLASH->ECC2R |= FLASH_ECC2R_ECCD;
    s_ecc_fault = 1U;
    handled = 1U;
  }
#endif
  if (handled) return;
  while (1) {}
}
void HardFault_Handler(void) { while (1) {} }
void SysTick_Handler(void) { HAL_IncTick(); }
