#include "gw_board.h"

#include "usbd_desc.h"

static uint32_t s_reset_flags;
static volatile uint8_t s_ecc_fault;

/* Never park the gateway: a reset brings CAN back in bus monitoring within the cold-boot budget. */
void Error_Handler(void) { NVIC_SystemReset(); }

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
  __HAL_RCC_CRC_CLK_ENABLE(); /* GwCrc16 hardware path (gw_crc.c, GW_CRC16_HW) */

  /* LED1 = PA3, LED2 = PC5 (SANPO_USB_OTA/Core/Inc/main.h): keep Analog Hi-Z (OFF) until a fault. */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  MODIFY_REG(GPIOA->MODER, GPIO_MODER_MODE3, GPIO_MODER_MODE3);
  MODIFY_REG(GPIOC->MODER, GPIO_MODER_MODE5, GPIO_MODER_MODE5);
}

static void set_led_pin(GPIO_TypeDef *port, uint32_t pin_pos, uint8_t enable, uint8_t level)
{
  uint32_t shift = pin_pos * 2U;
  if (!enable)
  {
    /* Analog Hi-Z keeps the LED guaranteed off regardless of active-high or active-low wiring. */
    MODIFY_REG(port->MODER, 3UL << shift, 3UL << shift);
    return;
  }
  port->BSRR = level ? (1UL << pin_pos) : (1UL << (pin_pos + 16U));
  MODIFY_REG(port->MODER, 3UL << shift, 1UL << shift);
}

void GwBoard_LedService(uint32_t now_ms, uint8_t peer_seen, uint8_t mode, uint8_t fault)
{
  if (fault)
  {
    uint8_t lvl = (uint8_t)((now_ms / 100U) & 1U); /* 5 Hz fast blink on both LEDs */
    set_led_pin(GPIOA, 3U, 1U, lvl);
    set_led_pin(GPIOC, 5U, 1U, lvl);
    return;
  }
  uint8_t degraded = (now_ms >= 3000U) && (!peer_seen || mode == GW_MODE_SAFE_UNCONFIGURED);
  if (degraded)
  {
    uint8_t lvl = (uint8_t)((now_ms / 333U) & 1U); /* ~1.5 Hz slow blink on LED2 only */
    set_led_pin(GPIOA, 3U, 0U, 0U);
    set_led_pin(GPIOC, 5U, 1U, lvl);
    return;
  }
  /* Healthy (including C3 offroad / normal boot grace): both LEDs completely OFF. */
  set_led_pin(GPIOA, 3U, 0U, 0U);
  set_led_pin(GPIOC, 5U, 0U, 0U);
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
  NVIC_SystemReset();
}
void HardFault_Handler(void) { NVIC_SystemReset(); }
void SysTick_Handler(void) { HAL_IncTick(); }
