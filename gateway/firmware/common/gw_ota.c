#include "gw_ota.h"

#include "stm32g0xx_hal.h"

static volatile uint32_t s_reset_request __attribute__((section(".noinit.ota")));

uint8_t GwOta_BootloaderValid(void)
{
  uint32_t stack = *(const uint32_t *)GW_OTA_BOOTLOADER_ADDRESS;
  uint32_t reset = *(const uint32_t *)(GW_OTA_BOOTLOADER_ADDRESS + 4UL);
  return (uint8_t)(((stack & 0xFF000000UL) == 0x20000000UL) &&
                   ((reset & 0xFFFF0000UL) == GW_OTA_BOOTLOADER_ADDRESS));
}

static void dplus_hold_delay(void)
{
  for (uint32_t i = 0; i < 1000000U; i++) __NOP();
}

void GwOta_OnReset(void)
{
  /* ROM can branch to Reset_Handler with its own vectors and peripherals active. */
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  if ((SYSCFG->CFGR1 & SYSCFG_CFGR1_MEM_MODE) == SYSCFG_CFGR1_MEM_MODE_0 ||
      SCB->VTOR == GW_OTA_BOOTLOADER_ADDRESS)
  {
    s_reset_request = 0U;
    NVIC_SystemReset();
  }
  SCB->VTOR = FLASH_BASE;

  /* The board hub still sees D+ high when only the internal pull-up is off.
   * Hold D+ low across enumeration changes, including return from ROM DFU. */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  if (__HAL_RCC_USB_IS_CLK_ENABLED()) CLEAR_BIT(USB_DRD_FS->BCDR, USB_BCDR_DPPU);
  GPIOA->OTYPER |= GPIO_PIN_12;
  GPIOA->BRR = GPIO_PIN_12;
  MODIFY_REG(GPIOA->MODER, GPIO_MODER_MODE12, GPIO_MODER_MODE12_0);

  uint32_t request = s_reset_request;
  s_reset_request = 0U;
  if (request != GW_OTA_RESET_REQUEST || !(RCC->CSR & RCC_CSR_SFTRSTF))
  {
    /* Normal boot: D+ stays low; GwOta_ReleaseUsbDplus() finishes the hold after the CAN
     * controllers are already listening, so CAN cold boot stays well under 150 ms. */
    return;
  }

  /* OTA boot: same hold as V83 (at 16 MHz HSI), then enter ROM before any peripheral setup. */
  dplus_hold_delay();
  MODIFY_REG(GPIOA->MODER, GPIO_MODER_MODE12, GPIO_MODER_MODE12);
  GPIOA->OTYPER &= ~GPIO_PIN_12;
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_SYSCFG_REMAPMEMORY_SYSTEMFLASH();
  SCB->VTOR = GW_OTA_BOOTLOADER_ADDRESS;
  uint32_t stack = *(const uint32_t *)GW_OTA_BOOTLOADER_ADDRESS;
  uint32_t entry = *(const uint32_t *)(GW_OTA_BOOTLOADER_ADDRESS + 4UL);
  __DSB();
  __ISB();
  __asm volatile ("msr msp, %0\n bx %1" :: "r"(stack), "r"(entry) : "memory");
  __builtin_unreachable();
}

int GwOta_ReleaseUsbDplus(uint32_t start_ms, uint32_t now_ms)
{
  /* Hold D+ low for 200 ms (matching V83's ~250 ms disconnect at 16 MHz HSI) so the onboard
   * USB hub reliably re-enumerates after ROM DFU leave. Polled from the superloop, so CAN rings
   * are drained during the hold instead of overflowing behind a busy-wait. */
  if ((uint32_t)(now_ms - start_ms) < 200U) return 0;
  MODIFY_REG(GPIOA->MODER, GPIO_MODER_MODE12, GPIO_MODER_MODE12); /* analog: USB PHY takes over */
  GPIOA->OTYPER &= ~GPIO_PIN_12;
  return 1;
}

void GwOta_EnterBootloader(void)
{
  __disable_irq();
  s_reset_request = GW_OTA_RESET_REQUEST;
  NVIC_SystemReset();
}
