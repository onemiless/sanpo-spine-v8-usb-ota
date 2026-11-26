#include "customer_ota.h"

#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <string.h>

#define CUSTOMER_OTA_DELAY_MS 100U
#ifndef CUSTOMER_OTA_BOOTLOADER_ADDRESS
#define CUSTOMER_OTA_BOOTLOADER_ADDRESS 0x1FFF0000UL
#endif

#define OTA_RESET_REQUEST 0x4F544131UL
static volatile uint32_t s_reset_request __attribute__((section(".noinit.ota")));
static volatile uint8_t s_ota_pending;
static volatile uint32_t s_ota_ms;

static uint8_t CustomerOta_BootloaderValid(void)
{
  uint32_t stack = *(const uint32_t *)CUSTOMER_OTA_BOOTLOADER_ADDRESS;
  uint32_t reset = *(const uint32_t *)(CUSTOMER_OTA_BOOTLOADER_ADDRESS + 4UL);
  return (uint8_t)(((stack & 0xFF000000UL) == 0x20000000UL) &&
    ((reset & 0xFFFF0000UL) == CUSTOMER_OTA_BOOTLOADER_ADDRESS));
}

void CustomerOta_Init(void)
{
  s_ota_pending = 0U;
  s_ota_ms = 0U;
}

uint8_t CustomerOta_Receive(const uint8_t *data, uint32_t length)
{
  static const uint8_t command[] = "AT+OTA\r\n";
  static uint8_t acknowledgement[] = "OTA\r\n";

  if ((data == NULL) || (length != (sizeof(command) - 1U)) ||
      (memcmp(data, command, sizeof(command) - 1U) != 0) ||
      !CustomerOta_BootloaderValid()) return 0U;
  if (s_ota_pending == 0U)
  {
    if (CDC_Transmit_FS(acknowledgement, sizeof(acknowledgement) - 1U) != USBD_OK) return 1U;
    s_ota_ms = HAL_GetTick();
    s_ota_pending = 1U;
  }
  return 1U;
}

void CustomerOta_OnReset(void)
{
  /* ROM can branch to Reset_Handler with its own vectors and peripherals active. */
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  if ((SYSCFG->CFGR1 & SYSCFG_CFGR1_MEM_MODE) == SYSCFG_CFGR1_MEM_MODE_0 ||
      SCB->VTOR == CUSTOMER_OTA_BOOTLOADER_ADDRESS)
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
  /* Reset hook runs before HAL tick initialization. */
  for (uint32_t i = 0; i < 1000000U; i++) __NOP();
  MODIFY_REG(GPIOA->MODER, GPIO_MODER_MODE12, GPIO_MODER_MODE12);
  GPIOA->OTYPER &= ~GPIO_PIN_12;

  uint32_t request = s_reset_request;
  s_reset_request = 0U;
  if (request != OTA_RESET_REQUEST || !(RCC->CSR & RCC_CSR_SFTRSTF)) return;

  /* Enter ROM before the scheduler selects PSP or configures USB and interrupts. */
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_SYSCFG_REMAPMEMORY_SYSTEMFLASH();
  SCB->VTOR = CUSTOMER_OTA_BOOTLOADER_ADDRESS;
  uint32_t stack = *(const uint32_t *)CUSTOMER_OTA_BOOTLOADER_ADDRESS;
  uint32_t entry = *(const uint32_t *)(CUSTOMER_OTA_BOOTLOADER_ADDRESS + 4UL);
  __DSB();
  __ISB();
  __asm volatile ("msr msp, %0\n bx %1" :: "r"(stack), "r"(entry) : "memory");
  __builtin_unreachable();
}

void CustomerOta_Process(void)
{
  if ((s_ota_pending != 0U) &&
      ((uint32_t)(HAL_GetTick() - s_ota_ms) >= CUSTOMER_OTA_DELAY_MS))
  {
    s_ota_pending = 0U;
    s_reset_request = OTA_RESET_REQUEST;
    NVIC_SystemReset();
  }
}
