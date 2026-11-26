/* Route A pure-USB OTA: ported from SANPO_USB_OTA/CustomerApp/Src/customer_ota.c (V83, verified). */
#ifndef GW_OTA_H
#define GW_OTA_H

#include <stdint.h>

#ifndef GW_OTA_BOOTLOADER_ADDRESS
#define GW_OTA_BOOTLOADER_ADDRESS 0x1FFF0000UL
#endif
#define GW_OTA_RESET_REQUEST 0x4F544131UL /* "OTA1" */

/* Called from Reset_Handler before SystemInit, .data copy and .bss zero. Uses no initialised RAM. */
void GwOta_OnReset(void);
/* Finish the D+ low hold started in GwOta_OnReset (~1,000,000 NOPs) and release PA12. */
void GwOta_ReleaseUsbDplus(void);
uint8_t GwOta_BootloaderValid(void);
/* Set the .noinit.ota magic and soft-reset; GwOta_OnReset then jumps to the STM32 ROM DFU. */
void GwOta_EnterBootloader(void) __attribute__((noreturn));

#endif
