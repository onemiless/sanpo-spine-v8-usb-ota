#ifndef GW_FLASH_STM32_H
#define GW_FLASH_STM32_H

#include "gw_flash_store.h"

/* STM32G0B1 internal Flash ops. Every erase/program re-checks GwFlash_RangeWritable(), so nothing
 * below 0x0801A000 (application) or at/above 0x0801C000 (factory) can ever be modified. */
extern const gw_flash_ops_t g_gw_flash_stm32_ops;

#endif
