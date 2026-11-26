#include "gw_flash_stm32.h"

#include "gw_board.h"
#include <string.h>

static int stm32_flash_layout_ok(void)
{
  if (FLASH_SIZE != 256UL * 1024UL) return 0;
  /* In dual-bank mode, Bank 1 maps 0x08000000..0x0801FFFF only when nSWAP_BANK=1 (not swapped). */
  if ((FLASH->OPTR & FLASH_OPTR_DUAL_BANK) && !(FLASH->OPTR & FLASH_OPTR_nSWAP_BANK)) return 0;
  return 1;
}

static void stm32_clear_errors(void)
{
  FLASH->SR = FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR |
              FLASH_SR_SIZERR | FLASH_SR_PGSERR | FLASH_SR_MISERR | FLASH_SR_FASTERR |
              FLASH_SR_OPTVERR
#ifdef FLASH_SR_RDERR
              | FLASH_SR_RDERR
#endif
      ;
}

static int stm32_erase(void *ctx, uint32_t addr)
{
  (void)ctx;
  if (!stm32_flash_layout_ok() || !GwFlash_RangeWritable(addr, GW_FLASH_PAGE_SIZE) || (addr % GW_FLASH_PAGE_SIZE))
    return -1;
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t page_error = 0;
  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.Banks = FLASH_BANK_1; /* 0x0801A000..0x0801BFFF = bank 1 pages 52..55 */
  erase.Page = (addr - GW_FLASH_BASE) / GW_FLASH_PAGE_SIZE;
  erase.NbPages = 1;
  HAL_FLASH_Unlock();
  stm32_clear_errors();
  HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&erase, &page_error);
  HAL_FLASH_Lock();
  return st == HAL_OK ? 0 : -1;
}

static int stm32_program(void *ctx, uint32_t addr, const uint8_t *data, uint32_t len)
{
  (void)ctx;
  if (!stm32_flash_layout_ok() || !GwFlash_RangeWritable(addr, len) || (len % 8U) || (addr % 8U)) return -1;
  int rc = 0;
  HAL_FLASH_Unlock();
  stm32_clear_errors();
  for (uint32_t i = 0; i < len && rc == 0; i += 8U)
  {
    uint64_t dw;
    memcpy(&dw, data + i, 8);
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr + i, dw) != HAL_OK) rc = -1;
  }
  HAL_FLASH_Lock();
  return rc;
}

static int stm32_read(void *ctx, uint32_t addr, uint8_t *data, uint32_t len)
{
  (void)ctx;
  if (addr < GW_FLASH_BASE || len > GW_FLASH_END - addr) return -1;
  GwBoard_ClearEccFault();
  memcpy(data, (const void *)addr, len);
  __DSB();
  return GwBoard_HadEccFault() ? -1 : 0;
}

const gw_flash_ops_t g_gw_flash_stm32_ops = {stm32_erase, stm32_program, stm32_read, NULL};
