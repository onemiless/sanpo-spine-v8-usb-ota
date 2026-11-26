#include "gw_flash_store.h"

#include "gw_crc.h"
#include <string.h>

#if (GW_SLOT_SIZE % 8U) != 0U || GW_SLOT_SIZE > GW_FLASH_PAGE_SIZE
#error "Config slot must be doubleword aligned and fit one 2 KiB page"
#endif

static const uint32_t slot_addr[2] = {GW_FLASH_CFG_SLOT_A, GW_FLASH_CFG_SLOT_B};

int GwFlash_RangeWritable(uint32_t addr, uint32_t len)
{
  return len != 0U && addr >= GW_FLASH_APP_END && addr < GW_FLASH_FACTORY_START &&
         len <= GW_FLASH_FACTORY_START - addr;
}

static int slot_valid(const uint8_t *s, gw_config_t *cfg)
{
  return gw_get_u32(s) == GW_SLOT_MAGIC && gw_get_u32(s + 8U + GW_CFG_IMAGE_SIZE) == 0U &&
         GwCrc32(s, GW_SLOT_SIZE - 4U) == gw_get_u32(s + GW_SLOT_SIZE - 4U) &&
         GwConfig_Parse(s + 8, GW_CFG_IMAGE_SIZE, cfg) == GW_CFG_OK;
}

int GwFlashStore_Load(gw_flash_store_t *st, const gw_flash_ops_t *ops, gw_config_t *cfg,
                      uint8_t image[GW_CFG_IMAGE_SIZE])
{
  uint32_t gen[2] = {0, 0};
  int valid[2] = {0, 0};
  static gw_config_t parsed;
  st->ops = ops;
  st->active_slot = -1;
  st->generation = 0U;
  for (int i = 0; i < 2; i++)
  {
    if (ops->read(ops->ctx, slot_addr[i], st->slot_buf, GW_SLOT_SIZE) != 0) continue;
    valid[i] = slot_valid(st->slot_buf, &parsed);
    gen[i] = gw_get_u32(st->slot_buf + 4);
  }
  int pick = (valid[0] && valid[1]) ? ((int32_t)(gen[1] - gen[0]) > 0 ? 1 : 0) : (valid[1] ? 1 : (valid[0] ? 0 : -1));
  if (pick < 0) return GW_STORE_EMPTY;
  if (ops->read(ops->ctx, slot_addr[pick], st->slot_buf, GW_SLOT_SIZE) != 0 || !slot_valid(st->slot_buf, cfg))
    return GW_STORE_EMPTY;
  memcpy(image, st->slot_buf + 8, GW_CFG_IMAGE_SIZE);
  st->active_slot = (int8_t)pick;
  st->generation = gen[pick];
  return GW_STORE_OK;
}

int GwFlashStore_Save(gw_flash_store_t *st, const uint8_t image[GW_CFG_IMAGE_SIZE])
{
  static gw_config_t check;
  if (!st->ops || GwConfig_Parse(image, GW_CFG_IMAGE_SIZE, &check) != GW_CFG_OK) return GW_STORE_E_CONFIG;
  int target = st->active_slot == 0 ? 1 : 0; /* never overwrite the active slot */
  uint32_t addr = slot_addr[target];
  if (!GwFlash_RangeWritable(addr, GW_FLASH_PAGE_SIZE)) return GW_STORE_E_BOUNDS;

  uint32_t generation = st->generation + 1U;
  memset(st->slot_buf, 0, GW_SLOT_SIZE);
  gw_put_u32(st->slot_buf, GW_SLOT_MAGIC);
  gw_put_u32(st->slot_buf + 4, generation);
  memcpy(st->slot_buf + 8, image, GW_CFG_IMAGE_SIZE);
  gw_put_u32(st->slot_buf + GW_SLOT_SIZE - 4U, GwCrc32(st->slot_buf, GW_SLOT_SIZE - 4U));

  if (st->ops->erase_page(st->ops->ctx, addr) != 0) return GW_STORE_E_IO;
  if (st->ops->program(st->ops->ctx, addr, st->slot_buf, GW_SLOT_SIZE) != 0) return GW_STORE_E_IO;
  if (st->ops->read(st->ops->ctx, addr, st->verify_buf, GW_SLOT_SIZE) != 0 ||
      memcmp(st->verify_buf, st->slot_buf, GW_SLOT_SIZE) != 0)
    return GW_STORE_E_VERIFY;
  st->active_slot = (int8_t)target;
  st->generation = generation;
  return GW_STORE_OK;
}
