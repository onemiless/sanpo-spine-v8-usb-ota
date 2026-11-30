#include "gw_flash_store.h"

#include "gw_crc.h"
#include <string.h>

#if (GW_SLOT_SIZE % 8U) != 0U || GW_SLOT_PAGE_DATA > GW_FLASH_PAGE_SIZE
#error "Config slot must be doubleword aligned and fit one 2 KiB page"
#endif

static const uint32_t slot_addr[2] = {GW_FLASH_CFG_SLOT_A, GW_FLASH_CFG_SLOT_B};

int GwFlash_RangeWritable(uint32_t addr, uint32_t len)
{
  return len != 0U && addr >= GW_FLASH_APP_END && addr < GW_FLASH_FACTORY_START &&
         len <= GW_FLASH_FACTORY_START - addr;
}

static int ext_v1_valid(const uint8_t *s)
{
  const uint8_t *ext = s + GW_SLOT_SIZE;
  return gw_get_u16(ext) == 0x5301U && ext[2] <= 127U && ext[3] >= 20U && ext[3] <= 50U &&
         gw_get_u32(ext + 4) == GwCrc32(s, GW_SLOT_SIZE + 4U);
}

static int ext_v2_valid(const uint8_t *s)
{
  const uint8_t *ext = s + GW_SLOT_SIZE;
  if (gw_get_u16(ext) != 0x5302U || gw_get_u16(ext + 2) > GW_FEATURE_MASK_MAX ||
      ext[4] < 20U || ext[4] > 50U || ext[5] > 1U)
    return 0;
  if (ext[5] == 0U)
    for (unsigned i = 6U; i < 12U; i++)
      if (ext[i] != 0U) return 0;
  return gw_get_u32(ext + 12) == GwCrc32(s, GW_SLOT_SIZE + 12U);
}

static int das_record_valid(const uint8_t *s)
{
  const uint8_t *d = s + GW_SLOT_RECORD_SIZE;
  return gw_get_u16(d) == 0x5331U && gw_get_u32(d + 8) == 0U &&
         gw_get_u32(d + 12) == GwCrc32(s, GW_SLOT_RECORD_SIZE + 12U);
}

static int slot_valid(const uint8_t *s, gw_config_t *cfg)
{
  const uint8_t *ext = s + GW_SLOT_SIZE;
  int legacy = gw_get_u32(ext) == UINT32_MAX && gw_get_u32(ext + 4) == UINT32_MAX;
  if (!legacy && !ext_v1_valid(s) && !ext_v2_valid(s)) return 0;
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
  st->settings = GW_FEATURE_SETTINGS_DEFAULT;
  memset(&st->das_cfg, 0, sizeof(st->das_cfg));
  st->settings_dirty = 0U;
  for (int i = 0; i < 2; i++)
  {
    if (ops->read(ops->ctx, slot_addr[i], st->slot_buf, GW_SLOT_RECORD_SIZE) != 0) continue;
    valid[i] = slot_valid(st->slot_buf, &parsed);
    gen[i] = gw_get_u32(st->slot_buf + 4);
  }
  int pick = (valid[0] && valid[1]) ? ((int32_t)(gen[1] - gen[0]) > 0 ? 1 : 0) : (valid[1] ? 1 : (valid[0] ? 0 : -1));
  if (pick < 0) return GW_STORE_EMPTY;
  if (ops->read(ops->ctx, slot_addr[pick], st->slot_buf, GW_SLOT_PAGE_DATA) != 0 || !slot_valid(st->slot_buf, cfg))
    return GW_STORE_EMPTY;
  memcpy(image, st->slot_buf + 8, GW_CFG_IMAGE_SIZE);
  const uint8_t *ext = st->slot_buf + GW_SLOT_SIZE;
  if (ext_v2_valid(st->slot_buf))
  {
    st->settings = (gw_feature_settings_t){gw_get_u16(ext + 2), ext[4]};
    if (das_record_valid(st->slot_buf))
    {
      st->das_cfg.valid = 1U;
      memcpy(st->das_cfg.data, st->slot_buf + GW_SLOT_RECORD_SIZE + 2, GW_DAS_CFG_DLC);
    }
    else if (ext[5] == 1U) /* slot written by 98c0bc3: cache inside the ext record; rewritten on next save */
    {
      st->das_cfg.valid = 1U;
      memcpy(st->das_cfg.data, ext + 6, GW_DAS_CFG_DLC);
    }
  }
  else if (ext_v1_valid(st->slot_buf)) st->settings = (gw_feature_settings_t){ext[2], ext[3]};
  st->active_slot = (int8_t)pick;
  st->generation = gen[pick];
  return GW_STORE_OK;
}

static int settings_valid(gw_feature_settings_t s)
{
  return s.enabled_mask <= GW_FEATURE_MASK_MAX && s.target_c >= 20U && s.target_c <= 50U;
}

static int save(gw_flash_store_t *st, const uint8_t image[GW_CFG_IMAGE_SIZE], gw_feature_settings_t settings)
{
  static gw_config_t check;
  if (!st->ops || GwConfig_Parse(image, GW_CFG_IMAGE_SIZE, &check) != GW_CFG_OK) return GW_STORE_E_CONFIG;
  int target = st->active_slot == 0 ? 1 : 0; /* never overwrite the active slot */
  uint32_t addr = slot_addr[target];
  if (!GwFlash_RangeWritable(addr, GW_FLASH_PAGE_SIZE)) return GW_STORE_E_BOUNDS;

  uint32_t generation = st->generation + 1U;
  memset(st->slot_buf, 0, GW_SLOT_RECORD_SIZE);
  memset(st->slot_buf + GW_SLOT_RECORD_SIZE, 0xFF, GW_SLOT_DAS_SIZE); /* erased unless a cache is written */
  gw_put_u32(st->slot_buf, GW_SLOT_MAGIC);
  gw_put_u32(st->slot_buf + 4, generation);
  memcpy(st->slot_buf + 8, image, GW_CFG_IMAGE_SIZE);
  gw_put_u32(st->slot_buf + GW_SLOT_SIZE - 4U, GwCrc32(st->slot_buf, GW_SLOT_SIZE - 4U));

  uint8_t *ext = st->slot_buf + GW_SLOT_SIZE;
  gw_put_u16(ext, 0x5302U);
  gw_put_u16(ext + 2, settings.enabled_mask);
  ext[4] = settings.target_c;
  gw_put_u32(ext + 12, GwCrc32(st->slot_buf, GW_SLOT_SIZE + 12U));
  uint8_t *das = st->slot_buf + GW_SLOT_RECORD_SIZE;
  if (st->das_cfg.valid)
  {
    memset(das, 0, GW_SLOT_DAS_SIZE);
    gw_put_u16(das, 0x5331U);
    memcpy(das + 2, st->das_cfg.data, GW_DAS_CFG_DLC);
    gw_put_u32(das + 12, GwCrc32(st->slot_buf, GW_SLOT_RECORD_SIZE + 12U));
  }

  if (st->ops->erase_page(st->ops->ctx, addr) != 0) return GW_STORE_E_IO;
  if (st->das_cfg.valid &&
      (st->ops->program(st->ops->ctx, addr + GW_SLOT_RECORD_SIZE, das, GW_SLOT_DAS_SIZE) != 0)) return GW_STORE_E_IO;
  /* A torn update cannot masquerade as a legacy slot with an erased extension. */
  if (st->ops->program(st->ops->ctx, addr + GW_SLOT_SIZE, ext, GW_SLOT_EXT_V2_SIZE) != 0) return GW_STORE_E_IO;
  if (st->ops->read(st->ops->ctx, addr + GW_SLOT_SIZE, st->verify_buf, GW_SLOT_EXT_V2_SIZE) != 0 ||
      memcmp(ext, st->verify_buf, GW_SLOT_EXT_V2_SIZE) != 0) return GW_STORE_E_VERIFY;
  if (st->ops->program(st->ops->ctx, addr, st->slot_buf, GW_SLOT_SIZE) != 0) return GW_STORE_E_IO;
  if (st->ops->read(st->ops->ctx, addr, st->verify_buf, GW_SLOT_PAGE_DATA) != 0 ||
      memcmp(st->verify_buf, st->slot_buf, GW_SLOT_PAGE_DATA) != 0)
    return GW_STORE_E_VERIFY;
  st->active_slot = (int8_t)target;
  st->generation = generation;
  st->settings = settings;
  st->settings_dirty = 0U;
  return GW_STORE_OK;
}

int GwFlashStore_Save(gw_flash_store_t *st, const uint8_t image[GW_CFG_IMAGE_SIZE])
{
  return save(st, image, st->settings);
}

int GwFlashStore_SaveSettings(gw_flash_store_t *st, const uint8_t image[GW_CFG_IMAGE_SIZE], gw_feature_settings_t settings)
{
  if (st->active_slot < 0 || !settings_valid(settings)) return GW_STORE_E_CONFIG;
  if (!st->settings_dirty && settings.enabled_mask == st->settings.enabled_mask && settings.target_c == st->settings.target_c)
    return GW_STORE_OK;
  return save(st, image, settings);
}

int GwFlashStore_SetSettings(gw_flash_store_t *st, gw_feature_settings_t settings)
{
  if (st->active_slot < 0 || !settings_valid(settings)) return GW_STORE_E_CONFIG;
  if (settings.enabled_mask == st->settings.enabled_mask && settings.target_c == st->settings.target_c)
    return GW_STORE_OK;
  st->settings = settings;
  st->settings_dirty = 1U;
  return GW_STORE_OK;
}

int GwFlashStore_CacheDasConfig(gw_flash_store_t *st, const uint8_t data[GW_DAS_CFG_DLC])
{
  if (!st || !data || st->active_slot < 0) return GW_STORE_E_CONFIG;
  if (st->das_cfg.valid) return GW_STORE_OK;
  st->das_cfg.valid = 1U;
  memcpy(st->das_cfg.data, data, GW_DAS_CFG_DLC);
  st->settings_dirty = 1U;
  return GW_STORE_OK;
}

int GwFlashStore_FlushSettings(gw_flash_store_t *st, const uint8_t image[GW_CFG_IMAGE_SIZE])
{
  if (!st->settings_dirty) return GW_STORE_OK;
  st->settings_dirty = 0U;
  return save(st, image, st->settings);
}
