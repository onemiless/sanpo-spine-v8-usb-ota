/* Flash partition guard + Config v4 A/B dual-slot persistence with pluggable Flash ops. */
#ifndef GW_FLASH_STORE_H
#define GW_FLASH_STORE_H

#include "gw_config.h"

#define GW_FLASH_BASE          0x08000000UL
#define GW_FLASH_APP_END       0x0801A000UL /* application hard ceiling (104 KiB) */
#define GW_FLASH_FAULT_SLOT_A  0x0801A000UL /* reserved: fault / bus-off snapshot A */
#define GW_FLASH_FAULT_SLOT_B  0x0801A800UL /* reserved: fault / bus-off snapshot B */
#define GW_FLASH_CFG_SLOT_A    0x0801B000UL
#define GW_FLASH_CFG_SLOT_B    0x0801B800UL
#define GW_FLASH_FACTORY_START 0x0801C000UL /* 0x0801C000..0x0803FFFF: factory, never erased/written */
#define GW_FLASH_END           0x08040000UL
#define GW_FLASH_PAGE_SIZE     2048UL

#define GW_SLOT_MAGIC 0x33535747UL /* "GWS3" */
/* slot = magic u32 | generation u32 | image[984] | reserved u32 | crc32 u32 (over first 996) */
#define GW_SLOT_SIZE  (8U + GW_CFG_IMAGE_SIZE + 8U)

/* Optional annotated slot: the original 1000 bytes remain readable by older firmware.
 * The additional doublewords are programmed and checked before committing the base record. */
#define GW_SLOT_EXT_V1_SIZE 8U
#define GW_SLOT_EXT_V2_SIZE 16U
#define GW_SLOT_RECORD_SIZE (GW_SLOT_SIZE + GW_SLOT_EXT_V2_SIZE)
/* DAS config cache record after the 0x5302 extension: tag u16 0x5331 | data[6] | zero[4] | crc32 over
 * slot+ext+first 12 bytes. Older firmware reads only GW_SLOT_RECORD_SIZE, so it never sees it. */
#define GW_SLOT_DAS_SIZE    16U
#define GW_SLOT_PAGE_DATA   (GW_SLOT_RECORD_SIZE + GW_SLOT_DAS_SIZE)
#define GW_FEATURE_MASK_MAX 0x7FFFU
#define GW_DAS_CFG_DLC      6U

typedef struct
{
  /* bits 0..14: heat, visualization, service, TLSSC, highway, NOA, restore, R79/Summon, Summon Force0,
   * FSD AP pause, Auto Lane Change Enable, Confirm-Free, Off-Highway ALC, Blind Spot mode (bits 13..14). */
  uint16_t enabled_mask;
  uint8_t target_c;
} gw_feature_settings_t;

typedef struct
{
  uint8_t valid;
  uint8_t data[GW_DAS_CFG_DLC];
} gw_das_cfg_cache_t;

#define GW_FEATURE_SETTINGS_DEFAULT ((gw_feature_settings_t){0U, 40U})

/* 1 iff [addr, addr+len) lies entirely inside the writable window 0x0801A000..0x0801BFFF. */
int GwFlash_RangeWritable(uint32_t addr, uint32_t len);

typedef struct
{
  int (*erase_page)(void *ctx, uint32_t addr);                                 /* 0 = ok */
  int (*program)(void *ctx, uint32_t addr, const uint8_t *data, uint32_t len); /* len % 8 == 0 */
  int (*read)(void *ctx, uint32_t addr, uint8_t *data, uint32_t len);
  void *ctx;
} gw_flash_ops_t;

enum { GW_STORE_OK = 0, GW_STORE_EMPTY = 1, GW_STORE_E_BOUNDS, GW_STORE_E_IO, GW_STORE_E_VERIFY, GW_STORE_E_CONFIG };

typedef struct
{
  const gw_flash_ops_t *ops;
  int8_t active_slot; /* -1 none, 0 = A, 1 = B */
  uint32_t generation;
  gw_feature_settings_t settings; /* live value (RAM); equals the active slot unless settings_dirty */
  gw_das_cfg_cache_t das_cfg;     /* single-shot cached real vehicle DAS config frame (RAM/Flash) */
  uint8_t settings_dirty;         /* GwFlashStore_SetSettings() or CacheDasConfig() not yet persisted */
  uint8_t slot_buf[GW_SLOT_PAGE_DATA];
  uint8_t verify_buf[GW_SLOT_PAGE_DATA];
} gw_flash_store_t;

/* Loads the newest valid slot into cfg/image. GW_STORE_EMPTY => fail closed (SAFE_UNCONFIGURED). */
int GwFlashStore_Load(gw_flash_store_t *st, const gw_flash_ops_t *ops, gw_config_t *cfg,
                      uint8_t image[GW_CFG_IMAGE_SIZE]);
/* Writes a validated image to the inactive slot, reads back, then makes it active. */
int GwFlashStore_Save(gw_flash_store_t *st, const uint8_t image[GW_CFG_IMAGE_SIZE]);

int GwFlashStore_SaveSettings(gw_flash_store_t *st, const uint8_t image[GW_CFG_IMAGE_SIZE], gw_feature_settings_t settings);
/* RAM-first: validates and applies settings at once, marks them dirty; nothing touches Flash. */
int GwFlashStore_SetSettings(gw_flash_store_t *st, gw_feature_settings_t settings);
/* Single-shot RAM-first cache of the real vehicle DAS config frame (DLC 6). Once valid (from Flash
 * or an earlier capture), later calls are a no-op so Flash is never rewritten for it. */
int GwFlashStore_CacheDasConfig(gw_flash_store_t *st, const uint8_t data[GW_DAS_CFG_DLC]);
/* Persists dirty settings (one A/B slot write). OK when nothing is dirty. The dirty flag is cleared by
 * every attempt, so a failing Flash is not erased again until the settings change. */
int GwFlashStore_FlushSettings(gw_flash_store_t *st, const uint8_t image[GW_CFG_IMAGE_SIZE]);

/* Bus-quiet window for deferred Flash writes: a page erase stalls the CPU (and every ISR) for tens of
 * ms, so writes wait until no frame has been seen on any bus for GW_QUIET_MS. */
#define GW_QUIET_MS 3000U
typedef struct
{
  uint32_t activity, since_ms;
} gw_quiet_t;
/* activity = any monotonically changing RX counter sum. Returns 1 once per quiet window. */
static inline int GwQuiet_Due(gw_quiet_t *q, uint32_t activity, uint32_t now_ms)
{
  if (activity != q->activity) { q->activity = activity; q->since_ms = now_ms; return 0; }
  if ((uint32_t)(now_ms - q->since_ms) < GW_QUIET_MS) return 0;
  q->since_ms = now_ms; /* next opportunity one full window later */
  return 1;
}

#endif
