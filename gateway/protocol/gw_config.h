/* Config v4: fixed 984-byte little-endian image, CRC-32 protected, statically validated.
 *
 *   0   magic u32 'GWC4'      4 version u16 = 4   6 rule_count u8   7 fp_count u8
 *   8   revision u32          12 flags u16        14 reserved u16 (0)
 *       flags bit 0 = ENABLE_REVERSE_TX (Phase 3 reverse TX opt-in), bit 1 = isolated CAN4 bench (mutually exclusive)
 *   16  expected_port_map[3] u8 (logical bus 1..3 -> CAN1..CAN3, 0 = unset) + pad u8
 *   20  rules[96] x 8 : dir u8, src u8, dst u8, dlc u8, can_id u16, remap_id u16
 *       forward: src LOGICAL_BUS_n -> dst CAN4 (C3); car can_id is sent on C3 as remap_id (0 = can_id)
 *       reverse: src CAN4 (C3) -> dst LOGICAL_BUS_n; C3 frame remap_id (0 = can_id) becomes car can_id
 *   788 fingerprints[48] x 4 : logical_bus u8, dlc u8, can_id u16
 *   980 crc32 over bytes 0..979
 * Unused rule/fingerprint slots and reserved fields must be zero, so config_hash (= stored CRC-32)
 * is a deterministic function of content. Default = no image = SAFE_UNCONFIGURED. */
#ifndef GW_CONFIG_H
#define GW_CONFIG_H

#include "gw_types.h"

#define GW_CFG_MAGIC      0x34435747UL /* "GWC4" */
#define GW_CFG_VERSION    4U
#define GW_CFG_MAX_RULES  96U
#define GW_CFG_MAX_FPS    48U
#define GW_CFG_IMAGE_SIZE 984U

#define GW_RULE_FORWARD 1U /* logical car bus -> CAN4 (C3) */
#define GW_RULE_REVERSE 2U /* CAN4 (C3) -> logical car bus (transmitted only in Phase 3 BIDIR_ACTIVE) */

#define GW_CFG_FLAG_ENABLE_REVERSE_TX 0x0001U
#define GW_CFG_FLAG_BENCH_CAN4 0x0002U

typedef struct
{
  uint8_t dir, src, dst, dlc; /* forward: dlc 0 = any, 1..8 exact; reverse: exact 1..8 required */
  uint16_t can_id;            /* car-side 11-bit standard ID */
  uint16_t remap_id;          /* C3-side 11-bit ID, 0 = same as can_id */
} gw_rule_t;

/* C3-side ID of a rule: forward output ID / reverse input ID. */
static inline uint16_t GwRule_C3Id(const gw_rule_t *r) { return r->remap_id ? r->remap_id : r->can_id; }

typedef struct
{
  uint8_t logical_bus; /* GW_LOGICAL_BUS_1..3 */
  uint8_t dlc;         /* exact DLC 1..8 */
  uint16_t can_id;     /* 11-bit standard ID, exclusive across the table */
} gw_fingerprint_t;

typedef struct
{
  uint32_t revision;
  uint16_t flags;
  uint8_t rule_count, fp_count;
  uint8_t expected_port_map[GW_LOGICAL_BUS_COUNT];
  gw_rule_t rules[GW_CFG_MAX_RULES];
  gw_fingerprint_t fps[GW_CFG_MAX_FPS];
} gw_config_t;

enum
{
  GW_CFG_OK = 0,
  GW_CFG_E_LEN = 1, GW_CFG_E_MAGIC, GW_CFG_E_VERSION, GW_CFG_E_COUNT, GW_CFG_E_CRC, GW_CFG_E_RESERVED,
  GW_CFG_E_RULE_DIR, GW_CFG_E_RULE_BUS, GW_CFG_E_RULE_ID, GW_CFG_E_RULE_DLC,
  GW_CFG_E_FWD_CONFLICT, GW_CFG_E_REV_MULTI_EXIT, GW_CFG_E_LOOP,
  GW_CFG_E_FP_BUS, GW_CFG_E_FP_ID, GW_CFG_E_FP_DLC, GW_CFG_E_FP_CONFLICT, GW_CFG_E_PORT_MAP,
  GW_CFG_E_REMAP_ID, GW_CFG_E_FWD_OUT_COLLISION
};

int GwConfig_Validate(const gw_config_t *cfg);
/* Writes the canonical image (unused slots zeroed, CRC appended). Returns config_hash. */
uint32_t GwConfig_Serialize(const gw_config_t *cfg, uint8_t out[GW_CFG_IMAGE_SIZE]);
/* Parses + validates an image. Returns GW_CFG_OK or an error; *cfg is only written on success. */
int GwConfig_Parse(const uint8_t *img, size_t len, gw_config_t *cfg);
static inline uint32_t GwConfig_ImageHash(const uint8_t *img) { return gw_get_u32(img + GW_CFG_IMAGE_SIZE - 4U); }

/* In-order staged image upload (USB CFG_BEGIN/WRITE/COMMIT and SPI CFG_SYNC reassembly). */
typedef struct
{
  uint8_t buf[GW_CFG_IMAGE_SIZE];
  uint16_t total, received;
  uint8_t active;
} gw_cfg_session_t;

int GwCfgSession_Begin(gw_cfg_session_t *s, uint16_t total);
int GwCfgSession_Write(gw_cfg_session_t *s, uint16_t offset, const uint8_t *data, uint16_t len);
int GwCfgSession_Commit(gw_cfg_session_t *s, gw_config_t *out);
void GwCfgSession_Abort(gw_cfg_session_t *s);

/* Software TX gate. Phase < 2 or SAFE_* modes: always 0. Phase 2: CAN4 (C3) in FORWARD_ACTIVE only.
 * Phase >= 3: CAN4 in FORWARD_ACTIVE or BIDIR_ACTIVE; car ports CAN1..CAN3 in BIDIR_ACTIVE only. */
uint8_t GwTxGate_Allowed(uint8_t phase, uint8_t mode, uint8_t port);

/* 2048-bit standard-ID bitmap of every fingerprint and forward-rule car ID ("IDs of interest"):
 * MCU2 SPI selective filter and MCU1 narrow-ID blackbox. */
#define GW_ID_FILTER_BYTES 256U
void GwConfig_BuildIdFilter(const gw_config_t *cfg, uint8_t bitmap[GW_ID_FILTER_BYTES]);
static inline int GwIdFilter_Has(const uint8_t bitmap[GW_ID_FILTER_BYTES], const gw_can_frame_t *f)
{
  return !(f->flags & GW_FRAME_FLAG_EXT) && f->id <= 0x7FFU && (bitmap[f->id >> 3] & (1U << (f->id & 7U)));
}

#endif
