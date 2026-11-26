/* Config v3: fixed 984-byte little-endian image, CRC-32 protected, statically validated.
 *
 *   0   magic u32 'GWC3'      4 version u16 = 3   6 rule_count u8   7 fp_count u8
 *   8   revision u32          12 flags u16 (0)    14 reserved u16 (0)
 *   16  expected_port_map[3] u8 (logical bus 1..3 -> CAN2..CAN4, 0 = unset) + pad u8
 *   20  rules[96] x 8 : dir u8, src u8, dst u8, dlc u8, can_id u16, reserved u16
 *   788 fingerprints[48] x 4 : logical_bus u8, dlc u8, can_id u16
 *   980 crc32 over bytes 0..979
 * Unused rule/fingerprint slots and reserved fields must be zero, so config_hash (= stored CRC-32)
 * is a deterministic function of content. Default = no image = SAFE_UNCONFIGURED. */
#ifndef GW_CONFIG_H
#define GW_CONFIG_H

#include "gw_types.h"

#define GW_CFG_MAGIC      0x33435747UL /* "GWC3" */
#define GW_CFG_VERSION    3U
#define GW_CFG_MAX_RULES  96U
#define GW_CFG_MAX_FPS    48U
#define GW_CFG_IMAGE_SIZE 984U

#define GW_RULE_FORWARD 1U /* logical car bus -> CAN1 */
#define GW_RULE_REVERSE 2U /* CAN1 -> logical car bus (Phase 1: validated, never transmitted) */

typedef struct
{
  uint8_t dir, src, dst, dlc; /* forward: dlc 0 = any, 1..8 exact; reverse: exact 1..8 required */
  uint16_t can_id;            /* 11-bit standard ID */
} gw_rule_t;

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
  GW_CFG_E_FP_BUS, GW_CFG_E_FP_ID, GW_CFG_E_FP_DLC, GW_CFG_E_FP_CONFLICT, GW_CFG_E_PORT_MAP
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

/* Software TX gate. Phase 1 / SAFE_* modes: always 0 (no transmission on any port). */
uint8_t GwTxGate_Allowed(uint8_t phase, uint8_t mode, uint8_t port);

#endif
