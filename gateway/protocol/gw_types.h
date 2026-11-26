/* Shared types for the SANPO SPINE V8 dual-MCU gateway (portable: MCU + host). */
#ifndef GW_TYPES_H
#define GW_TYPES_H

#include <stddef.h>
#include <stdint.h>

#define GW_FW_VERSION_MAJOR 1U
#define GW_FW_VERSION_MINOR 1U
#define GW_FW_VERSION_PATCH 0U

#ifndef GW_PHASE
#define GW_PHASE 2U
#endif

/* Role 1 = MCU1 gateway, role 2 = MCU2 collector. */
#define GW_ROLE_MCU1 1U
#define GW_ROLE_MCU2 2U

/* Neutral physical port IDs (enclosure silkscreen). CAN1..CAN3 = car-side ports (always 0-TX in
 * Phase 2); CAN4 = fixed C3 bus1 (MCU1 FDCAN2), the only port that may ever transmit in Phase 2. */
#define GW_PORT_NONE 0U
#define GW_PORT_CAN1 1U
#define GW_PORT_CAN2 2U
#define GW_PORT_CAN3 3U
#define GW_PORT_CAN4 4U
#define GW_CAR_PORT_COUNT 3U
#define GW_PORT_C3 GW_PORT_CAN4
#define GW_IS_CAR_PORT(p) ((p) >= GW_PORT_CAN1 && (p) <= GW_PORT_CAN3)

/* Configurable logical bus slots (meaning is defined only by the loaded Config v4). */
#define GW_LOGICAL_BUS_1 0x11U
#define GW_LOGICAL_BUS_2 0x12U
#define GW_LOGICAL_BUS_3 0x13U
#define GW_LOGICAL_BUS_COUNT 3U
#define GW_IS_LOGICAL_BUS(b) ((b) >= GW_LOGICAL_BUS_1 && (b) <= GW_LOGICAL_BUS_3)

/* Operating modes. FORWARD_ACTIVE = valid Config v4 + line IDENTIFIED + C3 port not bus-off:
 * the only mode in which MCU1 may transmit, and only on CAN4 (C3). */
#define GW_MODE_SAFE_UNCONFIGURED 0U
#define GW_MODE_SAFE_LISTEN       1U
#define GW_MODE_FORWARD_ACTIVE    2U

#define GW_FRAME_FLAG_EXT 0x01U
#define GW_FRAME_FLAG_RTR 0x02U

typedef struct
{
  uint32_t ts_us;   /* capture timestamp (µs, MCU1 time base after SPI transfer) */
  uint32_t id;      /* 11-bit or 29-bit identifier */
  uint8_t port;     /* GW_PORT_CAN1..4 */
  uint8_t dlc;      /* raw classic DLC 0..15 (9..15 carry 8 data bytes) */
  uint8_t flags;    /* GW_FRAME_FLAG_* */
  uint8_t reserved;
  uint8_t data[8];
} gw_can_frame_t;

/* Little-endian helpers used by every wire format. */
static inline void gw_put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void gw_put_u32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static inline uint16_t gw_get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t gw_get_u32(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* 18-byte frame record shared by SPI batches and USB CAN_FRAME streaming:
 * ts_us u32 | id u32 (bit31 EXT, bit30 RTR) | port u8 | dlc u8 | data[8]. */
#define GW_FRAME_RECORD_SIZE 18U
void GwFrame_Encode(uint8_t *out, const gw_can_frame_t *f);
int GwFrame_Decode(const uint8_t *in, gw_can_frame_t *f); /* 0 = ok, -1 = invalid */

/* STM32 UID -> 12-hex-char USB serial, identical to SANPO_USB_OTA usbd_desc.c Get_SerialNum(). */
void GwSerial_Format(uint32_t uid0, uint32_t uid1, uint32_t uid2, char out[13]);

#endif
