/* USB CDC management protocol: text AT commands (V83-compatible) + binary frames.
 *
 * Text:   "AT+VER\r\n" -> "SANPO-GW MCU<n> V<x.y.z> PHASE<p> SN=<serial>\r\n"
 *         "AT+OTA\r\n" -> "OTA\r\n" then Route-A ROM DFU entry after the ACK IN transfer completes.
 * Binary: 0xAA 0x55 | type u8 | seq u8 | len u16 LE | payload[len] | crc16 LE (CCITT over type..payload)
 *         Responses use type | 0x80 and echo seq. */
#ifndef GW_USB_PROTO_H
#define GW_USB_PROTO_H

#include "gw_types.h"

#define GW_USB_SOF0 0xAAU
#define GW_USB_SOF1 0x55U
#define GW_USB_MAX_PAYLOAD 480U
#define GW_USB_OVERHEAD 8U
#define GW_USB_MAX_FRAME (GW_USB_MAX_PAYLOAD + GW_USB_OVERHEAD)
#define GW_USB_CFG_CHUNK 256U
#define GW_USB_CAPTURE_MAX_FRAMES 26U /* 1 + 26 * 18 = 469 <= 480 */

enum
{
  GW_CMD_GET_IDENTITY = 0x01, GW_CMD_GET_STATUS = 0x02, GW_CMD_SET_CAPTURE = 0x03,
  GW_CMD_GET_TELEMETRY = 0x04,  /* MCU1: start u8 -> see GwTelemetry_EncodePage */
  GW_CMD_BLACKBOX_CTRL = 0x05,  /* MCU1: op u8 (1 freeze, 2 resume, 3 clear) -> GwBlackbox_EncodeState */
  GW_CMD_BLACKBOX_READ = 0x06,  /* MCU1: start u16 -> GwBlackbox_EncodePage */
  GW_CMD_GET_FAULTS = 0x07,     /* MCU1: no payload -> GwFaultStore_EncodeReport */
  GW_CMD_GET_T2CAN = 0x08,      /* MCU1: no payload -> read-only GwT2can_Encode v1 */
  GW_CMD_T2CAN_THERMAL = 0x09, /* MCU1: empty = read; [0/1] = disable/enable thermal monitoring in RAM */
  GW_CMD_GET_CAN1_ERRORS = 0x0A, /* MCU2: first passive and bus-off snapshots in RAM */
  GW_CMD_FEATURE_SETTINGS = 0x0C,     /* MCU1: local persistent feature preferences */
  GW_CMD_CFG_BEGIN = 0x10, GW_CMD_CFG_WRITE_CHUNK = 0x11, GW_CMD_CFG_COMMIT = 0x12,
  GW_CMD_CFG_ABORT = 0x13, GW_CMD_CFG_READ_CHUNK = 0x14,
  GW_CMD_ENTER_OTA = 0x20,
  GW_EVT_CAN_FRAME = 0x40, /* device -> host stream: count u8 | count x 18-byte records */
  GW_RSP_ERROR = 0x7F,     /* status u8 | offending type u8 */
  GW_RSP_FLAG = 0x80
};

enum
{
  GW_ST_OK = 0, GW_ST_BAD_LEN = 1, GW_ST_BAD_CRC, GW_ST_UNKNOWN_CMD, GW_ST_BAD_MAGIC, GW_ST_WRONG_ROLE,
  GW_ST_NOT_SUPPORTED, GW_ST_BUSY, GW_ST_NO_SESSION, GW_ST_CFG_INVALID, GW_ST_FLASH_ERROR,
  GW_ST_NO_CONFIG, GW_ST_BAD_OFFSET, GW_ST_BOOTLOADER_INVALID
};

#define GW_OTA_MAGIC0 0xA5U
#define GW_OTA_MAGIC1 0x5AU

enum { GW_USB_EV_NONE = 0, GW_USB_EV_AT_VER, GW_USB_EV_AT_OTA, GW_USB_EV_AT_UNKNOWN, GW_USB_EV_FRAME, GW_USB_EV_BAD_FRAME };

typedef struct
{
  uint8_t state;
  uint16_t pos, need;
  uint8_t buf[GW_USB_MAX_FRAME];
  char line[16];
  uint8_t line_len;
} gw_usb_parser_t;

typedef struct
{
  uint8_t type, seq;
  uint16_t len;
  const uint8_t *payload; /* points into the parser: valid until the next Feed() */
} gw_usb_msg_t;

void GwUsbParser_Init(gw_usb_parser_t *p);
int GwUsbParser_Feed(gw_usb_parser_t *p, uint8_t byte, gw_usb_msg_t *msg);

/* Returns total encoded size, or 0 if it does not fit in cap / payload too long. */
size_t GwUsb_Encode(uint8_t *out, size_t cap, uint8_t type, uint8_t seq, const uint8_t *payload, uint16_t len);

/* GET_STATUS response payload (identical layout on MCU1 and MCU2), 88 bytes (Phase 2 hosts read the first 71):
 *  0 role | 1 mode | 2 line_state | 3 port_of_bus[3] | 6 config_hash u32 | 10 map_epoch u32 |
 * 14 uptime_ms u32 | 18 rx_frames[4] u32 (CAN1..CAN4, 0 = not observed) | 34 drops u32 |
 * 38 bus_off_mask u8 | 39 passive_mask u8 (bit n = CANn) | 40 spi_ok u32 | 44 spi_err u32 |
 * 48 peer_seen u8 | 49 peer_cfg_synced u8 | 50 capture_mask u8 | 51 tx_frames u32 (all ports) |
 * 55 hw_lost u32 (FDCAN RX FIFO overruns) | 59 forwarded u32 | 63 remapped u32 | 67 tx_drops u32 |
 * 71 rev_forwarded u32 | 75 rev_remapped u32 | 79 rev_drops u32 | 83 rev_rejected u32 |
 * 87 car_tx_mask u8 (bit n = CANn in normal / TX-capable mode; MCU1 reports CAN1..CAN3 combined) */
/* Restore stage counters + per-frame RX->HW_DONE latency (us) are cumulative since boot, local to each MCU. */
enum { GW_RS_RX, GW_RS_BLOCKED, GW_RS_UNCHANGED, GW_RS_REQUIRED, GW_RS_QUEUED,
       GW_RS_EXPIRED, GW_RS_FULL, GW_RS_HW_SUBMIT, GW_RS_HW_DONE,
       GW_RS_LAT_LAST_US, GW_RS_LAT_MAX_US, GW_RS_SPI_UNCONFIRMED,
       GW_RS_ABORT_REQUESTED, GW_RS_HW_CANCELLED, GW_RS_ABORT_UNKNOWN, GW_RS_COUNT };
extern uint32_t gw_restore_counts[GW_RS_COUNT];
#define GW_STATUS_SIZE (88U + 4U * GW_RS_COUNT)
typedef struct
{
  uint8_t role, mode, line_state, port_of_bus[3];
  uint32_t config_hash, map_epoch, uptime_ms, rx_frames[4], drops;
  uint8_t bus_off_mask, passive_mask;
  uint32_t spi_ok, spi_err;
  uint8_t peer_seen, peer_cfg_synced, capture_mask;
  uint32_t tx_frames, hw_lost;
  uint32_t forwarded, remapped, tx_drops;
  uint32_t rev_forwarded, rev_remapped, rev_drops, rev_rejected;
  uint8_t car_tx_mask;
} gw_status_t;
void GwStatus_Encode(const gw_status_t *s, uint8_t out[GW_STATUS_SIZE]);

/* ENTER_OTA payload = 0xA5 0x5A role. Wrong role is rejected in firmware. */
int GwUsb_CheckEnterOta(const uint8_t *payload, uint16_t len, uint8_t my_role);

/* OTA reset gate: the reset countdown starts only after the ACK's IN transfer has completed.
 * tx_mark = USB TX byte counter value once the ACK has been sent. Bound the wait for both a lost host and a stalled IN transfer. */
#define GW_OTA_RESET_DELAY_MS    100U
#define GW_OTA_FALLBACK_MS       1500U
#define GW_OTA_MAX_WAIT_MS       10000U
enum { GW_OTA_IDLE = 0, GW_OTA_WAIT_TX, GW_OTA_COUNTDOWN };
typedef struct
{
  uint8_t state;
  uint32_t request_ms, tx_done_ms, tx_mark;
} gw_ota_gate_t;

void GwOtaGate_Request(gw_ota_gate_t *g, uint32_t now_ms, uint32_t tx_mark);
/* tx_completed = running count of bytes whose IN transfer completed. Returns 1 when reset is due. */
int GwOtaGate_Poll(gw_ota_gate_t *g, uint32_t now_ms, uint32_t tx_completed, int host_gone);

#endif
