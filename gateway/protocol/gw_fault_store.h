/* R6 fault / bus-off snapshot persistence: A/B dual slot at 0x0801A000 / 0x0801A800.
 * magic + monotonic generation + CRC-32; reads go through gw_flash_ops_t, so an AN4894 double-ECC
 * NMI on a torn slot only invalidates that slot. Rate limited to one Flash write per 60 s. */
#ifndef GW_FAULT_STORE_H
#define GW_FAULT_STORE_H

#include "gw_blackbox.h"
#include "gw_flash_store.h"

#define GW_FAULT_MAGIC       0x31465747UL /* "GWF1" */
#define GW_FAULT_FRAMES      8U
/* magic u32 | generation u32 | reason u8 | line_state u8 | bus_off_mask u8 | passive_mask u8 |
 * uptime_ms u32 | map_epoch u32 | spi_err u32 | drops u32 | hw_lost u32 | n_frames u8 | pad[3] |
 * frames[8] x 18 | crc32 (over the first 180 bytes) */
#define GW_FAULT_RECORD_SIZE 184U
#define GW_FAULT_MIN_INTERVAL_MS 60000U

typedef struct
{
  uint32_t generation;
  uint8_t reason, line_state, bus_off_mask, passive_mask;
  uint32_t uptime_ms, map_epoch, spi_err, drops, hw_lost;
  uint8_t n_frames;
  gw_can_frame_t frames[GW_FAULT_FRAMES];
} gw_fault_record_t;

enum { GW_FAULT_E_RATE = 10 }; /* in addition to GW_STORE_* codes */

typedef struct
{
  const gw_flash_ops_t *ops;
  int8_t active_slot; /* -1 none */
  uint32_t generation;
  uint8_t written;    /* at least one write since boot: rate limit armed */
  uint32_t last_write_ms;
  uint32_t suppressed;
  uint8_t buf[GW_FAULT_RECORD_SIZE], verify[GW_FAULT_RECORD_SIZE];
} gw_fault_store_t;

void GwFaultRecord_Encode(const gw_fault_record_t *r, uint8_t out[GW_FAULT_RECORD_SIZE]); /* adds magic + CRC */
int GwFaultRecord_Decode(const uint8_t in[GW_FAULT_RECORD_SIZE], gw_fault_record_t *r); /* 0 = valid */
/* Fills the last (up to 8) blackbox frames into r. */
void GwFaultRecord_FromBlackbox(gw_fault_record_t *r, const gw_blackbox_t *bb);

/* Scans both slots; picks the newest valid generation. Returns number of valid slots (0..2). */
int GwFaultStore_Init(gw_fault_store_t *st, const gw_flash_ops_t *ops);
/* Persists r (generation assigned here) into the inactive slot. GW_FAULT_E_RATE if a write happened
 * less than 60 s ago (nothing touched), otherwise GW_STORE_OK / GW_STORE_E_*. */
int GwFaultStore_Save(gw_fault_store_t *st, gw_fault_record_t *r, uint32_t now_ms);
/* GET_FAULTS response: status u8 | valid u8 | suppressed u16 | newest record (184 B) | older (184 B).
 * Invalid / empty slots are sent as zeros. Returns length. */
uint16_t GwFaultStore_EncodeReport(gw_fault_store_t *st, uint8_t *out);

#endif
