/* R5 offline narrow-ID blackbox: 512-frame RAM ring of car frames whose ID is a fingerprint or a
 * forward-rule ID. Freezes automatically on a fault or manually over USB; readout is chunked. */
#ifndef GW_BLACKBOX_H
#define GW_BLACKBOX_H

#include "gw_types.h"

#define GW_BB_SLOTS     512U
#define GW_BB_PAGE      24U /* records per BLACKBOX_READ response: 8 + 24 * 18 = 440 B */

/* Freeze / fault reasons (shared with the R6 fault snapshot). */
enum { GW_FAULT_NONE = 0, GW_FAULT_BUS_OFF = 1, GW_FAULT_LINE_AMBIGUOUS = 2, GW_FAULT_LINE_MISMATCH = 3,
       GW_FAULT_MANUAL = 0x10 };
enum { GW_BB_OP_FREEZE = 1, GW_BB_OP_RESUME = 2, GW_BB_OP_CLEAR = 3 };

typedef struct
{
  gw_can_frame_t f[GW_BB_SLOTS];
  uint32_t head;  /* total frames recorded since clear (free running) */
  uint8_t frozen, reason, wrapped;
} gw_blackbox_t;

void GwBlackbox_Clear(gw_blackbox_t *bb);
void GwBlackbox_Record(gw_blackbox_t *bb, const gw_can_frame_t *f); /* no-op while frozen */
void GwBlackbox_Freeze(gw_blackbox_t *bb, uint8_t reason);          /* first reason sticks */
void GwBlackbox_Resume(gw_blackbox_t *bb);
uint16_t GwBlackbox_Count(const gw_blackbox_t *bb);
/* idx 0 = oldest retained frame. Returns 0 on success. */
int GwBlackbox_Get(const gw_blackbox_t *bb, uint16_t idx, gw_can_frame_t *f);
/* BLACKBOX_CTRL response: status u8 | frozen u8 | reason u8 | count u16. Returns length (5). */
uint16_t GwBlackbox_EncodeState(const gw_blackbox_t *bb, uint8_t *out);
/* BLACKBOX_READ response: state (5 B) | start u16 | n u8 | n x 18-byte records. Returns length. */
uint16_t GwBlackbox_EncodePage(const gw_blackbox_t *bb, uint16_t start, uint8_t *out);

#endif
