#include "gw_blackbox.h"

#include <string.h>

void GwBlackbox_Clear(gw_blackbox_t *bb)
{
  bb->head = 0U;
  bb->frozen = 0U;
  bb->reason = GW_FAULT_NONE;
  bb->wrapped = 0U;
}

void GwBlackbox_Record(gw_blackbox_t *bb, const gw_can_frame_t *f)
{
  if (bb->frozen) return;
  bb->f[bb->head % GW_BB_SLOTS] = *f;
  bb->head++;
  if (bb->head >= GW_BB_SLOTS) bb->wrapped = 1U;
}

void GwBlackbox_Freeze(gw_blackbox_t *bb, uint8_t reason)
{
  if (bb->frozen) return;
  bb->frozen = 1U;
  bb->reason = reason;
}

void GwBlackbox_Resume(gw_blackbox_t *bb)
{
  bb->frozen = 0U;
  bb->reason = GW_FAULT_NONE;
}

uint16_t GwBlackbox_Count(const gw_blackbox_t *bb)
{
  return bb->wrapped ? GW_BB_SLOTS : (uint16_t)bb->head;
}

int GwBlackbox_Get(const gw_blackbox_t *bb, uint16_t idx, gw_can_frame_t *f)
{
  uint16_t n = GwBlackbox_Count(bb);
  if (idx >= n) return -1;
  *f = bb->f[(bb->head - n + idx) % GW_BB_SLOTS];
  return 0;
}

uint16_t GwBlackbox_EncodeState(const gw_blackbox_t *bb, uint8_t *out)
{
  out[0] = 0U;
  out[1] = bb->frozen;
  out[2] = bb->reason;
  gw_put_u16(out + 3, GwBlackbox_Count(bb));
  return 5U;
}

uint16_t GwBlackbox_EncodePage(const gw_blackbox_t *bb, uint16_t start, uint8_t *out)
{
  gw_can_frame_t f;
  uint8_t n = 0;
  (void)GwBlackbox_EncodeState(bb, out);
  gw_put_u16(out + 5, start);
  while (n < GW_BB_PAGE && GwBlackbox_Get(bb, (uint16_t)(start + n), &f) == 0)
  {
    GwFrame_Encode(out + 8 + n * GW_FRAME_RECORD_SIZE, &f);
    n++;
  }
  out[7] = n;
  return (uint16_t)(8U + n * GW_FRAME_RECORD_SIZE);
}
