#include "gw_fault_store.h"

#include "gw_crc.h"
#include <string.h>

#if (GW_FAULT_RECORD_SIZE % 8U) != 0U || 40U + GW_FAULT_FRAMES * GW_FRAME_RECORD_SIZE != GW_FAULT_RECORD_SIZE
#error "Fault record layout mismatch"
#endif

static const uint32_t fault_addr[2] = {GW_FLASH_FAULT_SLOT_A, GW_FLASH_FAULT_SLOT_B};

void GwFaultRecord_Encode(const gw_fault_record_t *r, uint8_t out[GW_FAULT_RECORD_SIZE])
{
  memset(out, 0, GW_FAULT_RECORD_SIZE);
  gw_put_u32(out, GW_FAULT_MAGIC);
  gw_put_u32(out + 4, r->generation);
  out[8] = r->reason;
  out[9] = r->line_state;
  out[10] = r->bus_off_mask;
  out[11] = r->passive_mask;
  gw_put_u32(out + 12, r->uptime_ms);
  gw_put_u32(out + 16, r->map_epoch);
  gw_put_u32(out + 20, r->spi_err);
  gw_put_u32(out + 24, r->drops);
  gw_put_u32(out + 28, r->hw_lost);
  out[32] = r->n_frames > GW_FAULT_FRAMES ? GW_FAULT_FRAMES : r->n_frames;
  for (unsigned i = 0; i < out[32]; i++) GwFrame_Encode(out + 36 + i * GW_FRAME_RECORD_SIZE, &r->frames[i]);
  gw_put_u32(out + GW_FAULT_RECORD_SIZE - 4U, GwCrc32(out, GW_FAULT_RECORD_SIZE - 4U));
}

int GwFaultRecord_Decode(const uint8_t in[GW_FAULT_RECORD_SIZE], gw_fault_record_t *r)
{
  if (gw_get_u32(in) != GW_FAULT_MAGIC || in[32] > GW_FAULT_FRAMES ||
      GwCrc32(in, GW_FAULT_RECORD_SIZE - 4U) != gw_get_u32(in + GW_FAULT_RECORD_SIZE - 4U))
    return -1;
  memset(r, 0, sizeof(*r));
  r->generation = gw_get_u32(in + 4);
  r->reason = in[8];
  r->line_state = in[9];
  r->bus_off_mask = in[10];
  r->passive_mask = in[11];
  r->uptime_ms = gw_get_u32(in + 12);
  r->map_epoch = gw_get_u32(in + 16);
  r->spi_err = gw_get_u32(in + 20);
  r->drops = gw_get_u32(in + 24);
  r->hw_lost = gw_get_u32(in + 28);
  r->n_frames = in[32];
  for (unsigned i = 0; i < r->n_frames; i++)
    if (GwFrame_Decode(in + 36 + i * GW_FRAME_RECORD_SIZE, &r->frames[i]) != 0) return -1;
  return 0;
}

void GwFaultRecord_FromBlackbox(gw_fault_record_t *r, const gw_blackbox_t *bb)
{
  uint16_t n = GwBlackbox_Count(bb), first = (uint16_t)(n > GW_FAULT_FRAMES ? n - GW_FAULT_FRAMES : 0U);
  r->n_frames = 0U;
  for (uint16_t i = first; i < n; i++) (void)GwBlackbox_Get(bb, i, &r->frames[r->n_frames++]);
}

/* 0 = valid record read into st->buf */
static int read_slot(gw_fault_store_t *st, int slot, gw_fault_record_t *r)
{
  return st->ops->read(st->ops->ctx, fault_addr[slot], st->buf, GW_FAULT_RECORD_SIZE) != 0 ? -1
                                                                                         : GwFaultRecord_Decode(st->buf, r);
}

int GwFaultStore_Init(gw_fault_store_t *st, const gw_flash_ops_t *ops)
{
  static gw_fault_record_t r;
  uint32_t gen[2] = {0, 0};
  int valid[2];
  memset(st, 0, sizeof(*st));
  st->ops = ops;
  st->active_slot = -1;
  for (int i = 0; i < 2; i++)
  {
    valid[i] = read_slot(st, i, &r) == 0;
    gen[i] = r.generation;
  }
  int pick = (valid[0] && valid[1]) ? ((int32_t)(gen[1] - gen[0]) > 0 ? 1 : 0) : (valid[1] ? 1 : (valid[0] ? 0 : -1));
  if (pick >= 0)
  {
    st->active_slot = (int8_t)pick;
    st->generation = gen[pick];
  }
  return valid[0] + valid[1];
}

int GwFaultStore_Save(gw_fault_store_t *st, gw_fault_record_t *r, uint32_t now_ms)
{
  if (!st->ops) return GW_STORE_E_IO;
  if (st->written && (uint32_t)(now_ms - st->last_write_ms) < GW_FAULT_MIN_INTERVAL_MS)
  {
    st->suppressed++;
    return GW_FAULT_E_RATE;
  }
  int target = st->active_slot == 0 ? 1 : 0; /* never overwrite the newest snapshot */
  uint32_t addr = fault_addr[target];
  if (!GwFlash_RangeWritable(addr, GW_FLASH_PAGE_SIZE) || addr >= GW_FLASH_CFG_SLOT_A) return GW_STORE_E_BOUNDS;
  /* Arm the rate limit before touching Flash: a failing write must not retry in a tight loop. */
  st->written = 1U;
  st->last_write_ms = now_ms;
  r->generation = st->generation + 1U;
  GwFaultRecord_Encode(r, st->buf);
  if (st->ops->erase_page(st->ops->ctx, addr) != 0) return GW_STORE_E_IO;
  if (st->ops->program(st->ops->ctx, addr, st->buf, GW_FAULT_RECORD_SIZE) != 0) return GW_STORE_E_IO;
  if (st->ops->read(st->ops->ctx, addr, st->verify, GW_FAULT_RECORD_SIZE) != 0 ||
      memcmp(st->verify, st->buf, GW_FAULT_RECORD_SIZE) != 0)
    return GW_STORE_E_VERIFY;
  st->active_slot = (int8_t)target;
  st->generation = r->generation;
  return GW_STORE_OK;
}

uint16_t GwFaultStore_EncodeReport(gw_fault_store_t *st, uint8_t *out)
{
  static gw_fault_record_t r;
  uint8_t valid = 0;
  memset(out, 0, 4U + 2U * GW_FAULT_RECORD_SIZE);
  if (st->ops && st->active_slot >= 0)
  {
    int order[2] = {st->active_slot, 1 - st->active_slot};
    for (int k = 0; k < 2; k++)
      if (read_slot(st, order[k], &r) == 0) memcpy(out + 4 + (valid++) * GW_FAULT_RECORD_SIZE, st->buf, GW_FAULT_RECORD_SIZE);
  }
  out[1] = valid;
  gw_put_u16(out + 2, (uint16_t)(st->suppressed > 0xFFFFU ? 0xFFFFU : st->suppressed));
  return (uint16_t)(4U + 2U * GW_FAULT_RECORD_SIZE);
}
