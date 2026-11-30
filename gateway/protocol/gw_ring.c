#include "gw_ring.h"

int GwRing_Init(gw_ring_t *r, gw_can_frame_t *storage, uint32_t slots)
{
  if (!r || !storage || slots < 2U || (slots & (slots - 1U))) return -1;
  r->buf = storage;
  r->mask = slots - 1U;
  r->head = r->tail = r->drops = 0U;
  return 0;
}

uint32_t GwRing_Count(const gw_ring_t *r)
{
  return __atomic_load_n(&r->head, __ATOMIC_ACQUIRE) - __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);
}

uint32_t GwRing_DiscardTlssc(gw_ring_t *q)
{
  uint32_t dropped = 0U;
  gw_can_frame_t f;
  for (uint32_t n = GwRing_Count(q); n > 0; n--)
  {
    (void)GwRing_Pop(q, &f);
    if (f.tlssc_overlay) dropped++;
    else (void)GwRing_Push(q, &f);
  }
  return dropped;
}

uint32_t GwRing_DiscardId(gw_ring_t *q, uint32_t id)
{
  uint32_t dropped = 0U;
  gw_can_frame_t f;
  for (uint32_t n = GwRing_Count(q); n > 0; n--)
  {
    (void)GwRing_Pop(q, &f);
    if (f.id == id) dropped++;
    else (void)GwRing_Push(q, &f);
  }
  return dropped;
}

uint32_t GwRing_Free(const gw_ring_t *r) { return r->mask + 1U - GwRing_Count(r); }

int GwRing_Push(gw_ring_t *r, const gw_can_frame_t *f)
{
  uint32_t head = r->head;
  if (head - __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE) > r->mask)
  {
    r->drops++;
    return -1;
  }
  r->buf[head & r->mask] = *f;
  __atomic_store_n(&r->head, head + 1U, __ATOMIC_RELEASE);
  return 0;
}

int GwRing_Pop(gw_ring_t *r, gw_can_frame_t *f)
{
  uint32_t tail = r->tail;
  if (__atomic_load_n(&r->head, __ATOMIC_ACQUIRE) == tail) return -1;
  *f = r->buf[tail & r->mask];
  __atomic_store_n(&r->tail, tail + 1U, __ATOMIC_RELEASE);
  return 0;
}
