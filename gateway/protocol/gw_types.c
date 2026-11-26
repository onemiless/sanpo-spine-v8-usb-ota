#include "gw_types.h"

#include <string.h>

void GwFrame_Encode(uint8_t *out, const gw_can_frame_t *f)
{
  uint32_t id = f->id & ((f->flags & GW_FRAME_FLAG_EXT) ? 0x1FFFFFFFUL : 0x7FFUL);
  if (f->flags & GW_FRAME_FLAG_EXT) id |= 0x80000000UL;
  if (f->flags & GW_FRAME_FLAG_RTR) id |= 0x40000000UL;
  if (f->flags & GW_FRAME_FLAG_TX) id |= 0x20000000UL;
  gw_put_u32(out, f->ts_us);
  gw_put_u32(out + 4, id);
  out[8] = f->port;
  out[9] = f->dlc;
  memcpy(out + 10, f->data, 8);
}

int GwFrame_Decode(const uint8_t *in, gw_can_frame_t *f)
{
  uint32_t id = gw_get_u32(in + 4);
  memset(f, 0, sizeof(*f));
  f->ts_us = gw_get_u32(in);
  f->flags = (uint8_t)(((id & 0x80000000UL) ? GW_FRAME_FLAG_EXT : 0U) |
                       ((id & 0x40000000UL) ? GW_FRAME_FLAG_RTR : 0U) |
                       ((id & 0x20000000UL) ? GW_FRAME_FLAG_TX : 0U));
  f->id = id & ((f->flags & GW_FRAME_FLAG_EXT) ? 0x1FFFFFFFUL : 0x7FFUL);
  if (!(f->flags & GW_FRAME_FLAG_EXT) && (id & 0x1FFFF800UL)) return -1;
  f->port = in[8];
  f->dlc = in[9];
  if (f->port < GW_PORT_CAN1 || f->port > GW_PORT_CAN4 || f->dlc > 15U) return -1; /* classic DLC 9..15 = 8 data bytes */
  memcpy(f->data, in + 10, 8);
  return 0;
}

static void hex_nibbles(uint32_t value, char *out, unsigned count)
{
  for (unsigned i = 0; i < count; i++)
  {
    uint32_t n = value >> 28;
    out[i] = (char)(n < 0xAU ? ('0' + n) : ('A' + n - 10U));
    value <<= 4;
  }
}

void GwSerial_Format(uint32_t uid0, uint32_t uid1, uint32_t uid2, char out[13])
{
  hex_nibbles(uid0 + uid2, out, 8U); /* DEVICE_ID1 + DEVICE_ID3 */
  hex_nibbles(uid1, out + 8, 4U);    /* DEVICE_ID2, top 16 bits */
  out[12] = '\0';
}
