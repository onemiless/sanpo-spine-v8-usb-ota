#include "gw_usb_proto.h"

#include "gw_crc.h"
#include <string.h>

enum { P_IDLE = 0, P_SOF1, P_HEADER, P_BODY, P_TEXT };

void GwUsbParser_Init(gw_usb_parser_t *p) { memset(p, 0, sizeof(*p)); }

int GwUsbParser_Feed(gw_usb_parser_t *p, uint8_t b, gw_usb_msg_t *msg)
{
  switch (p->state)
  {
    case P_IDLE:
      if (b == GW_USB_SOF0) p->state = P_SOF1;
      else if (b == 'A') { p->line[0] = 'A'; p->line_len = 1U; p->state = P_TEXT; }
      return GW_USB_EV_NONE;
    case P_TEXT:
      if (p->line_len >= sizeof(p->line)) { p->state = P_IDLE; return GW_USB_EV_AT_UNKNOWN; }
      p->line[p->line_len++] = (char)b;
      if (b != '\n') return GW_USB_EV_NONE;
      p->state = P_IDLE;
      if (p->line_len == 8U && memcmp(p->line, "AT+VER\r\n", 8) == 0) return GW_USB_EV_AT_VER;
      if (p->line_len == 8U && memcmp(p->line, "AT+OTA\r\n", 8) == 0) return GW_USB_EV_AT_OTA;
      return GW_USB_EV_AT_UNKNOWN;
    case P_SOF1:
      if (b == GW_USB_SOF1) { p->state = P_HEADER; p->pos = 0U; }
      else if (b != GW_USB_SOF0) p->state = P_IDLE;
      return GW_USB_EV_NONE;
    case P_HEADER:
      p->buf[p->pos++] = b;
      if (p->pos < 4U) return GW_USB_EV_NONE;
      p->need = (uint16_t)(4U + gw_get_u16(p->buf + 2) + 2U);
      if (gw_get_u16(p->buf + 2) > GW_USB_MAX_PAYLOAD) { p->state = P_IDLE; return GW_USB_EV_BAD_FRAME; }
      p->state = P_BODY;
      return GW_USB_EV_NONE;
    case P_BODY:
      p->buf[p->pos++] = b;
      if (p->pos < p->need) return GW_USB_EV_NONE;
      p->state = P_IDLE;
      if (GwCrc16(p->buf, (size_t)p->need - 2U) != gw_get_u16(p->buf + p->need - 2U)) return GW_USB_EV_BAD_FRAME;
      msg->type = p->buf[0];
      msg->seq = p->buf[1];
      msg->len = gw_get_u16(p->buf + 2);
      msg->payload = p->buf + 4;
      return GW_USB_EV_FRAME;
    default:
      p->state = P_IDLE;
      return GW_USB_EV_NONE;
  }
}

size_t GwUsb_Encode(uint8_t *out, size_t cap, uint8_t type, uint8_t seq, const uint8_t *payload, uint16_t len)
{
  size_t total = (size_t)len + GW_USB_OVERHEAD;
  if (len > GW_USB_MAX_PAYLOAD || total > cap) return 0U;
  out[0] = GW_USB_SOF0;
  out[1] = GW_USB_SOF1;
  out[2] = type;
  out[3] = seq;
  gw_put_u16(out + 4, len);
  if (len) memmove(out + 6, payload, len);
  gw_put_u16(out + 6 + len, GwCrc16(out + 2, (size_t)len + 4U));
  return total;
}

int GwUsb_CheckEnterOta(const uint8_t *payload, uint16_t len, uint8_t my_role)
{
  if (len != 3U) return GW_ST_BAD_LEN;
  if (payload[0] != GW_OTA_MAGIC0 || payload[1] != GW_OTA_MAGIC1) return GW_ST_BAD_MAGIC;
  if (payload[2] != my_role) return GW_ST_WRONG_ROLE;
  return GW_ST_OK;
}

void GwOtaGate_Request(gw_ota_gate_t *g, uint32_t now_ms, uint32_t tx_mark)
{
  if (g->state != GW_OTA_IDLE) return;
  g->state = GW_OTA_WAIT_TX;
  g->request_ms = now_ms;
  g->tx_mark = tx_mark;
}

int GwOtaGate_Poll(gw_ota_gate_t *g, uint32_t now_ms, uint32_t tx_completed, int host_gone)
{
  if (g->state == GW_OTA_WAIT_TX)
  {
    if (host_gone) return (uint32_t)(now_ms - g->request_ms) >= GW_OTA_FALLBACK_MS;
    if ((int32_t)(tx_completed - g->tx_mark) >= 0) { g->state = GW_OTA_COUNTDOWN; g->tx_done_ms = now_ms; }
    else if ((uint32_t)(now_ms - g->request_ms) >= GW_OTA_MAX_WAIT_MS) return 1;
  }
  return g->state == GW_OTA_COUNTDOWN && (uint32_t)(now_ms - g->tx_done_ms) >= GW_OTA_RESET_DELAY_MS;
}

uint32_t gw_restore_counts[GW_RS_COUNT];

void GwStatus_Encode(const gw_status_t *s, uint8_t out[GW_STATUS_SIZE])
{
  out[0] = s->role;
  out[1] = s->mode;
  out[2] = s->line_state;
  memcpy(out + 3, s->port_of_bus, 3);
  gw_put_u32(out + 6, s->config_hash);
  gw_put_u32(out + 10, s->map_epoch);
  gw_put_u32(out + 14, s->uptime_ms);
  for (unsigned i = 0; i < 4; i++) gw_put_u32(out + 18 + 4 * i, s->rx_frames[i]);
  gw_put_u32(out + 34, s->drops);
  out[38] = s->bus_off_mask;
  out[39] = s->passive_mask;
  gw_put_u32(out + 40, s->spi_ok);
  gw_put_u32(out + 44, s->spi_err);
  out[48] = s->peer_seen;
  out[49] = s->peer_cfg_synced;
  out[50] = s->capture_mask;
  gw_put_u32(out + 51, s->tx_frames);
  gw_put_u32(out + 55, s->hw_lost);
  gw_put_u32(out + 59, s->forwarded);
  gw_put_u32(out + 63, s->remapped);
  gw_put_u32(out + 67, s->tx_drops);
  gw_put_u32(out + 71, s->rev_forwarded);
  gw_put_u32(out + 75, s->rev_remapped);
  gw_put_u32(out + 79, s->rev_drops);
  gw_put_u32(out + 83, s->rev_rejected);
  out[87] = s->car_tx_mask;
  for (unsigned i = 0; i < GW_RS_COUNT; i++) gw_put_u32(out + 88U + 4U * i, gw_restore_counts[i]);
}
