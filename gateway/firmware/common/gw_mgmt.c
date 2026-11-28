#include "gw_mgmt.h"

#include "gw_board.h"
#include "gw_config.h"
#include "gw_ota.h"
#include "gw_usb_link.h"
#include <string.h>

static const gw_mgmt_hooks_t *s_hooks;
static gw_ring_t *s_cap;
static gw_usb_parser_t s_parser;
static gw_cfg_session_t s_session;
static gw_ota_gate_t s_ota;
static uint32_t s_usb_session;
static uint8_t s_capture_mask;
static uint8_t s_out[GW_USB_MAX_FRAME];
static uint8_t s_payload[GW_USB_MAX_PAYLOAD];

/* Linked string for ELF verification: the text OTA command this firmware accepts. */
const char g_gw_at_ota[] __attribute__((used, section(".gw_markers"))) = "AT+OTA\r\n";

void GwMgmt_Init(const gw_mgmt_hooks_t *hooks, gw_ring_t *capture_ring)
{
  s_hooks = hooks;
  s_cap = capture_ring;
  GwUsbParser_Init(&s_parser);
}

uint8_t GwMgmt_CaptureMask(void) { return s_capture_mask; }

void GwMgmt_Capture(const gw_can_frame_t *f)
{
  if (s_capture_mask & (1U << f->port)) (void)GwRing_Push(s_cap, f);
}

_Static_assert(GW_USB_MAX_FRAME <= GW_USB_TX_BUF, "one reply must fit in the USB TX buffer");

static void reply(uint8_t type, uint8_t seq, const uint8_t *payload, uint16_t len)
{
  size_t n = GwUsb_Encode(s_out, sizeof(s_out), type, seq, payload, len);
  if (n) (void)GwUsbLink_Send(s_out, (uint32_t)n, s_usb_session);
}

static void reply_status(uint8_t type, uint8_t seq, uint8_t status)
{
  reply((uint8_t)(type | GW_RSP_FLAG), seq, &status, 1);
}

static uint32_t current_hash(void)
{
  const uint8_t *img = s_hooks->cfg_image();
  return img ? GwConfig_ImageHash(img) : 0U;
}

static void handle_identity(uint8_t seq)
{
  static const char product[] = "SANPO SPINE GW " GW_ROLE_NAME;
  char sn[13];
  uint8_t *p = s_payload;
  GwBoard_Serial(sn);
  p[0] = GW_MCU_ROLE;
  p[1] = GW_FW_VERSION_MAJOR;
  p[2] = GW_FW_VERSION_MINOR;
  p[3] = GW_FW_VERSION_PATCH;
  p[4] = GW_PHASE;
  p[5] = s_hooks->mode();
  memcpy(p + 6, sn, 12);
  gw_put_u32(p + 18, current_hash());
  p[22] = (uint8_t)(GwBoard_ResetFlags() >> 24);
  p[23] = (uint8_t)(sizeof(product) - 1U);
  memcpy(p + 24, product, sizeof(product) - 1U);
  reply(GW_CMD_GET_IDENTITY | GW_RSP_FLAG, seq, p, (uint16_t)(24U + sizeof(product) - 1U));
}

static void handle_status(uint8_t seq)
{
  gw_status_t st;
  memset(&st, 0, sizeof(st));
  s_hooks->fill_status(&st);
  st.role = GW_MCU_ROLE;
  st.capture_mask = s_capture_mask;
  st.uptime_ms = HAL_GetTick();
  st.drops += s_cap->drops;
  GwStatus_Encode(&st, s_payload);
  reply(GW_CMD_GET_STATUS | GW_RSP_FLAG, seq, s_payload, GW_STATUS_SIZE);
}

static void start_ota(uint8_t seq, int text)
{
  if (!GwOta_BootloaderValid())
  {
    if (text) (void)GwUsbLink_Send((const uint8_t *)"ERR BOOTLOADER\r\n", 16, s_usb_session);
    else reply_status(GW_CMD_ENTER_OTA, seq, GW_ST_BOOTLOADER_INVALID);
    return;
  }
  s_capture_mask = 0U; /* stop streaming so the ACK is the last thing sent */
  if (text) (void)GwUsbLink_Send((const uint8_t *)"OTA\r\n", 5, s_usb_session);
  else reply_status(GW_CMD_ENTER_OTA, seq, GW_ST_OK);
  GwOtaGate_Request(&s_ota, HAL_GetTick(), GwUsbLink_TxQueued());
}

static void handle_frame(const gw_usb_msg_t *m)
{
  const uint8_t *p = m->payload;
  switch (m->type)
  {
    case GW_CMD_GET_IDENTITY: handle_identity(m->seq); break;
    case GW_CMD_GET_STATUS: handle_status(m->seq); break;
    case GW_CMD_SET_CAPTURE:
      if (m->len != 2U) { reply_status(m->type, m->seq, GW_ST_BAD_LEN); break; }
      s_capture_mask = p[0] ? (uint8_t)(p[1] & 0x1EU) : 0U; /* bits 1..4 = CAN1..CAN4 */
      { uint8_t r[2] = {GW_ST_OK, s_capture_mask}; reply(GW_CMD_SET_CAPTURE | GW_RSP_FLAG, m->seq, r, 2); }
      break;
    case GW_CMD_CFG_BEGIN:
      if (!s_hooks->cfg_commit) { reply_status(m->type, m->seq, GW_ST_NOT_SUPPORTED); break; }
      if (m->len != 2U) { reply_status(m->type, m->seq, GW_ST_BAD_LEN); break; }
      reply_status(m->type, m->seq, GwCfgSession_Begin(&s_session, gw_get_u16(p)) == GW_CFG_OK ? GW_ST_OK : GW_ST_BAD_LEN);
      break;
    case GW_CMD_CFG_WRITE_CHUNK:
      if (!s_hooks->cfg_commit) { reply_status(m->type, m->seq, GW_ST_NOT_SUPPORTED); break; }
      if (!s_session.active) { reply_status(m->type, m->seq, GW_ST_NO_SESSION); break; }
      if (m->len < 3U || m->len > 2U + GW_USB_CFG_CHUNK) { reply_status(m->type, m->seq, GW_ST_BAD_LEN); break; }
      reply_status(m->type, m->seq,
                   GwCfgSession_Write(&s_session, gw_get_u16(p), p + 2, (uint16_t)(m->len - 2U)) == GW_CFG_OK
                       ? GW_ST_OK : GW_ST_BAD_OFFSET);
      break;
    case GW_CMD_CFG_COMMIT:
    {
      uint8_t r[6] = {GW_ST_NOT_SUPPORTED, 0, 0, 0, 0, 0};
      uint32_t hash = 0;
      if (s_hooks->cfg_commit)
      {
        static gw_config_t parsed;
        int rc = GwCfgSession_Commit(&s_session, &parsed); /* validates before anything touches Flash */
        r[0] = rc == GW_CFG_OK ? (uint8_t)s_hooks->cfg_commit(s_session.buf, &hash)
                               : (rc == GW_CFG_E_LEN ? GW_ST_NO_SESSION : GW_ST_CFG_INVALID);
        r[1] = (uint8_t)rc;
      }
      gw_put_u32(r + 2, hash);
      reply(GW_CMD_CFG_COMMIT | GW_RSP_FLAG, m->seq, r, 6);
      break;
    }
    case GW_CMD_CFG_ABORT:
      GwCfgSession_Abort(&s_session);
      reply_status(m->type, m->seq, GW_ST_OK);
      break;
    case GW_CMD_CFG_READ_CHUNK:
    {
      const uint8_t *img = s_hooks->cfg_image();
      if (m->len != 3U) { reply_status(m->type, m->seq, GW_ST_BAD_LEN); break; }
      uint16_t off = gw_get_u16(p), n = p[2] ? p[2] : 256U;
      if (!img) { reply_status(m->type, m->seq, GW_ST_NO_CONFIG); break; }
      if (off >= GW_CFG_IMAGE_SIZE) { reply_status(m->type, m->seq, GW_ST_BAD_OFFSET); break; }
      if (n > GW_CFG_IMAGE_SIZE - off) n = (uint16_t)(GW_CFG_IMAGE_SIZE - off);
      s_payload[0] = GW_ST_OK;
      gw_put_u16(s_payload + 1, off);
      gw_put_u16(s_payload + 3, GW_CFG_IMAGE_SIZE);
      memcpy(s_payload + 5, img + off, n);
      reply(GW_CMD_CFG_READ_CHUNK | GW_RSP_FLAG, m->seq, s_payload, (uint16_t)(5U + n));
      break;
    }
    case GW_CMD_GET_CAN1_ERRORS:
      if (GW_MCU_ROLE != 2) { reply_status(m->type, m->seq, GW_ST_NOT_SUPPORTED); break; }
      /* fall through */
    case GW_CMD_GET_TELEMETRY:
    case GW_CMD_BLACKBOX_CTRL:
    case GW_CMD_BLACKBOX_READ:
    case GW_CMD_GET_FAULTS:
    case GW_CMD_FEATURE_SETTINGS:
    case GW_CMD_T2CAN_THERMAL:
    case GW_CMD_GET_T2CAN:
      if (!s_hooks->diag) { reply_status(m->type, m->seq, GW_ST_NOT_SUPPORTED); break; }
      reply((uint8_t)(m->type | GW_RSP_FLAG), m->seq, s_payload, s_hooks->diag(m->type, p, m->len, s_payload));
      break;
    case GW_CMD_ENTER_OTA:
    {
      int st = GwUsb_CheckEnterOta(p, m->len, GW_MCU_ROLE); /* wrong-role OTA rejected here */
      if (st != GW_ST_OK) reply_status(m->type, m->seq, (uint8_t)st);
      else start_ota(m->seq, 0);
      break;
    }
    default:
    {
      uint8_t r[2] = {GW_ST_UNKNOWN_CMD, m->type};
      reply(GW_RSP_ERROR, m->seq, r, 2);
      break;
    }
  }
}

static void stream_capture(void)
{
  gw_can_frame_t f;
  while (GwRing_Count(s_cap) && GwUsbLink_TxSpace() >= GW_USB_OVERHEAD + 1U + GW_FRAME_RECORD_SIZE)
  {
    uint32_t room = (GwUsbLink_TxSpace() - GW_USB_OVERHEAD - 1U) / GW_FRAME_RECORD_SIZE;
    if (room > GW_USB_CAPTURE_MAX_FRAMES) room = GW_USB_CAPTURE_MAX_FRAMES;
    uint8_t n = 0;
    while (n < room && GwRing_Pop(s_cap, &f) == 0) GwFrame_Encode(&s_payload[1 + n++ * GW_FRAME_RECORD_SIZE], &f);
    s_payload[0] = n;
    size_t len = GwUsb_Encode(s_out, sizeof(s_out), GW_EVT_CAN_FRAME, 0, s_payload,
                              (uint16_t)(1U + n * GW_FRAME_RECORD_SIZE));
    if (GwUsbLink_Send(s_out, (uint32_t)len, s_usb_session) != 0) return;
  }
}

void GwMgmt_Process(void)
{
  uint8_t b;
  gw_usb_msg_t msg;
  GwUsbLink_Poll();
  uint32_t completed = GwUsbLink_TxCompleted();
  uint32_t session = GwUsbLink_Session();
  int configured = GwUsbLink_Configured();
  if (s_ota.state != GW_OTA_IDLE)
  {
    if (GwOtaGate_Poll(&s_ota, HAL_GetTick(), completed, !configured || session != s_usb_session))
      GwOta_EnterBootloader();
    return; /* no further commands or streaming once OTA is committed */
  }
  if (session != s_usb_session || !configured)
  {
    s_usb_session = session;
    s_capture_mask = 0U;
    GwUsbParser_Init(&s_parser);
    GwCfgSession_Abort(&s_session);
    s_cap->tail = s_cap->head;
  }
  if (!configured) return;
  /* Reserve space before dispatching a command, including those that change Flash or request DFU. */
  for (int budget = 0; budget < 512 && GwUsbLink_TxSpace() >= GW_USB_MAX_FRAME &&
                       GwUsbLink_ReadByte(&b, s_usb_session) == 0; budget++)
  {
    char line[64];
    switch (GwUsbParser_Feed(&s_parser, b, &msg))
    {
      case GW_USB_EV_AT_VER:
      {
        static const char head[] = "SANPO-GW " GW_ROLE_NAME " V";
        uint32_t n = sizeof(head) - 1U;
        memcpy(line, head, n);
        line[n++] = (char)('0' + GW_FW_VERSION_MAJOR);
        line[n++] = '.';
        line[n++] = (char)('0' + GW_FW_VERSION_MINOR);
        line[n++] = '.';
        line[n++] = (char)('0' + GW_FW_VERSION_PATCH);
        memcpy(line + n, " PHASE", 6);
        n += 6U;
        line[n++] = (char)('0' + GW_PHASE);
        memcpy(line + n, " SN=", 4);
        n += 4U;
        GwBoard_Serial(line + n); /* 12 hex chars + NUL */
        n += 12U;
        line[n++] = '\r';
        line[n++] = '\n';
        (void)GwUsbLink_Send((const uint8_t *)line, n, s_usb_session);
        break;
      }
      case GW_USB_EV_AT_OTA: start_ota(0, 1); return;
      case GW_USB_EV_AT_UNKNOWN: (void)GwUsbLink_Send((const uint8_t *)"ERR\r\n", 5, s_usb_session); break;
      case GW_USB_EV_FRAME: handle_frame(&msg); if (s_ota.state != GW_OTA_IDLE) return; break;
      case GW_USB_EV_BAD_FRAME: { uint8_t r[2] = {GW_ST_BAD_CRC, 0}; reply(GW_RSP_ERROR, 0, r, 2); break; }
      default: break;
    }
  }
  GwUsbLink_Poll();
  if (s_capture_mask && GwUsbLink_TxSpace() >= GW_USB_MAX_FRAME)
  {
    stream_capture();
    GwUsbLink_Poll();
  }
}
