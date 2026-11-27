#include "gw_mgmt.h"
#include "gw_usb_link.h"

#include <assert.h>
#include <setjmp.h>
#include <string.h>

static uint32_t tick, fill, queued, completed, session, read_index, request_len;
static int configured = 1;
static uint8_t request[GW_USB_MAX_FRAME], tx[GW_USB_TX_BUF];
static jmp_buf reset;
static int reset_due;
static uint32_t tick_reads;
static unsigned status_requests;
static int reset_on_read;

uint32_t HAL_GetTick(void) { tick_reads++; return tick; }
void GwBoard_Serial(char out[13]) { memcpy(out, "123456789012", 13); }
uint32_t GwBoard_ResetFlags(void) { return 0; }
uint8_t GwOta_BootloaderValid(void) { return 1; }
void GwOta_EnterBootloader(void) { longjmp(reset, 1); }
int GwUsbLink_Configured(void) { return configured; }
uint32_t GwUsbLink_Session(void) { return session; }
uint32_t GwUsbLink_TxSpace(void) { return GW_USB_TX_BUF - fill; }
uint32_t GwUsbLink_TxQueued(void) { return queued; }
uint32_t GwUsbLink_TxCompleted(void) { return completed; }
void GwUsbLink_Poll(void) {}
int GwUsbLink_ReadByte(uint8_t *b, uint32_t expected_session)
{
  if (reset_on_read && read_index == 4)
  {
    reset_on_read = 0;
    session++; /* next byte belongs to a freshly enumerated CDC session */
  }
  if (expected_session != session || read_index == request_len) return -1;
  *b = request[read_index++];
  return 0;
}
int GwUsbLink_Send(const uint8_t *data, uint32_t len, uint32_t expected_session)
{
  if (expected_session != session || len > GwUsbLink_TxSpace()) return -1;
  memcpy(tx + fill, data, len);
  fill += len;
  queued += len;
  return 0;
}

static void status(gw_status_t *st) { status_requests++; st->mode = GW_MODE_SAFE_LISTEN; }
static const gw_mgmt_hooks_t hooks = {.fill_status = status};

int main(int argc, char **argv)
{
  gw_can_frame_t frames[2];
  gw_ring_t ring;
  GwRing_Init(&ring, frames, 2);
  GwMgmt_Init(&hooks, &ring);

  if (argc > 1 && strcmp(argv[1], "reset-during-command") == 0)
  {
    memcpy(request, "AT+OTA\r\n", 8);
    request_len = 8;
    reset_on_read = 1;
    GwMgmt_Process();
    assert(session == 1 && read_index == 4 && fill == 0);
    read_index = 0;
    request_len = (uint32_t)GwUsb_Encode(request, sizeof(request), GW_CMD_GET_STATUS, 45, NULL, 0);
    GwMgmt_Process();
    assert(status_requests == 1 && tx[2] == (GW_CMD_GET_STATUS | GW_RSP_FLAG) && tx[3] == 45);
    return 0;
  }

  fill = queued = GW_USB_TX_BUF;
  request_len = (uint32_t)GwUsb_Encode(request, sizeof(request), GW_CMD_GET_STATUS, 42, NULL, 0);
  GwMgmt_Process();
  assert(tick_reads <= 1 && status_requests == 0 && read_index == 0); /* neither spin nor drop the reply */
  completed = queued;
  fill = 0;
  GwMgmt_Process();
  assert(status_requests == 1 && read_index == request_len && tx[2] == (GW_CMD_GET_STATUS | GW_RSP_FLAG) && tx[3] == 42);

  /* Queue the OTA command behind a full IN buffer. */
  int binary = argc > 1 && strcmp(argv[1], "binary") == 0;
  if (binary)
  {
    const uint8_t payload[] = {GW_OTA_MAGIC0, GW_OTA_MAGIC1, GW_ROLE_MCU1};
    request_len = (uint32_t)GwUsb_Encode(request, sizeof(request), GW_CMD_ENTER_OTA, 43, payload, sizeof(payload));
  }
  else
  {
    memcpy(request, "AT+OTA\r\n", 8);
    request_len = 8;
  }
  read_index = 0;
  fill = GW_USB_TX_BUF;
  GwMgmt_Process();
  assert(read_index == 0);
  completed = queued;
  fill = 0;
  GwMgmt_Process();
  assert(read_index == request_len);
  if (binary) assert(fill == GW_USB_OVERHEAD + 1 && tx[2] == (GW_CMD_ENTER_OTA | GW_RSP_FLAG) &&
                     tx[3] == 43 && tx[6] == GW_ST_OK);
  else assert(fill == 5 && memcmp(tx, "OTA\r\n", 5) == 0);

  if (setjmp(reset)) return reset_due ? 0 : 1;
  tick += 2000; /* the connected host may still be draining USB IN */
  GwMgmt_Process();
  if (argc > 1 && strcmp(argv[1], "stalled-in") == 0)
  {
    tick += 7999;
    GwMgmt_Process();
    tick++;
    reset_due = 1;
    GwMgmt_Process();
    return 1;
  }
  if (argc > 1 && strcmp(argv[1], "disconnect") == 0)
  {
    reset_due = 1;
    session++; /* ACK discarded by USB reset, then the host reconnects */
    completed = queued; /* accounting must not mistake this for an IN completion */
  }
  else completed = queued;
  GwMgmt_Process();
  reset_due = 1;
  tick += 100;
  GwMgmt_Process();
  return 1; /* the firmware should have entered DFU */
}
