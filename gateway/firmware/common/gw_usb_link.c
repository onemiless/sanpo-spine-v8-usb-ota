#include "gw_usb_link.h"

#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <string.h>

#define RX_SIZE 1024U /* power of two */

static uint8_t s_rx[RX_SIZE];
static volatile uint32_t s_rx_head, s_rx_tail;
static uint8_t s_tx[2][GW_USB_TX_BUF];
static uint32_t s_fill;     /* bytes pending in s_tx[s_cur] */
static uint8_t s_cur;
static volatile uint8_t s_in_flight;
static uint32_t s_queued;
static volatile uint32_t s_completed;

void GwUsbLink_OnRx(const uint8_t *data, uint32_t len)
{
  for (uint32_t i = 0; i < len; i++)
  {
    if (s_rx_head - s_rx_tail >= RX_SIZE) break; /* host waits for replies; overflow = host bug */
    s_rx[s_rx_head & (RX_SIZE - 1U)] = data[i];
    s_rx_head++;
  }
}

void GwUsbLink_OnTxComplete(uint32_t len)
{
  s_completed += len;
  s_in_flight = 0U;
}

void GwUsbLink_OnReset(void)
{
  /* Anything in flight is gone; count it as completed so the OTA gate cannot stall on it. */
  s_completed = s_queued - s_fill;
  s_in_flight = 0U;
}

int GwUsbLink_ReadByte(uint8_t *b)
{
  if (s_rx_head == s_rx_tail) return -1;
  *b = s_rx[s_rx_tail & (RX_SIZE - 1U)];
  s_rx_tail++;
  return 0;
}

uint32_t GwUsbLink_TxSpace(void) { return GW_USB_TX_BUF - s_fill; }

int GwUsbLink_Send(const uint8_t *data, uint32_t len)
{
  if (len > GwUsbLink_TxSpace()) return -1;
  memcpy(&s_tx[s_cur][s_fill], data, len);
  __disable_irq();
  s_fill += len;
  s_queued += len;
  __enable_irq();
  return 0;
}

void GwUsbLink_Poll(void)
{
  __disable_irq();
  if (s_fill == 0U || s_in_flight || !GwUsbLink_Configured())
  {
    __enable_irq();
    return;
  }
  uint8_t *buf = s_tx[s_cur];
  uint16_t len = (uint16_t)s_fill;
  s_cur ^= 1U;
  s_fill = 0U;
  s_in_flight = 1U;
  __enable_irq();

  if (CDC_Transmit_FS(buf, len) != USBD_OK)
  {
    __disable_irq();
    if (s_in_flight)
    {
      s_in_flight = 0U;
      if (s_fill == 0U)
      {
        s_cur ^= 1U;
        s_fill = len;
      }
    }
    __enable_irq();
  }
}

uint32_t GwUsbLink_TxQueued(void) { return s_queued; }
uint32_t GwUsbLink_TxCompleted(void) { return s_completed; }
int GwUsbLink_Configured(void) { return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED; }
