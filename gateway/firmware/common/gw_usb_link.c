#include "gw_usb_link.h"

#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <string.h>

#define RX_SIZE 1024U /* power of two */

static uint8_t s_rx[RX_SIZE];
static volatile uint32_t s_rx_head, s_rx_tail;
static volatile uint8_t s_rx_paused;
static volatile uint32_t s_session;
static uint8_t s_tx[2][GW_USB_TX_BUF];
static volatile uint32_t s_fill; /* bytes pending in s_tx[s_cur] */
static uint8_t s_cur;
static volatile uint8_t s_in_flight;
static volatile uint32_t s_queued;
static volatile uint32_t s_completed;

/* Only the USB ISR (CDC callbacks) shares this state: mask that one line instead of every interrupt,
 * so FDCAN RX (3-deep FIFO) and SPI DMA are never delayed by the USB path. */
static uint32_t usb_lock(void)
{
  uint32_t on = NVIC_GetEnableIRQ(USB_UCPD1_2_IRQn);
  NVIC_DisableIRQ(USB_UCPD1_2_IRQn); /* CMSIS adds DSB + ISB: no USB ISR runs past this point */
  return on;
}
static void usb_unlock(uint32_t on)
{
  if (on) NVIC_EnableIRQ(USB_UCPD1_2_IRQn);
}

void GwUsbLink_OnRx(const uint8_t *data, uint32_t len)
{
  for (uint32_t i = 0; i < len; i++)
  {
    s_rx[s_rx_head & (RX_SIZE - 1U)] = data[i];
    s_rx_head++;
  }
  /* Reserve one full OUT packet before re-arming. The host will retry on USB NAK. */
  s_rx_paused = s_rx_head - s_rx_tail > RX_SIZE - CDC_DATA_FS_MAX_PACKET_SIZE;
  if (!s_rx_paused) (void)USBD_CDC_ReceivePacket(&hUsbDeviceFS);
}

void GwUsbLink_OnTxComplete(uint32_t len)
{
  s_completed += len;
  s_in_flight = 0U;
}

void GwUsbLink_OnReset(void)
{
  s_session++;
  s_rx_tail = s_rx_head;
  s_rx_paused = 0U;
  s_fill = 0U;
  s_completed = s_queued; /* new CDC session starts with no bytes outstanding */
  s_in_flight = 0U;
}

int GwUsbLink_ReadByte(uint8_t *b, uint32_t session)
{
  uint32_t irq = usb_lock();
  if (session != s_session || s_rx_head == s_rx_tail)
  {
    usb_unlock(irq);
    return -1;
  }
  *b = s_rx[s_rx_tail & (RX_SIZE - 1U)];
  s_rx_tail++;
  usb_unlock(irq);
  return 0;
}

uint32_t GwUsbLink_TxSpace(void) { return GW_USB_TX_BUF - s_fill; }

int GwUsbLink_Send(const uint8_t *data, uint32_t len, uint32_t session)
{
  uint32_t fill = s_fill;
  if (session != s_session || len > GW_USB_TX_BUF - fill) return -1;
  memcpy(&s_tx[s_cur][fill], data, len);
  uint32_t irq = usb_lock();
  if (session != s_session)
  {
    usb_unlock(irq);
    return -1;
  }
  s_fill += len;
  s_queued += len;
  usb_unlock(irq);
  return 0;
}

void GwUsbLink_Poll(void)
{
  uint32_t irq = usb_lock();
  if (s_rx_paused && GwUsbLink_Configured() && s_rx_head - s_rx_tail <= RX_SIZE - CDC_DATA_FS_MAX_PACKET_SIZE)
  {
    (void)USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    s_rx_paused = 0U;
  }
  if (s_fill == 0U || s_in_flight || !GwUsbLink_Configured())
  {
    usb_unlock(irq);
    return;
  }
  uint8_t *buf = s_tx[s_cur];
  uint16_t len = (uint16_t)s_fill;
  s_cur ^= 1U;
  s_fill = 0U;
  s_in_flight = 1U;
  if (CDC_Transmit_FS(buf, len) != USBD_OK)
  {
    s_in_flight = 0U;
    s_cur ^= 1U;
    s_fill = len;
  }
  usb_unlock(irq);
}

uint32_t GwUsbLink_TxQueued(void) { return s_queued; }
uint32_t GwUsbLink_TxCompleted(void) { return s_completed; }
uint32_t GwUsbLink_Session(void) { return s_session; }
int GwUsbLink_Configured(void) { return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED; }
