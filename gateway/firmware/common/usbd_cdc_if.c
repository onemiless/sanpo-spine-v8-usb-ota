#include "usbd_cdc_if.h"

#include "gw_usb_link.h"

extern USBD_HandleTypeDef hUsbDeviceFS;

static uint8_t s_rx_buf[CDC_DATA_FS_MAX_PACKET_SIZE];
static USBD_CDC_LineCodingTypeDef s_line = {115200, 0, 0, 8};

static int8_t CDC_Init_FS(void)
{
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, s_rx_buf);
  GwUsbLink_OnReset();
  return USBD_OK;
}

static int8_t CDC_DeInit_FS(void) { return USBD_OK; }

static int8_t CDC_Control_FS(uint8_t cmd, uint8_t *pbuf, uint16_t length)
{
  (void)length;
  if (cmd == CDC_SET_LINE_CODING)
  {
    s_line.bitrate = (uint32_t)(pbuf[0] | (pbuf[1] << 8) | (pbuf[2] << 16) | ((uint32_t)pbuf[3] << 24));
    s_line.format = pbuf[4];
    s_line.paritytype = pbuf[5];
    s_line.datatype = pbuf[6];
  }
  else if (cmd == CDC_GET_LINE_CODING)
  {
    pbuf[0] = (uint8_t)s_line.bitrate;
    pbuf[1] = (uint8_t)(s_line.bitrate >> 8);
    pbuf[2] = (uint8_t)(s_line.bitrate >> 16);
    pbuf[3] = (uint8_t)(s_line.bitrate >> 24);
    pbuf[4] = s_line.format;
    pbuf[5] = s_line.paritytype;
    pbuf[6] = s_line.datatype;
  }
  return USBD_OK;
}

static int8_t CDC_Receive_FS(uint8_t *buf, uint32_t *len)
{
  GwUsbLink_OnRx(buf, *len);
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, s_rx_buf);
  return (int8_t)USBD_CDC_ReceivePacket(&hUsbDeviceFS);
}

/* IN transfer complete: drives the OTA gate (reset only after the ACK has really left). */
static int8_t CDC_TransmitCplt_FS(uint8_t *buf, uint32_t *len, uint8_t epnum)
{
  (void)buf;
  (void)epnum;
  GwUsbLink_OnTxComplete(*len);
  return USBD_OK;
}

uint8_t CDC_Transmit_FS(uint8_t *buf, uint16_t len)
{
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
  if (hcdc == NULL || hcdc->TxState != 0U) return USBD_BUSY;
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, buf, len);
  return USBD_CDC_TransmitPacket(&hUsbDeviceFS);
}

USBD_CDC_ItfTypeDef USBD_Interface_fops_FS = {CDC_Init_FS, CDC_DeInit_FS, CDC_Control_FS, CDC_Receive_FS,
                                              CDC_TransmitCplt_FS};
