/* Device descriptors for the gateway's single CDC ACM management port.
 * VID 0x1209 / PID 0x2324 (V83 uses 0x2323) and a role-specific product string.
 * Get_SerialNum()/IntToUnicode() are kept byte-for-byte equivalent to
 * SANPO_USB_OTA/USB_Device/App/usbd_desc.c:384-401, so the 12-hex-char serial
 * (e.g. 206C387F4B4B / 2077308F4D4D) is identical in V83, this gateway and STM32 ROM DFU. */
#include "usbd_desc.h"

#include "gw_board.h"
#include "usbd_conf.h"
#include "usbd_core.h"

#define USBD_VID                0x1209U
#define USBD_PID                0x2324U
#define USBD_BCD_DEVICE         ((GW_FW_VERSION_MAJOR << 8) | (GW_FW_VERSION_MINOR << 4) | GW_FW_VERSION_PATCH)
#define USBD_LANGID_STRING      1033
#define USBD_MANUFACTURER_STRING "SANPO"
#define USBD_PRODUCT_STRING     "SANPO SPINE GW " GW_ROLE_NAME
#define USBD_CONFIGURATION_STRING "SANPO GW CDC Config"
#define USBD_INTERFACE_STRING   "SANPO GW Management"

static void Get_SerialNum(void);
static void IntToUnicode(uint32_t value, uint8_t *pbuf, uint8_t len);

static uint8_t *DeviceDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *LangIDStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *ManufacturerStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *ProductStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *SerialStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *ConfigStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *InterfaceStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);

USBD_DescriptorsTypeDef CDC_Desc = {
  DeviceDescriptor, LangIDStrDescriptor, ManufacturerStrDescriptor, ProductStrDescriptor,
  SerialStrDescriptor, ConfigStrDescriptor, InterfaceStrDescriptor};

/* Role marker kept in .rodata for ELF/BIN verification. */
const char g_gw_role_marker[] __attribute__((used, section(".gw_markers"))) = "GW_ROLE=" GW_ROLE_NAME;

__ALIGN_BEGIN static uint8_t USBD_DeviceDesc[USB_LEN_DEV_DESC] __ALIGN_END = {
  0x12, USB_DESC_TYPE_DEVICE, 0x00, 0x02,
  0x02, 0x02, 0x00, /* CDC device class */
  USB_MAX_EP0_SIZE,
  LOBYTE(USBD_VID), HIBYTE(USBD_VID), LOBYTE(USBD_PID), HIBYTE(USBD_PID),
  LOBYTE(USBD_BCD_DEVICE), HIBYTE(USBD_BCD_DEVICE),
  USBD_IDX_MFC_STR, USBD_IDX_PRODUCT_STR, USBD_IDX_SERIAL_STR, USBD_MAX_NUM_CONFIGURATION};

__ALIGN_BEGIN static uint8_t USBD_LangIDDesc[USB_LEN_LANGID_STR_DESC] __ALIGN_END = {
  USB_LEN_LANGID_STR_DESC, USB_DESC_TYPE_STRING, LOBYTE(USBD_LANGID_STRING), HIBYTE(USBD_LANGID_STRING)};

__ALIGN_BEGIN static uint8_t USBD_StrDesc[USBD_MAX_STR_DESC_SIZ] __ALIGN_END;

__ALIGN_BEGIN static uint8_t USBD_StringSerial[USB_SIZ_STRING_SERIAL] __ALIGN_END = {
  USB_SIZ_STRING_SERIAL, USB_DESC_TYPE_STRING};

static uint8_t *DeviceDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  UNUSED(speed);
  *length = sizeof(USBD_DeviceDesc);
  return USBD_DeviceDesc;
}

static uint8_t *LangIDStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  UNUSED(speed);
  *length = sizeof(USBD_LangIDDesc);
  return USBD_LangIDDesc;
}

static uint8_t *string_desc(const char *s, uint16_t *length)
{
  USBD_GetString((uint8_t *)s, USBD_StrDesc, length);
  return USBD_StrDesc;
}

static uint8_t *ManufacturerStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length) { UNUSED(speed); return string_desc(USBD_MANUFACTURER_STRING, length); }
static uint8_t *ProductStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length) { UNUSED(speed); return string_desc(USBD_PRODUCT_STRING, length); }
static uint8_t *ConfigStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length) { UNUSED(speed); return string_desc(USBD_CONFIGURATION_STRING, length); }
static uint8_t *InterfaceStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length) { UNUSED(speed); return string_desc(USBD_INTERFACE_STRING, length); }

static uint8_t *SerialStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  UNUSED(speed);
  *length = USB_SIZ_STRING_SERIAL;
  Get_SerialNum();
  return (uint8_t *)USBD_StringSerial;
}

static void Get_SerialNum(void)
{
  uint32_t deviceserial0;
  uint32_t deviceserial1;
  uint32_t deviceserial2;

  deviceserial0 = *(uint32_t *)DEVICE_ID1;
  deviceserial1 = *(uint32_t *)DEVICE_ID2;
  deviceserial2 = *(uint32_t *)DEVICE_ID3;

  deviceserial0 += deviceserial2;

  if (deviceserial0 != 0)
  {
    IntToUnicode(deviceserial0, &USBD_StringSerial[2], 8);
    IntToUnicode(deviceserial1, &USBD_StringSerial[18], 4);
  }
}

static void IntToUnicode(uint32_t value, uint8_t *pbuf, uint8_t len)
{
  uint8_t idx = 0;

  for (idx = 0; idx < len; idx++)
  {
    if (((value >> 28)) < 0xA)
    {
      pbuf[2 * idx] = (value >> 28) + '0';
    }
    else
    {
      pbuf[2 * idx] = (value >> 28) + 'A' - 10;
    }

    value = value << 4;

    pbuf[2 * idx + 1] = 0;
  }
}
