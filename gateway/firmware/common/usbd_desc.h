#ifndef __USBD_DESC__C__
#define __USBD_DESC__C__

#include "usbd_def.h"

/* Same UID words and serial derivation as SANPO_USB_OTA/USB_Device/App/usbd_desc.c. */
#define DEVICE_ID1 (UID_BASE)
#define DEVICE_ID2 (UID_BASE + 0x4)
#define DEVICE_ID3 (UID_BASE + 0x8)
#define USB_SIZ_STRING_SERIAL 0x1A

extern USBD_DescriptorsTypeDef CDC_Desc;

#endif
