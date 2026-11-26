/* USB device library configuration: single CDC ACM function (no composite, no gs_usb). */
#ifndef __USBD_CONF__H__
#define __USBD_CONF__H__

#include <string.h>
#include "stm32g0xx.h"
#include "stm32g0xx_hal.h"

#define USBD_MAX_NUM_INTERFACES       2U
#define USBD_MAX_NUM_CONFIGURATION    1U
#define USBD_MAX_STR_DESC_SIZ         128U
#define USBD_DEBUG_LEVEL              0U
#define USBD_LPM_ENABLED              0U
#define USBD_SELF_POWERED             1U
#define USBD_SUPPORT_USER_STRING_DESC 0U
#define USBD_CLASS_USER_STRING_DESC   0U

#define CDC_IN_EP  0x81U
#define CDC_OUT_EP 0x01U
#define CDC_CMD_EP 0x82U

#define DEVICE_FS 0

#define USBD_malloc  (void *)USBD_static_malloc
#define USBD_free    USBD_static_free
#define USBD_memset  memset
#define USBD_memcpy  memcpy
#define USBD_Delay   HAL_Delay
#define USBD_UsrLog(...)
#define USBD_ErrLog(...)
#define USBD_DbgLog(...)

void *USBD_static_malloc(uint32_t size);
void USBD_static_free(void *p);

#endif
