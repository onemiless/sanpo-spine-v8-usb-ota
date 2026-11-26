/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : App/usbd_composite.h
  * @brief          : USB composite class: gs_usb, management CDC and two
  *                   native RS485 CDC ACM functions.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __USBD_COMPOSITE_H__
#define __USBD_COMPOSITE_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g0xx_hal.h"
#include "usbd_cdc.h"

#define USBD_COMPOSITE_CDC_PORTS         3U
#define USBD_COMPOSITE_MANAGEMENT_PORT       0U
#define USBD_COMPOSITE_RS485A_PORT       1U
#define USBD_COMPOSITE_RS485B_PORT       2U
#define USBD_COMPOSITE_STATIC_POOL_WORDS 2048U

typedef struct
{
  int8_t (*Init)(uint8_t port);
  int8_t (*DeInit)(uint8_t port);
  int8_t (*Control)(uint8_t port, uint8_t cmd, uint8_t *pbuf,
                    uint16_t length);
  int8_t (*Receive)(uint8_t port, uint8_t *pbuf, uint32_t *length);
  int8_t (*TransmitCplt)(uint8_t port, uint8_t *pbuf, uint32_t *length,
                         uint8_t epnum);
} USBD_Composite_CDCItfTypeDef;

extern USBD_ClassTypeDef USBD_Composite;

uint8_t USBD_Composite_RegisterCDCInterface(USBD_HandleTypeDef *pdev,
                                            USBD_Composite_CDCItfTypeDef *fops);
uint8_t USBD_Composite_CDCSetRxBuffer(USBD_HandleTypeDef *pdev,
                                      uint8_t port, uint8_t *buffer);
uint8_t USBD_Composite_CDCEnqueueTx(USBD_HandleTypeDef *pdev, uint8_t port,
                                    const uint8_t *buffer, uint16_t length);
uint8_t USBD_Composite_CDCDiscardTx(USBD_HandleTypeDef *pdev, uint8_t port);
uint8_t USBD_Composite_CDCResumeRx(USBD_HandleTypeDef *pdev, uint8_t port);
uint8_t USBD_Composite_GSRxCanFrame(USBD_HandleTypeDef *pdev,
                                    uint8_t channel,
                                    const FDCAN_RxHeaderTypeDef *header,
                                    const uint8_t *data);
uint8_t USBD_Composite_GSReportBusOff(USBD_HandleTypeDef *pdev,
                                     uint8_t channel,
                                     uint8_t txerr,
                                     uint8_t rxerr);
uint8_t USBD_Composite_GSReportRestarted(USBD_HandleTypeDef *pdev,
                                        uint8_t channel,
                                        uint8_t txerr,
                                        uint8_t rxerr);
uint8_t USBD_Composite_GSReportError(USBD_HandleTypeDef *pdev,
                                    uint8_t channel,
                                    uint32_t error_mask,
                                    uint32_t state,
                                    const uint8_t data[8]);

#ifdef __cplusplus
}
#endif

#endif /* __USBD_COMPOSITE_H__ */
