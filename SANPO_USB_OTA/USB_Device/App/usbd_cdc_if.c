/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_cdc_if.c
  * @version        : v3.0_Cube
  * @brief          : Usb device for Virtual Com Port.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "usbd_cdc_if.h"

/* USER CODE BEGIN INCLUDE */
#include "loop_function.h"
#include "customer_ota.h"
/* USER CODE END INCLUDE */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* USER CODE END PV */

/** @addtogroup STM32_USB_OTG_DEVICE_LIBRARY
  * @brief Usb device library.
  * @{
  */

/** @addtogroup USBD_CDC_IF
  * @{
  */

/** @defgroup USBD_CDC_IF_Private_TypesDefinitions USBD_CDC_IF_Private_TypesDefinitions
  * @brief Private types.
  * @{
  */

/* USER CODE BEGIN PRIVATE_TYPES */

/* USER CODE END PRIVATE_TYPES */

/**
  * @}
  */
/** @defgroup USBD_CDC_IF_Private_Defines USBD_CDC_IF_Private_Defines
  * @brief Private defines.
  * @{
  */

/* USER CODE BEGIN PRIVATE_DEFINES */
/* USER CODE END PRIVATE_DEFINES */

/**
  * @}
  */
/** @defgroup USBD_CDC_IF_Private_Macros USBD_CDC_IF_Private_Macros
  * @brief Private macros.
  * @{
  */

/* USER CODE BEGIN PRIVATE_MACRO */

/* USER CODE END PRIVATE_MACRO */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Variables USBD_CDC_IF_Private_Variables
  * @brief Private variables.
  * @{
  */
/* Create buffer for reception and transmission           */
/* It's up to user to redefine and/or remove those define */
/** Received data over USB are stored in this buffer      */
uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];

/** Native RS485 CDC receive buffers.  management CDC reception remains queue-backed. */
static uint8_t NativeRxBufferFS[2U][APP_RX_DATA_SIZE];
static volatile uint8_t NativePortOpen[2U];

/** Data to send over USB CDC are stored in this buffer   */
uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];

/* USER CODE BEGIN PRIVATE_VARIABLES */
USBD_CDC_LineCodingTypeDef LineCoding = {
  .bitrate = 9600,
  .format = 0,
  .paritytype = 0,
  .datatype = 8
};

static USBD_CDC_LineCodingTypeDef NativeLineCoding[2U] = {
  {4000000U, 0U, 0U, 8U},
  {4000000U, 0U, 0U, 8U}
};
/* USER CODE END PRIVATE_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_Variables USBD_CDC_IF_Exported_Variables
  * @brief Public variables.
  * @{
  */

extern USBD_HandleTypeDef hUsbDeviceFS;

/* USER CODE BEGIN EXPORTED_VARIABLES */

/* USER CODE END EXPORTED_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_FunctionPrototypes USBD_CDC_IF_Private_FunctionPrototypes
  * @brief Private functions declaration.
  * @{
  */

static int8_t CDC_Init_FS(uint8_t port);
static int8_t CDC_DeInit_FS(uint8_t port);
static int8_t CDC_Control_FS(uint8_t port, uint8_t cmd, uint8_t* pbuf,
                             uint16_t length);
static int8_t CDC_Receive_FS(uint8_t port, uint8_t* pbuf, uint32_t *Len);
static int8_t CDC_TransmitCplt_FS(uint8_t port, uint8_t *pbuf,
                                  uint32_t *Len, uint8_t epnum);

/* USER CODE BEGIN PRIVATE_FUNCTIONS_DECLARATION */

/* USER CODE END PRIVATE_FUNCTIONS_DECLARATION */

/**
  * @}
  */

USBD_Composite_CDCItfTypeDef USBD_Interface_fops_FS =
{
  CDC_Init_FS,
  CDC_DeInit_FS,
  CDC_Control_FS,
  CDC_Receive_FS,
  CDC_TransmitCplt_FS
};

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  Initializes the CDC media low layer over the FS USB IP
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Init_FS(uint8_t port)
{
  /* USER CODE BEGIN 3 */
  if (port >= USBD_COMPOSITE_CDC_PORTS)
  {
    return (USBD_FAIL);
  }

  if (port != USBD_COMPOSITE_MANAGEMENT_PORT)
  {
    uint8_t native_port = (uint8_t)(port - USBD_COMPOSITE_RS485A_PORT);
    NativePortOpen[native_port] = 0U;
    return (USBD_Composite_CDCSetRxBuffer(&hUsbDeviceFS, port,
                                          NativeRxBufferFS[native_port]) == USBD_OK) ?
           (USBD_OK) : (USBD_FAIL);
  }

  /* Set Application Buffers */
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, 0);
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBufferFS);
  init_cdc_fs(&hUsbDeviceFS);
  return (USBD_OK);
  /* USER CODE END 3 */
}

/**
  * @brief  DeInitializes the CDC media low layer
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_DeInit_FS(uint8_t port)
{
  /* USER CODE BEGIN 4 */
  if ((port >= USBD_COMPOSITE_RS485A_PORT) &&
      (port < USBD_COMPOSITE_CDC_PORTS))
  {
    NativePortOpen[port - USBD_COMPOSITE_RS485A_PORT] = 0U;
  }
  return (USBD_OK);
  /* USER CODE END 4 */
}

/**
  * @brief  Manage the CDC class requests
  * @param  cmd: Command code
  * @param  pbuf: Buffer containing command data (request parameters)
  * @param  length: Number of data to be sent (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Control_FS(uint8_t port, uint8_t cmd, uint8_t* pbuf,
                             uint16_t length)
{
  /* USER CODE BEGIN 5 */
  if ((port >= USBD_COMPOSITE_CDC_PORTS) || (pbuf == NULL))
  {
    return (USBD_FAIL);
  }

  if (port != USBD_COMPOSITE_MANAGEMENT_PORT)
  {
    uint8_t native_port = (uint8_t)(port - USBD_COMPOSITE_RS485A_PORT);
    USBD_CDC_LineCodingTypeDef *coding = &NativeLineCoding[native_port];

    UNUSED(length);
    switch (cmd)
    {
      case CDC_SET_LINE_CODING:
      {
        uint32_t bitrate = (uint32_t)pbuf[0] |
                           ((uint32_t)pbuf[1] << 8) |
                           ((uint32_t)pbuf[2] << 16) |
                           ((uint32_t)pbuf[3] << 24);
        uint8_t format = pbuf[4];
        uint8_t paritytype = pbuf[5];
        uint8_t datatype = pbuf[6];
        uint32_t actual_bitrate;

        if (rs485_usb_apply_line_coding(native_port, bitrate, format,
                                         paritytype, datatype,
                                         &actual_bitrate) != 0)
        {
          return (USBD_FAIL);
        }
        coding->bitrate = actual_bitrate;
        coding->format = format;
        coding->paritytype = paritytype;
        coding->datatype = datatype;
        NativePortOpen[native_port] = 1U;
        return (USBD_OK);
      }

      case CDC_GET_LINE_CODING:
        pbuf[0] = (uint8_t)coding->bitrate;
        pbuf[1] = (uint8_t)(coding->bitrate >> 8);
        pbuf[2] = (uint8_t)(coding->bitrate >> 16);
        pbuf[3] = (uint8_t)(coding->bitrate >> 24);
        pbuf[4] = coding->format;
        pbuf[5] = coding->paritytype;
        pbuf[6] = coding->datatype;
        break;

      case CDC_SET_CONTROL_LINE_STATE:
      {
        const USBD_SetupReqTypedef *request =
            (const USBD_SetupReqTypedef *)pbuf;
        NativePortOpen[native_port] =
            ((request->wValue & 0x0001U) != 0U) ? 1U : 0U;
        if (NativePortOpen[native_port] == 0U)
        {
          (void)USBD_Composite_CDCDiscardTx(&hUsbDeviceFS, port);
        }
        break;
      }
      case CDC_SEND_BREAK:
      default:
        break;
    }
    return (USBD_OK);
  }

  switch(cmd)
  {
    case CDC_SEND_ENCAPSULATED_COMMAND:

    break;

    case CDC_GET_ENCAPSULATED_RESPONSE:

    break;

    case CDC_SET_COMM_FEATURE:

    break;

    case CDC_GET_COMM_FEATURE:

    break;

    case CDC_CLEAR_COMM_FEATURE:

    break;

  /*******************************************************************************/
  /* Line Coding Structure                                                       */
  /*-----------------------------------------------------------------------------*/
  /* Offset | Field       | Size | Value  | Description                          */
  /* 0      | dwDTERate   |   4  | Number |Data terminal rate, in bits per second*/
  /* 4      | bCharFormat |   1  | Number | Stop bits                            */
  /*                                        0 - 1 Stop bit                       */
  /*                                        1 - 1.5 Stop bits                    */
  /*                                        2 - 2 Stop bits                      */
  /* 5      | bParityType |  1   | Number | Parity                               */
  /*                                        0 - None                             */
  /*                                        1 - Odd                              */
  /*                                        2 - Even                             */
  /*                                        3 - Mark                             */
  /*                                        4 - Space                            */
  /* 6      | bDataBits  |   1   | Number Data bits (5, 6, 7, 8 or 16).          */
  /*******************************************************************************/
    case CDC_SET_LINE_CODING:
	  LineCoding.bitrate = (uint32_t)(pbuf[0] | (pbuf[1] << 8) | (pbuf[2] << 16) | (pbuf[3] << 24));
	  LineCoding.format = pbuf[4];
	  LineCoding.paritytype = pbuf[5];
	  LineCoding.datatype = pbuf[6];
	  /* Runtime CAN/RS485 settings are controlled by V8 management commands. */
    break;

    case CDC_GET_LINE_CODING:
      pbuf[0] = (uint8_t)(LineCoding.bitrate);
      pbuf[1] = (uint8_t)(LineCoding.bitrate >> 8);
      pbuf[2] = (uint8_t)(LineCoding.bitrate >> 16);
      pbuf[3] = (uint8_t)(LineCoding.bitrate >> 24);
      pbuf[4] = LineCoding.format;
      pbuf[5] = LineCoding.paritytype;
      pbuf[6] = LineCoding.datatype;
    break;

    case CDC_SET_CONTROL_LINE_STATE:

    break;

    case CDC_SEND_BREAK:

    break;

  default:
    break;
  }

  return (USBD_OK);
  /* USER CODE END 5 */
}

/**
  * @brief  Data received over USB OUT endpoint are sent over CDC interface
  *         through this function.
  *
  *         @note
  *         This function will issue a NAK packet on any OUT packet received on
  *         USB endpoint until exiting this function. If you exit this function
  *         before transfer is complete on CDC interface (ie. using DMA controller)
  *         it will result in receiving more data while previous ones are still
  *         not sent.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Receive_FS(uint8_t port, uint8_t* Buf, uint32_t *Len)
{
  /* USER CODE BEGIN 6 */
  if ((port >= USBD_COMPOSITE_CDC_PORTS) || (Buf == NULL) || (Len == NULL))
  {
    return (USBD_FAIL);
  }

  if (port != USBD_COMPOSITE_MANAGEMENT_PORT)
  {
    uint8_t native_port = (uint8_t)(port - USBD_COMPOSITE_RS485A_PORT);
    return (rs485_usb_receive(native_port, Buf, (uint16_t)*Len) == 0) ?
           (USBD_OK) : (USBD_BUSY);
  }

  if (CustomerOta_Receive(Buf, *Len))
  {
    return USBD_CDC_ReceivePacket(&hUsbDeviceFS);
  }
  cdc_recv_fs(&hUsbDeviceFS, Buf, Len);
  return (USBD_OK);
  /* USER CODE END 6 */
}

/**
  * @brief  CDC_Transmit_FS
  *         Data to send over USB IN endpoint are sent over CDC interface
  *         through this function.
  *         @note
  *
  *
  * @param  Buf: Buffer of data to be sent
  * @param  Len: Number of data to be sent (in bytes)
  * @retval USBD_OK if all operations are OK else USBD_FAIL or USBD_BUSY
  */
uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 7 */
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
  if (hcdc->TxState != 0){
    return USBD_BUSY;
  }
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, Buf, Len);
  result = USBD_CDC_TransmitPacket(&hUsbDeviceFS);
  /* USER CODE END 7 */
  return result;
}

uint8_t CDC_Transmit_RS485_FS(uint8_t port, const uint8_t *Buf, uint16_t Len)
{
  uint8_t composite_port;

  if ((port >= 2U) || (Buf == NULL) || (Len == 0U))
  {
    return USBD_FAIL;
  }
  if (NativePortOpen[port] == 0U)
  {
    /* No host reader is active.  Drop the mirrored bus traffic without
     * filling the native FIFO or affecting the unchanged management path. */
    return USBD_OK;
  }
  composite_port = (uint8_t)(USBD_COMPOSITE_RS485A_PORT + port);
  return USBD_Composite_CDCEnqueueTx(&hUsbDeviceFS, composite_port, Buf, Len);
}

/**
  * @brief  CDC_TransmitCplt_FS
  *         Data transmitted callback
  *
  *         @note
  *         This function is IN transfer complete callback used to inform user that
  *         the submitted Data is successfully sent over USB.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_TransmitCplt_FS(uint8_t port, uint8_t *Buf,
                                  uint32_t *Len, uint8_t epnum)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 13 */
  UNUSED(port);
  UNUSED(Buf);
  UNUSED(Len);
  UNUSED(epnum);
  /* USER CODE END 13 */
  return result;
}

/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */

/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */

/**
  * @}
  */

/**
  * @}
  */
