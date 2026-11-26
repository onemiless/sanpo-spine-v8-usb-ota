/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc.h"
#include "loop_function.h"
#include "spi.h"
#include "usart.h"
#include "i2c.h"
#include "adc.h"
#include "fdcan.h"
#include "usb_device.h"
#include "customer_app.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for cdcRXTask */
osThreadId_t cdcRXTaskHandle;
const osThreadAttr_t cdcRXTask_attributes = {
  .name = "cdcRXTask",
  .priority = (osPriority_t) osPriorityAboveNormal,
  .stack_size = 384 * 4
};
/* Definitions for canaTXTask */
osThreadId_t canaTXTaskHandle;
const osThreadAttr_t canaTXTask_attributes = {
  .name = "canaTXTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 256 * 4
};
/* Definitions for dataRXTask */
osThreadId_t dataRXTaskHandle;
const osThreadAttr_t dataRXTask_attributes = {
  .name = "dataRXTask",
  .priority = (osPriority_t) osPriorityAboveNormal,
  .stack_size = 256 * 4
};
/* Definitions for cdcTXTask */
osThreadId_t cdcTXTaskHandle;
const osThreadAttr_t cdcTXTask_attributes = {
  .name = "cdcTXTask",
  .priority = (osPriority_t) osPriorityAboveNormal,
  .stack_size = 256 * 4
};
/* Definitions for spiRXTask */
osThreadId_t spiRXTaskHandle;
const osThreadAttr_t spiRXTask_attributes = {
  .name = "spiRXTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 256 * 4
};
/* Definitions for usartTXTask */
osThreadId_t usartTXTaskHandle;
const osThreadAttr_t usartTXTask_attributes = {
  .name = "usartTXTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for i2cRXTask */
osThreadId_t i2cRXTaskHandle;
const osThreadAttr_t i2cRXTask_attributes = {
  .name = "i2cRXTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for adcRXTask */
osThreadId_t adcRXTaskHandle;
const osThreadAttr_t adcRXTask_attributes = {
  .name = "adcRXTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for rs485ATXTask */
osThreadId_t rs485ATXTaskHandle;
const osThreadAttr_t rs485ATXTask_attributes = {
  .name = "rs485ATXTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 256 * 4
};
/* Definitions for rs485BTXTask */
osThreadId_t rs485BTXTaskHandle;
const osThreadAttr_t rs485BTXTask_attributes = {
  .name = "rs485BTXTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 256 * 4
};
/* Definitions for canbTXTask */
osThreadId_t canbTXTaskHandle;
const osThreadAttr_t canbTXTask_attributes = {
  .name = "canbTXTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 256 * 4
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartCDCRXTask(void *argument);
void StartCANATXTask(void *argument);
void StartDataRXTask(void *argument);
void StartCDCTXTask(void *argument);
void StartSPIRXTask(void *argument);
void StartUSARTTXTask(void *argument);
void StartI2CRXTask(void *argument);
void StartADCRXTask(void *argument);
void StartRS485ATXTask(void *argument);
void StartRS485BTXTask(void *argument);
void StartCANBTXTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of cdcRXTask */
  cdcRXTaskHandle = osThreadNew(StartCDCRXTask, NULL, &cdcRXTask_attributes);

  /* creation of canaTXTask */
  canaTXTaskHandle = osThreadNew(StartCANATXTask, NULL, &canaTXTask_attributes);

  /* creation of dataRXTask */
  dataRXTaskHandle = osThreadNew(StartDataRXTask, NULL, &dataRXTask_attributes);

  /* creation of cdcTXTask */
  cdcTXTaskHandle = osThreadNew(StartCDCTXTask, NULL, &cdcTXTask_attributes);

  /* creation of spiRXTask */
  spiRXTaskHandle = osThreadNew(StartSPIRXTask, NULL, &spiRXTask_attributes);

  /* creation of usartTXTask */
  usartTXTaskHandle = osThreadNew(StartUSARTTXTask, NULL, &usartTXTask_attributes);

  /* creation of i2cRXTask */
  i2cRXTaskHandle = osThreadNew(StartI2CRXTask, NULL, &i2cRXTask_attributes);

  /* creation of adcRXTask */
  adcRXTaskHandle = osThreadNew(StartADCRXTask, NULL, &adcRXTask_attributes);

  /* creation of rs485ATXTask */
  rs485ATXTaskHandle = osThreadNew(StartRS485ATXTask, NULL, &rs485ATXTask_attributes);

  /* creation of rs485BTXTask */
  rs485BTXTaskHandle = osThreadNew(StartRS485BTXTask, NULL, &rs485BTXTask_attributes);

  /* creation of canbTXTask */
  canbTXTaskHandle = osThreadNew(StartCANBTXTask, NULL, &canbTXTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_Device */
  MX_USB_Device_Init();
  /* USER CODE BEGIN StartDefaultTask */
  init_task(&hspi2,
            RS485A_RE_GPIO_Port,
            RS485A_RE_Pin,
            &huart1,
            &hdma_usart1_rx,
            RS485B_RE_GPIO_Port,
            RS485B_RE_Pin,
            &huart2,
            &hdma_usart2_rx,
            &hUsbDeviceFS,
            &canaTXTaskHandle,
            &canbTXTaskHandle,
            &rs485ATXTaskHandle,
            &rs485BTXTaskHandle);

  commcfg_apply_startup(&hfdcan1, &hfdcan2, &huart1, &huart2);
  CustomerApp_Init();

  for(;;)
  {
    CustomerApp_BackgroundTask();
    osDelay(10);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartCDCRXTask */
/**
* @brief Function implementing the cdcRXTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCDCRXTask */
void StartCDCRXTask(void *argument)
{
  /* USER CODE BEGIN StartCDCRXTask */
  for(;;)
  {
    if (cdc_rx_loop() == 0)
    {
      osDelay(1);
    }
  }
  /* USER CODE END StartCDCRXTask */
}

/* USER CODE BEGIN Header_StartCANATXTask */
/**
* @brief Function implementing the canaTXTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCANATXTask */
void StartCANATXTask(void *argument)
{
  /* USER CODE BEGIN StartCANATXTask */
  for(;;)
  {
    if (cana_tx_loop(&hfdcan1) == 0)
    {
      osDelay(1);
    }
  }
  /* USER CODE END StartCANATXTask */
}

/* USER CODE BEGIN Header_StartDataRXTask */
/**
* @brief Function implementing the dataRXTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDataRXTask */
void StartDataRXTask(void *argument)
{
  /* USER CODE BEGIN StartDataRXTask */
  for(;;)
  {
    if (data_rx_loop() == 0)
    {
      osDelay(1);
    }
  }
  /* USER CODE END StartDataRXTask */
}

/* USER CODE BEGIN Header_StartCDCTXTask */
/**
* @brief Function implementing the cdcTXTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCDCTXTask */
void StartCDCTXTask(void *argument)
{
  /* USER CODE BEGIN StartCDCTXTask */
  for(;;)
  {
    if (cdc_tx_loop() == 0)
    {
      osDelay(1);
    }
  }
  /* USER CODE END StartCDCTXTask */
}

/* USER CODE BEGIN Header_StartSPIRXTask */
/**
* @brief Function implementing the spiRXTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSPIRXTask */
void StartSPIRXTask(void *argument)
{
  /* USER CODE BEGIN StartSPIRXTask */
  HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);

  for(;;)
  {
    if (spi_rx_loop(&hfdcan1, &hfdcan2, &huart1, &huart2) == 0)
    {
      osDelay(1);
    }
  }
  /* USER CODE END StartSPIRXTask */
}

/* USER CODE BEGIN Header_StartUSARTTXTask */
/**
* @brief Function implementing the usartTXTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartUSARTTXTask */
void StartUSARTTXTask(void *argument)
{
  /* USER CODE BEGIN StartUSARTTXTask */
  for(;;)
  {
    CustomerApp_UART3Task();
    osDelay(1);
  }
  /* USER CODE END StartUSARTTXTask */
}

/* USER CODE BEGIN Header_StartI2CRXTask */
/**
* @brief Function implementing the i2cRXTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartI2CRXTask */
void StartI2CRXTask(void *argument)
{
  /* USER CODE BEGIN StartI2CRXTask */
  for(;;)
  {
    CustomerApp_I2CTask();
    osDelay(10);
  }
  /* USER CODE END StartI2CRXTask */
}

/* USER CODE BEGIN Header_StartADCRXTask */
/**
* @brief Function implementing the adcRXTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartADCRXTask */
void StartADCRXTask(void *argument)
{
  /* USER CODE BEGIN StartADCRXTask */
  for(;;)
  {
    CustomerApp_ADCTask();
    osDelay(10);
  }
  /* USER CODE END StartADCRXTask */
}

/* USER CODE BEGIN Header_StartRS485ATXTask */
/**
* @brief Function implementing the rs485ATXTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartRS485ATXTask */
void StartRS485ATXTask(void *argument)
{
  /* USER CODE BEGIN StartRS485ATXTask */
  for(;;)
  {
    if (rs485a_tx_loop(&huart1, RS485A_RE_GPIO_Port, RS485A_RE_Pin) == 0)
    {
      /* Legacy producers keep their original one-tick polling behavior;
       * native USB data can wake the task immediately. */
      (void)osThreadFlagsWait(RS485A_TX_WORK_FLAG, osFlagsWaitAny, 1U);
    }
  }
  /* USER CODE END StartRS485ATXTask */
}

/* USER CODE BEGIN Header_StartRS485BTXTask */
/**
* @brief Function implementing the rs485BTXTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartRS485BTXTask */
void StartRS485BTXTask(void *argument)
{
  /* USER CODE BEGIN StartRS485BTXTask */
  for(;;)
  {
    if (rs485b_tx_loop(&huart2, RS485B_RE_GPIO_Port, RS485B_RE_Pin) == 0)
    {
      (void)osThreadFlagsWait(RS485B_TX_WORK_FLAG, osFlagsWaitAny, 1U);
    }
  }
  /* USER CODE END StartRS485BTXTask */
}

/* USER CODE BEGIN Header_StartCANBTXTask */
/**
* @brief Function implementing the canbTXTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCANBTXTask */
void StartCANBTXTask(void *argument)
{
  /* USER CODE BEGIN StartCANBTXTask */
  for(;;)
  {
    if (canb_tx_loop(&hfdcan2) == 0)
    {
      osDelay(1);
    }
  }
  /* USER CODE END StartCANBTXTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

