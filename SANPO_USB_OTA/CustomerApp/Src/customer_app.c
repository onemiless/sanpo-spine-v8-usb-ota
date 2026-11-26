#include "customer_app.h"
#include "customer_protocol.h"
#include "customer_ota.h"

#include "adc.h"
#include "i2c.h"
#include "usart.h"

#define CUSTOMER_UART3_FRAME_SIZE  256U
#define CUSTOMER_UART3_DRAIN_LIMIT 64U

static uint8_t s_uart3_frame[CUSTOMER_UART3_FRAME_SIZE];
static uint16_t s_uart3_length;
static uint32_t s_uart3_received_frames;
static uint32_t s_uart3_dropped_frames;
static uint32_t s_uart3_received_bytes;

void CustomerApp_Init(void)
{
  s_uart3_length = 0U;
  s_uart3_received_frames = 0U;
  s_uart3_dropped_frames = 0U;
  s_uart3_received_bytes = 0U;
  CustomerOta_Init();
  CustomerProtocol_Init(&hi2c1, &hadc1, &huart3);
}

void CustomerApp_BackgroundTask(void)
{
  CustomerOta_Process();
  CustomerProtocol_BackgroundProcess();
}

void CustomerApp_UART3Task(void)
{
  uint8_t byte;
  uint32_t drained = 0U;

  while ((drained < CUSTOMER_UART3_DRAIN_LIMIT) &&
         (HAL_UART_Receive(&huart3, &byte, 1U, 0U) == HAL_OK))
  {
    drained++;
    s_uart3_received_bytes++;

    if (s_uart3_length < CUSTOMER_UART3_FRAME_SIZE)
    {
      s_uart3_frame[s_uart3_length++] = byte;
    }
    else
    {
      s_uart3_length = 0U;
      s_uart3_dropped_frames++;
    }

    if ((byte == (uint8_t)'\n') && (s_uart3_length > 0U))
    {
      CustomerProtocol_UART3Frame(s_uart3_frame, s_uart3_length);
      s_uart3_length = 0U;
      s_uart3_received_frames++;
    }
  }
}

void CustomerApp_I2CTask(void)
{
  CustomerProtocol_I2CProcess(&hi2c1);
}

void CustomerApp_ADCTask(void)
{
  CustomerProtocol_ADCProcess(&hadc1);
}

HAL_StatusTypeDef CustomerApp_UART3Send(const uint8_t *data,
                                        uint16_t length,
                                        uint32_t timeout_ms)
{
  if ((data == NULL) || (length == 0U))
  {
    return HAL_ERROR;
  }

  return HAL_UART_Transmit(&huart3, (uint8_t *)data, length, timeout_ms);
}

void CustomerApp_GetUART3Stats(CustomerApp_UART3Stats *stats)
{
  if (stats == NULL)
  {
    return;
  }

  stats->received_frames = s_uart3_received_frames;
  stats->dropped_frames = s_uart3_dropped_frames;
  stats->received_bytes = s_uart3_received_bytes;
}

