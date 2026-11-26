#include "customer_protocol.h"
#include "customer_app.h"

#include <string.h>

void CustomerProtocol_Init(I2C_HandleTypeDef *hi2c,
                           ADC_HandleTypeDef *hadc,
                           UART_HandleTypeDef *huart)
{
  (void)hi2c;
  (void)hadc;
  (void)huart;
  /* Initialize customer sensors, state machines and protocol state here. */
}

void CustomerProtocol_BackgroundProcess(void)
{
  /* Add low-frequency, non-blocking customer services here. */
}

void CustomerProtocol_UART3Frame(const uint8_t *data, uint16_t length)
{
  static const uint8_t pong[] = "PONG\r\n";

  while ((length > 0U) &&
         ((data[length - 1U] == (uint8_t)'\r') ||
          (data[length - 1U] == (uint8_t)'\n')))
  {
    length--;
  }

  if ((length == 4U) && (memcmp(data, "PING", 4U) == 0))
  {
    (void)CustomerApp_UART3Send(pong, (uint16_t)(sizeof(pong) - 1U), 20U);
  }

  /* Add binary framing, checksum validation and command dispatch here. */
}

void CustomerProtocol_I2CProcess(I2C_HandleTypeDef *hi2c)
{
  (void)hi2c;
  /* Add a short non-blocking I2C state machine here. */
}

void CustomerProtocol_ADCProcess(ADC_HandleTypeDef *hadc)
{
  (void)hadc;
  /* Trigger, read and filter ADC1 channel 8/9 here. */
}

