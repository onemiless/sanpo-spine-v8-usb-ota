#ifndef INC_LOOP_FUNCTION_H_
#define INC_LOOP_FUNCTION_H_

#include "stm32g0xx_hal.h"
#include "usbd_cdc.h"
#include "cmsis_os2.h"
#include <string.h>
#include <stdint.h>

#define RS485A_TX_WORK_FLAG (1UL << 12)
#define RS485B_TX_WORK_FLAG (1UL << 13)

int cdc_rx_loop();
int cdc_tx_loop();
int spi_rx_loop(FDCAN_HandleTypeDef* phcan1, FDCAN_HandleTypeDef* phcan2, UART_HandleTypeDef* phrs485A, UART_HandleTypeDef* phrs485B);
int cana_tx_loop(FDCAN_HandleTypeDef* phcan1);
int canb_tx_loop(FDCAN_HandleTypeDef* phcan2);
int rs485a_tx_loop(UART_HandleTypeDef* phRS485A, GPIO_TypeDef* RS485A_Port, uint16_t RS485A_Pin);
int rs485b_tx_loop(UART_HandleTypeDef* phRS485B, GPIO_TypeDef* RS485B_Port, uint16_t RS485B_Pin);
int data_rx_loop();
int init_loop();
int init_task(SPI_HandleTypeDef *hspi,
		      GPIO_TypeDef* RS485A_Port,
			  uint16_t RS485A_Pin,
			  UART_HandleTypeDef *huart_RS485A,
			  DMA_HandleTypeDef *hdma_RS485A_rx,
			  GPIO_TypeDef* RS485B_Port,
			  uint16_t RS485B_Pin,
			  UART_HandleTypeDef *huart_RS485B,
			  DMA_HandleTypeDef *hdma_RS485B_rx,
			  USBD_HandleTypeDef* phUsbDeviceFS,
			  osThreadId_t* phcanaTXTask,
			  osThreadId_t* phcanbTXTask,
			  osThreadId_t* phrs485aTXTask,
			  osThreadId_t* phrs485bTXTask);
int commcfg_apply_startup(FDCAN_HandleTypeDef *phcan1,
                          FDCAN_HandleTypeDef *phcan2,
                          UART_HandleTypeDef *phrs485A,
                          UART_HandleTypeDef *phrs485B);
int update_usart(UART_HandleTypeDef* phusart, uint32_t bitrate, uint8_t format, uint8_t paritytype, uint8_t datatype);
int rs485_usb_receive(uint8_t port, const uint8_t *data, uint16_t length);
int rs485_usb_apply_line_coding(uint8_t port, uint32_t bitrate,
                                uint8_t format, uint8_t paritytype,
                                uint8_t datatype, uint32_t *actual_bitrate);
int rs485_usb_apply_pending_line_coding(void);
int update_can(FDCAN_HandleTypeDef* phcan, uint32_t bitrate, uint32_t ActiveITs);
int socketcan_enqueue_tx(uint8_t channel, uint32_t can_id, uint8_t dlc, uint8_t flags, const uint8_t *data);
int socketcan_configure_channel(uint8_t channel, uint32_t arb_bitrate);
int socketcan_configure_channel_timing(uint8_t channel,
                                       uint32_t prop_seg,
                                       uint32_t phase_seg1,
                                       uint32_t phase_seg2,
                                       uint32_t sjw,
                                       uint32_t brp);
int socketcan_configure_channel_data_timing(uint8_t channel,
                                            uint32_t prop_seg,
                                            uint32_t phase_seg1,
                                            uint32_t phase_seg2,
                                            uint32_t sjw,
                                            uint32_t brp);
int socketcan_set_channel_fd_mode(uint8_t channel, uint8_t fd_enabled);
int socketcan_set_channel_started(uint8_t channel, uint8_t start);
int socketcan_get_channel_state(uint8_t channel,
                                uint32_t *state,
                                uint32_t *rxerr,
                                uint32_t *txerr);
int park_unused_task(void);

void callback_can_rxfifo0_msgpending(FDCAN_HandleTypeDef *hcan);
void callback_can_rxfifo1_msgpending(FDCAN_HandleTypeDef *hcan);
void callback_spi_txrxcplt(SPI_HandleTypeDef *hspi);
void callback_spi_error(SPI_HandleTypeDef *hspi);
void callback_uartex_rxevent(UART_HandleTypeDef *huart, uint16_t Size, DMA_HandleTypeDef* hdma_usarta_rx, DMA_HandleTypeDef* hdma_usartb_rx);
void callback_uart_txcplt(UART_HandleTypeDef *huart, DMA_HandleTypeDef* hdma_usarta_rx, DMA_HandleTypeDef* hdma_usartb_rx);
void init_cdc_fs(USBD_HandleTypeDef* hUsbDeviceFS);
int8_t cdc_recv_fs(USBD_HandleTypeDef* hUsbDeviceFS, uint8_t* Buf, uint32_t *Len);
#endif /* INC_LOOP_FUNCTION_H_ */
