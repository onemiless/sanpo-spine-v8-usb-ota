/* USB CDC byte transport: ISR-fed RX FIFO, double-buffered TX, completed-byte accounting. */
#ifndef GW_USB_LINK_H
#define GW_USB_LINK_H

#include <stdint.h>

#define GW_USB_TX_BUF 512U

void GwUsbLink_OnRx(const uint8_t *data, uint32_t len);  /* USB ISR */
void GwUsbLink_OnTxComplete(uint32_t len);               /* USB ISR */
void GwUsbLink_OnReset(void);                            /* CDC (re)initialised */
int GwUsbLink_ReadByte(uint8_t *b, uint32_t session);    /* 0 = got byte from the specified session */
int GwUsbLink_Send(const uint8_t *data, uint32_t len, uint32_t session); /* all-or-nothing; 0 = queued */
uint32_t GwUsbLink_TxSpace(void);
void GwUsbLink_Poll(void);                               /* start next IN transfer if idle */
uint32_t GwUsbLink_TxQueued(void);                       /* bytes accepted by Send() so far */
uint32_t GwUsbLink_TxCompleted(void);                    /* bytes whose IN transfer completed */
uint32_t GwUsbLink_Session(void);                        /* CDC reinitialisation counter */
int GwUsbLink_Configured(void);

#endif
