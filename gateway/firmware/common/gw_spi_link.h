/* SPI1 inter-MCU link: PA4 NSS, PA5 SCK, PA6 MISO, PA7 MOSI (AF0), mode 0, 8-bit MSB first,
 * DMA1 Ch1 = RX, Ch2 = TX, fixed 256-byte full-duplex transfers.
 * MCU1 = master with software CS on PA4; MCU2 = slave with hardware NSS input on PA4. */
#ifndef GW_SPI_LINK_H
#define GW_SPI_LINK_H

#include "gw_board.h"
#include "gw_spi_proto.h"

extern uint8_t g_spi_tx[GW_SPI_XFER_SIZE];
extern uint8_t g_spi_rx[GW_SPI_XFER_SIZE];

void GwSpiLink_Init(uint8_t master);
/* Master: start one transfer of g_spi_tx/g_spi_rx. Returns 0 if started. */
int GwSpiLink_MasterStart(void);
/* Master: 1 = transfer finished (g_spi_rx valid), -1 = aborted after 5 ms timeout, 0 = in progress. */
int GwSpiLink_MasterDone(uint32_t now_ms);
/* Slave: bind protocol state; completion is processed in the superloop. */
void GwSpiLink_SlaveStart(gw_spi_slave_t *slave);
int GwSpiLink_SlaveHealthy(void); /* no DMA fault awaiting resynchronisation */
/* Slave: resynchronise when a transfer ended misaligned (call from the superloop). */
void GwSpiLink_SlaveService(void);

#endif
