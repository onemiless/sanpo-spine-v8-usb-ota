/* Inter-MCU SPI1 batch protocol: every transfer is exactly 256 bytes, full duplex.
 *
 * Header (32 B): 0 magic u16 | 2 version u8 | 3 msg_type u8 | 4 seq u16 | 6 role u8 | 7 count u8 |
 *   8 config_hash u32 | 12 map_epoch u32 | 16 tx_time_us u32 | 20 drops u32 | 24 health u8 |
 *   25 mode u8 | 26 ack_seq u16 | 28 cfg_progress u16 | 30 flags u8 | 31 reserved u8
 * Payload (222 B @32): DATA/CFG_ACK = count x 18-byte frame records (<= 12);
 *   CFG_SYNC = hash u32 | total u16 | offset u16 | len u8 | data[<= 208]
 * CRC-16-CCITT over bytes 0..253, stored LE at 254.
 *
 * Reliability: MCU2 (slave) -> MCU1 (master) frame batches use go-back-N with a 4-batch window and
 * cumulative ack_seq, so CRC errors and MCU1 ring back-pressure cause retransmission, not loss. */
#ifndef GW_SPI_PROTO_H
#define GW_SPI_PROTO_H

#include "gw_config.h"
#include "gw_ring.h"

#define GW_SPI_XFER_SIZE    256U
#define GW_SPI_MAGIC        0x5347U
#define GW_SPI_VERSION      1U
#define GW_SPI_HDR_SIZE     32U
#define GW_SPI_PAYLOAD_SIZE 222U
#define GW_SPI_CRC_OFFSET   254U
#define GW_SPI_MAX_FRAMES   12U
#define GW_SPI_CFG_CHUNK    208U
#define GW_SPI_WINDOW       4U

enum { GW_SPI_MSG_DATA = 1, GW_SPI_MSG_CFG_SYNC = 2, GW_SPI_MSG_CFG_ACK = 3 };
enum { GW_SPI_OK = 0, GW_SPI_E_MAGIC = -1, GW_SPI_E_VERSION = -2, GW_SPI_E_CRC = -3, GW_SPI_E_FORMAT = -4 };

/* health bits (sender's local state) */
#define GW_HEALTH_BUSOFF_A   0x01U /* FDCAN1 bus-off */
#define GW_HEALTH_BUSOFF_B   0x02U /* FDCAN2 bus-off */
#define GW_HEALTH_PASSIVE_A  0x04U
#define GW_HEALTH_PASSIVE_B  0x08U
#define GW_HEALTH_DROPPED    0x10U /* at least one frame dropped since boot */
#define GW_HEALTH_CFG_VALID  0x20U
#define GW_HEALTH_BACKLOG    0x40U /* slave has more frames queued: master should poll sooner */
#define GW_SPI_FLAG_SYNCED      0x01U /* master: ack_seq is meaningful */
#define GW_SPI_FLAG_CAPTURE_ALL 0x02U /* master: USB capture includes CAN1/CAN2 -> slave sends every frame */

typedef struct
{
  uint8_t msg_type, role, count, health, mode, flags;
  uint16_t seq, ack_seq, cfg_progress;
  uint32_t config_hash, map_epoch, tx_time_us, drops;
} gw_spi_hdr_t;

void GwSpi_Encode(uint8_t out[GW_SPI_XFER_SIZE], const gw_spi_hdr_t *h, const uint8_t *payload, size_t len);
int GwSpi_Decode(const uint8_t in[GW_SPI_XFER_SIZE], gw_spi_hdr_t *h);

typedef struct
{
  gw_ring_t *tx_ring;
  uint8_t batch[GW_SPI_WINDOW][GW_SPI_MAX_FRAMES * GW_FRAME_RECORD_SIZE];
  uint8_t batch_count[GW_SPI_WINDOW];
  uint16_t base_seq, next_new, send_seq, cur_sent, prev_sent;
  uint8_t sent_transfers;
  int32_t time_offset_us; /* master_time = slave_time + offset */
  /* Config mirror (RAM only on MCU2) */
  gw_cfg_session_t cfg_rx;
  uint32_t cfg_rx_hash;
  gw_config_t mirror;
  uint8_t mirror_image[GW_CFG_IMAGE_SIZE];
  uint8_t mirror_valid, send_cfg_ack;
  uint32_t mirror_hash, master_map_epoch;
  uint8_t capture_all; /* last GW_SPI_FLAG_CAPTURE_ALL seen from the master */
  /* Selective filter (built from the mirror on first use after every config change) */
  uint8_t id_filter[GW_ID_FILTER_BYTES];
  uint32_t filter_hash; /* mirror hash id_filter was built from, 0 = none */
  uint32_t filtered;    /* frames withheld from SPI by the filter */
  /* Local status supplied by the application before each Build() */
  uint8_t health, mode;
  uint32_t drops;
  uint32_t rx_ok, rx_err, rewinds;
} gw_spi_slave_t;

void GwSpiSlave_Init(gw_spi_slave_t *s, gw_ring_t *tx_ring);
void GwSpiSlave_Receive(gw_spi_slave_t *s, const uint8_t in[GW_SPI_XFER_SIZE], uint32_t now_us);
void GwSpiSlave_Build(gw_spi_slave_t *s, uint8_t out[GW_SPI_XFER_SIZE], uint32_t now_us);
/* Queue a local car frame for MCU1. Without CAPTURE_ALL and with a valid mirror, only fingerprint /
 * forward-rule IDs are queued. Returns 1 queued, 0 filtered out, -1 ring full (counted in drops). */
int GwSpiSlave_Offer(gw_spi_slave_t *s, const gw_can_frame_t *f);

typedef struct
{
  uint8_t synced, ooo_run;
  uint16_t expect_seq, tx_seq;
  const uint8_t *cfg_image; /* active config image to mirror to MCU2, NULL = none */
  uint32_t cfg_hash, sync_hash, map_epoch, drops;
  uint8_t mode, health, capture_all;
  /* Last valid slave status */
  uint8_t slave_seen, slave_health, slave_mode;
  uint16_t slave_cfg_progress, err_streak;
  uint32_t slave_hash, slave_drops, slave_map_epoch;
  uint32_t rx_ok, rx_err, rx_dup, rx_backpressure, frames_rx;
} gw_spi_master_t;

void GwSpiMaster_Init(gw_spi_master_t *m);
void GwSpiMaster_Build(gw_spi_master_t *m, uint8_t out[GW_SPI_XFER_SIZE], uint32_t now_us);
/* Returns accepted frame count (>= 0) or a GW_SPI_E_* error. Frames land in rx_ring. */
int GwSpiMaster_Receive(gw_spi_master_t *m, const uint8_t in[GW_SPI_XFER_SIZE], gw_ring_t *rx_ring);
static inline int GwSpiMaster_CfgSynced(const gw_spi_master_t *m)
{
  return m->cfg_image && m->slave_seen && m->slave_hash == m->cfg_hash;
}

#endif
