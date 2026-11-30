/* Inter-MCU SPI1 batch protocol: every transfer is exactly 256 bytes, full duplex.
 *
 * Header (32 B): 0 magic u16 | 2 version u8 | 3 msg_type u8 | 4 seq u16 | 6 role u8 | 7 count u8 |
 *   8 config_hash u32 | 12 map_epoch u32 | 16 tx_time_us u32 | 20 drops u32 | 24 health u8 |
 *   25 mode u8 | 26 ack_seq u16 | 28 cfg_progress u16 | 30 flags u8 | 31 aux u8
 *   aux: master = map_ports (port_of_bus[0..2], 2 bits each: p0 | p1 << 2 | p2 << 4), every transfer;
 *        slave  = rev_ack_seq (last accepted REV_TX sequence number). Slave flags = GW_SPI_SLAVE_FLAG_*.
 * Payload (222 B @32): DATA/CFG_ACK = count x 18-byte frame records (<= 12);
 *   CFG_SYNC = hash u32 | total u16 | offset u16 | len u8 | data[<= 208]
 *   REV_TX (master only, Phase 3) = rev_seq u8 (1..255) | 0 u8 | count (1..12) x 18-byte records
 * CRC-16-CCITT over bytes 0..253, stored LE at 254.
 *
 * Reliability: MCU2 (slave) -> MCU1 (master) frame batches use go-back-N with a 4-batch window and
 * cumulative ack_seq, so CRC errors and MCU1 ring back-pressure cause retransmission, not loss.
 * REV_TX (MCU1 -> MCU2 car TX) is stop-and-wait and at-most-once: MCU2 ignores a repeated rev_seq, MCU1
 * resends the in-flight batch until rev_ack_seq matches, and drops it once a frame is older than 100 ms
 * or the mode leaves BIDIR_ACTIVE. A late or duplicate frame never reaches the car. */
#ifndef GW_SPI_PROTO_H
#define GW_SPI_PROTO_H

#include "gw_config.h"
#include "gw_feature_rewrite.h"
#include "gw_ring.h"
#include "gw_router.h"

#define GW_SPI_XFER_SIZE    256U
#define GW_SPI_MAGIC        0x5347U
#define GW_SPI_VERSION      1U
#define GW_SPI_HDR_SIZE     32U
#define GW_SPI_PAYLOAD_SIZE 222U
#define GW_SPI_CRC_OFFSET   254U
#define GW_SPI_MAX_FRAMES   12U
#define GW_SPI_CFG_CHUNK    208U
#define GW_SPI_WINDOW       4U
#define GW_SPI_ERR_STREAK_MAX 100U /* consecutive MCU1 RX / transport errors before the peer is dropped */

enum { GW_SPI_MSG_DATA = 1, GW_SPI_MSG_CFG_SYNC = 2, GW_SPI_MSG_CFG_ACK = 3, GW_SPI_MSG_REV_TX = 4 };
enum { GW_SPI_OK = 0, GW_SPI_E_MAGIC = -1, GW_SPI_E_VERSION = -2, GW_SPI_E_CRC = -3, GW_SPI_E_FORMAT = -4 };

/* health bits (sender's local state) */
#define GW_HEALTH_BUSOFF_A   0x01U /* FDCAN1 bus-off */
#define GW_HEALTH_BUSOFF_B   0x02U /* FDCAN2 bus-off */
#define GW_HEALTH_PASSIVE_A  0x04U
#define GW_HEALTH_PASSIVE_B  0x08U
#define GW_HEALTH_DROPPED    0x10U /* at least one frame dropped since boot */
#define GW_HEALTH_CFG_VALID  0x20U
#define GW_HEALTH_BACKLOG    0x40U /* slave has more frames queued: master should poll sooner */
#define GW_SPI_FLAG_THERMAL       0x04U /* master requests thermal observations from CAN2 */
#define GW_SPI_FLAG_FEAT_SETTINGS 0x08U /* master appends 3-byte feature settings at payload[218..220] */
#define GW_SPI_FLAG_DAS_CFG_CACHE 0x10U /* master: DATA payload[0..5] carries cached DAS config frame */
#define GW_SPI_FLAG_SYNCED        0x01U /* master: ack_seq is meaningful */
#define GW_SPI_FLAG_CAPTURE_ALL   0x02U /* master: USB capture includes CAN1/CAN2 -> slave sends every frame */
#define GW_SPI_SLAVE_FLAG_TX_A    0x01U /* slave: FDCAN1 (CAN1) in normal (TX-capable) mode */
#define GW_SPI_SLAVE_FLAG_TX_B    0x02U /* slave: FDCAN2 (CAN2) in normal (TX-capable) mode */
#define GW_SPI_SLAVE_FLAG_CAN_ACT 0x04U /* slave: toggles on build when local CAN1/CAN2 activity advances */
#define GW_SPI_REV_HDR            2U    /* REV_TX payload: rev_seq u8 | reserved u8 */
#define GW_SPI_FEAT_OFFSET        218U  /* trailing payload bytes [218..220]: mask u16 LE | target_c u8 */

static inline uint8_t GwSpi_PackMap(const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT])
{
  return (uint8_t)((port_of_bus[0] & 3U) | ((port_of_bus[1] & 3U) << 2) | ((port_of_bus[2] & 3U) << 4));
}
static inline void GwSpi_UnpackMap(uint8_t v, uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT])
{
  for (unsigned i = 0; i < GW_LOGICAL_BUS_COUNT; i++) port_of_bus[i] = (uint8_t)(((unsigned)v >> (2U * i)) & 3U);
}

typedef struct
{
  uint8_t msg_type, role, count, health, mode, flags, aux;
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
  uint8_t thermal_enabled;
  uint8_t capture_all; /* last GW_SPI_FLAG_CAPTURE_ALL seen from the master */
  /* Selective filter (built from the mirror on first use after every config change) */
  uint8_t id_filter[GW_ID_FILTER_BYTES];
  uint32_t filter_hash; /* mirror hash id_filter was built from, 0 = none */
  uint32_t filtered;    /* frames withheld from SPI by the filter */
  /* Local status supplied by the application before each Build() */
  uint8_t health, mode, slave_flags, can_act_toggle;
  uint32_t drops, can_activity, last_can_act;
  uint32_t rx_ok, rx_err, rewinds;
  /* Phase 3: master state seen on every valid transfer + REV_TX downlink */
  uint8_t master_mode, master_port_of_bus[GW_LOGICAL_BUS_COUNT];
  uint32_t master_hash;
  gw_ring_t *rev_ring; /* accepted REV_TX frames for the superloop; NULL = every REV_TX is rejected */
  uint8_t last_rev_seq, rev_invalidated, local_revoked; /* latched until the MCU2 TX pass clears old queues */
  uint8_t link_fault; /* last SPI event was a transport / CRC error (cleared by the next valid packet) */
  uint8_t withdrawn;  /* last valid packet withdrew authorization; kept across later transport errors */
  uint32_t rev_rx, rev_rejected, rev_flushed;
  uint16_t feat_changed; /* accumulated until the collector invalidates queued feature frames */
  gw_feature_settings_t feat_settings; /* synced from MCU1 every SPI transfer; cleared on transport error */
  gw_das_cfg_cache_t das_cfg;          /* cached real DAS config frame synced from MCU1 DATA packets */
} gw_spi_slave_t;

void GwSpiSlave_Init(gw_spi_slave_t *s, gw_ring_t *tx_ring);
void GwSpiSlave_TransportError(gw_spi_slave_t *s);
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
  uint8_t mode, health, capture_all, thermal_enabled;
  /* Last valid slave status */
  uint8_t slave_seen, slave_health, slave_mode;
  uint16_t slave_cfg_progress, err_streak;
  uint32_t slave_hash, slave_drops, slave_map_epoch;
  uint32_t rx_ok, rx_err, rx_dup, rx_backpressure, frames_rx;
  /* Phase 3 */
  uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT]; /* sent as map_ports in every header (0 = not identified) */
  gw_ring_t *rev_ring;                       /* reverse frames for CAN1/CAN2 (NULL = none) */
  uint8_t rev_batch[GW_SPI_MAX_FRAMES * GW_FRAME_RECORD_SIZE];
  uint8_t rev_count, rev_restore_count, rev_seq, rev_next_seq, rev_sends; /* rev_seq 0 = no batch in flight */
  uint32_t rev_oldest_us, rev_epoch, rev_cfg_hash;
  uint8_t slave_flags, slave_rev_ack, slave_act_bit;
  uint32_t slave_act_bumps;
  uint32_t rev_batches, rev_retries, rev_acked, rev_expired, rev_flushed;
  gw_feature_settings_t feat_settings;
  gw_das_cfg_cache_t das_cfg;
} gw_spi_master_t;

void GwSpiMaster_Init(gw_spi_master_t *m);
void GwSpiMaster_FlushRev(gw_spi_master_t *m);
void GwSpiMaster_TransportError(gw_spi_master_t *m);
void GwSpiMaster_Build(gw_spi_master_t *m, uint8_t out[GW_SPI_XFER_SIZE], uint32_t now_us);
/* Returns accepted frame count (>= 0) or a GW_SPI_E_* error. Frames land in rx_ring. */
int GwSpiMaster_Receive(gw_spi_master_t *m, const uint8_t in[GW_SPI_XFER_SIZE], gw_ring_t *rx_ring);
static inline int GwSpiMaster_CfgSynced(const gw_spi_master_t *m)
{
  return m->cfg_image && m->slave_seen && m->slave_hash == m->cfg_hash;
}

#endif
