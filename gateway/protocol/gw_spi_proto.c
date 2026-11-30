#include "gw_spi_proto.h"
#include "gw_usb_proto.h"
#include "gw_t2can.h"

#include "gw_crc.h"
#include <string.h>

#define SEQ_DIFF(a, b) ((int16_t)(uint16_t)((a) - (b)))

/* Master flag bits stay distinct; feature settings sit after the largest REV_TX / CFG_SYNC payload
 * and inside the CRC-covered bytes 0..253. */
_Static_assert(((GW_SPI_FLAG_SYNCED | GW_SPI_FLAG_CAPTURE_ALL | GW_SPI_FLAG_THERMAL) & GW_SPI_FLAG_FEAT_SETTINGS) == 0U &&
               ((GW_SPI_FLAG_SYNCED | GW_SPI_FLAG_CAPTURE_ALL | GW_SPI_FLAG_THERMAL | GW_SPI_FLAG_FEAT_SETTINGS) &
                GW_SPI_FLAG_DAS_CFG_CACHE) == 0U,
               "master SPI flag overlap");
_Static_assert(GW_SPI_REV_HDR + GW_SPI_MAX_FRAMES * GW_FRAME_RECORD_SIZE <= GW_SPI_FEAT_OFFSET &&
               9U + GW_SPI_CFG_CHUNK <= GW_SPI_FEAT_OFFSET &&
               GW_DAS_CFG_DLC <= GW_SPI_FEAT_OFFSET &&
               GW_SPI_HDR_SIZE + GW_SPI_FEAT_OFFSET + 3U <= GW_SPI_CRC_OFFSET, "feature settings layout");

void GwSpi_Encode(uint8_t out[GW_SPI_XFER_SIZE], const gw_spi_hdr_t *h, const uint8_t *payload, size_t len)
{
  memset(out, 0, GW_SPI_XFER_SIZE);
  gw_put_u16(out, GW_SPI_MAGIC);
  out[2] = GW_SPI_VERSION;
  out[3] = h->msg_type;
  gw_put_u16(out + 4, h->seq);
  out[6] = h->role;
  out[7] = h->count;
  gw_put_u32(out + 8, h->config_hash);
  gw_put_u32(out + 12, h->map_epoch);
  gw_put_u32(out + 16, h->tx_time_us);
  gw_put_u32(out + 20, h->drops);
  out[24] = h->health;
  out[25] = h->mode;
  gw_put_u16(out + 26, h->ack_seq);
  gw_put_u16(out + 28, h->cfg_progress);
  out[30] = h->flags;
  out[31] = h->aux;
  if (payload && len) memcpy(out + GW_SPI_HDR_SIZE, payload, len > GW_SPI_PAYLOAD_SIZE ? GW_SPI_PAYLOAD_SIZE : len);
  gw_put_u16(out + GW_SPI_CRC_OFFSET, GwCrc16(out, GW_SPI_CRC_OFFSET));
}

int GwSpi_Decode(const uint8_t in[GW_SPI_XFER_SIZE], gw_spi_hdr_t *h)
{
  if (gw_get_u16(in) != GW_SPI_MAGIC) return GW_SPI_E_MAGIC;
  if (GwCrc16(in, GW_SPI_CRC_OFFSET) != gw_get_u16(in + GW_SPI_CRC_OFFSET)) return GW_SPI_E_CRC;
  if (in[2] != GW_SPI_VERSION) return GW_SPI_E_VERSION;
  h->msg_type = in[3];
  h->seq = gw_get_u16(in + 4);
  h->role = in[6];
  h->count = in[7];
  h->config_hash = gw_get_u32(in + 8);
  h->map_epoch = gw_get_u32(in + 12);
  h->tx_time_us = gw_get_u32(in + 16);
  h->drops = gw_get_u32(in + 20);
  h->health = in[24];
  h->mode = in[25];
  h->ack_seq = gw_get_u16(in + 26);
  h->cfg_progress = gw_get_u16(in + 28);
  h->flags = in[30];
  h->aux = in[31];
  if (h->msg_type < GW_SPI_MSG_DATA || h->msg_type > GW_SPI_MSG_REV_TX || h->count > GW_SPI_MAX_FRAMES ||
      (h->msg_type == GW_SPI_MSG_CFG_SYNC && h->count != 0U) || (h->msg_type == GW_SPI_MSG_REV_TX && h->count == 0U))
    return GW_SPI_E_FORMAT;
  return GW_SPI_OK;
}

/* ------------------------------------------------------------------ slave (MCU2) */

void GwSpiSlave_Init(gw_spi_slave_t *s, gw_ring_t *tx_ring)
{
  memset(s, 0, sizeof(*s));
  s->tx_ring = tx_ring;
}

static void slave_cfg_chunk(gw_spi_slave_t *s, const uint8_t *p)
{
  uint32_t hash = gw_get_u32(p);
  uint16_t total = gw_get_u16(p + 4), offset = gw_get_u16(p + 6);
  uint8_t len = p[8];
  if (len > GW_SPI_CFG_CHUNK) return;
  if (s->cfg_rx.active && hash != s->cfg_rx_hash) GwCfgSession_Abort(&s->cfg_rx);
  if (offset == 0U && (!s->cfg_rx.active || s->cfg_rx.received != 0U || s->cfg_rx_hash != hash))
  {
    if (GwCfgSession_Begin(&s->cfg_rx, total) != GW_CFG_OK) return;
    s->cfg_rx_hash = hash;
  }
  if (!s->cfg_rx.active || hash != s->cfg_rx_hash) return;
  if (offset != s->cfg_rx.received) return; /* duplicate or out of order: master follows cfg_progress */
  if (GwCfgSession_Write(&s->cfg_rx, offset, p + 9, len) != GW_CFG_OK) { GwCfgSession_Abort(&s->cfg_rx); return; }
  if (s->cfg_rx.received != s->cfg_rx.total) return;
  if (GwConfig_ImageHash(s->cfg_rx.buf) != hash) { GwCfgSession_Abort(&s->cfg_rx); return; }
  if (GwCfgSession_Commit(&s->cfg_rx, &s->mirror) == GW_CFG_OK)
  {
    memcpy(s->mirror_image, s->cfg_rx.buf, GW_CFG_IMAGE_SIZE);
    s->mirror_valid = 1U;
    s->mirror_hash = hash;
    s->send_cfg_ack = 1U;
  }
}

/* At-most-once: a repeated rev_seq (master retry after a lost ack) is acked again but never re-queued. */
static void slave_rev_tx(gw_spi_slave_t *s, const gw_spi_hdr_t *h, const uint8_t *p)
{
  if (p[0] == 0U || p[0] == s->last_rev_seq) return;
  s->last_rev_seq = p[0];
  if (h->mode != GW_MODE_BIDIR_ACTIVE || !s->rev_ring)
  {
    for (unsigned i = 0; i < h->count; i++)
    {
      gw_can_frame_t f;
      if (GwFrame_Decode(p + GW_SPI_REV_HDR + i * GW_FRAME_RECORD_SIZE, &f) == 0 && GwT2can_IsRestoreFrame(&f))
        gw_restore_counts[GW_RS_BLOCKED]++;
    }
    s->rev_rejected += h->count;
    return;
  }
  for (unsigned i = 0; i < h->count; i++)
  {
    gw_can_frame_t f;
    if (GwFrame_Decode(p + GW_SPI_REV_HDR + i * GW_FRAME_RECORD_SIZE, &f) != 0) { s->rev_rejected++; continue; }
    if (GwRing_Push(s->rev_ring, &f) == 0) s->rev_rx++; /* overflow counted in rev_ring->drops */
    else if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[GW_RS_FULL]++;
  }
}

/* Retire only frames received under the previous authorization, before accepting this packet. */
static void slave_invalidate_rev(gw_spi_slave_t *s)
{
  if (s->rev_ring)
  {
    gw_can_frame_t f;
    while (GwRing_Pop(s->rev_ring, &f) == 0)
    {
      if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[GW_RS_BLOCKED]++;
      s->rev_flushed++;
    }
  }
  s->rev_invalidated = 1U;
}

void GwSpiSlave_TransportError(gw_spi_slave_t *s)
{
  s->rx_err++;
  s->link_fault = 1U;
  s->thermal_enabled = 0U;
  s->feat_settings.enabled_mask = 0U;
  s->das_cfg.valid = 0U;
  s->master_mode = GW_MODE_SAFE_LISTEN;
  s->master_hash = 0U;
  s->master_map_epoch = 0U;
  memset(s->master_port_of_bus, 0, sizeof(s->master_port_of_bus));
  slave_invalidate_rev(s);
}

void GwSpiSlave_Receive(gw_spi_slave_t *s, const uint8_t in[GW_SPI_XFER_SIZE], uint32_t now_us)
{
  gw_spi_hdr_t h;
  if (GwSpi_Decode(in, &h) != GW_SPI_OK || h.role != GW_ROLE_MCU1)
  {
    GwSpiSlave_TransportError(s);
    return;
  }
  s->rx_ok++;
  s->link_fault = 0U;
  uint8_t map[GW_LOGICAL_BUS_COUNT];
  GwSpi_UnpackMap(h.aux, map);
  /* Only a validated master packet can explicitly withdraw the local map. Keep
   * this edge until service, even if another packet restores the same mapping. */
  s->withdrawn = (uint8_t)(h.mode != GW_MODE_BIDIR_ACTIVE || !h.map_epoch || !s->mirror_valid ||
                           h.config_hash != s->mirror_hash || !GwRouter_ValidPortMap(&s->mirror, map));
  if (s->withdrawn || s->master_hash != h.config_hash || s->master_map_epoch != h.map_epoch ||
      memcmp(s->master_port_of_bus, map, sizeof(map)))
    s->local_revoked = 1U;
  if (s->master_map_epoch != h.map_epoch || s->master_mode != h.mode || s->master_hash != h.config_hash ||
      memcmp(s->master_port_of_bus, map, sizeof(map)) != 0)
    slave_invalidate_rev(s);
  s->time_offset_us = (int32_t)(h.tx_time_us - now_us);
  s->master_map_epoch = h.map_epoch;
  s->master_mode = h.mode;
  s->master_hash = h.config_hash;
  memcpy(s->master_port_of_bus, map, sizeof(map));
  s->thermal_enabled = (h.flags & GW_SPI_FLAG_THERMAL) != 0U;
  s->capture_all = (h.flags & GW_SPI_FLAG_CAPTURE_ALL) ? 1U : 0U;
  uint16_t previous_mask = s->feat_settings.enabled_mask;
  if (h.flags & GW_SPI_FLAG_FEAT_SETTINGS)
  {
    const uint8_t *fp = in + GW_SPI_HDR_SIZE + GW_SPI_FEAT_OFFSET;
    s->feat_settings.enabled_mask = gw_get_u16(fp);
    s->feat_settings.target_c = fp[2];
  }
  else
  {
    s->feat_settings.enabled_mask = 0U;
  }
  s->feat_changed |= previous_mask ^ s->feat_settings.enabled_mask;
  if (h.msg_type == GW_SPI_MSG_DATA)
  {
    if (h.flags & GW_SPI_FLAG_DAS_CFG_CACHE)
    {
      s->das_cfg.valid = 1U;
      memcpy(s->das_cfg.data, in + GW_SPI_HDR_SIZE, GW_DAS_CFG_DLC);
    }
    else
    {
      s->das_cfg.valid = 0U;
    }
  }
  if (h.msg_type == GW_SPI_MSG_CFG_SYNC) slave_cfg_chunk(s, in + GW_SPI_HDR_SIZE);
  if (h.msg_type == GW_SPI_MSG_REV_TX) slave_rev_tx(s, &h, in + GW_SPI_HDR_SIZE);

  if (!(h.flags & GW_SPI_FLAG_SYNCED)) return;
  uint16_t acked_next = (uint16_t)(h.ack_seq + 1U);
  int16_t advance = SEQ_DIFF(acked_next, s->base_seq);
  if (advance > 0 && advance <= SEQ_DIFF(s->next_new, s->base_seq)) s->base_seq = acked_next;
  /* The ack reflects transfers up to the previous one: if that batch is still unacked, go back. */
  if (s->sent_transfers >= 2U && SEQ_DIFF(h.ack_seq, s->prev_sent) < 0 && s->send_seq != s->base_seq)
  {
    s->send_seq = s->base_seq;
    s->rewinds++;
  }
}

void GwSpiSlave_Build(gw_spi_slave_t *s, uint8_t out[GW_SPI_XFER_SIZE], uint32_t now_us)
{
  if (s->send_seq == s->next_new)
  {
    if ((uint16_t)(s->next_new - s->base_seq) >= GW_SPI_WINDOW)
      s->send_seq = s->base_seq; /* window full: resend oldest */
    else
    {
      unsigned slot = s->next_new % GW_SPI_WINDOW, n = 0;
      gw_can_frame_t f;
      while (n < GW_SPI_MAX_FRAMES && GwRing_Pop(s->tx_ring, &f) == 0)
      {
        f.ts_us = (uint32_t)(f.ts_us + (uint32_t)s->time_offset_us);
        GwFrame_Encode(&s->batch[slot][n * GW_FRAME_RECORD_SIZE], &f);
        n++;
      }
      s->batch_count[slot] = (uint8_t)n;
      s->next_new++;
    }
  }
  unsigned slot = s->send_seq % GW_SPI_WINDOW;
  gw_spi_hdr_t h = {0};
  h.msg_type = s->send_cfg_ack ? GW_SPI_MSG_CFG_ACK : GW_SPI_MSG_DATA;
  h.role = GW_ROLE_MCU2;
  h.seq = s->send_seq;
  h.count = s->batch_count[slot];
  h.config_hash = s->mirror_valid ? s->mirror_hash : 0U;
  h.map_epoch = s->master_map_epoch;
  h.tx_time_us = now_us;
  h.drops = s->drops + s->tx_ring->drops;
  h.health = (uint8_t)(s->health | (s->mirror_valid ? GW_HEALTH_CFG_VALID : 0U) |
                       (s->tx_ring->drops ? GW_HEALTH_DROPPED : 0U) |
                       (GwRing_Count(s->tx_ring) ? GW_HEALTH_BACKLOG : 0U));
  h.mode = s->mode;
  if (s->can_activity != s->last_can_act)
  {
    s->last_can_act = s->can_activity;
    s->can_act_toggle ^= GW_SPI_SLAVE_FLAG_CAN_ACT;
  }
  h.flags = (uint8_t)((s->slave_flags & ~GW_SPI_SLAVE_FLAG_CAN_ACT) | s->can_act_toggle);
  h.aux = s->last_rev_seq;
  h.cfg_progress = s->cfg_rx.active ? s->cfg_rx.received : 0U;
  GwSpi_Encode(out, &h, s->batch[slot], (size_t)h.count * GW_FRAME_RECORD_SIZE);
  s->send_cfg_ack = 0U;
  s->prev_sent = s->cur_sent;
  s->cur_sent = s->send_seq;
  if (s->sent_transfers < 2U) s->sent_transfers++;
  s->send_seq++;
}

int GwSpiSlave_Offer(gw_spi_slave_t *s, const gw_can_frame_t *f)
{
  if (!s->capture_all && s->mirror_valid)
  {
    if (s->filter_hash != s->mirror_hash)
    {
      GwConfig_BuildIdFilter(&s->mirror, s->id_filter);
      s->filter_hash = s->mirror_hash;
    }
    int want_das_cfg = !s->das_cfg.valid && s->master_port_of_bus[0] == f->port &&
                       f->id == GW_FEAT_ID_DAS_CONFIG && f->dlc == GW_DAS_CFG_DLC && f->flags == 0U;
    if (!GwIdFilter_Has(s->id_filter, f) && !GwT2can_Wants(f, s->thermal_enabled) && !want_das_cfg &&
        !(s->master_mode == GW_MODE_BIDIR_ACTIVE && GwFeat_Can3TlsscInput(s->master_port_of_bus, f))) { s->filtered++; return 0; }
  }
  return GwRing_Push(s->tx_ring, f) == 0 ? 1 : -1;
}

/* ------------------------------------------------------------------ master (MCU1) */

void GwSpiMaster_Init(gw_spi_master_t *m) { memset(m, 0, sizeof(*m)); }

void GwSpiMaster_FlushRev(gw_spi_master_t *m)
{
  gw_can_frame_t f;
  if (m->rev_seq)
  {
    m->rev_flushed += m->rev_count;
    gw_restore_counts[m->rev_sends ? GW_RS_SPI_UNCONFIRMED : GW_RS_BLOCKED] += m->rev_restore_count;
  }
  m->rev_seq = 0U;
  m->rev_restore_count = 0U;
  while (m->rev_ring && GwRing_Pop(m->rev_ring, &f) == 0)
  {
    if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[GW_RS_BLOCKED]++;
    m->rev_flushed++;
  }
}

static void master_forget_peer(gw_spi_master_t *m)
{
  m->slave_seen = 0U;
  m->slave_health = 0U;
  m->slave_mode = 0U;
  m->slave_hash = 0U;
  m->slave_flags = 0U;
  m->slave_cfg_progress = 0U;
  GwSpiMaster_FlushRev(m);
}

/* Shared by CRC / format errors and DMA start / timeout errors: only a long streak drops the peer. */
static void master_rx_error(gw_spi_master_t *m)
{
  m->rx_err++;
  if (m->err_streak < GW_SPI_ERR_STREAK_MAX) m->err_streak++;
  if (m->err_streak >= GW_SPI_ERR_STREAK_MAX)
  {
    m->synced = 0U;
    m->ooo_run = 0U;
    master_forget_peer(m);
  }
}

void GwSpiMaster_TransportError(gw_spi_master_t *m) { master_rx_error(m); }

/* Keeps / refills the single in-flight REV_TX batch. Returns 1 when a batch must be (re)sent. */
static int master_rev_prepare(gw_spi_master_t *m, uint32_t now_us)
{
  gw_can_frame_t f;
  if (m->mode != GW_MODE_BIDIR_ACTIVE ||
      (m->rev_seq && (m->map_epoch != m->rev_epoch || m->cfg_hash != m->rev_cfg_hash)))
  {
    GwSpiMaster_FlushRev(m);
    if (m->mode != GW_MODE_BIDIR_ACTIVE) return 0;
  }
  if (m->rev_seq && GwRouter_IsExpired(now_us, m->rev_oldest_us))
  {
    m->rev_expired += m->rev_count; /* never deliver late: drop the whole unacked batch */
    gw_restore_counts[m->rev_sends ? GW_RS_SPI_UNCONFIRMED : GW_RS_EXPIRED] += m->rev_restore_count;
    m->rev_seq = 0U;
    m->rev_restore_count = 0U;
  }
  if (m->rev_seq || !m->rev_ring) return m->rev_seq != 0U;
  uint8_t n = 0, rn = 0;
  while (n < GW_SPI_MAX_FRAMES && GwRing_Pop(m->rev_ring, &f) == 0)
  {
    if (GwRouter_IsExpired(now_us, f.ts_us))
    {
      if (GwT2can_IsRestoreFrame(&f)) gw_restore_counts[GW_RS_EXPIRED]++;
      m->rev_expired++;
      continue;
    }
    if (n == 0U) m->rev_oldest_us = f.ts_us;
    if (GwT2can_IsRestoreFrame(&f)) rn++;
    GwFrame_Encode(&m->rev_batch[n * GW_FRAME_RECORD_SIZE], &f);
    n++;
  }
  if (n == 0U) return 0;
  m->rev_count = n;
  m->rev_restore_count = rn;
  uint8_t next = (uint8_t)(m->rev_next_seq + 1U);
  if (next == 0U) next = 1U;
  if (next == m->slave_rev_ack) next = (uint8_t)(next + 1U == 0U ? 1U : next + 1U);
  m->rev_next_seq = next;
  m->rev_seq = next;
  m->rev_epoch = m->map_epoch;
  m->rev_cfg_hash = m->cfg_hash;
  m->rev_sends = 0U;
  m->rev_batches++;
  return 1;
}

void GwSpiMaster_Build(gw_spi_master_t *m, uint8_t out[GW_SPI_XFER_SIZE], uint32_t now_us)
{
  uint8_t payload[GW_SPI_PAYLOAD_SIZE];
  memset(payload, 0, sizeof(payload));
  size_t len = 0;
  gw_spi_hdr_t h = {0};
  h.msg_type = GW_SPI_MSG_DATA;
  h.role = GW_ROLE_MCU1;
  h.seq = m->tx_seq++;
  h.config_hash = m->cfg_image ? m->cfg_hash : 0U;
  h.map_epoch = m->map_epoch;
  h.tx_time_us = now_us;
  h.drops = m->drops;
  h.health = m->health;
  h.mode = m->mode;
  h.ack_seq = (uint16_t)(m->expect_seq - 1U);
  h.flags = (uint8_t)((m->thermal_enabled ? GW_SPI_FLAG_THERMAL : 0U) | (m->synced ? GW_SPI_FLAG_SYNCED : 0U) | (m->capture_all ? GW_SPI_FLAG_CAPTURE_ALL : 0U));
  h.aux = GwSpi_PackMap(m->port_of_bus);
  int rev = master_rev_prepare(m, now_us);
  if (m->cfg_image && m->slave_seen && m->slave_hash != m->cfg_hash)
  {
    if (m->sync_hash != m->cfg_hash)
    {
      m->sync_hash = m->cfg_hash;
      m->slave_cfg_progress = 0U;
    }
    uint16_t offset = m->slave_cfg_progress < GW_CFG_IMAGE_SIZE ? m->slave_cfg_progress : 0U;
    uint16_t n = (uint16_t)(GW_CFG_IMAGE_SIZE - offset);
    if (n > GW_SPI_CFG_CHUNK) n = GW_SPI_CFG_CHUNK;
    h.msg_type = GW_SPI_MSG_CFG_SYNC;
    gw_put_u32(payload, m->cfg_hash);
    gw_put_u16(payload + 4, GW_CFG_IMAGE_SIZE);
    gw_put_u16(payload + 6, offset);
    payload[8] = (uint8_t)n;
    memcpy(payload + 9, m->cfg_image + offset, n);
    len = 9U + n;
  }
  else if (rev)
  {
    h.msg_type = GW_SPI_MSG_REV_TX;
    h.count = m->rev_count;
    payload[0] = m->rev_seq;
    payload[1] = 0U;
    memcpy(payload + GW_SPI_REV_HDR, m->rev_batch, (size_t)m->rev_count * GW_FRAME_RECORD_SIZE);
    len = GW_SPI_REV_HDR + (size_t)m->rev_count * GW_FRAME_RECORD_SIZE;
    if (m->rev_sends++) m->rev_retries++;
  }
  else if (m->das_cfg.valid)
  {
    h.flags |= GW_SPI_FLAG_DAS_CFG_CACHE;
    memcpy(payload, m->das_cfg.data, GW_DAS_CFG_DLC);
    len = GW_DAS_CFG_DLC;
  }
  if (m->feat_settings.enabled_mask || m->feat_settings.target_c)
  {
    h.flags |= GW_SPI_FLAG_FEAT_SETTINGS;
    gw_put_u16(payload + GW_SPI_FEAT_OFFSET, m->feat_settings.enabled_mask);
    payload[GW_SPI_FEAT_OFFSET + 2U] = m->feat_settings.target_c;
    len = GW_SPI_PAYLOAD_SIZE;
  }
  GwSpi_Encode(out, &h, payload, len);
}

int GwSpiMaster_Receive(gw_spi_master_t *m, const uint8_t in[GW_SPI_XFER_SIZE], gw_ring_t *rx_ring)
{
  gw_spi_hdr_t h;
  int rc = GwSpi_Decode(in, &h);
  if (rc == GW_SPI_OK && (h.role != GW_ROLE_MCU2 || h.msg_type == GW_SPI_MSG_CFG_SYNC || h.msg_type == GW_SPI_MSG_REV_TX))
    rc = GW_SPI_E_FORMAT;
  if (rc != GW_SPI_OK)
  {
    master_rx_error(m);
    return rc;
  }
  m->err_streak = 0U;
  m->rx_ok++;
  if (m->slave_seen && m->slave_hash != 0U && h.config_hash == 0U)
  {
    m->synced = 0U;
    m->ooo_run = 0U;
  }
  uint8_t act_bit = (uint8_t)(h.flags & GW_SPI_SLAVE_FLAG_CAN_ACT);
  if (m->slave_seen && act_bit != m->slave_act_bit) m->slave_act_bumps++;
  m->slave_act_bit = act_bit;
  m->slave_seen = 1U;
  m->slave_health = h.health;
  m->slave_mode = h.mode;
  m->slave_hash = h.config_hash;
  m->slave_drops = h.drops;
  m->slave_map_epoch = h.map_epoch;
  m->slave_cfg_progress = h.cfg_progress;
  m->slave_flags = h.flags;
  m->slave_rev_ack = h.aux;
  if (m->rev_seq && h.aux == m->rev_seq && m->rev_sends)
  {
    m->rev_acked += m->rev_count;
    m->rev_seq = 0U;
    m->rev_restore_count = 0U;
  }

  if (!m->synced) { m->synced = 1U; m->expect_seq = h.seq; }
  if (h.seq != m->expect_seq)
  {
    m->rx_dup++;
    /* Go-back-N resends land in [expect - WINDOW, expect): normal, never a resync reason (a resync there
     * would re-deliver frames already accepted). Only sequence numbers outside it mean MCU2 rebooted. */
    int16_t behind = SEQ_DIFF(m->expect_seq, h.seq);
    if ((behind <= 0 || behind > (int16_t)GW_SPI_WINDOW) && ++m->ooo_run >= 16U) m->synced = 0U;
    return 0;
  }
  if (GwRing_Free(rx_ring) < h.count) { m->rx_backpressure++; return 0; } /* not acked -> resent */
  for (unsigned i = 0; i < h.count; i++)
  {
    gw_can_frame_t f;
    if (GwFrame_Decode(in + GW_SPI_HDR_SIZE + i * GW_FRAME_RECORD_SIZE, &f) == 0) (void)GwRing_Push(rx_ring, &f);
  }
  m->ooo_run = 0U;
  m->expect_seq++;
  m->frames_rx += h.count;
  return h.count;
}
