#include "gw_feature_rewrite.h"

#include <string.h>

/* Byte-for-byte copies of the reference constants (preheat_pure.h PREHEAT_REFERENCE_FRAME and
 * PREHEAT_REFERENCE_FRAME_347). Fixed payloads: 0xAB/0xAF is the car's own preconditioning byte,
 * byte2 = 0xC8 decodes to 50.00 C, and neither frame carries a counter or a checksum. */
static const uint8_t k_preheat_std[GW_FEAT_DLC_PREHEAT] = {0xABu, 0x50u, 0xC8u, 0x13u, 0xFFu, 0x03u, 0x8Eu, 0x14u};
static const uint8_t k_preheat_hw4[GW_FEAT_DLC_PREHEAT] = {0xAFu, 0x24u, 0x9Du, 0x1Du, 0xFFu, 0x03u, 0xF2u, 0x07u};

static int classic_std_f(const gw_can_frame_t *f)
{
  return !(f->flags & (GW_FRAME_FLAG_EXT | GW_FRAME_FLAG_RTR)) && f->dlc >= 1U && f->dlc <= 8U && f->id <= 0x7FFU;
}

void GwFeat_StateInit(gw_feature_state_t *st)
{
  if (!st) return;
  memset(st, 0, sizeof(*st));
  st->das_state = 0xFFU;
  st->trip_id_known = 1U; /* HW4 Model Y template: 0x347 is the car's own request frame */
  st->trip_hw4 = 1U;
}

void GwFeat_ObserveState(gw_feature_state_t *st, const gw_can_frame_t *f, uint32_t now_ms)
{
  if (!st || !f || !classic_std_f(f)) return;

  if (f->id == GW_FEAT_ID_ACC_STATUS && f->dlc == 8U)
  {
    const uint8_t acc = f->data[1] >> 4;
    st->acc_active = (uint8_t)(acc == 3U || acc == 4U); /* ACC_HOLD, ACC_ON */
    st->acc_ms = now_ms;
    return;
  }

  if (f->id == 0x399U && f->dlc >= 6U)
  {
    const uint8_t raw = (uint8_t)(f->data[0] & 0x0FU);
    st->das_ms = now_ms;
    st->das_state = raw;
    st->ap_active = (uint8_t)(raw >= 3U && raw <= 6U);
    st->noa_active = (uint8_t)(raw == 5U);
    return;
  }

  if (f->id == 0x238U && f->dlc >= 5U)
  {
    st->road_valid = 1U;
    st->road_ms = now_ms;
    st->road_trusted = (uint8_t)((f->data[3] >> 4) & 1U);
    st->road_controlled = (uint8_t)((f->data[4] >> 5) & 1U);
    if (!st->road_trusted)
    {
      /* An untrusted map frame resets the hysteresis outright, exactly as the reference does. */
      st->highway_pos = 0U;
      st->highway_neg = 0U;
      st->highway_confirmed = 0U;
    }
    else if (st->road_controlled)
    {
      st->highway_neg = 0U;
      if (st->highway_pos < 2U) st->highway_pos++;
      if (st->highway_pos >= 2U) st->highway_confirmed = 1U;
    }
    else
    {
      st->highway_pos = 0U;
      if (st->highway_neg < 2U) st->highway_neg++;
      if (st->highway_neg >= 2U) st->highway_confirmed = 0U;
    }
    return;
  }

  if (f->id == 0x332U && f->dlc >= 6U && (f->data[0] & 3U) == 0U)
  {
    st->pack_temp_raw = f->data[4]; /* 0.5 C/LSB, -40 C offset, mux 0 */
    st->pack_temp_valid = 1U;
    st->pack_temp_ms = now_ms;
    return;
  }

  if (f->id == 0x212U && f->dlc == 8U)
  {
    st->bms_permitted = (uint8_t)((f->data[0] >> 3) & 1U);
    st->bms_valid = 1U;
    st->bms_ms = now_ms;
    return;
  }

  if (f->id == GW_FEAT_ID_PREHEAT_STD && f->dlc == GW_FEAT_DLC_PREHEAT)
  {
    st->trip_id_known = 1U; /* 0x082 wins outright over 0x347, as in the reference latch */
    st->trip_hw4 = 0U;
    return;
  }
  if (f->id == GW_FEAT_ID_PREHEAT_HW4 && f->dlc == GW_FEAT_DLC_PREHEAT && !st->trip_id_known)
  {
    st->trip_id_known = 1U;
    st->trip_hw4 = 1U;
  }
}

void GwFeat_ExpireState(gw_feature_state_t *st, uint32_t now_ms)
{
  if (!st) return;
  if ((uint32_t)(now_ms - st->acc_ms) > GW_FEAT_ACC_FRESH_MS) st->acc_active = 0U;
  if (st->das_state != 0xFFU && now_ms - st->das_ms > GW_FEAT_DAS_FRESH_MS)
  {
    st->das_state = 0xFFU;
    st->ap_active = 0U;
    st->noa_active = 0U;
  }
  if (st->road_valid && (uint32_t)(now_ms - st->road_ms) > GW_FEAT_ROAD_FRESH_MS)
  {
    st->road_valid = 0U;
    st->road_trusted = 0U;
    st->road_controlled = 0U;
    st->highway_pos = 0U;
    st->highway_neg = 0U;
    st->highway_confirmed = 0U;
  }
  if (st->pack_temp_valid && (uint32_t)(now_ms - st->pack_temp_ms) > GW_FEAT_PACK_TEMP_FRESH_MS)
    st->pack_temp_valid = 0U;
  if (st->bms_valid && (uint32_t)(now_ms - st->bms_ms) > GW_FEAT_BMS_FRESH_MS)
  {
    st->bms_valid = 0U;
    st->bms_permitted = 0U;
  }
}

int GwFeat_Can3TlsscInput(const uint8_t ports[GW_LOGICAL_BUS_COUNT], const gw_can_frame_t *f)
{
  if (ports[0] != GW_PORT_CAN3) return 0;
  return (f->port == GW_PORT_CAN3 && (f->id == GW_FEAT_ID_ACC_STATUS || f->id == 0x399U)) ||
         (f->port == ports[1] && f->id == 0x238U);
}

int GwFeat_TlsscAllowed(const gw_feature_settings_t *s, const gw_feature_state_t *st)
{
  return (s->enabled_mask & GW_FEAT_BIT_TLSSC) && (st->ap_active || st->acc_active) &&
         !((s->enabled_mask & GW_FEAT_BIT_HIGHWAY) && st->highway_confirmed) &&
         !((s->enabled_mask & GW_FEAT_BIT_NOA) && (st->das_state == 0xFFU || st->noa_active));
}

static int rewrite_payload(gw_can_frame_t *f, const gw_feature_settings_t *s, const gw_feature_state_t *st)
{
  uint8_t before[8];
  memcpy(before, f->data, sizeof(before));
  if (f->id == GW_FEAT_ID_DAS_CTRL && f->dlc == GW_FEAT_DLC_CTRL)
  {
    const uint8_t mux = (uint8_t)(f->data[0] & 0x07U);
    const int fsd_allowed = (s->enabled_mask & GW_FEAT_BIT_FSD) != 0U &&
                            !((s->enabled_mask & GW_FEAT_BIT_FSD_AP_PAUSE) != 0U &&
                              (st->das_state == 0xFFU || st->ap_active != 0U));
    if (mux == 0U)
    {
      if (GwFeat_TlsscAllowed(s, st)) f->data[4] |= GW_FEAT_TLSSC_MASK;
      if (fsd_allowed)
        f->data[5] = (uint8_t)(f->data[5] | GW_FEAT_FSD_MUX0_MASK);
    }
    else if (mux == 1U && (s->enabled_mask & GW_FEAT_BIT_R79) != 0U)
    {
      f->data[2] = (uint8_t)(f->data[2] & (uint8_t)~GW_FEAT_R79_ECE_MASK);
      if ((s->enabled_mask & GW_FEAT_BIT_SUMMON_FORCE0) != 0U)
        f->data[2] = (uint8_t)(f->data[2] & (uint8_t)~GW_FEAT_SUMMON_ONLY_MASK);
      f->data[5] = (uint8_t)(f->data[5] | GW_FEAT_HARDCORE_SUMMON_MASK);
    }
    else if (mux == 2U && fsd_allowed)
    {
      f->data[7] = (uint8_t)((f->data[7] & (uint8_t)~GW_FEAT_FSD_MUX2_MASK) |
                             (uint8_t)(GW_FEAT_FSD_PROFILE_NORMAL << GW_FEAT_FSD_MUX2_SHIFT));
    }
    return memcmp(before, f->data, f->dlc) != 0;
  }

  if (f->id == GW_FEAT_ID_DAS_CONFIG && f->dlc == 6U && (s->enabled_mask & GW_FEAT_BIT_RESTORE) != 0U)
  {
    /* Preserve byte0 bits 7..6, force the low six bits to 0x1B; bytes 1..7 stay verbatim. */
    f->data[0] = (uint8_t)((f->data[0] & 0xC0U) | 0x1BU);
    return memcmp(before, f->data, f->dlc) != 0;
  }

  if (f->id == GW_FEAT_ID_CHASSIS_CTRL && f->dlc == 8U &&
      (s->enabled_mask & GW_FEAT_BIT_ALC_ENABLE) != 0U && st->ap_active != 0U)
  {
    f->data[3] = (uint8_t)((f->data[3] & (uint8_t)~GW_FEAT_ALC_ENABLE_MASK) | GW_FEAT_ALC_ENABLE_VAL);
    if (f->data[3] != before[3])
    {
      /* Recompute 0x293 Tesla 8-bit sum checksum: (sum(data[0..6]) + id_lo + id_hi) & 0xFF. */
      uint32_t sum = (GW_FEAT_ID_CHASSIS_CTRL & 0xFFU) + (GW_FEAT_ID_CHASSIS_CTRL >> 8);
      for (unsigned i = 0; i < 7U; i++) sum += f->data[i];
      f->data[7] = (uint8_t)(sum & 0xFFU);
      return 1;
    }
    return 0;
  }

  if (f->id == GW_FEAT_ID_ASSIST_CTRL && f->dlc == 8U && st->ap_active != 0U)
  {
    if ((s->enabled_mask & GW_FEAT_BIT_CONFIRM_FREE) != 0U)
      f->data[0] = (uint8_t)(f->data[0] & (uint8_t)~GW_FEAT_CONFIRM_FREE_MASK);
    if ((s->enabled_mask & GW_FEAT_BIT_OFF_HWY_ALC) != 0U)
      f->data[7] = (uint8_t)(f->data[7] | GW_FEAT_OFF_HWY_ALC_MASK);
    const uint8_t bs_mode = (uint8_t)((s->enabled_mask & GW_FEAT_BLIND_SPOT_MASK) >> GW_FEAT_BLIND_SPOT_SHIFT);
    if (bs_mode >= 1U && bs_mode <= 3U)
    {
      const uint8_t raw = (uint8_t)(bs_mode - 1U); /* 0=Standard, 1=Aggressive, 2=Mad Max */
      f->data[6] = (uint8_t)((f->data[6] & (uint8_t)~GW_FEAT_BLIND_SPOT_BITS) |
                             (uint8_t)(raw << GW_FEAT_BLIND_SPOT_BIT_SH));
    }
    return memcmp(before, f->data, f->dlc) != 0;
  }
  return 0;
}

void GwFeat_RewriteFrame(gw_can_frame_t *f, const gw_feature_settings_t *s, const gw_feature_state_t *st)
{
  if (f->port != GW_PORT_C3 || !classic_std_f(f)) return;
  (void)rewrite_payload(f, s, st);
}

int GwFeat_RewriteCarFrame(gw_can_frame_t *f, uint8_t chassis_port, const gw_feature_settings_t *s,
                           const gw_feature_state_t *st)
{
  if (!f || !s || !st || !GW_IS_CAR_PORT(chassis_port) || f->port != chassis_port || !classic_std_f(f)) return 0;
  uint8_t old_bits = f->data[4];
  int changed = rewrite_payload(f, s, st);
  f->tlssc_overlay = (f->id == GW_FEAT_ID_DAS_CTRL && (f->data[0] & 7U) == 0U &&
                      ((old_bits ^ f->data[4]) & GW_FEAT_TLSSC_MASK) != 0U) ? 1U : 0U;
  return changed;
}

int GwFeat_PreheatDue(uint32_t now_ms, uint32_t boot_ms, uint32_t last_tx_ms, const gw_feature_settings_t *s,
                      const gw_feature_state_t *st)
{
  if (!s || !st) return 0;
  if ((s->enabled_mask & GW_FEAT_BIT_HEAT) == 0U) return 0;
  if (st->trip_id_known == 0U) return 0;
  if ((uint32_t)(now_ms - boot_ms) < GW_FEAT_PREHEAT_BOOT_DELAY_MS) return 0;
  /* Fail-closed BMS interlock: require fresh 0x212 permission alongside fresh pack temperature. */
  if (!st->bms_valid || !st->bms_permitted || (uint32_t)(now_ms - st->bms_ms) > GW_FEAT_BMS_FRESH_MS) return 0;
  /* Auto-off once the pack average reaches the configured target (raw = (C + 40) * 2). */
  if (!st->pack_temp_valid || (uint32_t)(now_ms - st->pack_temp_ms) > GW_FEAT_PACK_TEMP_FRESH_MS ||
      (int32_t)st->pack_temp_raw >= (int32_t)s->target_c * 2 + 80) return 0;
  if (last_tx_ms != 0U && (uint32_t)(now_ms - last_tx_ms) < GW_FEAT_PREHEAT_PERIOD_MS) return 0;
  return 1;
}

void GwFeat_PreheatPayload(uint8_t out[GW_FEAT_DLC_PREHEAT], uint8_t hw4)
{
  if (!out) return;
  memcpy(out, hw4 ? k_preheat_hw4 : k_preheat_std, GW_FEAT_DLC_PREHEAT);
}

int GwFeat_ServiceRequest(const gw_service_tx_t *tx, uint8_t level, uint32_t now_ms, gw_can_frame_t *f)
{
  uint8_t marker = tx->requested;
  if ((marker & 1U) != level)
  {
    marker++;
    if (marker == tx->confirmed) marker += 2U;
  }
  else if (marker == tx->confirmed || now_ms - tx->submitted_ms < 250U) return 0;
  f->service_marker = marker;
  f->id = GW_FEAT_ID_SERVICE_REQ;
  f->dlc = GW_FEAT_DLC_SERVICE;
  GwFeat_ServicePayload(f->data, level);
  return 1;
}

void GwFeat_ServicePayload(uint8_t out[GW_FEAT_DLC_SERVICE], uint8_t enter)
{
  if (!out) return;
  memset(out, 0, GW_FEAT_DLC_SERVICE);
  out[5] = enter ? 0x80U : 0x00U;
}

void GwFeat_RestoreInit(gw_restore_backfill_t *bf)
{
  if (!bf) return;
  memset(bf, 0, sizeof(*bf));
  bf->phase = GW_RESTORE_ARMED;
}

void GwFeat_RestoreOnCarRx(gw_restore_backfill_t *bf, uint32_t now_ms)
{
  if (!bf) return;
  bf->phase = GW_RESTORE_QUIET_WAIT;
  bf->car_rx_seen = 1U;
  bf->sent_count = 0U;
  bf->last_car_rx_ms = now_ms;
}

int GwFeat_RestoreDue(gw_restore_backfill_t *bf, const gw_feature_settings_t *s,
                      const gw_das_cfg_cache_t *cache, uint32_t now_ms, gw_can_frame_t *f)
{
  if (!bf || !s || !cache || !f) return 0;

  if (bf->phase == GW_RESTORE_QUIET_WAIT &&
      (uint32_t)(now_ms - bf->last_car_rx_ms) > GW_FEAT_RESTORE_SILENCE_MS)
    bf->last_car_rx_ms = now_ms - (GW_FEAT_RESTORE_SILENCE_MS + 1U);

  if ((s->enabled_mask & GW_FEAT_BIT_RESTORE) == 0U || !cache->valid)
  {
    if (bf->phase == GW_RESTORE_BACKFILL)
    {
      bf->phase = bf->car_rx_seen ? GW_RESTORE_QUIET_WAIT : GW_RESTORE_ARMED;
      bf->sent_count = 0U;
    }
    return 0;
  }

  if (bf->phase == GW_RESTORE_ARMED)
  {
    bf->phase = GW_RESTORE_BACKFILL;
    bf->window_start_ms = now_ms;
    bf->sent_count = 0U;
  }
  else if (bf->phase == GW_RESTORE_QUIET_WAIT)
  {
    if ((uint32_t)(now_ms - bf->last_car_rx_ms) <= GW_FEAT_RESTORE_SILENCE_MS) return 0;
    bf->phase = GW_RESTORE_BACKFILL;
    bf->window_start_ms = now_ms;
    bf->sent_count = 0U;
  }
  else if (bf->phase == GW_RESTORE_EXHAUSTED)
  {
    return 0;
  }

  if (bf->sent_count >= GW_FEAT_RESTORE_MAX_FRAMES ||
      (uint32_t)(now_ms - bf->window_start_ms) >= GW_FEAT_RESTORE_MAX_MS)
  {
    bf->phase = GW_RESTORE_EXHAUSTED;
    return 0;
  }
  if (bf->sent_count != 0U && (uint32_t)(now_ms - bf->last_tx_ms) < GW_FEAT_RESTORE_PERIOD_MS)
    return 0;

  f->id = GW_FEAT_ID_DAS_CONFIG;
  f->dlc = GW_DAS_CFG_DLC;
  f->flags = 0U;
  f->tlssc_overlay = 0U;
  f->service_marker = 0U;
  memcpy(f->data, cache->data, GW_DAS_CFG_DLC);
  f->data[6] = 0U;
  f->data[7] = 0U;
  f->data[0] = (uint8_t)((f->data[0] & 0xC0U) | 0x1BU);
  return 1;
}

void GwFeat_RestoreOnTx(gw_restore_backfill_t *bf, uint32_t now_ms)
{
  if (!bf || bf->phase != GW_RESTORE_BACKFILL) return;
  bf->last_tx_ms = now_ms;
  if (bf->sent_count < UINT16_MAX) bf->sent_count++;
  if (bf->sent_count >= GW_FEAT_RESTORE_MAX_FRAMES) bf->phase = GW_RESTORE_EXHAUSTED;
}
