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

  if (f->id == 0x399U && f->dlc >= 6U)
  {
    const uint8_t raw = (uint8_t)(f->data[0] & 0x0FU);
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
}

int GwFeat_RewriteFrame(gw_can_frame_t *f, uint8_t destination_port, const gw_feature_settings_t *s,
                        gw_feature_state_t *st, uint8_t chassis_port)
{
  if (!f || !s || !st) return 1;
  if (!GW_IS_CAR_PORT(destination_port) || !classic_std_f(f)) return 1;

  if (f->id == GW_FEAT_ID_DAS_CTRL && f->dlc == GW_FEAT_DLC_CTRL && destination_port == chassis_port)
  {
    const uint8_t mux = (uint8_t)(f->data[0] & 0x07U);
    if (mux == 0U)
    {
      const int desired = (s->enabled_mask & GW_FEAT_BIT_TLSSC) != 0U && st->ap_active != 0U &&
                          !((s->enabled_mask & GW_FEAT_BIT_HIGHWAY) != 0U && st->highway_confirmed != 0U) &&
                          !((s->enabled_mask & GW_FEAT_BIT_NOA) != 0U && st->noa_active != 0U);
      if (desired)
      {
        if ((f->data[4] & GW_FEAT_TLSSC_MASK) != GW_FEAT_TLSSC_MASK)
        {
          f->data[4] = (uint8_t)(f->data[4] | GW_FEAT_TLSSC_MASK);
          st->tlssc_owned = 1U;
        }
      }
      else if (st->tlssc_owned)
      {
        /* Only release bits this gateway asserted; a stock assertion is never stomped. */
        f->data[4] = (uint8_t)(f->data[4] & (uint8_t)~GW_FEAT_TLSSC_MASK);
        st->tlssc_owned = 0U;
      }
      if ((s->enabled_mask & GW_FEAT_BIT_FSD) != 0U)
        f->data[5] = (uint8_t)(f->data[5] | GW_FEAT_FSD_MUX0_MASK);
    }
    else if (mux == 2U && (s->enabled_mask & GW_FEAT_BIT_FSD) != 0U)
    {
      f->data[7] = (uint8_t)((f->data[7] & (uint8_t)~GW_FEAT_FSD_MUX2_MASK) |
                             (uint8_t)(GW_FEAT_FSD_PROFILE_NORMAL << GW_FEAT_FSD_MUX2_SHIFT));
    }
    return 1;
  }

  if (f->id == GW_FEAT_ID_DAS_CONFIG && (s->enabled_mask & GW_FEAT_BIT_RESTORE) != 0U)
  {
    /* Preserve byte0 bits 7..6, force the low six bits to 0x1B; bytes 1..7 stay verbatim. */
    f->data[0] = (uint8_t)((f->data[0] & 0xC0U) | 0x1BU);
  }
  return 1;
}

int GwFeat_PreheatDue(uint32_t now_ms, uint32_t boot_ms, uint32_t last_tx_ms, const gw_feature_settings_t *s,
                      const gw_feature_state_t *st)
{
  if (!s || !st) return 0;
  if ((s->enabled_mask & GW_FEAT_BIT_HEAT) == 0U) return 0;
  if (st->trip_id_known == 0U) return 0;
  if ((uint32_t)(now_ms - boot_ms) < GW_FEAT_PREHEAT_BOOT_DELAY_MS) return 0;
  /* Auto-off once the pack average reaches the configured target (raw = (C + 40) * 2). */
  if (st->pack_temp_valid && (int32_t)st->pack_temp_raw >= (int32_t)s->target_c * 2 + 80) return 0;
  if (last_tx_ms != 0U && (uint32_t)(now_ms - last_tx_ms) < GW_FEAT_PREHEAT_PERIOD_MS) return 0;
  return 1;
}

void GwFeat_PreheatPayload(uint8_t out[GW_FEAT_DLC_PREHEAT], uint8_t hw4)
{
  if (!out) return;
  memcpy(out, hw4 ? k_preheat_hw4 : k_preheat_std, GW_FEAT_DLC_PREHEAT);
}

void GwFeat_ServicePayload(uint8_t out[GW_FEAT_DLC_SERVICE], uint8_t enter)
{
  if (!out) return;
  memset(out, 0, GW_FEAT_DLC_SERVICE);
  out[5] = enter ? 0x80U : 0x00U;
}
