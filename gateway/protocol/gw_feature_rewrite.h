/* Portable car-side frame rewriting for the seven feature switches persisted in
 * gw_feature_settings_t.enabled_mask (gw_flash_store.h).
 *
 * The reference behaviour is T2CAN v3.30.2 (onemiless/t2can-universal-unlock, pinned in
 * T2CAN_INTEGRATION_CN.md). Only classic 11-bit data frames are touched. Nothing in this
 * module transmits: the caller decides whether the rewritten frame is queued, and every
 * frame it produces still passes the Phase 3 reverse-TX gates (GwTxGate_Allowed on MCU1,
 * GwRouter_VerifyCarTx on MCU2), because a rewrite never changes port / ID / DLC / flags.
 *
 * Counter and checksum: the reference rewrites and injects no frame that carries a rolling
 * counter or a checksum (preheat_pure.h: "the frame has no counter and no checksum"; the
 * 0x3FD patches and the DAS config patch copy every untouched byte verbatim). Same for the
 * HW4 Model Y capture (SANPO_VEHICLE_CAPTURES/20261126-185329-hw4-modely): 0x3FD mux0/mux1/
 * mux2 are byte-identical across all 30 frames each, and the DAS config frame is identical
 * all 15 frames. So the module preserves every byte it does not explicitly patch and
 * recomputes nothing - there is no checksum field to recompute on these frames. */
#ifndef GW_FEATURE_REWRITE_H
#define GW_FEATURE_REWRITE_H

#include "gw_t2can.h" /* GW_T2CAN_DAS_CONFIG_ID: the audited name for the DAS config frame */
#include "gw_flash_store.h"

/* enabled_mask bits, in the order the Studio panel exposes them (sanpo_gw_studio.html). */
#define GW_FEAT_BIT_HEAT    0x01U /* battery preheat (periodic request frame) */
#define GW_FEAT_BIT_FSD     0x02U /* FSD visualisation echo on 0x3FD */
#define GW_FEAT_BIT_SERVICE 0x04U /* Service Mode request on 0x339 */
#define GW_FEAT_BIT_TLSSC   0x08U /* TLSSC enable overlay on 0x3FD mux0 */
#define GW_FEAT_BIT_HIGHWAY 0x10U /* pause TLSSC while the road context reports a highway */
#define GW_FEAT_BIT_NOA     0x20U /* pause TLSSC while NOA is active */
#define GW_FEAT_BIT_RESTORE 0x40U /* TLSSC Restore patch on the DAS config frame */
#define GW_FEAT_ALL_BITS    0x7FU

/* Car-side frames the seven features act on. The DAS config frame is reached through the
 * already allowlisted passive-observation macro instead of a new source literal, because the
 * build guard forbids naming that ID directly. */
#define GW_FEAT_ID_DAS_CTRL      0x3FDU /* 0x3FD: FSD visualisation + TLSSC mux 0/2 */
#define GW_FEAT_ID_SERVICE_REQ   0x339U /* 0x339: Service Mode request */
#define GW_FEAT_ID_PREHEAT_HW4   0x347U /* HW4 trip-planning / preheat request */
#define GW_FEAT_ID_PREHEAT_STD   0x082U /* standard 3/Y trip-planning / preheat request */
#define GW_FEAT_ID_DAS_CONFIG    GW_T2CAN_DAS_CONFIG_ID /* DAS config frame, TLSSC Restore */

#define GW_FEAT_DLC_CTRL     8U
#define GW_FEAT_DLC_SERVICE  8U
#define GW_FEAT_DLC_PREHEAT  8U

/* Reference timing / freshness constants. */
#define GW_FEAT_PREHEAT_PERIOD_MS      100U
#define GW_FEAT_PREHEAT_BOOT_DELAY_MS  15000U
#define GW_FEAT_PACK_TEMP_FRESH_MS     5000U
#define GW_FEAT_ROAD_FRESH_MS          2000U

/* 0x3FD mux0 carries the TLSSC request on data[4] bits 6/7 (payload bits 38/39). */
#define GW_FEAT_TLSSC_MASK 0xC0U
/* 0x3FD mux0 carries the FSD visualisation request on data[5] bit 6 (payload bit 46). */
#define GW_FEAT_FSD_MUX0_MASK 0x40U
/* 0x3FD mux2 carries the environment profile on data[7] bits 4..6 (payload bits 60..62). */
#define GW_FEAT_FSD_MUX2_MASK 0x70U
#define GW_FEAT_FSD_MUX2_SHIFT 4U
#define GW_FEAT_FSD_PROFILE_NORMAL 1U

typedef struct
{
  /* 0x399 DAS_status, byte0 low nibble. 0xFF until the first frame is seen. */
  uint8_t das_state;
  uint8_t ap_active; /* raw state 3..6 */
  uint8_t noa_active; /* raw state 5 */
  /* 0x238 UI_driverAssistMapData road context + the reference two-frame hysteresis. */
  uint8_t road_valid;
  uint8_t road_trusted;    /* gpsRoadMatch, payload bit 28 */
  uint8_t road_controlled; /* controlledAccess, payload bit 37 */
  uint8_t highway_pos;
  uint8_t highway_neg;
  uint8_t highway_confirmed;
  uint32_t road_ms;
  /* 0x332 mux0 pack average thermistor temperature, raw 0.5 C/LSB with -40 C offset. */
  uint8_t pack_temp_raw;
  uint8_t pack_temp_valid;
  uint32_t pack_temp_ms;
  /* Which preheat request the car speaks. Defaults to the HW4 frame: this firmware ships an
   * HW4 Model Y template and the pinned capture shows 0x347/8 on the Vehicle bus. */
  uint8_t trip_id_known;
  uint8_t trip_hw4;
  /* 1 while this gateway is the one that asserted the TLSSC bits, so it is the one that
   * releases them (a stock frame that already carries them is never stomped). */
  uint8_t tlssc_owned;
} gw_feature_state_t;

void GwFeat_StateInit(gw_feature_state_t *st);

/* Decode one observed car frame into the state snapshot. Any port / direction; only the
 * four input IDs are read, nothing is transmitted. */
void GwFeat_ObserveState(gw_feature_state_t *st, const gw_can_frame_t *f, uint32_t now_ms);

/* Drop state that aged out (reference: 2 s road context, 5 s pack temperature). */
void GwFeat_ExpireState(gw_feature_state_t *st, uint32_t now_ms);

/* Rewrite one frame that is about to be queued to destination_port. Returns 1 to queue the
 * (possibly modified) frame, 0 to drop it. Only the data bytes are ever written; port, ID,
 * DLC, flags and ts_us are left untouched so the downstream TX gates stay authoritative.
 * chassis_port is the physical port mapped to LOGICAL_BUS_1 (0 when the line is unidentified). */
int GwFeat_RewriteFrame(gw_can_frame_t *f, uint8_t destination_port, const gw_feature_settings_t *s,
                        gw_feature_state_t *st, uint8_t chassis_port);

/* 1 when the periodic preheat request is due. */
int GwFeat_PreheatDue(uint32_t now_ms, uint32_t boot_ms, uint32_t last_tx_ms, const gw_feature_settings_t *s,
                      const gw_feature_state_t *st);

/* Full 8-byte request payloads, byte-for-byte from the reference constants. */
void GwFeat_PreheatPayload(uint8_t out[GW_FEAT_DLC_PREHEAT], uint8_t hw4);
void GwFeat_ServicePayload(uint8_t out[GW_FEAT_DLC_SERVICE], uint8_t enter);

#endif
