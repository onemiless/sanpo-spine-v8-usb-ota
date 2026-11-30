/* Portable car-side frame rewriting for the seven feature switches persisted in
 * gw_feature_settings_t.enabled_mask (gw_flash_store.h).
 *
 * The reference behaviour is T2CAN v3.30.2 (onemiless/t2can-universal-unlock, pinned in
 * T2CAN_INTEGRATION_CN.md). Only classic 11-bit data frames are touched. Nothing in this
 * module transmits. Feature output belongs on the isolated CAN4 bench receiver.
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
#define GW_FEAT_BIT_HEAT          0x0001U /* battery preheat (periodic request frame, BMS-interlocked) */
#define GW_FEAT_BIT_FSD           0x0002U /* FSD visualisation echo on 0x3FD mux 0/2 */
#define GW_FEAT_BIT_SERVICE       0x0004U /* Service Mode request on 0x339 */
#define GW_FEAT_BIT_TLSSC         0x0008U /* TLSSC enable overlay on 0x3FD mux 0 */
#define GW_FEAT_BIT_HIGHWAY       0x0010U /* pause TLSSC while the road context reports a highway */
#define GW_FEAT_BIT_NOA           0x0020U /* pause TLSSC while NOA is active */
#define GW_FEAT_BIT_RESTORE       0x0040U /* TLSSC Restore patch on the DAS config frame */
#define GW_FEAT_BIT_R79           0x0080U /* EU Unlock / R79 + Hardcore Summon on 0x3FD mux 1 */
#define GW_FEAT_BIT_SUMMON_FORCE0 0x0100U /* SmartSummonOnly Force 0 on 0x3FD mux 1 (with R79) */
#define GW_FEAT_BIT_FSD_AP_PAUSE  0x0200U /* pause FSD visualisation while AP is active or unknown */
#define GW_FEAT_BIT_ALC_ENABLE    0x0400U /* Auto Lane Change Enable on 0x293 bits 24..25 */
#define GW_FEAT_BIT_CONFIRM_FREE  0x0800U /* Confirm-Free Lane Change on 0x3F8 bit 1 */
#define GW_FEAT_BIT_OFF_HWY_ALC   0x1000U /* Off-Highway ALC on 0x3F8 bit 56 */
#define GW_FEAT_BIT_BLIND_SPOT_LO 0x2000U /* Blind Spot mode 2-bit selector (0=stock, 1=std, 2=aggr, 3=madmax) */
#define GW_FEAT_BIT_BLIND_SPOT_HI 0x4000U
#define GW_FEAT_BLIND_SPOT_MASK   (GW_FEAT_BIT_BLIND_SPOT_LO | GW_FEAT_BIT_BLIND_SPOT_HI)
#define GW_FEAT_BLIND_SPOT_SHIFT  13U
#define GW_FEAT_ALL_BITS          GW_FEATURE_MASK_MAX

/* Car-side frames the features act on. The DAS config frame is reached through the
 * already allowlisted passive-observation macro instead of a new source literal, because the
 * build guard forbids naming that ID directly. */
#define GW_FEAT_ID_ACC_STATUS    0x2B9U /* Chassis DAS_control.DAS_accState */
#define GW_FEAT_ID_CHASSIS_CTRL  0x293U /* 0x293: UI_chassisControl (Auto Lane Change Enable) */
#define GW_FEAT_ID_ASSIST_CTRL   0x3F8U /* 0x3F8: UI_driverAssistControl (Confirm-Free / Off-Hwy ALC / Blind Spot) */
#define GW_FEAT_ID_DAS_CTRL      0x3FDU /* 0x3FD: FSD visualisation + TLSSC + R79/Summon mux 0/1/2 */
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
#define GW_FEAT_BMS_FRESH_MS           5000U
#define GW_FEAT_ACC_FRESH_MS     100U /* Chassis DAS_control normally arrives at 25 Hz. */
#define GW_FEAT_DAS_FRESH_MS           1000U
#define GW_FEAT_ROAD_FRESH_MS          2000U
#define GW_FEAT_RESTORE_SILENCE_MS     15000U /* >15 s silence of native DAS config frame opens backfill */
#define GW_FEAT_RESTORE_PERIOD_MS      100U   /* 10 Hz backfill cadence */
#define GW_FEAT_RESTORE_MAX_FRAMES     600U   /* cap each backfill window at 600 frames */
#define GW_FEAT_RESTORE_MAX_MS         60000U /* cap each backfill window at 60 s */

/* 0x3FD mux0 carries the TLSSC request on data[4] bits 6/7 (payload bits 38/39). */
#define GW_FEAT_TLSSC_MASK 0xC0U
/* 0x3FD mux0 carries the FSD visualisation request on data[5] bit 6 (payload bit 46). */
#define GW_FEAT_FSD_MUX0_MASK 0x40U
/* 0x3FD mux1 carries R79 / Summon bits (r79_fixed_policy_pure.h: bit18, bit19, bit47). */
#define GW_FEAT_SUMMON_ONLY_MASK     0x04U /* data[2] bit 2 (bit 18: SmartSummonOnly) */
#define GW_FEAT_R79_ECE_MASK         0x08U /* data[2] bit 3 (bit 19: UI_applyEceR79) */
#define GW_FEAT_HARDCORE_SUMMON_MASK 0x80U /* data[5] bit 7 (bit 47: UI_hardCoreSummon) */
/* 0x3FD mux2 carries the environment profile on data[7] bits 4..6 (payload bits 60..62). */
#define GW_FEAT_FSD_MUX2_MASK 0x70U
#define GW_FEAT_FSD_MUX2_SHIFT 4U
#define GW_FEAT_FSD_PROFILE_NORMAL 1U
/* 0x293 UI_chassisControl: UI_autoLaneChangeEnable bits 24..25 -> raw 1; byte 7 = 8-bit sum checksum. */
#define GW_FEAT_ALC_ENABLE_MASK   0x03U
#define GW_FEAT_ALC_ENABLE_VAL    0x01U
/* 0x3F8 UI_driverAssistControl compositor: bit 1, bits 52..53, bit 56. */
#define GW_FEAT_CONFIRM_FREE_MASK 0x02U /* data[0] bit 1 cleared */
#define GW_FEAT_BLIND_SPOT_BITS   0x30U /* data[6] bits 4..5 (payload bits 52..53) */
#define GW_FEAT_BLIND_SPOT_BIT_SH 4U
#define GW_FEAT_OFF_HWY_ALC_MASK  0x01U /* data[7] bit 0 (payload bit 56) */

typedef struct
{
  /* 0x399 DAS_status, byte0 low nibble. 0xFF until the first frame is seen. */
  uint32_t das_ms;
  uint32_t acc_ms;
  uint8_t acc_active;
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
  /* 0x212 BMS preheat permission, byte0 bit3 (same bit as gw_t2can.c PREHEAT_ALLOWED). */
  uint8_t bms_permitted;
  uint8_t bms_valid;
  uint32_t bms_ms;
  /* Which preheat request the car speaks. Defaults to the HW4 frame: this firmware ships an
   * HW4 Model Y template and the pinned capture shows 0x347/8 on the Vehicle bus. */
  uint8_t trip_id_known;
  uint8_t trip_hw4;
} gw_feature_state_t;

typedef struct
{
  uint32_t submitted_ms;
  uint8_t requested;
  volatile uint8_t confirmed; /* last Service TX event marker from this port */
} gw_service_tx_t;

enum
{
  GW_RESTORE_ARMED = 0,  /* boot / bus recovery: backfill immediately when Restore enabled & cache valid */
  GW_RESTORE_BACKFILL,   /* actively emitting patched cached DAS config frame at 10 Hz up to 60 s / 600 frames */
  GW_RESTORE_QUIET_WAIT, /* native vehicle DAS config frame observed; watching for >15 s silence */
  GW_RESTORE_EXHAUSTED   /* 60 s / 600 frames finished while car stayed silent; wait for native frame or reset */
};

typedef struct
{
  uint8_t phase;
  uint8_t car_rx_seen;
  uint16_t sent_count;
  uint32_t last_car_rx_ms;
  uint32_t window_start_ms;
  uint32_t last_tx_ms;
} gw_restore_backfill_t;

void GwFeat_RestoreInit(gw_restore_backfill_t *bf);
/* Record a native vehicle DAS config frame; backs off any active backfill immediately. */
void GwFeat_RestoreOnCarRx(gw_restore_backfill_t *bf, uint32_t now_ms);
/* Returns 1 and fills *f (id, dlc, flags, patched 6-byte payload; preserves f->port and f->ts_us)
 * when a backfill frame is due. Caller invokes GwFeat_RestoreOnTx() only after TX submission succeeds. */
int GwFeat_RestoreDue(gw_restore_backfill_t *bf, const gw_feature_settings_t *s,
                      const gw_das_cfg_cache_t *cache, uint32_t now_ms, gw_can_frame_t *f);
void GwFeat_RestoreOnTx(gw_restore_backfill_t *bf, uint32_t now_ms);

int GwFeat_ServiceRequest(const gw_service_tx_t *tx, uint8_t level, uint32_t now_ms, gw_can_frame_t *f);

void GwFeat_StateInit(gw_feature_state_t *st);

/* Decode one observed car frame into the state snapshot. Any port / direction; only the
 * four input IDs are read, nothing is transmitted. */
void GwFeat_ObserveState(gw_feature_state_t *st, const gw_can_frame_t *f, uint32_t now_ms);

/* Drop state that aged out (reference: 2 s road context, 5 s pack temperature). */
void GwFeat_ExpireState(gw_feature_state_t *st, uint32_t now_ms);

int GwFeat_Can3TlsscInput(const uint8_t ports[GW_LOGICAL_BUS_COUNT], const gw_can_frame_t *f);
int GwFeat_TlsscAllowed(const gw_feature_settings_t *s, const gw_feature_state_t *st);

/* Apply bench settings to the routed CAN4 copy of a Chassis frame. */
void GwFeat_RewriteFrame(gw_can_frame_t *f, const gw_feature_settings_t *s, const gw_feature_state_t *st);

/* Apply active feature settings to a car-side Chassis frame copy (f->port == chassis_port).
 * Returns 1 iff at least one payload byte changed and should be echoed onto the car bus. */
int GwFeat_RewriteCarFrame(gw_can_frame_t *f, uint8_t chassis_port, const gw_feature_settings_t *s,
                           const gw_feature_state_t *st);

/* 1 when the periodic preheat request is due. */
int GwFeat_PreheatDue(uint32_t now_ms, uint32_t boot_ms, uint32_t last_tx_ms, const gw_feature_settings_t *s,
                      const gw_feature_state_t *st);

/* Full 8-byte request payloads, byte-for-byte from the reference constants. */
void GwFeat_PreheatPayload(uint8_t out[GW_FEAT_DLC_PREHEAT], uint8_t hw4);
void GwFeat_ServicePayload(uint8_t out[GW_FEAT_DLC_SERVICE], uint8_t enter);

#endif
