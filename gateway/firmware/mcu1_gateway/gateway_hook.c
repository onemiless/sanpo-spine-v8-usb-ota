#include "gateway_hook.h"

#include <string.h>

/* Feature state survives across calls: AP/NOA, road context hysteresis, pack temperature,
 * which preheat request the car speaks, and whether this gateway owns the TLSSC bits. */
static gw_feature_state_t s_state;
static uint32_t s_preheat_ms;   /* 0 = nothing sent yet */
static uint8_t s_service_active; /* last Service Mode level actually put on the bus */

/* Physical port mapped to a logical bus, 0 when the line is unidentified or the map is unset. */
static uint8_t port_of(const gw_gateway_ctx_t *ctx, uint8_t logical_bus)
{
  if (!ctx || !ctx->port_of_bus || !GW_IS_LOGICAL_BUS(logical_bus)) return 0U;
  const uint8_t p = ctx->port_of_bus[logical_bus - GW_LOGICAL_BUS_1];
  return GW_IS_CAR_PORT(p) ? p : 0U;
}

void GwGateway_Init(void)
{
  GwFeat_StateInit(&s_state);
  s_preheat_ms = 0U;
  s_service_active = 0U;
}

int GwGateway_Observe(gw_can_frame_t *frame, uint8_t destination_port, const gw_gateway_ctx_t *ctx)
{
  if (!frame || !ctx) return GW_HOOK_PASS;
  /* Every frame the hook sees can carry an input signal (DAS state, road context, pack
   * temperature, the car's preheat request) regardless of which direction it leaves on. */
  GwFeat_ObserveState(&s_state, frame, ctx->now_ms);
  /* The seven rewrites only ever apply to car-destined frames; the C3-destined side keeps the
   * forward routes byte-for-byte. */
  return GwFeat_RewriteFrame(frame, destination_port, &ctx->settings, &s_state,
                             port_of(ctx, GW_LOGICAL_BUS_1)) ? GW_HOOK_PASS : GW_HOOK_DROP;
}

void GwGateway_Tick(const gw_gateway_ctx_t *ctx)
{
  if (!ctx) return;
  GwFeat_ExpireState(&s_state, ctx->now_ms);

  /* Both originated frames belong on the Vehicle/Body bus: 0x339 Service Mode and the 0x082 /
   * 0x347 preheat request live there on the pinned HW4 Model Y topology. */
  const uint8_t vehicle = port_of(ctx, GW_LOGICAL_BUS_2);

  unsigned const want_service = (ctx->settings.enabled_mask & GW_FEAT_BIT_SERVICE) ? 1U : 0U;
  if (want_service != s_service_active && vehicle != 0U && ctx->tx.emit)
  {
    gw_can_frame_t f;
    memset(&f, 0, sizeof(f));
    f.port = vehicle;
    f.id = GW_FEAT_ID_SERVICE_REQ;
    f.dlc = GW_FEAT_DLC_SERVICE;
    GwFeat_ServicePayload(f.data, (uint8_t)want_service);
    /* Retry on a later tick while the TX gate is closed; the level only latches on success. */
    if (ctx->tx.emit(ctx->tx.ctx, &f) == 0) s_service_active = (uint8_t)want_service;
  }

  if (vehicle != 0U && ctx->tx.emit &&
      GwFeat_PreheatDue(ctx->now_ms, 0U, s_preheat_ms, &ctx->settings, &s_state))
  {
    gw_can_frame_t f;
    memset(&f, 0, sizeof(f));
    f.port = vehicle;
    f.id = s_state.trip_hw4 ? GW_FEAT_ID_PREHEAT_HW4 : GW_FEAT_ID_PREHEAT_STD;
    f.dlc = GW_FEAT_DLC_PREHEAT;
    GwFeat_PreheatPayload(f.data, s_state.trip_hw4);
    if (ctx->tx.emit(ctx->tx.ctx, &f) == 0) s_preheat_ms = ctx->now_ms ? ctx->now_ms : 1U;
  }
}
