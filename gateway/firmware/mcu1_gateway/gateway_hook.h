#ifndef GATEWAY_HOOK_H
#define GATEWAY_HOOK_H

#include "gw_feature_rewrite.h"
#include "gw_router.h"
#include "gw_ring.h"

void GwGateway_ResetInputs(void);
void GwGateway_Expire(uint32_t now_ms); /* age out bench rewrite inputs; once per superloop pass */
/* rule = GwRouter_LookupForward() result for in (< 0: observed for bench state only, returns -1). */
int GwGateway_Forward(const gw_config_t *cfg, const uint8_t bus_of_port[GW_CAR_PORT_COUNT], int rule,
                      const gw_can_frame_t *in, gw_can_frame_t *out, gw_router_stats_t *stats,
                      const gw_feature_settings_t *settings, uint32_t now_ms, uint32_t now_us);
void GwGateway_ServiceSent(uint8_t level);
void GwGateway_Tick(const gw_feature_settings_t *settings, uint32_t now_ms, uint32_t now_us, gw_ring_t *can4_tx);

#endif
