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
void GwGateway_CarProcess(const gw_config_t *cfg, const uint8_t bus_of_port[GW_CAR_PORT_COUNT],
                          const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT], const gw_can_frame_t *in,
                          const gw_feature_settings_t *settings, uint32_t now_ms, uint32_t now_us,
                          gw_ring_t *rev_spi_tx, gw_ring_t *can3_tx);
int GwGateway_WithdrawTlssc(const gw_feature_settings_t *settings, uint32_t now_ms);
/* Native vehicle DAS config frame seen: backs off the backfill. Returns 1 if backfill frames may still be queued. */
int GwGateway_NativeDasCfg(uint32_t now_ms);
void GwGateway_RearmRestore(void);
void GwGateway_ServiceSent(uint8_t level);
void GwGateway_Tick(const gw_feature_settings_t *settings, const gw_das_cfg_cache_t *das_cfg,
                    uint32_t now_ms, uint32_t now_us, gw_ring_t *can4_tx);
void GwGateway_TickCar(const gw_config_t *cfg, const uint8_t port_of_bus[GW_LOGICAL_BUS_COUNT],
                       const gw_feature_settings_t *settings, const gw_das_cfg_cache_t *das_cfg,
                       uint32_t now_ms, uint32_t now_us, gw_ring_t *rev_spi_tx, gw_ring_t *can3_tx,
                       gw_service_tx_t *service_tx);

#endif
