#ifndef GATEWAY_HOOK_H
#define GATEWAY_HOOK_H
#include "gw_flash_store.h"

/* Physical destination is GW_PORT_CAN1..GW_PORT_CAN4. Both snapshots are passed by value. */
void GwGateway_Observe(gw_can_frame_t frame, uint8_t destination_port, gw_feature_settings_t settings);
#endif
