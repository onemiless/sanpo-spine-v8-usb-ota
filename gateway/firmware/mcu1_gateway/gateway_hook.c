#include "gateway_hook.h"

void GwGateway_Observe(gw_can_frame_t frame, uint8_t destination_port, gw_feature_settings_t settings)
{
  /* Synchronous observation point: keep offline diagnostics bounded and nonblocking. */
  (void)frame;
  (void)destination_port;
  (void)settings;
}
