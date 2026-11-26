/* USB management: AT text + binary commands, CAN capture streaming, OTA gate. Shared by both MCUs. */
#ifndef GW_MGMT_H
#define GW_MGMT_H

#include "gw_ring.h"
#include "gw_usb_proto.h"

typedef struct
{
  void (*fill_status)(gw_status_t *st);
  /* Config upload (MCU1 only; NULL on MCU2 -> GW_ST_NOT_SUPPORTED). Returns GW_ST_*. */
  int (*cfg_commit)(const uint8_t *image, uint32_t *hash);
  const uint8_t *(*cfg_image)(void); /* active image (MCU1 flash / MCU2 RAM mirror) or NULL */
  uint8_t (*mode)(void);
  /* MCU1 diagnostics (GET_TELEMETRY / BLACKBOX_CTRL / BLACKBOX_READ / GET_FAULTS); NULL on MCU2 ->
   * GW_ST_NOT_SUPPORTED. Writes the response payload (status byte first) into out (480 B), returns length. */
  uint16_t (*diag)(uint8_t type, const uint8_t *payload, uint16_t len, uint8_t *out);
} gw_mgmt_hooks_t;

void GwMgmt_Init(const gw_mgmt_hooks_t *hooks, gw_ring_t *capture_ring);
void GwMgmt_Capture(const gw_can_frame_t *f); /* superloop: queue frame if capture enabled for its port */
uint8_t GwMgmt_CaptureMask(void);
void GwMgmt_Process(void);

#endif
