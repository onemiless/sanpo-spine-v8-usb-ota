#define main gateway_main
#include "../firmware/mcu1_gateway/main.c"
#undef main

#include <assert.h>
#include <stdio.h>

static uint32_t micros;
static unsigned can4_aborts;
uint32_t GwBoard_Micros(void) { return micros; }
uint32_t GwCan_TxAbort(gw_can_t *c) { assert(c == &s_c3); can4_aborts++; return 0; }
uint32_t GwCan_TxAbortMask(gw_can_t *c, uint32_t mask) { (void)c; (void)mask; return 0; }

int main(int argc, char **argv)
{
  assert(argc == 2);
  FILE *file = fopen(argv[1], "rb");
  assert(file && fread(s_image, 1, sizeof(s_image), file) == sizeof(s_image));
  fclose(file);
  assert(GwConfig_Parse(s_image, sizeof(s_image), &s_cfg) == GW_CFG_OK);
  s_have_cfg = 1;
  s_spi.cfg_image = s_image;
  s_spi.slave_seen = 1;
  s_spi.slave_hash = s_spi.cfg_hash = GwConfig_ImageHash(s_image);
  GwRing_Init(&s_tx_ring, s_tx_store, GW_TX_RING_SLOTS);
  GwConfig_BuildIdFilter(&s_cfg, s_id_filter);
  GwRouter_BuildForwardIndex(&s_cfg, &s_fwd_ix); /* apply_config() does this on target */
  GwLineId_Init(&s_line, &s_cfg, 0);
  for (unsigned i = 0; i < s_cfg.fp_count; i++)
  {
    const gw_fingerprint_t *fp = &s_cfg.fps[i];
    gw_can_frame_t f = {.port = s_cfg.expected_port_map[fp->logical_bus - GW_LOGICAL_BUS_1],
                        .id = fp->can_id, .dlc = fp->dlc};
    GwLineId_Observe(&s_line, &f, 1);
    GwLineId_Observe(&s_line, &f, 2);
  }
  assert(GwLineId_Tick(&s_line, 2000) == GW_LINE_IDENTIFIED && mode() == GW_MODE_BIDIR_ACTIVE);
  gw_can_frame_t out;
  gw_can_frame_t old = {.port = GW_PORT_CAN1, .id = 0x309, .dlc = 8};
  process_car(&old, 2000);
  assert(GwRing_Count(&s_tx_ring) == 1);
  s_spi.slave_health = GW_HEALTH_BUSOFF_A;
  check_car_bus_off(2001);
  assert(mode() == GW_MODE_FORWARD_ACTIVE && can4_aborts == 1 && !GwRing_Count(&s_tx_ring));
  for (unsigned i = 0; i < s_cfg.rule_count; i++)
  {
    const gw_rule_t *r = &s_cfg.rules[i];
    if (r->dir != GW_RULE_FORWARD) continue;
    gw_can_frame_t f = {.port = s_cfg.expected_port_map[r->src - GW_LOGICAL_BUS_1],
                        .id = r->can_id, .dlc = r->dlc ? r->dlc : 8};
    process_car(&f, 2002);
    if (f.port == GW_PORT_CAN1) assert(!GwRing_Count(&s_tx_ring));
    else assert(!GwRing_Pop(&s_tx_ring, &out) && out.port == GW_PORT_C3 && out.id == GwRule_C3Id(r));
  }
  s_spi.slave_health = 0;
  check_car_bus_off(2100);
  micros = 2300000;
  for (unsigned i = 0; i < s_cfg.fp_count; i++)
  {
    const gw_fingerprint_t *fp = &s_cfg.fps[i];
    if (fp->logical_bus != GW_LOGICAL_BUS_1) continue;
    gw_can_frame_t f = {.port = GW_PORT_CAN1, .id = fp->can_id, .dlc = fp->dlc};
    process_car(&f, 2300);
    assert(!s_line.fp_hits[0][i]);
    f.ts_us = micros;
    process_car(&f, 2300);
    process_car(&f, 2300);
  }
  assert(!GwRing_Count(&s_tx_ring));
  assert(GwLineId_Tick(&s_line, 4099) == GW_LINE_CAN1_ISOLATED && mode() == GW_MODE_FORWARD_ACTIVE);
  assert(GwLineId_Tick(&s_line, 4100) == GW_LINE_IDENTIFIED && mode() == GW_MODE_BIDIR_ACTIVE);
  s_spi.slave_health = GW_HEALTH_BUSOFF_A;
  check_car_bus_off(4200);
  s_spi.slave_health |= GW_HEALTH_BUSOFF_B;
  check_car_bus_off(4210);
  assert(mode() == GW_MODE_SAFE_LISTEN && s_line.state == GW_LINE_PENDING);
}
