#include "gateway_hook.h"
#include <assert.h>
#include <stdio.h>

int main(int argc, char **argv)
{
  assert(argc == 2);
  FILE *file = fopen(argv[1], "rb");
  uint8_t image[GW_CFG_IMAGE_SIZE], filter[GW_ID_FILTER_BYTES];
  gw_config_t cfg;
  assert(file && fread(image, 1, sizeof(image), file) == sizeof(image));
  fclose(file);
  assert(GwConfig_Parse(image, sizeof(image), &cfg) == GW_CFG_OK);
  assert(cfg.flags == GW_CFG_FLAG_BENCH_CAN4);
  assert(GwRouter_CarTxNeededMask(&cfg, cfg.expected_port_map, GW_MODE_BIDIR_ACTIVE) == 0);
  GwConfig_BuildIdFilter(&cfg, filter);

  const uint8_t buses[] = {GW_LOGICAL_BUS_1, GW_LOGICAL_BUS_2, GW_LOGICAL_BUS_3};
  gw_feature_settings_t settings = {.enabled_mask = GW_FEAT_BIT_TLSSC | GW_FEAT_BIT_FSD |
    GW_FEAT_BIT_RESTORE | GW_FEAT_BIT_HEAT | GW_FEAT_BIT_SERVICE | GW_FEAT_BIT_R79 | GW_FEAT_BIT_SUMMON_FORCE0, .target_c = 40};
  gw_can_frame_t out, inputs[] = {
    {.port = GW_PORT_CAN1, .id = 0x399, .dlc = 8, .data = {3}},
    {.port = GW_PORT_CAN1, .id = GW_FEAT_ID_DAS_CTRL, .dlc = 8},
    {.port = GW_PORT_CAN1, .id = GW_FEAT_ID_DAS_CTRL, .dlc = 8, .data = {1, 0, 0x0C, 0, 0, 0, 0, 0}},
    {.port = GW_PORT_CAN1, .id = GW_FEAT_ID_DAS_CONFIG, .dlc = 6},
    {.port = GW_PORT_CAN2, .id = 0x212, .dlc = 8, .data = {8}},
    {.port = GW_PORT_CAN2, .id = 0x332, .dlc = 6, .data = {0,0,0,0,122}},
    {.port = GW_PORT_CAN2, .id = GW_FEAT_ID_PREHEAT_STD, .dlc = 8}
  };
  GwGateway_ResetInputs();
  for (unsigned i = 0; i < sizeof(inputs)/sizeof(inputs[0]); i++)
  {
    assert(GwIdFilter_Has(filter, &inputs[i]));
    if (inputs[i].id == GW_FEAT_ID_DAS_CONFIG) (void)GwGateway_NativeDasCfg(20000); /* as process_car does */
    int rule = GwGateway_Forward(&cfg, buses, GwRouter_LookupForward(&cfg, NULL, buses, &inputs[i]), &inputs[i],
                                 &out, NULL, &settings, 20000, 0);
    if (inputs[i].id == GW_FEAT_ID_PREHEAT_STD) assert(rule < 0);
    else assert(rule >= 0 && out.port == GW_PORT_C3);
    if (inputs[i].id == GW_FEAT_ID_DAS_CTRL && inputs[i].data[0] == 0)
      assert(out.data[4] == GW_FEAT_TLSSC_MASK && out.data[5] == GW_FEAT_FSD_MUX0_MASK && !inputs[i].data[4]);
    if (inputs[i].id == GW_FEAT_ID_DAS_CTRL && inputs[i].data[0] == 1)
      assert(out.data[2] == 0x00 && out.data[5] == GW_FEAT_HARDCORE_SUMMON_MASK);
    if (inputs[i].id == GW_FEAT_ID_DAS_CONFIG) assert(out.data[0] == 0x1B);
  }
  gw_can_frame_t storage[4];
  gw_ring_t queue;
  assert(!GwRing_Init(&queue, storage, 4));
  const gw_das_cfg_cache_t das_cache = {.valid = 1, .data = {0xC0, 0x11, 0x22, 0x33, 0x44, 0x55}};
  GwGateway_Tick(&settings, &das_cache, 20000, 0, &queue);
  assert(!GwRing_Pop(&queue, &out) && out.port == GW_PORT_C3 && out.id == GW_FEAT_ID_SERVICE_REQ);
  assert(!GwRing_Pop(&queue, &out) && out.port == GW_PORT_C3 && out.id == GW_FEAT_ID_PREHEAT_STD);
  assert(!GwRing_Count(&queue)); /* native DAS config arrived at 20000: no backfill */
  settings.enabled_mask = GW_FEAT_BIT_SERVICE;
  GwGateway_Tick(&settings, &das_cache, 20249, 0, &queue);
  assert(!GwRing_Count(&queue));
  GwGateway_Tick(&settings, &das_cache, 20250, 0, &queue);
  assert(!GwRing_Pop(&queue, &out) && out.id == GW_FEAT_ID_SERVICE_REQ && out.data[5] == 0x80);
  GwGateway_ServiceSent(1);
  GwGateway_Tick(&settings, &das_cache, 21000, 0, &queue);
  assert(!GwRing_Count(&queue));
  settings.enabled_mask = 0;
  GwGateway_Tick(&settings, &das_cache, 21001, 0, &queue);
  assert(!GwRing_Pop(&queue, &out) && out.id == GW_FEAT_ID_SERVICE_REQ && !out.data[5]);
  GwGateway_ServiceSent(0);
  /* >15 s silence on CAN4 bench triggers 10 Hz patched cached DAS config backfill. */
  settings.enabled_mask = GW_FEAT_BIT_RESTORE;
  GwGateway_Tick(&settings, &das_cache, 20000U + GW_FEAT_RESTORE_SILENCE_MS, 0, &queue);
  assert(!GwRing_Count(&queue));
  GwGateway_Tick(&settings, &das_cache, 20000U + GW_FEAT_RESTORE_SILENCE_MS + 1U, 0, &queue);
  assert(!GwRing_Pop(&queue, &out) && out.port == GW_PORT_C3 && out.id == GW_FEAT_ID_DAS_CONFIG &&
         out.dlc == 6U && out.data[0] == 0xDBU && out.data[5] == 0x55U);
  return 0;
}
