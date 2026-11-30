#include "gateway_hook.h"
#include "gw_usb_proto.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(int argc, char **argv)
{
  assert(argc == 2);
  FILE *file = fopen(argv[1], "rb");
  uint8_t image[GW_CFG_IMAGE_SIZE], filter[GW_ID_FILTER_BYTES];
  gw_config_t cfg;
  assert(file && fread(image, 1, sizeof(image), file) == sizeof(image));
  fclose(file);
  assert(GwConfig_Parse(image, sizeof(image), &cfg) == GW_CFG_OK);
  assert(cfg.flags == GW_CFG_FLAG_ENABLE_REVERSE_TX);
  const uint8_t ports[] = {GW_PORT_CAN1, GW_PORT_CAN2, GW_PORT_CAN3};
  const uint8_t buses[] = {GW_LOGICAL_BUS_1, GW_LOGICAL_BUS_2, GW_LOGICAL_BUS_3};
  /* CAN1 (Chassis) + CAN2 (Vehicle) leave monitoring; CAN3 (Party) stays hardware listen-only. */
  assert(GwRouter_CarTxNeededMask(&cfg, ports, GW_MODE_BIDIR_ACTIVE) == 0x06U);
  GwConfig_BuildIdFilter(&cfg, filter);

  gw_can_frame_t spi_storage[8], can3_storage[4], out;
  gw_ring_t rev_spi, can3_tx;
  assert(!GwRing_Init(&rev_spi, spi_storage, 8));
  assert(!GwRing_Init(&can3_tx, can3_storage, 4));

  const uint16_t gps_ids[] = {0x309U, 0x2F8U};
  for (unsigned i = 0; i < sizeof(gps_ids) / sizeof(gps_ids[0]); i++)
  {
    gw_can_frame_t gps = {.port = GW_PORT_CAN1, .id = gps_ids[i], .dlc = 8, .data = {1,2,3,4,5,6,7,8}};
    assert(GwIdFilter_Has(filter, &gps));
    assert(GwRouter_Forward(&cfg, buses, &gps, &out, NULL) >= 0);
    assert(out.port == GW_PORT_C3 && out.id == gps.id && out.dlc == 8 && !memcmp(out.data, gps.data, 8));
    gps.port = GW_PORT_CAN2;
    assert(GwRouter_Forward(&cfg, buses, &gps, &out, NULL) < 0);
  }

  /* Existing C3 -> Vehicle reverse rules still coexist untouched (3 C3 rules, 5 local-only feature exits). */
  unsigned rev_checked = 0, local_only = 0;
  for (unsigned i = 0; i < cfg.rule_count; i++)
  {
    const gw_rule_t *r = &cfg.rules[i];
    if (r->dir != GW_RULE_REVERSE) continue;
    gw_can_frame_t in = {.port = GW_PORT_C3, .id = GwRule_C3Id(r), .dlc = r->dlc};
    if (r->can_id == GW_FEAT_ID_DAS_CONFIG || r->can_id == GW_FEAT_ID_DAS_CTRL ||
        r->can_id == GW_FEAT_ID_CHASSIS_CTRL || r->can_id == GW_FEAT_ID_ASSIST_CTRL ||
        r->can_id == GW_FEAT_ID_SERVICE_REQ || r->can_id == GW_FEAT_ID_PREHEAT_STD ||
        r->can_id == GW_FEAT_ID_PREHEAT_HW4)
    {
      assert(GwRouter_MatchReverse(&cfg, ports, &in, &out, 3, GW_MODE_BIDIR_ACTIVE) == GW_REV_REFUSED);
      local_only++;
      continue;
    }
    assert(GwRouter_MatchReverse(&cfg, ports, &in, &out, 3, GW_MODE_BIDIR_ACTIVE) == (int)i);
    assert(out.port == ports[r->dst - GW_LOGICAL_BUS_1] && out.id == r->can_id);
    assert(GwRouter_VerifyCarTx(&cfg, ports, &out, 3, GW_MODE_BIDIR_ACTIVE) == 1);
    rev_checked++;
  }
  assert(rev_checked == 3 && local_only == 7);

  /* Car-side feature rewrites + originated frames in BIDIR_ACTIVE. */
  gw_feature_settings_t settings = {
    .enabled_mask = GW_FEAT_BIT_TLSSC | GW_FEAT_BIT_FSD | GW_FEAT_BIT_RESTORE |
                    GW_FEAT_BIT_HEAT | GW_FEAT_BIT_SERVICE | GW_FEAT_BIT_R79 | GW_FEAT_BIT_SUMMON_FORCE0,
    .target_c = 40
  };
  gw_can_frame_t inputs[] = {
    {.port = GW_PORT_CAN1, .id = 0x399, .dlc = 8, .data = {3}},
    {.port = GW_PORT_CAN1, .id = GW_FEAT_ID_DAS_CTRL, .dlc = 8, .data = {0}},
    {.port = GW_PORT_CAN1, .id = GW_FEAT_ID_DAS_CTRL, .dlc = 8, .data = {1, 0, 0x0C, 0, 0, 0, 0, 0}},
    {.port = GW_PORT_CAN1, .id = GW_FEAT_ID_DAS_CONFIG, .dlc = 6, .data = {0xC0}},
    {.port = GW_PORT_CAN2, .id = 0x212, .dlc = 8, .data = {8}},
    {.port = GW_PORT_CAN2, .id = 0x332, .dlc = 6, .data = {0, 0, 0, 0, 122}},
    {.port = GW_PORT_CAN2, .id = GW_FEAT_ID_PREHEAT_HW4, .dlc = 8}
  };
  GwGateway_ResetInputs();
  for (unsigned i = 0; i < sizeof(inputs) / sizeof(inputs[0]); i++)
  {
    GwGateway_CarProcess(&cfg, buses, ports, &inputs[i], &settings, 20000, 0, &rev_spi, &can3_tx);
    int rule = GwGateway_Forward(&cfg, buses, GwRouter_LookupForward(&cfg, NULL, buses, &inputs[i]), &inputs[i],
                                 &out, NULL, &settings, 20000, 0);
    if (inputs[i].id == 0x399 || inputs[i].id == 0x212 || inputs[i].id == 0x332)
    {
      assert(GwIdFilter_Has(filter, &inputs[i]));
      assert(rule >= 0 && out.port == GW_PORT_C3 && !memcmp(out.data, inputs[i].data, inputs[i].dlc));
    }
    else
    {
      assert(!GwIdFilter_Has(filter, &inputs[i])); /* feature-only car IDs stay local on MCU2, off SPI and C3 */
      assert(rule < 0);
    }
  }
  /* MCU1 must not emit any CAN1/CAN2 feature frames onto rev_spi (handled locally on MCU2). */
  assert(GwRing_Count(&rev_spi) == 0 && GwRing_Count(&can3_tx) == 0);
  gw_service_tx_t service_tx = {0};
  const gw_das_cfg_cache_t das_cache = {.valid = 1, .data = {0x80, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5}};
  GwGateway_TickCar(&cfg, ports, &settings, &das_cache, 20000, 0, &rev_spi, &can3_tx, &service_tx);
  assert(GwRing_Count(&rev_spi) == 0 && GwRing_Count(&can3_tx) == 0);
  const uint8_t chassis3[] = {GW_PORT_CAN3, GW_PORT_CAN2, GW_PORT_CAN1};
  const uint8_t buses3[] = {GW_LOGICAL_BUS_3, GW_LOGICAL_BUS_2, GW_LOGICAL_BUS_1};
  memcpy(cfg.expected_port_map, chassis3, sizeof(chassis3));
  gw_can_frame_t acc = {.port = GW_PORT_CAN3, .id = GW_FEAT_ID_ACC_STATUS, .dlc = 8};
  assert(GwFeat_Can3TlsscInput(chassis3, &acc) && !GwFeat_Can3TlsscInput(ports, &acc));
  gw_can_frame_t ctrl = inputs[1];
  ctrl.port = GW_PORT_CAN3;
  for (unsigned cause = 0; cause < 3; cause++)
  {
    GwGateway_ResetInputs();
    acc.data[1] = 0x40U;
    settings.enabled_mask = GW_FEAT_BIT_TLSSC;
    GwGateway_CarProcess(&cfg, buses3, chassis3, &acc, &settings, 50, 0, &rev_spi, &can3_tx);
    GwGateway_CarProcess(&cfg, buses3, chassis3, &ctrl, &settings, 50, 0, &rev_spi, &can3_tx);
    assert(GwRing_Count(&can3_tx) == 1 && !GwGateway_WithdrawTlssc(&settings, 50));
    assert(!GwRing_Push(&can3_tx, &acc));
    if (cause == 0) settings.enabled_mask = 0;
    if (cause == 1)
    {
      acc.data[1] = 0;
      GwGateway_CarProcess(&cfg, buses3, chassis3, &acc, &settings, 51, 0, &rev_spi, &can3_tx);
    }
    assert(GwGateway_WithdrawTlssc(&settings, cause == 2 ? 51 + GW_FEAT_ACC_FRESH_MS : 51));
    assert(GwRing_DiscardTlssc(&can3_tx) == 1 && !GwRing_Pop(&can3_tx, &out) && out.id == acc.id);
  }

  const uint8_t vehicle3[] = {GW_PORT_CAN1, GW_PORT_CAN3, GW_PORT_CAN2};
  memcpy(cfg.expected_port_map, vehicle3, sizeof(vehicle3));
  settings.enabled_mask = GW_FEAT_BIT_SERVICE;
  GwGateway_TickCar(&cfg, vehicle3, &settings, &das_cache, 10, 0, &rev_spi, &can3_tx, &service_tx);
  assert(!GwRing_Pop(&can3_tx, &out) && out.data[5] == 0x80U);
  service_tx.confirmed = out.service_marker;
  settings.enabled_mask = 0;
  GwGateway_TickCar(&cfg, vehicle3, &settings, &das_cache, 11, 0, &rev_spi, &can3_tx, &service_tx);
  assert(!GwRing_Pop(&can3_tx, &out) && out.data[5] == 0);
  GwGateway_TickCar(&cfg, vehicle3, &settings, &das_cache, 260, 0, &rev_spi, &can3_tx, &service_tx);
  assert(!GwRing_Count(&can3_tx));
  GwGateway_TickCar(&cfg, vehicle3, &settings, &das_cache, 261, 0, &rev_spi, &can3_tx, &service_tx);
  assert(!GwRing_Pop(&can3_tx, &out) && out.data[5] == 0);
  service_tx.confirmed = out.service_marker;
  GwGateway_TickCar(&cfg, vehicle3, &settings, &das_cache, 600, 0, &rev_spi, &can3_tx, &service_tx);
  assert(!GwRing_Count(&can3_tx));

  /* CAN3 Chassis anti-reboot backfill + immediate backoff on native DAS config RX. */
  memcpy(cfg.expected_port_map, chassis3, sizeof(chassis3));
  GwGateway_ResetInputs();
  settings.enabled_mask = GW_FEAT_BIT_RESTORE;
  GwGateway_TickCar(&cfg, chassis3, &settings, &das_cache, 1000, 0, &rev_spi, &can3_tx, &service_tx);
  assert(!GwRing_Pop(&can3_tx, &out) && out.port == GW_PORT_CAN3 && out.id == GW_FEAT_ID_DAS_CONFIG &&
         out.dlc == 6U && out.data[0] == 0x9BU && out.data[5] == 0xE5U);
  gw_can_frame_t native_das = {.port = GW_PORT_CAN3, .id = GW_FEAT_ID_DAS_CONFIG, .dlc = 6,
                               .data = {0x9B, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5}};
  assert(GwGateway_NativeDasCfg(1050) == 1); /* process_car: backfill was active, withdraw CAN3 */
  GwGateway_CarProcess(&cfg, buses3, chassis3, &native_das, &settings, 1050, 0, &rev_spi, &can3_tx);
  assert(GwGateway_NativeDasCfg(1100) == 0); /* steady native traffic: nothing to withdraw */
  assert(!GwRing_Count(&can3_tx));
  GwGateway_TickCar(&cfg, chassis3, &settings, &das_cache, 1200, 0, &rev_spi, &can3_tx, &service_tx);
  assert(!GwRing_Count(&can3_tx)); /* backed off immediately */
  return 0;
}
