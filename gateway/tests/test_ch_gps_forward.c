#include "gw_router.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(int argc, char **argv)
{
  assert(argc == 2);
  FILE *file = fopen(argv[1], "rb");
  uint8_t image[GW_CFG_IMAGE_SIZE], filter[GW_ID_FILTER_BYTES];
  assert(file && fread(image, 1, sizeof(image), file) == sizeof(image));
  fclose(file);
  gw_config_t cfg;
  assert(GwConfig_Parse(image, sizeof(image), &cfg) == GW_CFG_OK);
  GwConfig_BuildIdFilter(&cfg, filter);
  const uint8_t buses[] = {GW_LOGICAL_BUS_1, GW_LOGICAL_BUS_2, GW_LOGICAL_BUS_3};
  const uint16_t ids[] = {0x309U, 0x2F8U};
  for (unsigned i = 0; i < sizeof(ids) / sizeof(ids[0]); i++)
  {
    gw_can_frame_t in = {.port = GW_PORT_CAN1, .id = ids[i], .dlc = 8, .data = {1,2,3,4,5,6,7,8}}, out;
    assert(GwIdFilter_Has(filter, &in));
    assert(GwRouter_Forward(&cfg, buses, &in, &out, NULL) >= 0);
    assert(out.port == GW_PORT_C3 && out.id == in.id && out.dlc == 8 && !memcmp(in.data, out.data, 8));
    in.port = GW_PORT_CAN2;
    assert(GwRouter_Forward(&cfg, buses, &in, &out, NULL) < 0);
    in.port = GW_PORT_CAN1;
    in.dlc = 7;
    assert(GwRouter_Forward(&cfg, buses, &in, &out, NULL) < 0);
  }
  return 0;
}
