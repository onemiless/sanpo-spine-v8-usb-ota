"""Run the firmware hardware-CRC16 driver (gw_crc.c, GW_CRC16_HW) against a bit-serial model of the STM32G0
CRC unit (POLYSIZE=16, no reversal: byte writes feed bit 7 first, word writes feed bit 31 first) and require
byte-for-byte equality with the software table CRC for every alignment and length 0..300."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

GW = Path(__file__).resolve().parents[1]
SOURCE = GW / "protocol/gw_crc.c"


def hw_update():
    source = SOURCE.read_text()
    block = source[source.index("#ifdef GW_CRC16_HW"):source.index("#else", source.index("#ifdef GW_CRC16_HW"))]
    start = block.index("uint16_t GwCrc16_Update(")
    body = block[start:block.index("\n}", start) + 2]
    return body.replace("uint16_t GwCrc16_Update(", "static uint16_t hw_update(", 1)


HARNESS = r"""
#include "gw_crc.h"
#include <assert.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static uint32_t dr; /* CRC_DR model, 16-bit polynomial 0x1021 */
static void feed(uint32_t v, int bits)
{
  for (int i = bits - 1; i >= 0; i--)
  {
    uint32_t top = ((dr >> 15) ^ (v >> i)) & 1U;
    dr = (dr << 1) & 0xFFFFU;
    if (top) dr ^= 0x1021U;
  }
}
static void crc_begin(uint16_t init) { dr = init; }
static void crc_put8(uint8_t b) { feed(b, 8); }
static void crc_put32(uint32_t w) { feed(w, 32); }
static uint16_t crc_result(void) { return (uint16_t)dr; }

HW_UPDATE

int main(void)
{
  static uint8_t buf[512] __attribute__((aligned(4)));
  srand(1);
  for (unsigned i = 0; i < sizeof(buf); i++) buf[i] = (uint8_t)rand();
  assert(hw_update(0xFFFFU, (const uint8_t *)"123456789", 9) == 0x29B1U);
  for (unsigned off = 0; off < 4; off++)
    for (unsigned len = 0; len <= 300; len++)
      for (unsigned k = 0; k < 3; k++)
      {
        uint16_t init = k == 0 ? 0xFFFFU : (uint16_t)rand();
        assert(hw_update(init, buf + off, len) == GwCrc16_Update(init, buf + off, len));
      }
  /* the SPI frame shape: 254 bytes from a 4-aligned buffer, as GwSpi_Encode / GwSpi_Decode use it */
  assert(hw_update(0xFFFFU, buf, 254) == GwCrc16(buf, 254));
  return 0;
}
"""


class CrcHardwareTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("gcc"), "gcc not installed")
    def test_hw_driver_matches_software_crc(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            (path / "crc_hw.c").write_text(HARNESS.replace("HW_UPDATE", hw_update()))
            subprocess.run(["gcc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                            "-I", str(GW / "protocol"), "crc_hw.c", str(SOURCE), "-o", "crc_hw"], cwd=path, check=True)
            subprocess.run(["./crc_hw"], cwd=path, check=True, timeout=30)


if __name__ == "__main__":
    unittest.main()
