"""Run the production SPI poll against a completion interrupt at either flag read."""
from pathlib import Path
import subprocess
import tempfile
import unittest


SOURCE = Path(__file__).resolve().parents[1] / "firmware/common/gw_spi_link.c"


def function_body(source, declaration):
    start = source.index(declaration)
    return source[start:source.index("\n}", start) + 2]


class SpiMasterPollTests(unittest.TestCase):
    def test_completion_interrupt_and_timeout(self):
        source = SOURCE.read_text()
        harness = """
#include <assert.h>
#include <stdint.h>

typedef int SPI_HandleTypeDef;
static SPI_HandleTypeDef s_spi;
static volatile uint8_t s_busy, s_done, s_rx_ready, s_resync;
static uint32_t s_start_ms;
static int s_master = 1, aborts;
static struct { uint32_t BSRR; } gpio;
#define GPIOA (&gpio)
#define GPIO_PIN_4 16U
static void HAL_SPI_Abort(SPI_HandleTypeDef *h) { (void)h; aborts++; }

COMPLETION_CALLBACK
ERROR_CALLBACK

static unsigned interrupt_at, accesses;
static volatile uint8_t *read_flag(volatile uint8_t *flag)
{
  if (++accesses == interrupt_at) HAL_SPI_TxRxCpltCallback(&s_spi);
  return flag;
}

#define s_busy (*read_flag(&s_busy))
#define s_done (*read_flag(&s_done))
MASTER_POLL
#undef s_busy
#undef s_done

int main(void)
{
  for (unsigned irq = 1; irq <= 2; irq++)
  {
    interrupt_at = irq;
    accesses = aborts = s_done = 0;
    s_busy = 1;
    s_start_ms = 10;
    int result = GwSpiLink_MasterDone(11);
    if (result == 0)
    {
      if (accesses < irq) HAL_SPI_TxRxCpltCallback(&s_spi);
      interrupt_at = 0;
      result = GwSpiLink_MasterDone(12);
    }
    assert(result == 1 && aborts == 0);
  }

  interrupt_at = 0;
  s_busy = 1;
  s_done = 0;
  s_start_ms = UINT32_MAX - 1;
  assert(GwSpiLink_MasterDone(2) == 0);
  assert(GwSpiLink_MasterDone(3) == -1 && aborts == 1);

  s_busy = 1;
  HAL_SPI_ErrorCallback(&s_spi);
  assert(GwSpiLink_MasterDone(4) == -1 && aborts == 2);
}
"""
        for token, declaration in (
            ("COMPLETION_CALLBACK", "void HAL_SPI_TxRxCpltCallback("),
            ("ERROR_CALLBACK", "void HAL_SPI_ErrorCallback("),
            ("MASTER_POLL", "int GwSpiLink_MasterDone("),
        ):
            harness = harness.replace(token, function_body(source, declaration))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            (path / "poll.c").write_text(harness)
            subprocess.run(["cc", "-std=c11", "-Wall", "-Werror", "poll.c", "-o", "poll"], cwd=path, check=True)
            subprocess.run(["./poll"], cwd=path, check=True)
