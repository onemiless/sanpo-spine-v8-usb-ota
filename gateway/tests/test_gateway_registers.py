"""Run unchanged firmware routines around traced MMIO and fault-injected HAL shims."""
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

from test_spi_master_poll import function_body

GW = Path(__file__).resolve().parents[1]


@unittest.skipUnless(shutil.which("gcc"), "gcc not installed")
class RegisterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        work = tempfile.TemporaryDirectory()
        cls.addClassCleanup(work.cleanup)
        path = Path(work.name)
        common = GW / "firmware/common"
        crc = (GW / "protocol/gw_crc.c").read_text().split('#include "stm32g0xx.h"')[1].split("#else")[0]
        crc = crc.replace("*(__IO uint8_t *)(__IO void *)&CRC->DR = b;", 'crc_write("DR", 8, b);')
        crc = re.sub(r"CRC->(INIT|POL|CR|DR) = ([^;]+);", r'crc_write("\1", 32, \2);', crc)
        crc = crc.replace("(uint16_t)CRC->DR", "(uint16_t)crc_read()")
        crc = crc.replace("GwCrc16_Update(", "hw_update(").replace("memcpy(&w,", "read_word(&w,")
        (path / "crc.inc").write_text(crc)
        spi = (common / "gw_spi_link.c").read_text()
        (path / "spi.inc").write_text("\n".join(function_body(spi, start) for start in (
            "static void spi_hw_reset(", "static void master_reset(", "int GwSpiLink_MasterStart(",
            "int GwSpiLink_MasterDone(", "static void slave_arm(", "static void slave_reset_and_arm(",
            "void HAL_SPI_TxRxCpltCallback(", "void HAL_SPI_ErrorCallback(",
        )))
        can = (common / "gw_can.c").read_text()
        (path / "can.inc").write_text("\n".join(function_body(can, start) for start in (
            "static void read_abort_results(", "static uint32_t can_rx_it_mask(",
            "void HAL_FDCAN_RxFifo0Callback(", "void HAL_FDCAN_ErrorCallback(",
            "void TIM16_FDCAN_IT0_IRQHandler(",
            "static int reinit_car_port(", "int GwCan_SetCarTxMode(",
        )))
        usb = (common / "gw_usb_link.c").read_text()
        (path / "usb.inc").write_text(usb[usb.index("#define RX_SIZE"):])
        cls.exe = path / "gateway_registers"
        flags = ["gcc", "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
                 "-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
        if sys.platform.startswith("linux"):
            flags += ["-no-pie"]
        subprocess.run(flags + ["-I", path, "-I", GW / "protocol", GW / "tests/test_gateway_registers.c",
                                GW / "protocol/gw_crc.c", GW / "protocol/gw_ring.c", "-o", cls.exe], check=True)

    def test_crc_alignment_order_and_segments(self):
        subprocess.run([self.exe, "crc"], check=True, timeout=10)

    def test_fdcan_rx_and_irq_dispatch(self):
        subprocess.run([self.exe, "can"], check=True, timeout=10)

    def test_usb_irq_only_and_shutdown_session(self):
        subprocess.run([self.exe, "usb"], check=True, timeout=10)

    def test_spi_reset_and_hal_start_failure(self):
        subprocess.run([self.exe, "spi"], check=True, timeout=10)
        subprocess.run([self.exe, "spi-start"], check=True, timeout=10)
