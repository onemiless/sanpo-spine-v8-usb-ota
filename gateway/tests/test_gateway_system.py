"""Compile the two production superloops as deterministic, single-pass host functions."""
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

from test_spi_master_poll import function_body

GW = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(GW / "host"))
import gw_proto as gp


def superloop(source, role):
    """Lift only the entry point's persistent locals. Keep the loop body verbatim."""
    intro, main = source.split("int main(void)\n{\n")
    boundary = "  uint32_t dplus_ms" if role == 1 else "  uint32_t last_peer_rx"
    init, tail = main.split(boundary)
    locals_, loop = (boundary + tail).split("  for (;;)\n")
    declarations = []
    assignments = []
    for declaration in locals_.strip().splitlines():
        kind, variables = declaration.strip().rstrip(";").split(" ", 1)
        for variable in variables.split(","):
            name, value = map(str.strip, variable.split("=", 1))
            declarations.append(f"static {kind} {name};")
            assignments.append(f"  {name} = {value};")
    assert loop.endswith("}\n") and len(declarations) in (4, 5, 6)
    return intro + "\n".join(declarations) + (
        f"\nvoid init_{role}(void)\n{{\n{init}" + "\n".join(assignments)
        + f"\n}}\nvoid step_{role}(void)\n{{\n" + loop[:-2] + "}\n"
    )


@unittest.skipUnless(shutil.which("gcc"), "gcc not installed")
class SystemTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        work = tempfile.TemporaryDirectory()
        cls.addClassCleanup(work.cleanup)
        path = Path(work.name)
        hook = GW / "firmware/mcu1_gateway"
        stubs = (GW / "tests/stubs/stm32g0xx_hal.h").read_text()
        stubs = stubs.replace("uint32_t dummy;", "uint32_t TXEFS;", 1).replace(
            "uint32_t dummy;", "FDCAN_GlobalTypeDef *Instance;", 1
        ).replace("uint32_t HAL_GetTick(void);", """
typedef struct { uint32_t MessageMarker; } FDCAN_TxEventFifoTypeDef;
#define FDCAN_TXEFS_EFFL 7U
#define HAL_OK 0
int HAL_FDCAN_GetTxEvent(FDCAN_HandleTypeDef *, FDCAN_TxEventFifoTypeDef *);
uint32_t HAL_GetTick(void);
""")
        (path / "stm32g0xx_hal.h").write_text(stubs)
        common = GW / "firmware/common"
        for role, source in enumerate((hook / "main.c", GW / "firmware/mcu2_collector/main.c"), 1):
            (path / f"main_{role}.inc").write_text(superloop(source.read_text(), role))
        can = (common / "gw_can.c").read_text()
        ota = (common / "gw_ota.c").read_text()
        (path / "services.inc").write_text("\n\n".join([
            function_body(can, "static int tx_possible("),
            function_body(can, "uint32_t GwCan_ServiceTxQueue("),
            function_body(ota, "int GwOta_ReleaseUsbDplus("),
        ]))
        flags = ["gcc", "-std=gnu11", "-g", "-O2", "-Wall", "-Wextra", "-Werror",
                 "-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
        if sys.platform.startswith("linux"):
            flags += ["-no-pie"]
        for folder in (path, GW / "tests/stubs", common, hook, GW / "protocol"):
            flags += ["-I", str(folder)]
        harness = GW / "tests/test_gateway_system.c"
        collector = path / "collector.o"
        subprocess.run(flags + ["-DGW_MCU_ROLE=2", "-c", harness, "-o", collector], check=True)
        cls.exe = path / "gateway_system"
        subprocess.run(flags + ["-DGW_MCU_ROLE=1", harness, collector, hook / "gateway_hook.c",
                        *sorted((GW / "protocol").glob("gw_*.c")), "-o", cls.exe], check=True)

        config = json.loads((GW / "host/example_config.json").read_text())
        config["reverse_tx_enabled"] = True
        config["rules"].extend([
            {"dir": "forward", "src": "LOGICAL_BUS_2", "dst": "C3", "can_id": "0x121", "dlc": 8},
            {"dir": "forward", "src": "LOGICAL_BUS_3", "dst": "C3", "can_id": "0x122", "dlc": 8},
            {"dir": "reverse", "src": "C3", "dst": "LOGICAL_BUS_2", "can_id": "0x123", "dlc": 4},
        ])
        cls.config = path / "synthetic.bin"
        cls.config.write_bytes(gp.encode_config(gp.config_from_json(config)))
        cls.configs = []
        cls.bench = path / "hw4_modely_2024_config_rev5_bench.bin"
        for source in sorted((GW / "host").glob("*config*.json")):
            target = path / source.with_suffix(".bin").name
            target.write_bytes(gp.encode_config(gp.config_from_json(json.loads(source.read_text()))))
            cls.configs.append(target)
        hw4 = json.loads((GW / "host/hw4_modely_2024_config.json").read_text())
        hw4["rules"].extend(json.loads((GW / "host/ch_gps_forward_rules.json").read_text()))
        gps = path / "hw4_with_ch_gps.bin"
        gps.write_bytes(gp.encode_config(gp.config_from_json(hw4)))
        cls.configs.append(gps)

    def run_case(self, scenario, *args):
        result = subprocess.run([self.exe, self.config, scenario, *args],
                                timeout=30, text=True, capture_output=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        print(result.stdout, end="")
        return result.stdout

    def test_collector_hold(self):
        for scenario in ("crc", "dma", "burst", "timeout", "withdraw", "epoch", "epoch-zero", "hash", "offline", "rev-during-hold"):
            with self.subTest(scenario=scenario):
                self.run_case(scenario)

    def test_master_errors(self):
        for fault in ("crc", "dma", "mixed"):
            with self.subTest(fault=fault):
                self.run_case("master", fault)

    def test_restart_and_repeats(self):
        self.run_case("gbn")

    def test_can4_capacity_and_boot_wrap(self):
        for duration in ("222", "228", "250"):
            with self.subTest(frame_us=duration):
                self.run_case("load", duration)

    def test_settings(self):
        self.run_case("settings", self.bench)
        self.run_case("quiet-remote")
        self.run_case("commit-fails")

    def test_router_filter_and_t2can(self):
        self.run_case("signals", *self.configs)

    def test_reproduce_known_protocol_limits(self):
        # Unauthenticated SPI v1 sequence-space limits (MITM replay outside window; unconfigured reboot overlap).
        for case in ("gbn-replay", "restart-overlap"):
            with self.subTest(case=case):
                result = subprocess.run([self.exe, self.config, case], timeout=10, text=True, capture_output=True)
                self.assertEqual(result.returncode, 2, result.stdout + result.stderr)
                self.assertIn(f"REPRO {case}", result.stdout)
                print(result.stdout, end="")


if __name__ == "__main__":
    unittest.main()
