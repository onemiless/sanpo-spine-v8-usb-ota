#!/usr/bin/env python3
"""Cross-compile the SANPO SPINE V8 gateway firmware for MCU1 and MCU2.

Bare-metal superloop + HAL interrupts + DMA. Reuses ST HAL / CMSIS / USB Device Library sources
from ../SANPO_USB_OTA read-only. Never links libloop_function_v8_g0.a or FreeRTOS.
Outputs gateway/build/<app>/<app>.{elf,bin,map} and gateway/build/SHA256SUMS.txt.
"""
from pathlib import Path
import hashlib
import os
import shutil
import subprocess
import sys

GW = Path(__file__).resolve().parents[1]
V83 = GW.parent / "SANPO_USB_OTA"
BUILD = GW / "build"
APPS = {"mcu1_gateway": 1, "mcu2_collector": 2}

HAL_SOURCES = ["stm32g0xx_hal.c", "stm32g0xx_hal_cortex.c", "stm32g0xx_hal_rcc.c", "stm32g0xx_hal_rcc_ex.c",
               "stm32g0xx_hal_gpio.c", "stm32g0xx_hal_dma.c", "stm32g0xx_hal_dma_ex.c", "stm32g0xx_hal_fdcan.c",
               "stm32g0xx_hal_spi.c", "stm32g0xx_hal_spi_ex.c", "stm32g0xx_hal_flash.c", "stm32g0xx_hal_flash_ex.c",
               "stm32g0xx_hal_pwr.c", "stm32g0xx_hal_pwr_ex.c", "stm32g0xx_hal_pcd.c", "stm32g0xx_hal_pcd_ex.c",
               "stm32g0xx_ll_usb.c"]
USB_LIB = V83 / "Middlewares/ST/STM32_USB_Device_Library"
USB_SOURCES = [USB_LIB / "Core/Src/usbd_core.c", USB_LIB / "Core/Src/usbd_ctlreq.c",
               USB_LIB / "Core/Src/usbd_ioreq.c", USB_LIB / "Class/CDC/Src/usbd_cdc.c"]
INCLUDES = [GW / "protocol", GW / "firmware/common",
            V83 / "Drivers/STM32G0xx_HAL_Driver/Inc", V83 / "Drivers/STM32G0xx_HAL_Driver/Inc/Legacy",
            V83 / "Drivers/CMSIS/Device/ST/STM32G0xx/Include", V83 / "Drivers/CMSIS/Include",
            USB_LIB / "Core/Inc", USB_LIB / "Class/CDC/Inc"]
STRICT = ["-Wall", "-Wextra", "-Werror"]
# Per-frame / per-transfer hot paths: -O2 instead of -Os (everything else stays size-optimised).
HOT = {"gw_can.c", "gw_ring.c", "gw_router.c", "gw_spi_proto.c", "gw_crc.c", "gw_types.c", "gw_line_id.c",
       "gw_telemetry.c", "gw_t2can.c", "gw_blackbox.c", "gw_feature_rewrite.c", "gateway_hook.c", "main.c",
       "stm32g0xx_hal_fdcan.c"}


def tool(name):
    exe = os.environ.get(f"ARM_NONE_EABI_{name.upper()}") or shutil.which(f"arm-none-eabi-{name}")
    if not exe:
        raise SystemExit(f"Missing arm-none-eabi-{name}")
    return exe


def run(cmd):
    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode:
        sys.stderr.write(" ".join(map(str, cmd)) + "\n" + result.stdout + result.stderr)
        raise SystemExit(result.returncode)
    return result.stdout


def build(app, role, gcc, objcopy, size):
    out = BUILD / app
    objdir = out / "obj"
    if out.exists():
        shutil.rmtree(out)
    objdir.mkdir(parents=True)
    common = [gcc, "-mcpu=cortex-m0plus", "-mthumb", "-std=gnu11", "-Os", "-g", "-ffunction-sections",
              "-fdata-sections", "-DUSE_HAL_DRIVER", "-DSTM32G0B1xx", f"-DGW_MCU_ROLE={role}", "-DGW_PHASE=3",
              "-DGW_CRC16_HW"]
    for inc in INCLUDES:
        common += ["-I", str(inc)]
    strict = sorted((GW / "protocol").glob("*.c")) + sorted((GW / "firmware/common").glob("*.c")) + \
        sorted((GW / "firmware" / app).glob("*.c"))
    vendor = [V83 / "Drivers/STM32G0xx_HAL_Driver/Src" / s for s in HAL_SOURCES] + USB_SOURCES
    objects = []
    for src, flags in [(s, STRICT) for s in strict] + [(s, ["-Wall"]) for s in vendor]:
        obj = objdir / (src.stem + ".o")
        opt = ["-O2"] if src.name in HOT else []  # a later -O wins over -Os in common
        run(common + flags + opt + ["-c", str(src), "-o", str(obj)])
        objects.append(str(obj))
    startup = objdir / "startup_stm32g0b1rctx.o"
    run(common + STRICT + ["-x", "assembler-with-cpp", "-c", str(GW / "firmware/common/startup_stm32g0b1rctx.s"),
                           "-o", str(startup)])
    objects.append(str(startup))

    elf, binary, mapfile = out / f"{app}.elf", out / f"{app}.bin", out / f"{app}.map"
    run([gcc, "-mcpu=cortex-m0plus", "-mthumb", f"-T{GW / 'firmware/STM32G0B1RCTX_GW_FLASH.ld'}",
         "--specs=nano.specs", "--specs=nosys.specs", f"-Wl,-Map={mapfile}", "-Wl,--gc-sections",
         "-Wl,--no-warn-rwx-segments", "-static", "-Wl,--start-group", *objects, "-lc", "-lm", "-Wl,--end-group",
         "-o", str(elf)])
    run([objcopy, "-O", "binary", str(elf), str(binary)])
    print(run([size, str(elf)]).rstrip())
    shutil.rmtree(objdir)
    return elf, binary


def main():
    gcc, objcopy, size = tool("gcc"), tool("objcopy"), tool("size")
    sums = []
    for app, role in APPS.items():
        for path in build(app, role, gcc, objcopy, size):
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            sums.append(f"{digest}  {path.relative_to(BUILD)}")
        print(f"{app}: {path.stat().st_size} bytes ({path.stat().st_size / 1024:.1f} KiB of 104 KiB)")
    (BUILD / "SHA256SUMS.txt").write_text("\n".join(sums) + "\n")
    print("\n".join(sums))


if __name__ == "__main__":
    main()
