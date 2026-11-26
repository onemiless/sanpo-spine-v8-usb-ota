"""Build the V83 USB OTA patch with a system Arm GNU toolchain."""
from pathlib import Path
import os
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def main():
    tools = {}
    for name in ("gcc", "objcopy", "size"):
        executable = os.environ.get(f"ARM_NONE_EABI_{name.upper()}") or shutil.which(f"arm-none-eabi-{name}")
        if not executable:
            raise SystemExit(f"Missing arm-none-eabi-{name}")
        tools[name] = executable

    includes = ["CustomerApp/Inc", "Core/Inc", "USB_Device/App", "USB_Device/Target",
                "Drivers/STM32G0xx_HAL_Driver/Inc", "Drivers/STM32G0xx_HAL_Driver/Inc/Legacy",
                "Middlewares/Third_Party/FreeRTOS/Source/include",
                "Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2",
                "Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM0",
                "Middlewares/ST/STM32_USB_Device_Library/Core/Inc",
                "Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc",
                "Drivers/CMSIS/Device/ST/STM32G0xx/Include", "Drivers/CMSIS/Include"]
    common = [tools["gcc"], "-mcpu=cortex-m0plus", "-mthumb", "-std=gnu11", "-Os",
              "-ffunction-sections", "-fdata-sections", "-Wall", "-Wextra",
              "-DUSE_HAL_DRIVER", "-DSTM32G0B1xx", "-DCMSIS_device_header=<stm32g0xx.h>"]
    for include in includes:
        common += ["-I", str(ROOT / include)]
    bootloader = os.environ.get("CUSTOMER_OTA_BOOTLOADER_ADDRESS")
    if bootloader:
        common += [f"-DCUSTOMER_OTA_BOOTLOADER_ADDRESS={bootloader}"]

    build = ROOT / "Build/USB_OTA"
    objects_dir = build / "obj"
    objects_dir.mkdir(parents=True, exist_ok=True)
    sources = sorted(p for part in ("Core", "CustomerApp", "USB_Device", "Drivers", "Middlewares")
                     for p in (ROOT / part).rglob("*.c"))
    objects = []
    strict_sources = {ROOT / "CustomerApp/Src/customer_app.c",
                      ROOT / "CustomerApp/Src/customer_ota.c",
                      ROOT / "USB_Device/App/usbd_cdc_if.c"}
    for source in sources:
        obj = objects_dir / ("_".join(source.relative_to(ROOT).parts)[:-2] + ".o")
        flags = common + (["-Werror"] if source in strict_sources else [])
        subprocess.run(flags + ["-c", str(source), "-o", str(obj)], check=True)
        objects.append(str(obj))
    startup = ROOT / "Core/Startup/startup_stm32g0b1rctx.s"
    startup_obj = objects_dir / "startup.o"
    subprocess.run(common + ["-x", "assembler-with-cpp", "-c", str(startup), "-o", str(startup_obj)], check=True)
    objects.append(str(startup_obj))

    elf = build / "spine_v8_v83_usb_ota.elf"
    binary = build / "spine_v8_v83_usb_ota.bin"
    link = [tools["gcc"], "-mcpu=cortex-m0plus", "-mthumb",
            f"-T{ROOT / 'STM32G0B1RCTX_FLASH.ld'}", "--specs=nosys.specs", "--specs=nano.specs",
            f"-Wl,-Map={build / 'spine_v8_v83_usb_ota.map'}", "-Wl,--gc-sections",
            "-Wl,--print-memory-usage", "-static", "-Wl,--start-group"]
    link += objects + [str(ROOT / "Libs/libloop_function_v8_g0.a"), "-lc", "-lm", "-Wl,--end-group", "-o", str(elf)]
    subprocess.run(link, check=True)
    subprocess.run([tools["objcopy"], "-O", "binary", str(elf), str(binary)], check=True)
    subprocess.run([tools["size"], str(elf)], check=True)
    print(binary)


if __name__ == "__main__":
    main()
