"""Minimal dfu-util 0.11 stand-in for tests. State lives in $MOCK_DFU_DIR/flash.bin (256 KiB)."""
import os
from pathlib import Path
import sys

state = Path(os.environ["MOCK_DFU_DIR"])
serial = os.environ.get("MOCK_DFU_SERIAL", "206C387F4B4B")
argv = sys.argv[1:]
with open(state / "log.txt", "a") as log:
    log.write(" ".join(argv) + "\n")
flash = bytearray((state / "flash.bin").read_bytes())


def opt(name):
    return argv[argv.index(name) + 1] if name in argv else None


if "-l" in argv:
    for sn in filter(None, [serial, os.environ.get("MOCK_PARKED_MASTER")]):
        print(f'Found DFU: [0483:df11] ver=0200, devnum=7, cfg=1, intf=0, path="1-1", alt=0, '
              f'name="@Internal Flash   /0x08000000/128*0002Kg", serial="{sn}"')
    sys.exit(0)
if os.environ.get("MOCK_PARKED_MASTER") and opt("-S") == os.environ["MOCK_PARKED_MASTER"]:
    if opt("-s") == "0x08000000:leave" and opt("-d") == "0483:df11":
        sys.exit(0)
    sys.exit(64)
if opt("-S") != serial or opt("-d") != "0483:df11":
    print("dfu-util: No DFU capable USB device available", file=sys.stderr)
    sys.exit(74)
addr = opt("-s")
if addr.endswith(":leave"):
    (state / "left").write_text("1")
    print("Submitting leave request...")
    print("dfu-util: Error during download get_status", file=sys.stderr)
    sys.exit(74)
if "-U" in argv:
    out = Path(opt("-U"))
    if out.exists():
        print(f"dfu-util: Cannot open file {out} for writing", file=sys.stderr)
        sys.exit(65)
    length = int(addr.split(":")[1])
    out.write_bytes(flash[:length])
    sys.exit(0)
if "-D" in argv:
    data = Path(opt("-D")).read_bytes()
    if int(addr, 16) != 0x08000000 or len(data) % 2048:
        sys.exit(64)
    flash[:len(data)] = data  # DfuSe erases exactly the pages it writes
    if os.environ.get("MOCK_DFU_CORRUPT"):
        flash[0x1C000 + 5] ^= 0xFF
    (state / "flash.bin").write_bytes(flash)
    (state / "downloaded").write_text(str(len(data)))
    sys.exit(0)
sys.exit(64)
