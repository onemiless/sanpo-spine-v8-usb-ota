"""Leave verified STM32 DFU and check the same board's V83 management port."""
import os
from pathlib import Path
import re
import subprocess
import sys
import time
import tty

from usb_ota import exchange


def main(serial):
    if not re.fullmatch(r"[0-9A-F]{12}", serial):
        raise SystemExit("Expected the 12-digit SANPO USB serial")
    result = subprocess.run(
        ["dfu-util", "-d", "0483:df11", "-S", serial, "-a", "0",
         "-s", "0x08000000:leave"], capture_output=True, text=True)
    log = result.stdout + result.stderr
    # G0B1 may disconnect before the final status transfer completes.
    if result.returncode and not (result.returncode == 74 and
            "Submitting leave request" in log and "Error during download get_status" in log):
        raise SystemExit(log)
    port = Path("/dev") / f"cu.usbmodem{serial}2"
    deadline = time.monotonic() + 10
    while not port.exists():
        if time.monotonic() >= deadline:
            raise SystemExit(f"{serial}: management port did not return")
        time.sleep(0.1)
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        tty.setraw(fd)
        reply = exchange(fd, b"AT+VER\r\n", b"V83")
        print(f"{serial} restarted: {reply!r}")
    finally:
        os.close(fd)


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("Usage: usb_ota_finish.py SERIAL")
    main(sys.argv[1])
