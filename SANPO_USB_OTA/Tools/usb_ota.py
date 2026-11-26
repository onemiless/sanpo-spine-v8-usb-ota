#!/usr/bin/env python3
"""Verify a V83 management port, then request its STM32 ROM bootloader."""
import os
import select
import sys
import termios
import time
import tty


def exchange(fd, command, expected, timeout=2.0):
    os.write(fd, command)
    data = bytearray()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        ready, _, _ = select.select([fd], [], [], 0.1)
        if ready:
            data.extend(os.read(fd, 256))
            if expected in data:
                return bytes(data)
    raise RuntimeError(f"Expected {expected!r}, received {bytes(data)!r}")


def main():
    if len(sys.argv) != 2:
        raise SystemExit(f"Usage: {sys.argv[0]} /dev/cu.usbmodemXXXX")
    fd = os.open(sys.argv[1], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        exchange(fd, b"AT+VER\r\n", b"V83")
        reply = exchange(fd, b"AT+OTA\r\n", b"OTA")
        print(f"OTA ACK: {reply!r}")
        print("Select the STM32 USB DFU device in CubeProgrammer; do not use mass erase.")
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
