#!/usr/bin/env python3
"""Safe Route-A pure-USB OTA for SANPO SPINE V8 (works from V83 baseline or gateway firmware).

  calibrate  bind a 12-char USB serial to MCU1/MCU2 in devices.json (refuses conflicting bindings)
  flash      AT+VER/AT+OTA -> ROM DFU -> full 256 KiB backup -> page-exact program of the
             application (<= 104 KiB) -> full 256 KiB readback compare -> leave -> post-boot check

Bytes 0x0801A000..0x0803FFFF (fault slots, Config v4 slots, factory area) are never programmed;
the readback must prove they are byte-identical to the pre-flash backup.

Phase 2 physical roles: MCU1 = 2077308F4D4D (CAN3 + CAN4=C3), MCU2 = 206C387F4B4B (CAN1 + CAN2).
Moving a board away from its Phase 1 provisional role needs --allow-role-change on calibrate and flash;
serial, 104 KiB ceiling, backup, readback, factory SHA-256 and post-flash role checks still apply.
"""
import argparse
from contextlib import contextmanager, nullcontext
from copy import copy
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gw_proto as gp  # noqa: E402

FLASH_SIZE = 256 * 1024
APP_MAX = 0x1A000          # 104 KiB application window, 0x08000000..0x08019FFF
FACTORY_OFFSET = 0x1C000   # 0x0801C000..0x0803FFFF
PAGE = 2048
DFU_ID = "0483:df11"
DEFAULT_MANIFEST = Path(__file__).resolve().parent / "devices.json"


class OtaError(SystemExit):
    pass


def load_manifest(path):
    path = Path(path)
    return json.loads(path.read_text()) if path.exists() else {"devices": {}}


def port_candidates(dev_dir, serial):
    # Gateway: single CDC (interface 0) -> ...1. V83: management CDC is interface 2 -> ...2.
    # Never probe other V83 ports: those are RS485 bridges.
    return [Path(dev_dir) / f"cu.usbmodem{serial}1", Path(dev_dir) / f"cu.usbmodem{serial}2"]


def find_port(dev_dir, serial, timeout=0.0):
    deadline = time.monotonic() + timeout
    while True:
        for p in port_candidates(dev_dir, serial):
            if p.exists():
                return p
        if time.monotonic() >= deadline:
            return None
        time.sleep(0.1)


def serial_from_port(path):
    m = re.search(r"usbmodem([0-9A-F]{12})\d+$", str(path))
    return m.group(1) if m else None


def identify(port):
    """Returns (kind, role, serial, raw) where kind is 'gateway' or 'v83'."""
    fd = gp.open_port(str(port))
    try:
        reply = gp.exchange(fd, b"AT+VER\r\n", [b"SANPO-GW", b"V83"])
    finally:
        os.close(fd)
    m = gp.GW_VER_RE.search(reply)
    if m:
        return "gateway", m.group(1).decode().lower(), m.group(4).decode(), reply
    return "v83", None, None, reply


def cmd_calibrate(args):
    port = Path(args.port)
    serial = args.serial or serial_from_port(port)
    kind, role, fw_serial, reply = identify(port)
    if kind == "gateway":
        if role != args.role and not args.allow_role_change:
            raise OtaError(f"refusing: firmware reports {role.upper()}, you asked for {args.role.upper()} "
                           "(pass --allow-role-change to migrate this board)")
        if serial and serial != fw_serial:
            raise OtaError(f"refusing: port serial {serial} != firmware serial {fw_serial}")
        serial = fw_serial
    if not serial or not gp.SERIAL_RE.match(serial):
        raise OtaError("cannot determine the 12-hex-char USB serial; pass --serial")
    manifest = load_manifest(args.manifest)
    devices = manifest.setdefault("devices", {})
    holders = [other for other, r in devices.items() if r == args.role and other != serial]
    if not args.allow_role_change:
        if devices.get(serial, args.role) != args.role:
            raise OtaError(f"refusing: {serial} is already bound to {devices[serial].upper()} "
                           "(pass --allow-role-change to migrate)")
        if holders:
            raise OtaError(f"refusing: {args.role.upper()} is already bound to {holders[0]}")
    else:
        if devices.get(serial, args.role) != args.role:
            print(f"role change: {serial} {devices[serial].upper()} -> {args.role.upper()}")
        for other in holders:  # a role belongs to exactly one board: the previous holder must be re-calibrated
            print(f"role change: unbinding {other} from {args.role.upper()} (calibrate it for its new role)")
            del devices[other]
    devices[serial] = args.role
    Path(args.manifest).write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
    print(f"calibrated {serial} = {args.role.upper()} ({kind}: {reply.strip().decode(errors='replace')})")


def run_dfu(args, *extra, allow_leave_rc=False):
    cmd = [args.dfu_util, "-d", DFU_ID, "-S", args._serial, "-a", "0", *extra]
    result = subprocess.run(cmd, capture_output=True, text=True)
    log = result.stdout + result.stderr
    # G0B1 ROM may detach before the final status transfer of the leave request completes.
    if result.returncode and not (allow_leave_rc and result.returncode == 74 and
                                  "Submitting leave request" in log and "Error during download get_status" in log):
        raise OtaError(f"dfu-util failed (rc={result.returncode}): {' '.join(cmd)}\n{log}")
    return log


def wait_for_dfu(args, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        out = subprocess.run([args.dfu_util, "-l"], capture_output=True, text=True).stdout
        if any(f"[{DFU_ID}]" in line and f'serial="{args._serial}"' in line for line in out.splitlines()):
            return
        time.sleep(0.5)
    raise OtaError(f"{args._serial}: STM32 ROM DFU did not appear within {timeout:.0f} s")


def check_bin(data, role):
    if not data:
        raise OtaError("empty .bin")
    if len(data) > APP_MAX:
        raise OtaError(f"refusing: .bin is {len(data)} bytes > {APP_MAX} (104 KiB application ceiling)")
    sp, reset = int.from_bytes(data[0:4], "little"), int.from_bytes(data[4:8], "little")
    if not (0x20000000 < sp <= 0x20024000) or not (reset & 1) or not (0x08000000 <= reset < 0x08000000 + len(data)):
        raise OtaError("refusing: .bin does not start with a valid STM32G0 vector table")
    for r in ("MCU1", "MCU2"):
        if f"GW_ROLE={r}".encode() in data and r.lower() != role:
            raise OtaError(f"refusing: .bin is the {r} gateway image but the target is {role.upper()}")
    return "gateway" if b"SANPO-GW" in data else ("v83" if b"V83" in data else "unknown")


def enter_gateway_ota(port, role):
    role_id = 1 if role == "mcu1" else 2
    dev = gp.Device(str(port), timeout=2.0)
    try:
        body = dev.request("ENTER_OTA", bytes([0xA5, 0x5A, role_id]))
        if not body or body[0] != 0:
            raise OtaError(f"ENTER_OTA rejected by firmware: {gp.status_name(body[0]) if body else 'empty'}")
    finally:
        dev.close()


@contextmanager
def parked_spi_master(args, devices, collector_port):
    masters = [serial for serial, role in devices.items() if role == "mcu1"]
    if len(masters) != 1 or masters[0] == args._serial:
        raise OtaError("MCU2 isolated entry needs a separately calibrated MCU1")
    master = copy(args)
    master._serial = masters[0]
    port = find_port(args.dev_dir, master._serial)
    if not port or identify(port)[:3] != ("gateway", "mcu1", master._serial):
        raise OtaError("MCU1 management identity does not match the manifest")
    parked = False
    try:
        enter_gateway_ota(port, "mcu1")
        wait_for_dfu(master)
        parked = True
        dev = gp.Device(str(collector_port), timeout=2.0)
        try:
            first = gp.decode_status(dev.request("GET_STATUS"))
            time.sleep(0.5)  # MCU2 expires the SPI peer after 250 ms
            second = gp.decode_status(dev.request("GET_STATUS"))
        finally:
            dev.close()
        if second["peer_seen"] or first["spi_ok"] != second["spi_ok"]:
            raise OtaError("MCU2 still sees SPI traffic; refused MCU2 OTA entry")
        print(f"MCU1 {master._serial} parked in ROM; MCU2 reports SPI idle")
        yield
    finally:
        if not parked:
            port = find_port(args.dev_dir, master._serial)
            try:
                running = port and identify(port)[:3] == ("gateway", "mcu1", master._serial)
            except OSError:  # CDC can disappear between discovery and the identity read.
                running = False
            if not running:
                wait_for_dfu(master)
                parked = True
        if parked:
            run_dfu(master, "-s", "0x08000000:leave", allow_leave_rc=True)
        port = find_port(args.dev_dir, master._serial, timeout=10.0)
        if not port or identify(port)[:3] != ("gateway", "mcu1", master._serial):
            raise OtaError("MCU1 application did not return after isolated MCU2 entry")
        print(f"MCU1 {master._serial} returned to its original application")


def cmd_flash(args):
    data = Path(args.bin).read_bytes()
    image_kind = check_bin(data, args.role)
    manifest = load_manifest(args.manifest)
    serials = [s for s, r in manifest.get("devices", {}).items() if r == args.role]
    if len(serials) != 1:
        raise OtaError(f"{args.role.upper()} is not calibrated in {args.manifest}; run calibrate first")
    serial = args._serial = serials[0]

    port = Path(args.port) if args.port else find_port(args.dev_dir, serial)
    if port is None or not port.exists():
        raise OtaError(f"no management port for {serial} under {args.dev_dir}")
    port_serial = serial_from_port(port)
    if port_serial and port_serial != serial:
        raise OtaError(f"refusing: {port} belongs to {port_serial}, manifest binds {args.role.upper()} to {serial}")
    kind, fw_role, fw_serial, reply = identify(port)
    if kind == "gateway" and fw_serial != serial:
        raise OtaError(f"refusing: {port} runs SN={fw_serial}, expected SN={serial}")
    if kind == "gateway" and fw_role != args.role:
        if not args.allow_role_change:
            raise OtaError(f"refusing: {port} runs {fw_role.upper()} SN={fw_serial}, expected {args.role.upper()} "
                           f"SN={serial} (pass --allow-role-change to migrate this board)")
        print(f"role change: {serial} runs {fw_role.upper()} firmware, flashing the {args.role.upper()} image")

    backup = Path(args.backup_dir) if args.backup_dir else \
        Path(__file__).resolve().parent / "backups" / f"{serial}-{time.strftime('%Y%m%d-%H%M%S')}"
    backup.mkdir(parents=True, exist_ok=False)  # fresh directory: dfu-util -U never overwrites
    print(f"{serial} ({args.role.upper()}, {kind}) -> {image_kind} image {len(data)} bytes; backup in {backup}")

    isolation = nullcontext()
    if args.park_mcu1:
        if args.role != "mcu2" or kind != "gateway" or fw_role != "mcu2":
            raise OtaError("--park-mcu1 requires an identified MCU2 gateway target")
        isolation = parked_spi_master(args, manifest["devices"], port)
    with isolation:
        flash_target(args, port, serial, kind, fw_role, image_kind, data, backup)


def flash_target(args, port, serial, kind, fw_role, image_kind, data, backup):
    if kind == "gateway":
        enter_gateway_ota(port, fw_role)
        print("OTA ACK (binary ENTER_OTA OK); waiting for ROM DFU")
    else:
        fd = gp.open_port(str(port))
        try:
            ack = gp.exchange(fd, b"AT+OTA\r\n", b"OTA\r\n")
        finally:
            os.close(fd)
        print(f"OTA ACK {ack!r}; waiting for ROM DFU")
    wait_for_dfu(args)

    before_path = backup / "before.bin"
    run_dfu(args, "-s", f"0x08000000:{FLASH_SIZE}", "-U", str(before_path))
    before = before_path.read_bytes()
    if len(before) != FLASH_SIZE:
        raise OtaError(f"backup is {len(before)} bytes, expected {FLASH_SIZE}; nothing was written")

    pages = (len(data) + PAGE - 1) // PAGE
    expected = bytearray(before)
    expected[:len(data)] = data
    if pages * PAGE > APP_MAX or expected[APP_MAX:] != before[APP_MAX:]:
        raise OtaError("internal: overlay would touch 0x0801A000 or above")
    (backup / "expected.bin").write_bytes(expected)
    (backup / "pages.bin").write_bytes(expected[:pages * PAGE])
    print(f"programming {pages} pages (0x08000000..0x{0x08000000 + pages * PAGE - 1:08X})")
    run_dfu(args, "-s", "0x08000000", "-D", str(backup / "pages.bin"))

    after_path = backup / "after.bin"
    run_dfu(args, "-s", f"0x08000000:{FLASH_SIZE}", "-U", str(after_path))
    after = after_path.read_bytes()
    if len(after) != FLASH_SIZE:
        raise OtaError(f"readback is {len(after)} bytes; device left in DFU, backup in {before_path}")
    if after != bytes(expected):
        bad = next(i for i in range(FLASH_SIZE) if after[i] != expected[i])
        raise OtaError(f"readback mismatch at 0x{0x08000000 + bad:08X}; device left in DFU, backup in {before_path}")
    factory_before = hashlib.sha256(before[FACTORY_OFFSET:]).hexdigest()
    factory_after = hashlib.sha256(after[FACTORY_OFFSET:]).hexdigest()
    if factory_before != factory_after:
        raise OtaError("factory area >= 0x0801C000 changed")
    print(f"readback OK (256 KiB byte-for-byte); factory SHA-256 {factory_after}")

    run_dfu(args, "-s", "0x08000000:leave", allow_leave_rc=True)
    new_port = find_port(args.dev_dir, serial, timeout=10.0)
    if new_port is None:
        raise OtaError(f"{serial}: management port did not return within 10 s")
    kind, fw_role, fw_serial, reply = identify(new_port)
    if image_kind == "gateway" and (kind != "gateway" or fw_role != args.role or fw_serial != serial):
        raise OtaError(f"post-flash check failed: {reply!r}")
    if image_kind == "v83" and kind != "v83":
        raise OtaError(f"post-flash check failed (expected V83): {reply!r}")
    print(f"{serial} restarted: {reply.strip().decode(errors='replace')}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--manifest", default=str(DEFAULT_MANIFEST))
    ap.add_argument("--dev-dir", default=os.environ.get("SANPO_GW_DEV_DIR", "/dev"))
    ap.add_argument("--dfu-util", default=os.environ.get("DFU_UTIL", "dfu-util"))
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("calibrate")
    c.add_argument("--port", required=True)
    c.add_argument("--role", required=True, choices=["mcu1", "mcu2"])
    c.add_argument("--serial")
    c.add_argument("--allow-role-change", action="store_true",
                   help="explicitly move this board (and the role binding) to a different MCU role")
    f = sub.add_parser("flash")
    f.add_argument("--role", required=True, choices=["mcu1", "mcu2"])
    f.add_argument("--bin", required=True)
    f.add_argument("--port")
    f.add_argument("--park-mcu1", action="store_true", help="keep the SPI master in ROM while updating gateway MCU2")
    f.add_argument("--backup-dir")
    f.add_argument("--allow-role-change", action="store_true",
                   help="allow flashing a board whose running gateway firmware reports the other role")
    args = ap.parse_args(argv)
    (cmd_calibrate if args.cmd == "calibrate" else cmd_flash)(args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
