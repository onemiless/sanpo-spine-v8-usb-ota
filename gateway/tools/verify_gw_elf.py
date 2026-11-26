#!/usr/bin/env python3
"""Verify the built gateway ELF/BIN pair for MCU1 and MCU2 (no third-party dependencies)."""
from pathlib import Path
import re
import struct
import sys

GW = Path(__file__).resolve().parents[1]
BUILD = GW / "build"
FLASH_BASE, APP_END = 0x08000000, 0x0801A000
RAM_BASE, RAM_END = 0x20000000, 0x20024000
SHT_NOBITS, SHT_SYMTAB, SHF_ALLOC, PT_LOAD = 8, 2, 2, 1
FORBIDDEN_SYMBOLS = re.compile(r"(?i)(gw331|candidate|legacy_?rev|reverse_?fixed|wifi|s3xy|\bble_|_ble_|nag_|_nag|dms_|"
                               r"isa_|speed_?limit|ulc_|autopilot|freertos|xtaskcreate|vtaskstartscheduler|"
                               r"oskernel|init_loop|loop_function|cdc_recv_fs|usbd_composite)")
FORBIDDEN_LITERAL = re.compile(r"(?i)\b0x(221|3c2|3e9|679|331)u?l?\b|GW331")
APPS = {"mcu1_gateway": "MCU1", "mcu2_collector": "MCU2"}


class Elf32:
    def __init__(self, path):
        self.data = Path(path).read_bytes()
        if self.data[:6] != b"\x7fELF\x01\x01":
            raise ValueError(f"{path}: expected ELF32 little endian")
        h = struct.unpack_from("<16sHHIIIIIHHHHHH", self.data)
        self.entry, phoff, shoff, phentsize, phnum, shentsize, shnum, shstrndx = h[4], h[5], h[6], h[9], h[10], h[11], h[12], h[13]
        raw = [struct.unpack_from("<IIIIIIIIII", self.data, shoff + i * shentsize) for i in range(shnum)]
        names = raw[shstrndx]
        strtab = self.data[names[4]:names[4] + names[5]]
        self.sections = {}
        for s in raw:
            name = strtab[s[0]:].split(b"\0", 1)[0].decode()
            self.sections[name] = {"type": s[1], "flags": s[2], "addr": s[3], "offset": s[4], "size": s[5]}
        self.segments = [struct.unpack_from("<IIIIIIII", self.data, phoff + i * phentsize) for i in range(phnum)]
        self.symbols = {}
        for s in raw:
            if s[1] != SHT_SYMTAB:
                continue
            link = raw[s[6]]
            sym_names = self.data[link[4]:link[4] + link[5]]
            for off in range(s[4], s[4] + s[5], s[9]):
                name_off, value, size, _info, _other, shndx = struct.unpack_from("<IIIBBH", self.data, off)
                name = sym_names[name_off:].split(b"\0", 1)[0].decode()
                if name:
                    self.symbols[name] = (value, size, shndx)

    def read(self, addr, size):
        for name, s in self.sections.items():
            if s["type"] != SHT_NOBITS and s["addr"] <= addr and addr + size <= s["addr"] + s["size"] and s["flags"] & SHF_ALLOC:
                start = s["offset"] + addr - s["addr"]
                return self.data[start:start + size]
        raise KeyError(hex(addr))


def thumb_bl_targets(elf, func, max_bytes=64):
    """Decode Thumb-2 BL instructions at the start of a function."""
    addr = elf.symbols[func][0] & ~1
    code = elf.read(addr, max_bytes)
    out, i = [], 0
    while i + 4 <= len(code):
        hi, lo = struct.unpack_from("<HH", code, i)
        if (hi & 0xF800) == 0xF000 and (lo & 0xD000) == 0xD000:
            s = (hi >> 10) & 1
            j1, j2 = (lo >> 13) & 1, (lo >> 11) & 1
            i1, i2 = 1 - (j1 ^ s), 1 - (j2 ^ s)
            off = (s << 24) | (i1 << 23) | (i2 << 22) | ((hi & 0x3FF) << 12) | ((lo & 0x7FF) << 1)
            if s:
                off -= 1 << 25
            out.append(addr + i + 4 + off)
            i += 4
        else:
            i += 2
    return out


def check_app(app, role, errors):
    def check(cond, msg):
        if not cond:
            errors.append(f"{app}: {msg}")
        return cond

    elf_path, bin_path = BUILD / app / f"{app}.elf", BUILD / app / f"{app}.bin"
    if not check(elf_path.exists() and bin_path.exists(), "missing .elf/.bin (run build_gw.py)"):
        return None
    elf, binary = Elf32(elf_path), bin_path.read_bytes()

    isr = elf.sections.get(".isr_vector")
    check(isr is not None and isr["addr"] == FLASH_BASE, ".isr_vector not at 0x08000000")
    sp, reset = struct.unpack_from("<II", binary)
    check(sp == RAM_END, f"initial SP {sp:#x} != _estack {RAM_END:#x}")
    check(reset & 1 and FLASH_BASE <= reset < APP_END, f"reset vector {reset:#x} outside application")
    check("Reset_Handler" in elf.symbols and (elf.symbols["Reset_Handler"][0] | 1) == reset, "reset vector != Reset_Handler")

    loads = [p for p in elf.segments if p[0] == PT_LOAD and p[4]]
    flash_end = max(p[3] + p[4] for p in loads if FLASH_BASE <= p[3] < APP_END + 0x26000)
    check(flash_end <= APP_END, f"flash end {flash_end:#x} exceeds {APP_END:#x}")
    check(len(binary) <= APP_END - FLASH_BASE, f".bin is {len(binary)} bytes > 106496")
    check(len(binary) == flash_end - FLASH_BASE, ".bin length does not match ELF load image")
    image = bytearray(b"\xff" * len(binary))
    for p in loads:
        if FLASH_BASE <= p[3] < APP_END:
            image[p[3] - FLASH_BASE:p[3] - FLASH_BASE + p[4]] = elf.data[p[1]:p[1] + p[4]]
    check(bytes(image) == binary, ".bin content differs from ELF load segments")

    ram_end = max((s["addr"] + s["size"] for s in elf.sections.values()
                   if s["flags"] & SHF_ALLOC and RAM_BASE <= s["addr"] < RAM_END), default=RAM_BASE)
    check(ram_end <= RAM_END, f"RAM use ends at {ram_end:#x} > 144 KiB")
    check(elf.symbols.get("_estack", (0,))[0] == RAM_END, "_estack != 0x20024000")

    noinit = elf.sections.get(".noinit.ota")
    check(noinit is not None and noinit["type"] == SHT_NOBITS and RAM_BASE <= noinit["addr"] < RAM_END and noinit["size"] >= 4,
          ".noinit.ota must be a NOLOAD (NOBITS) section in RAM")

    check("GwOta_OnReset" in elf.symbols, "GwOta_OnReset not linked")
    if "GwOta_OnReset" in elf.symbols and "SystemInit" in elf.symbols:
        bls = thumb_bl_targets(elf, "Reset_Handler")
        check(bls[:2] == [elf.symbols["GwOta_OnReset"][0] & ~1, elf.symbols["SystemInit"][0] & ~1],
              "Reset_Handler must call GwOta_OnReset before SystemInit")
    check(b"AT+OTA\r\n" in binary, "AT+OTA\\r\\n not linked")
    check(b"AT+VER\r\n" in binary, "AT+VER\\r\\n not linked")

    other = "MCU2" if role == "MCU1" else "MCU1"
    check(f"GW_ROLE={role}".encode() in binary and f"SANPO SPINE GW {role}".encode() in binary, f"{role} role marker missing")
    check(f"GW_ROLE={other}".encode() not in binary and f"SANPO SPINE GW {other}".encode() not in binary,
          f"{other} role marker present in {role} image")

    bad = sorted(n for n in elf.symbols if FORBIDDEN_SYMBOLS.search(n))
    check(not bad, f"forbidden symbols linked: {bad}")
    check(b"GW331" not in binary and b"gw331" not in binary, "GW331 string present")
    # Phase 3: both MCUs may link exactly the TX FIFO queue call (MCU1: CAN4 forward + CAN3 reverse, MCU2:
    # CAN1/CAN2 reverse); dedicated TX buffers are never used. Car ports reach normal mode only through the
    # least-privilege switch GwCan_SetCarTxMode, behind GwTxGate_Allowed.
    tx = sorted(n for n in elf.symbols if n.startswith("HAL_FDCAN_AddMessageToTx") or n == "HAL_FDCAN_EnableTxBufferRequest"
                or n.startswith("HAL_FDCAN_AddMessageToTxBuffer"))
    check(tx == ["HAL_FDCAN_AddMessageToTxFifoQ"], f"{role} must link only HAL_FDCAN_AddMessageToTxFifoQ, got {tx}")
    for sym in ("GwCan_SetCarTxMode", "GwTxGate_Allowed"):
        check(sym in elf.symbols, f"{sym} not linked")
    check(("GwRouter_MatchReverse" if role == "MCU1" else "GwRouter_VerifyCarTx") in elf.symbols,
          "reverse path safety check not linked")
    check("GwT2can_Wants" in elf.symbols, "passive observation filter not linked")
    for sym in ("GwT2can_Observe", "GwT2can_Encode"):
        check((sym in elf.symbols) == (role == "MCU1"), f"{sym} belongs on MCU1 only")
    return {"flash": len(binary), "ram": ram_end - RAM_BASE}


def check_sources(errors):
    for path in sorted(GW.rglob("*")):
        if path.suffix not in {".c", ".h", ".s"} or "build" in path.parts:
            continue
        for lineno, line in enumerate(path.read_text(errors="replace").splitlines(), 1):
            # Only the passive decoder's named RX ID may use this previously forbidden literal.
            if path == GW / "protocol/gw_t2can.h" and line == "#define GW_T2CAN_DAS_CONFIG_ID 0x331U":
                continue
            if FORBIDDEN_LITERAL.search(line):
                errors.append(f"{path.relative_to(GW)}:{lineno}: forbidden legacy/candidate literal: {line.strip()}")


def main():
    errors = []
    results = {app: check_app(app, role, errors) for app, role in APPS.items()}
    check_sources(errors)
    m1, m2 = (BUILD / "mcu1_gateway/mcu1_gateway.bin"), (BUILD / "mcu2_collector/mcu2_collector.bin")
    if m1.exists() and m2.exists() and m1.read_bytes() == m2.read_bytes():
        errors.append("MCU1 and MCU2 images are identical")
    for app, r in results.items():
        if r:
            print(f"{app}: flash {r['flash']} B ({r['flash'] / 1024:.1f} KiB / 104 KiB), RAM {r['ram']} B "
                  f"({r['ram'] / 1024:.1f} KiB / 144 KiB)")
    if errors:
        print("\n".join("FAIL " + e for e in errors))
        return 1
    print("verify_gw_elf: all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
