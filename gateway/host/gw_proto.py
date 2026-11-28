"""Host-side mirror of gateway/protocol (USB frames, Config v4 image, status, diagnostics, CAN records).

Pure standard library so it runs on a stock macOS python3.
"""
import binascii
import os
import re
import select
import struct
import termios
import time
import tty

SOF = b"\xAA\x55"
CMD = {"GET_IDENTITY": 0x01, "GET_STATUS": 0x02, "SET_CAPTURE": 0x03, "GET_TELEMETRY": 0x04, "BLACKBOX_CTRL": 0x05,
       "BLACKBOX_READ": 0x06, "GET_FAULTS": 0x07, "GET_T2CAN": 0x08, "T2CAN_THERMAL": 0x09, "GET_CAN1_ERRORS": 0x0A, "FEATURE_SETTINGS": 0x0C, "CFG_BEGIN": 0x10, "CFG_WRITE_CHUNK": 0x11,
       "CFG_COMMIT": 0x12, "CFG_ABORT": 0x13, "CFG_READ_CHUNK": 0x14, "ENTER_OTA": 0x20}
EVT_CAN_FRAME, RSP_ERROR, RSP_FLAG = 0x40, 0x7F, 0x80
STATUS_NAMES = ["OK", "BAD_LEN", "BAD_CRC", "UNKNOWN_CMD", "BAD_MAGIC", "WRONG_ROLE", "NOT_SUPPORTED", "BUSY",
                "NO_SESSION", "CFG_INVALID", "FLASH_ERROR", "NO_CONFIG", "BAD_OFFSET", "BOOTLOADER_INVALID"]
CFG_ERRORS = ["OK", "LEN", "MAGIC", "VERSION", "COUNT", "CRC", "RESERVED", "RULE_DIR", "RULE_BUS", "RULE_ID",
              "RULE_DLC", "FWD_CONFLICT", "REV_MULTI_EXIT", "LOOP", "FP_BUS", "FP_ID", "FP_DLC", "FP_CONFLICT",
              "PORT_MAP", "REMAP_ID", "FWD_OUT_COLLISION"]
MODES = {0: "SAFE_UNCONFIGURED", 1: "SAFE_LISTEN", 2: "FORWARD_ACTIVE", 3: "BIDIR_ACTIVE"}
FAULT_REASONS = {0: "NONE", 1: "BUS_OFF", 2: "LINE_AMBIGUOUS", 3: "LINE_MISMATCH", 0x10: "MANUAL"}
BB_OPS = {"freeze": 1, "resume": 2, "clear": 3}
LINE_STATES = {0: "UNCONFIGURED", 1: "PENDING", 2: "IDENTIFIED", 3: "AMBIGUOUS", 4: "INCOMPLETE", 5: "MISMATCH", 6: "CAN1_ISOLATED"}
# CAN1..CAN3 = car-side ports (TX only as Phase 3 reverse exits), CAN4 = fixed C3 bus1 (alias "C3").
BUSES = {"CAN1": 1, "CAN2": 2, "CAN3": 3, "CAN4": 4, "LOGICAL_BUS_1": 0x11, "LOGICAL_BUS_2": 0x12, "LOGICAL_BUS_3": 0x13}
BUS_NAMES = {v: k for k, v in BUSES.items()}
BUSES.update({"C3": 4, "NONE": 0})
CAR_PORTS, C3_PORT, LOGICAL_BUSES = (1, 2, 3), 4, (0x11, 0x12, 0x13)
CFG_MAGIC, CFG_VERSION, CFG_IMAGE_SIZE, MAX_RULES, MAX_FPS = 0x34435747, 4, 984, 96, 48
OFF_MAP, OFF_RULES, OFF_FPS, OFF_CRC = 16, 20, 20 + 96 * 8, 20 + 96 * 8 + 48 * 4
CFG_FLAG_ENABLE_REVERSE_TX = 0x0001
CFG_FLAG_BENCH_CAN4 = 0x0002
STATUS_SIZE = 88
OTA_MAGIC = b"\xA5\x5A"
ROLES = {"mcu1": 1, "mcu2": 2}
CFG_CHUNK = 256
RECORD_SIZE = 18


def crc16(data, crc=0xFFFF):
    return binascii.crc_hqx(bytes(data), crc)


def crc32(data):
    return binascii.crc32(bytes(data)) & 0xFFFFFFFF


def encode_frame(msg_type, seq, payload=b""):
    body = struct.pack("<BBH", msg_type, seq & 0xFF, len(payload)) + bytes(payload)
    return SOF + body + struct.pack("<H", crc16(body))


class FrameParser:
    """Streaming parser for device -> host binary frames (text lines are returned separately)."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf.extend(data)
        out = []
        while True:
            i = self.buf.find(SOF)
            if i < 0:
                del self.buf[:-1]
                return out
            if i:
                out.append(("text", bytes(self.buf[:i])))
                del self.buf[:i]
            if len(self.buf) < 6:
                return out
            msg_type, seq, length = struct.unpack_from("<BBH", self.buf, 2)
            if length > 480:
                del self.buf[:2]
                continue
            if len(self.buf) < 8 + length:
                return out
            body = bytes(self.buf[2:6 + length])
            (crc,) = struct.unpack_from("<H", self.buf, 6 + length)
            del self.buf[:8 + length]
            if crc16(body) == crc:
                out.append(("frame", (msg_type, seq, body[4:])))


def decode_record(rec):
    ts, raw_id, port, dlc = struct.unpack_from("<IIBB", rec)
    ext, rtr, tx = bool(raw_id & 0x80000000), bool(raw_id & 0x40000000), bool(raw_id & 0x20000000)
    return {"ts_us": ts, "port": port, "id": raw_id & (0x1FFFFFFF if ext else 0x7FF), "ext": ext, "rtr": rtr,
            "tx": tx, "dlc": dlc, "data": bytes(rec[10:10 + min(dlc, 8)]).hex()}


def encode_record(frame):
    raw_id = frame["id"] | (0x80000000 if frame.get("ext") else 0) | (0x40000000 if frame.get("rtr") else 0) | \
        (0x20000000 if frame.get("tx") else 0)
    data = bytes.fromhex(frame.get("data", "")).ljust(8, b"\0")
    return struct.pack("<IIBB", frame["ts_us"], raw_id, frame["port"], frame["dlc"]) + data


# ------------------------------------------------------------------------------------------- config

def _bus(value):
    if isinstance(value, int):
        return value
    if value not in BUSES:
        raise ValueError(f"unknown bus {value!r}; use one of {sorted(BUSES)}")
    return BUSES[value]


def _int(value):
    return int(value, 0) if isinstance(value, str) else int(value)


def config_from_json(doc):
    """Convert the human JSON config into the canonical Config v4 dict."""
    rules = [{"dir": {"forward": 1, "reverse": 2}[r["dir"]], "src": _bus(r["src"]), "dst": _bus(r["dst"]),
              "dlc": _int(r.get("dlc", 0)), "can_id": _int(r["can_id"]), "remap_id": _int(r.get("remap_id", 0))}
             for r in doc.get("rules", [])]
    fps = [{"logical_bus": _bus(f["logical_bus"]), "dlc": _int(f["dlc"]), "can_id": _int(f["can_id"])}
           for f in doc.get("fingerprints", [])]
    epm = doc.get("expected_port_map", {})
    if isinstance(epm, list):  # ["NONE", "CAN2", "NONE"]: index = logical bus 1..3
        if len(epm) != 3:
            raise ValueError("expected_port_map list must have 3 entries")
        port_map = [_bus(p) for p in epm]
    else:  # {"LOGICAL_BUS_1": "CAN2"}
        port_map = [0, 0, 0]
        for bus, port in epm.items():
            port_map[_bus(bus) - 0x11] = _bus(port)
    rev_tx = doc.get("reverse_tx_enabled", False)
    if not isinstance(rev_tx, bool):
        raise ValueError("reverse_tx_enabled must be true or false")
    bench = doc.get("bench_can4", False)
    if not isinstance(bench, bool):
        raise ValueError("bench_can4 must be true or false")
    flags = int(rev_tx) | (CFG_FLAG_BENCH_CAN4 if bench else 0)
    return {"revision": _int(doc.get("revision", 0)), "flags": flags,
            "rules": rules, "fingerprints": fps, "expected_port_map": port_map}


def c3_id(rule):
    return rule.get("remap_id", 0) or rule["can_id"]


def validate_config(cfg):
    """Mirror of GwConfig_Validate(): returns the CFG_ERRORS name ("OK" when valid)."""
    rules, fps = cfg["rules"], cfg["fingerprints"]
    if len(rules) > MAX_RULES or len(fps) > MAX_FPS:
        return "COUNT"
    if cfg.get("flags", 0) not in (0, CFG_FLAG_ENABLE_REVERSE_TX, CFG_FLAG_BENCH_CAN4):
        return "RESERVED"
    for i, r in enumerate(rules):
        if r["dir"] == 1:
            if r["src"] not in LOGICAL_BUSES or r["dst"] != C3_PORT:
                return "RULE_BUS"
            if not 0 <= r["dlc"] <= 8:
                return "RULE_DLC"
        elif r["dir"] == 2:
            if r["src"] != C3_PORT or r["dst"] not in LOGICAL_BUSES:
                return "RULE_BUS"
            if not 1 <= r["dlc"] <= 8:
                return "RULE_DLC"
            if r["can_id"] == 0:
                return "RULE_ID"
        else:
            return "RULE_DIR"
        if not 0 <= r["can_id"] <= 0x7FF:
            return "RULE_ID"
        if not 0 <= r.get("remap_id", 0) <= 0x7FF:
            return "REMAP_ID"
        for o in rules[:i]:
            same_c3 = c3_id(o) == c3_id(r)
            if r["dir"] == 1 and o["dir"] == 1:
                if o["src"] == r["src"] and o["can_id"] == r["can_id"] and (0 in (o["dlc"], r["dlc"]) or o["dlc"] == r["dlc"]):
                    return "FWD_CONFLICT"
                if same_c3:
                    return "FWD_OUT_COLLISION"
            elif r["dir"] == 2 and o["dir"] == 2:
                if same_c3:
                    return "REV_MULTI_EXIT"
            elif same_c3:
                # only a same-bus bidirectional pair (same car bus + car ID) may share a C3 ID
                f, v = (r, o) if r["dir"] == 1 else (o, r)
                if f["src"] != v["dst"] or f["can_id"] != v["can_id"]:
                    return "LOOP"
    for i, f in enumerate(fps):
        if f["logical_bus"] not in LOGICAL_BUSES:
            return "FP_BUS"
        if not 0 <= f["can_id"] <= 0x7FF:
            return "FP_ID"
        if not 1 <= f["dlc"] <= 8:
            return "FP_DLC"
        if any(o["can_id"] == f["can_id"] for o in fps[:i]):
            return "FP_CONFLICT"
    pm = cfg["expected_port_map"]
    for i, p in enumerate(pm):
        if p and (p not in CAR_PORTS or p in pm[:i]):
            return "PORT_MAP"
    return "OK"


def encode_config(cfg):
    if len(cfg["rules"]) > MAX_RULES or len(cfg["fingerprints"]) > MAX_FPS:
        raise ValueError("too many rules or fingerprints")
    img = bytearray(CFG_IMAGE_SIZE)
    struct.pack_into("<IHBBIHH", img, 0, CFG_MAGIC, CFG_VERSION, len(cfg["rules"]), len(cfg["fingerprints"]),
                     cfg["revision"], cfg.get("flags", 0), 0)
    img[OFF_MAP:OFF_MAP + 3] = bytes(cfg["expected_port_map"])
    for i, r in enumerate(cfg["rules"]):
        struct.pack_into("<BBBBHH", img, OFF_RULES + 8 * i, r["dir"], r["src"], r["dst"], r["dlc"], r["can_id"],
                         r.get("remap_id", 0))
    for i, f in enumerate(cfg["fingerprints"]):
        struct.pack_into("<BBH", img, OFF_FPS + 4 * i, f["logical_bus"], f["dlc"], f["can_id"])
    struct.pack_into("<I", img, OFF_CRC, crc32(img[:OFF_CRC]))
    return bytes(img)


def decode_config(img):
    if len(img) != CFG_IMAGE_SIZE:
        raise ValueError(f"config image must be {CFG_IMAGE_SIZE} bytes")
    magic, version, nrules, nfps, revision, flags = struct.unpack_from("<IHBBIH", img)
    if magic != CFG_MAGIC or version != CFG_VERSION or crc32(img[:OFF_CRC]) != struct.unpack_from("<I", img, OFF_CRC)[0]:
        raise ValueError("not a valid Config v4 image (magic/version/CRC)")
    rules = []
    for i in range(nrules):
        d, s, t, dlc, cid, remap = struct.unpack_from("<BBBBHH", img, OFF_RULES + 8 * i)
        rules.append({"dir": d, "src": s, "dst": t, "dlc": dlc, "can_id": cid, "remap_id": remap})
    fps = []
    for i in range(nfps):
        b, dlc, cid = struct.unpack_from("<BBH", img, OFF_FPS + 4 * i)
        fps.append({"logical_bus": b, "dlc": dlc, "can_id": cid})
    return {"revision": revision, "flags": flags, "bench_can4": bool(flags & CFG_FLAG_BENCH_CAN4), "reverse_tx_enabled": bool(flags & CFG_FLAG_ENABLE_REVERSE_TX),
            "rules": rules, "fingerprints": fps, "expected_port_map": list(img[OFF_MAP:OFF_MAP + 3]),
            "hash": struct.unpack_from("<I", img, OFF_CRC)[0]}


def _port_name(p):
    return "C3" if p == C3_PORT else BUS_NAMES.get(p, hex(p))


def format_config(cfg):
    lines = [f"Config v4 revision {cfg['revision']}  hash 0x{cfg.get('hash', crc32(encode_config(cfg)[:OFF_CRC])):08X}",
             "Expected port map: " + ", ".join(
                 f"LOGICAL_BUS_{i + 1}->{BUS_NAMES.get(p, 'unset') if p else 'unset'}"
                 for i, p in enumerate(cfg["expected_port_map"])),
             "Reverse TX: " + ("ENABLED (Phase 3 BIDIR_ACTIVE: C3 -> one car exit per C3 ID, <= 100 Hz/rule, "
                               "<= 100 ms age)" if cfg.get("flags", 0) & CFG_FLAG_ENABLE_REVERSE_TX
                               else "disabled (forward only)"),
             f"Fingerprints ({len(cfg['fingerprints'])}):"]
    lines += [f"  {BUS_NAMES.get(f['logical_bus'], hex(f['logical_bus'])):<14} id 0x{f['can_id']:03X}  dlc {f['dlc']}"
              for f in cfg["fingerprints"]]
    lines.append(f"Routing table ({len(cfg['rules'])} rules; forward car -> C3 (CAN4), "
                 "reverse C3 -> car only when reverse TX is enabled):")
    lines.append("  #   dir      src            -> dst            car id -> C3 id      dlc")
    for i, r in enumerate(cfg["rules"]):
        car, c3 = f"0x{r['can_id']:03X}", f"C3:0x{c3_id(r):03X}"
        route = f"{car} -> {c3}" if r["dir"] == 1 else f"{c3} -> {car}"
        lines.append(f"  {i:<3} {'forward' if r['dir'] == 1 else 'reverse':<8} "
                     f"{_port_name(r['src']):<14} -> {_port_name(r['dst']):<14} {route:<20} "
                     f"{r['dlc'] if r['dlc'] else 'any'}")
    return "\n".join(lines)


# ------------------------------------------------------------------------------------------- status

def decode_identity(p):
    role, major, minor, patch, phase, mode = p[:6]
    plen = p[23]
    return {"role": f"MCU{role}", "version": f"{major}.{minor}.{patch}", "phase": phase,
            "mode": MODES.get(mode, mode), "serial": p[6:18].decode("ascii", "replace"),
            "config_hash": f"0x{struct.unpack_from('<I', p, 18)[0]:08X}", "reset_flags": f"0x{p[22]:02X}",
            "product": p[24:24 + plen].decode("ascii", "replace")}


def decode_status(p):
    if len(p) < 59:
        raise ValueError(f"status payload is {len(p)} bytes, expected {STATUS_SIZE} (71 Phase 2, 59 Phase 1)")
    (cfg_hash, epoch, uptime) = struct.unpack_from("<III", p, 6)
    rx = struct.unpack_from("<4I", p, 18)
    drops, = struct.unpack_from("<I", p, 34)
    spi_ok, spi_err = struct.unpack_from("<II", p, 40)
    tx, lost = struct.unpack_from("<II", p, 51)
    return {"role": f"MCU{p[0]}", "mode": MODES.get(p[1], p[1]), "line_state": LINE_STATES.get(p[2], p[2]),
            "port_of_bus": {f"LOGICAL_BUS_{i + 1}": BUS_NAMES.get(v, "-") if v else "-" for i, v in enumerate(p[3:6])},
            "config_hash": f"0x{cfg_hash:08X}", "map_epoch": epoch, "uptime_ms": uptime,
            "rx_frames": {f"CAN{i + 1}": n for i, n in enumerate(rx)}, "drops": drops,
            "bus_off": [f"CAN{i}" for i in range(1, 5) if p[38] & (1 << i)],
            "error_passive": [f"CAN{i}" for i in range(1, 5) if p[39] & (1 << i)],
            "spi_ok": spi_ok, "spi_err": spi_err, "peer_seen": bool(p[48]), "peer_cfg_synced": bool(p[49]),
            "capture_ports": [f"CAN{i}" for i in range(1, 5) if p[50] & (1 << i)], "tx_frames": tx, "hw_lost": lost,
            **(dict(zip(("forwarded", "remapped", "tx_drops"), struct.unpack_from("<3I", p, 59))) if len(p) >= 71 else {}),
            **(dict(zip(("rev_forwarded", "rev_remapped", "rev_drops", "rev_rejected"), struct.unpack_from("<4I", p, 71)),
                    car_tx_ports=[f"CAN{i}" for i in range(1, 4) if p[87] & (1 << i)]) if len(p) >= STATUS_SIZE else {}),
            **({"restore": dict(zip(
                ("rx", "blocked", "unchanged", "required", "queued", "expired", "full",
                 "hw_submit", "hw_done", "lat_last_us", "lat_max_us",
                 "spi_unconfirmed", "abort_requested", "hw_cancelled", "abort_unknown"),
                struct.unpack_from("<15I" if len(p) >= 148 else "<11I" if len(p) >= 132 else "<9I", p, 88)))} if len(p) >= 124 else {})}


def decode_t2can(p):
    if p == b"\x06":
        return {"supported": False, "available": False, "signals": {}}
    names = ("behavior", "visualization", "das_config", "gps_motion", "pack_average")
    if len(p) != 3 + 8 * len(names) or p[:2] != b"\x00\x01" or p[2] > 1:
        raise ValueError("invalid GET_T2CAN response")
    signals = {}
    for i, name in enumerate(names):
        age, raw, detail = struct.unpack_from("<HIH", p, 3 + i * 8)
        signals[name] = None if age == 0xFFFF or not p[2] else dict(age_ms=age, raw=raw, detail=detail)
    return {"supported": True, "available": bool(p[2]), "signals": signals}


def decode_telemetry(pages):
    """GET_TELEMETRY response bodies -> list of entries (age_ms relative to the device clock)."""
    out = []
    for p in pages:
        if p[0] != 0:
            raise ValueError(f"telemetry: {status_name(p[0])}")
        now, = struct.unpack_from("<I", p, 4)
        for i in range(p[3]):
            bus, dlc, cid = struct.unpack_from("<BBH", p, 8 + 20 * i)
            data = p[12 + 20 * i:20 + 20 * i]
            seen, count = struct.unpack_from("<II", p, 20 + 20 * i)
            out.append({"logical_bus": BUS_NAMES.get(bus, hex(bus)), "can_id": f"0x{cid:03X}", "dlc": dlc,
                        "data": bytes(data[:dlc]).hex(), "rx_count": count,
                        "age_ms": (now - seen) & 0xFFFFFFFF if count else None})
    return out


def decode_blackbox_state(p):
    if p[0] != 0:
        raise ValueError(f"blackbox: {status_name(p[0])}")
    return {"frozen": bool(p[1]), "reason": FAULT_REASONS.get(p[2], p[2]), "count": struct.unpack_from("<H", p, 3)[0]}


def decode_blackbox_page(p):
    st = decode_blackbox_state(p)
    start, n = struct.unpack_from("<HB", p, 5)
    return st, start, [decode_record(p[8 + i * RECORD_SIZE:8 + (i + 1) * RECORD_SIZE]) for i in range(n)]


FAULT_RECORD_SIZE = 184


def decode_fault_record(r):
    magic, gen, reason, line, bo, ep, up, epoch, spi_err, drops, lost, n = struct.unpack_from("<IIBBBBIIIIIB", r)
    if magic != 0x31465747 or crc32(r[:FAULT_RECORD_SIZE - 4]) != struct.unpack_from("<I", r, FAULT_RECORD_SIZE - 4)[0]:
        return None
    return {"generation": gen, "reason": FAULT_REASONS.get(reason, reason), "line_state": LINE_STATES.get(line, line),
            "bus_off": [f"CAN{i}" for i in range(1, 5) if bo & (1 << i)],
            "error_passive": [f"CAN{i}" for i in range(1, 5) if ep & (1 << i)], "uptime_ms": up, "map_epoch": epoch,
            "spi_err": spi_err, "drops": drops, "hw_lost": lost,
            "frames": [decode_record(r[36 + i * RECORD_SIZE:36 + (i + 1) * RECORD_SIZE]) for i in range(min(n, 8))]}


def decode_faults(p):
    if p[0] != 0:
        raise ValueError(f"faults: {status_name(p[0])}")
    recs = [decode_fault_record(p[4 + i * FAULT_RECORD_SIZE:4 + (i + 1) * FAULT_RECORD_SIZE]) for i in range(p[1])]
    return {"valid_slots": p[1], "suppressed_writes": struct.unpack_from("<H", p, 2)[0],
            "snapshots": [r for r in recs if r]}


# ------------------------------------------------------------------------------------------- serial

SERIAL_RE = re.compile(r"^[0-9A-F]{12}$")
GW_VER_RE = re.compile(rb"SANPO-GW (MCU[12]) V(\d+\.\d+\.\d+) PHASE(\d) SN=([0-9A-F]{12})")


def open_port(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
    except termios.error:
        pass
    return fd


def exchange(fd, command, expected, timeout=2.0):
    """Send a text command and wait until any of `expected` appears (same contract as V83 usb_ota.py)."""
    expected = expected if isinstance(expected, (list, tuple)) else [expected]
    os.write(fd, command)
    data = bytearray()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        ready, _, _ = select.select([fd], [], [], 0.05)
        if ready:
            try:
                data.extend(os.read(fd, 512))
            except BlockingIOError:
                continue
        if any(e in data for e in expected):
            if data.endswith(b"\n"):
                return bytes(data)
            deadline = min(deadline, time.monotonic() + 0.2)  # tolerate a reply without newline
    if any(e in data for e in expected):
        return bytes(data)
    raise RuntimeError(f"Expected {expected!r}, received {bytes(data)!r}")


class Device:
    """Binary command channel with CAN_FRAME events buffered on the side."""

    def __init__(self, path, timeout=2.0):
        self.fd = open_port(path)
        self.timeout = timeout
        self.parser = FrameParser()
        self.seq = 0
        self.events = []

    def close(self):
        os.close(self.fd)

    def _pump(self, wait):
        ready, _, _ = select.select([self.fd], [], [], wait)
        if not ready:
            return []
        try:
            data = os.read(self.fd, 4096)
        except (BlockingIOError, OSError):
            return []
        return self.parser.feed(data)

    def poll_events(self, wait=0.05):
        for kind, item in self._pump(wait):
            if kind == "frame" and item[0] == EVT_CAN_FRAME:
                self.events.append(item[2])

    def request(self, name, payload=b""):
        self.seq = (self.seq + 1) & 0xFF
        cmd = CMD[name]
        os.write(self.fd, encode_frame(cmd, self.seq, payload))
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            items = self._pump(0.05)
            for i, (kind, item) in enumerate(items):
                if kind != "frame":
                    continue
                msg_type, seq, body = item
                if msg_type == EVT_CAN_FRAME:
                    self.events.append(body)
                elif seq == self.seq and msg_type in (cmd | RSP_FLAG, RSP_ERROR):
                    # keep CAN_FRAME events that arrived in the same read after the response
                    self.events += [it[2] for k, it in items[i + 1:] if k == "frame" and it[0] == EVT_CAN_FRAME]
                    if msg_type == RSP_ERROR:
                        raise RuntimeError(f"{name}: device error {status_name(body[0])}")
                    return body
        raise TimeoutError(f"{name}: no response")


def status_name(code):
    return STATUS_NAMES[code] if code < len(STATUS_NAMES) else f"0x{code:02X}"
