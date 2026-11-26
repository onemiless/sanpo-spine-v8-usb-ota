"""Host-side mirror of gateway/protocol (USB frames, Config v3 image, status, CAN records).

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
CMD = {"GET_IDENTITY": 0x01, "GET_STATUS": 0x02, "SET_CAPTURE": 0x03, "CFG_BEGIN": 0x10, "CFG_WRITE_CHUNK": 0x11,
       "CFG_COMMIT": 0x12, "CFG_ABORT": 0x13, "CFG_READ_CHUNK": 0x14, "ENTER_OTA": 0x20}
EVT_CAN_FRAME, RSP_ERROR, RSP_FLAG = 0x40, 0x7F, 0x80
STATUS_NAMES = ["OK", "BAD_LEN", "BAD_CRC", "UNKNOWN_CMD", "BAD_MAGIC", "WRONG_ROLE", "NOT_SUPPORTED", "BUSY",
                "NO_SESSION", "CFG_INVALID", "FLASH_ERROR", "NO_CONFIG", "BAD_OFFSET", "BOOTLOADER_INVALID"]
CFG_ERRORS = ["OK", "LEN", "MAGIC", "VERSION", "COUNT", "CRC", "RESERVED", "RULE_DIR", "RULE_BUS", "RULE_ID",
              "RULE_DLC", "FWD_CONFLICT", "REV_MULTI_EXIT", "LOOP", "FP_BUS", "FP_ID", "FP_DLC", "FP_CONFLICT",
              "PORT_MAP"]
MODES = {0: "SAFE_UNCONFIGURED", 1: "SAFE_LISTEN", 2: "ACTIVE"}
LINE_STATES = {0: "UNCONFIGURED", 1: "PENDING", 2: "IDENTIFIED", 3: "AMBIGUOUS", 4: "INCOMPLETE", 5: "MISMATCH"}
BUSES = {"CAN1": 1, "CAN2": 2, "CAN3": 3, "CAN4": 4, "LOGICAL_BUS_1": 0x11, "LOGICAL_BUS_2": 0x12, "LOGICAL_BUS_3": 0x13}
BUS_NAMES = {v: k for k, v in BUSES.items()}
CFG_MAGIC, CFG_VERSION, CFG_IMAGE_SIZE, MAX_RULES, MAX_FPS = 0x33435747, 3, 984, 96, 48
OFF_MAP, OFF_RULES, OFF_FPS, OFF_CRC = 16, 20, 20 + 96 * 8, 20 + 96 * 8 + 48 * 4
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
    ext, rtr = bool(raw_id & 0x80000000), bool(raw_id & 0x40000000)
    return {"ts_us": ts, "port": port, "id": raw_id & (0x1FFFFFFF if ext else 0x7FF), "ext": ext, "rtr": rtr,
            "dlc": dlc, "data": bytes(rec[10:10 + min(dlc, 8)]).hex()}


def encode_record(frame):
    raw_id = frame["id"] | (0x80000000 if frame.get("ext") else 0) | (0x40000000 if frame.get("rtr") else 0)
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
    """Convert the human JSON config into the canonical Config v3 dict."""
    rules = [{"dir": {"forward": 1, "reverse": 2}[r["dir"]], "src": _bus(r["src"]), "dst": _bus(r["dst"]),
              "dlc": _int(r.get("dlc", 0)), "can_id": _int(r["can_id"])} for r in doc.get("rules", [])]
    fps = [{"logical_bus": _bus(f["logical_bus"]), "dlc": _int(f["dlc"]), "can_id": _int(f["can_id"])}
           for f in doc.get("fingerprints", [])]
    port_map = [0, 0, 0]
    for bus, port in doc.get("expected_port_map", {}).items():
        port_map[_bus(bus) - 0x11] = _bus(port)
    return {"revision": _int(doc.get("revision", 0)), "rules": rules, "fingerprints": fps,
            "expected_port_map": port_map}


def encode_config(cfg):
    if len(cfg["rules"]) > MAX_RULES or len(cfg["fingerprints"]) > MAX_FPS:
        raise ValueError("too many rules or fingerprints")
    img = bytearray(CFG_IMAGE_SIZE)
    struct.pack_into("<IHBBIHH", img, 0, CFG_MAGIC, CFG_VERSION, len(cfg["rules"]), len(cfg["fingerprints"]),
                     cfg["revision"], 0, 0)
    img[OFF_MAP:OFF_MAP + 3] = bytes(cfg["expected_port_map"])
    for i, r in enumerate(cfg["rules"]):
        struct.pack_into("<BBBBHH", img, OFF_RULES + 8 * i, r["dir"], r["src"], r["dst"], r["dlc"], r["can_id"], 0)
    for i, f in enumerate(cfg["fingerprints"]):
        struct.pack_into("<BBH", img, OFF_FPS + 4 * i, f["logical_bus"], f["dlc"], f["can_id"])
    struct.pack_into("<I", img, OFF_CRC, crc32(img[:OFF_CRC]))
    return bytes(img)


def decode_config(img):
    if len(img) != CFG_IMAGE_SIZE:
        raise ValueError(f"config image must be {CFG_IMAGE_SIZE} bytes")
    magic, version, nrules, nfps, revision = struct.unpack_from("<IHBBI", img)
    if magic != CFG_MAGIC or version != CFG_VERSION or crc32(img[:OFF_CRC]) != struct.unpack_from("<I", img, OFF_CRC)[0]:
        raise ValueError("not a valid Config v3 image (magic/version/CRC)")
    rules = []
    for i in range(nrules):
        d, s, t, dlc, cid, _ = struct.unpack_from("<BBBBHH", img, OFF_RULES + 8 * i)
        rules.append({"dir": d, "src": s, "dst": t, "dlc": dlc, "can_id": cid})
    fps = []
    for i in range(nfps):
        b, dlc, cid = struct.unpack_from("<BBH", img, OFF_FPS + 4 * i)
        fps.append({"logical_bus": b, "dlc": dlc, "can_id": cid})
    return {"revision": revision, "rules": rules, "fingerprints": fps,
            "expected_port_map": list(img[OFF_MAP:OFF_MAP + 3]), "hash": struct.unpack_from("<I", img, OFF_CRC)[0]}


def format_config(cfg):
    lines = [f"Config v3 revision {cfg['revision']}  hash 0x{cfg.get('hash', crc32(encode_config(cfg)[:OFF_CRC])):08X}",
             "Expected port map: " + ", ".join(
                 f"LOGICAL_BUS_{i + 1}->{BUS_NAMES.get(p, 'unset') if p else 'unset'}"
                 for i, p in enumerate(cfg["expected_port_map"])),
             f"Fingerprints ({len(cfg['fingerprints'])}):"]
    lines += [f"  {BUS_NAMES.get(f['logical_bus'], hex(f['logical_bus'])):<14} id 0x{f['can_id']:03X}  dlc {f['dlc']}"
              for f in cfg["fingerprints"]]
    lines.append(f"Routing table ({len(cfg['rules'])} rules; Phase 1 = listen-only, nothing is transmitted):")
    lines.append("  #   dir      src            -> dst            id     dlc")
    for i, r in enumerate(cfg["rules"]):
        lines.append(f"  {i:<3} {'forward' if r['dir'] == 1 else 'reverse':<8} "
                     f"{BUS_NAMES.get(r['src'], hex(r['src'])):<14} -> {BUS_NAMES.get(r['dst'], hex(r['dst'])):<14} "
                     f"0x{r['can_id']:03X}  {r['dlc'] if r['dlc'] else 'any'}")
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
    if len(p) != 59:
        raise ValueError(f"status payload is {len(p)} bytes, expected 59")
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
            "capture_ports": [f"CAN{i}" for i in range(1, 5) if p[50] & (1 << i)], "tx_frames": tx, "hw_lost": lost}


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
