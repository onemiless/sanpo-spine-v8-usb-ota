#!/usr/bin/env python3
"""SANPO Gateway Studio: local / LAN HTTP bridge for sanpo_gw_studio.html (pure Python 3 stdlib).

Serves the single-file UI and exposes the gateway's USB CDC binary protocol (gw_proto.py) as JSON APIs, so
browsers without Web Serial / WebUSB (macOS Safari, iPhone Safari over LAN) can configure and diagnose the gateway.
Only identity / status / config / capture / telemetry / blackbox / faults / T2CAN observations are exposed: never OTA, DFU or a shell.

  python3 gateway/host/sanpo_gw_studio.py            # http://127.0.0.1:8765 (this computer only)
  python3 gateway/host/sanpo_gw_studio.py --lan      # 0.0.0.0: phones on the same Wi-Fi (no authentication!)
"""
import argparse
import fnmatch
import json
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import platform
import socket
import struct
import sys
import threading
import time
from urllib.parse import urlparse
import webbrowser

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gw_proto as gp  # noqa: E402
import sanpo_gw_cli as cli  # noqa: E402

VERSION = "1.0.0"
HTML = HERE / "sanpo_gw_studio.html"
DEFAULT_CONFIG = HERE / "hw4_modely_2024_config.json"
PORT_PATTERNS = ("cu.usbmodem*", "ttyACM*", "ttyUSB*")
MAX_BODY = 64 * 1024
MAX_CAPTURE_S, MAX_RAW_FRAMES = 30.0, 5000
FRAME_KEYS = ("t", "ts_us", "port", "id", "ext", "rtr", "tx", "dlc", "data")


class ApiError(Exception):
    def __init__(self, status, error, detail=None):
        super().__init__(error)
        self.status, self.error, self.detail = status, error, detail


def summarize(frames, duration):
    """Bus scan table: one row per (port, ext, id) with count, Hz, DLC set and latest payload (same shape as JS)."""
    rows = {}
    for f in frames:
        r = rows.setdefault((f["port"], f["ext"], f["id"]),
                            {"port": f["port"], "id": f["id"], "ext": f["ext"], "count": 0, "dlcs": [], "last": ""})
        r["count"] += 1
        if f["dlc"] not in r["dlcs"]:
            r["dlcs"].append(f["dlc"])
        r["last"] = f["data"]
    d = duration if duration > 0 else 1.0
    for r in rows.values():
        r["dlcs"].sort()
        r["hz"] = round(r["count"] / d, 1)
    return [rows[k] for k in sorted(rows)]


class Session:
    """One serial session shared by all HTTP clients; every device exchange holds the lock."""

    def __init__(self, dev_dir):
        self.dev_dir = Path(dev_dir)
        self.lock = threading.Lock()
        self.dev, self.port = None, None

    def ports(self):
        try:
            names = os.listdir(self.dev_dir)
        except OSError:
            return []
        return sorted(n for n in names if any(fnmatch.fnmatch(n, p) for p in PORT_PATTERNS))

    def connect(self, port):
        name = Path(str(port)).name  # only names found in dev_dir: never an arbitrary path from the client
        if name not in self.ports():
            raise ApiError(400, "unknown port", f"{port!r} is not one of {self.ports()}")
        with self.lock:
            self._close()
            try:
                self.dev = gp.Device(str(self.dev_dir / name))
            except OSError as e:
                raise ApiError(502, "open failed", str(e))
            self.port = name
        return name

    def disconnect(self):
        with self.lock:
            self._close()

    def _close(self):
        if self.dev:
            try:
                self.dev.close()
            except OSError:
                pass
        self.dev, self.port = None, None

    def run(self, fn):
        with self.lock:
            if not self.dev:
                raise ApiError(409, "not connected", "POST /api/connect first")
            try:
                return fn(self.dev)
            except ApiError:
                raise
            except (RuntimeError, TimeoutError, OSError, ValueError, struct.error, IndexError) as e:
                raise ApiError(502, "device error", str(e))
            except SystemExit as e:  # sanpo_gw_cli helpers report device failures via SystemExit
                raise ApiError(502, "device error", str(e.code))


# ------------------------------------------------------------------------------------------- device operations

def op_read_config(dev):
    image = cli.read_config(dev)
    cfg = gp.decode_config(image)
    return {"image": image.hex(), "hash": f"0x{cfg['hash']:08X}", "config": cfg, "summary": gp.format_config(cfg)}


def parse_config_body(body):
    """{"image": "<984-byte hex>"} or a human JSON config (same format as hw4_modely_2024_config.json)."""
    try:
        image = bytes.fromhex(body["image"]) if "image" in body else gp.encode_config(gp.config_from_json(body))
        cfg = gp.decode_config(image)
    except (ValueError, KeyError, TypeError, struct.error) as e:
        raise ApiError(400, "invalid config", str(e))
    verdict = gp.validate_config(cfg)
    if verdict != "OK":
        raise ApiError(400, verdict, "rejected locally by the Phase 3 static validator; nothing was written")
    return image


def op_write_config(image):
    def run(dev):
        if dev.request("CFG_BEGIN", struct.pack("<H", len(image)))[0] != 0:
            raise ApiError(502, "CFG_BEGIN rejected")
        for off in range(0, len(image), gp.CFG_CHUNK):
            st = dev.request("CFG_WRITE_CHUNK", struct.pack("<H", off) + image[off:off + gp.CFG_CHUNK])[0]
            if st != 0:
                dev.request("CFG_ABORT")
                raise ApiError(502, "CFG_WRITE_CHUNK failed", f"@{off}: {gp.status_name(st)}")
        body = dev.request("CFG_COMMIT")
        if body[0] != 0:
            detail = gp.CFG_ERRORS[body[1]] if len(body) > 1 and body[1] < len(gp.CFG_ERRORS) else None
            raise ApiError(502, "CFG_COMMIT failed", f"{gp.status_name(body[0])} (validator: {detail})")
        hash_dev = struct.unpack_from("<I", body, 2)[0]
        readback = cli.read_config(dev)
        if readback != image:
            raise ApiError(502, "readback mismatch", "read-back differs from the written image")
        cfg = gp.decode_config(readback)
        if hash_dev != cfg["hash"]:
            raise ApiError(502, "config_hash mismatch", f"device 0x{hash_dev:08X} != image 0x{cfg['hash']:08X}")
        return {"ok": True, "verified": True, "bytes": len(image), "hash": f"0x{hash_dev:08X}",
                "reverse_tx_enabled": cfg["reverse_tx_enabled"], "summary": gp.format_config(cfg)}
    return run


def op_telemetry(dev):
    pages, start = [], 0
    while True:
        body = dev.request("GET_TELEMETRY", bytes([start]))
        pages.append(body)
        start += body[3]
        if body[0] != 0 or body[3] == 0 or start >= body[1]:
            break
    return {"entries": gp.decode_telemetry(pages)}


def op_blackbox(op):
    def run(dev):
        if op != "read":
            return {"state": gp.decode_blackbox_state(dev.request("BLACKBOX_CTRL", bytes([gp.BB_OPS[op]])))}
        state = gp.decode_blackbox_page(dev.request("BLACKBOX_READ", struct.pack("<H", 0xFFFF)))[0]
        records, start = [], 0
        while True:
            _, off, recs = gp.decode_blackbox_page(dev.request("BLACKBOX_READ", struct.pack("<H", start)))
            if off != start or not recs:
                break
            records += recs
            start += len(recs)
        return {"state": state, "frames": [{k: f.get(k, False) for k in FRAME_KEYS} for f in cli.unwrap(records)]}
    return run


def op_capture(duration, ports):
    def decode(events):
        out = [gp.decode_record(ev[1 + i * gp.RECORD_SIZE:1 + (i + 1) * gp.RECORD_SIZE])
               for ev in events for i in range(ev[0]) if 1 + (i + 1) * gp.RECORD_SIZE <= len(ev)]
        events.clear()
        return out

    def run(dev):
        mask = 0
        for p in ports:
            mask |= 1 << p
        dev.events.clear()
        t0 = time.monotonic()
        if dev.request("SET_CAPTURE", bytes([1, mask]))[0] != 0:
            raise ApiError(502, "SET_CAPTURE rejected")
        records = []
        try:
            while time.monotonic() - t0 < duration:
                dev.poll_events(0.05)
                records += decode(dev.events)
        finally:
            elapsed = time.monotonic() - t0
            dev.request("SET_CAPTURE", bytes([0, 0]))
            records += decode(dev.events)  # frames that arrived while stopping
        frames = cli.unwrap(records)
        return {"duration": round(elapsed, 3), "ports": ports, "total": len(frames), "truncated": len(frames) > MAX_RAW_FRAMES,
                "summary": summarize(frames, elapsed),
                "frames": [{k: f.get(k, False) for k in FRAME_KEYS} for f in frames[:MAX_RAW_FRAMES]]}
    return run


# ------------------------------------------------------------------------------------------- HTTP

class Handler(BaseHTTPRequestHandler):
    server_version = f"SanpoGwStudio/{VERSION}"

    def log_message(self, fmt, *args):  # quiet: errors are returned to the browser
        pass

    def send(self, status, body, ctype="application/json; charset=utf-8"):
        data = body if isinstance(body, bytes) else json.dumps(body, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")
        self.end_headers()
        self.wfile.write(data)

    def host_ok(self):
        # DNS-rebinding guard: a loopback-only bridge answers only to loopback Host names.
        if not self.server.loopback_only:
            return True
        host = urlparse("//" + (self.headers.get("Host") or "")).hostname
        return host in ("127.0.0.1", "localhost", "::1")

    def dispatch(self, routes, body=None):
        if not self.host_ok():
            return self.send(403, {"error": "forbidden host"})
        path = urlparse(self.path).path
        fn = routes.get(path)
        if not fn:
            return self.send(404, {"error": "not found", "detail": path})
        try:
            result = fn(body) if body is not None else fn()
        except ApiError as e:
            return self.send(e.status, {"error": e.error, **({"detail": e.detail} if e.detail else {})})
        if isinstance(result, tuple):  # (bytes, content type)
            return self.send(200, *result)
        self.send(200, result)

    def do_GET(self):
        s = self.server.session
        page = lambda: (HTML.read_bytes(), "text/html; charset=utf-8")  # noqa: E731
        self.dispatch({
            "/": page, "/index.html": page,
            "/api/default-config": lambda: (DEFAULT_CONFIG.read_bytes(), "application/json; charset=utf-8"),
            "/api/info": lambda: {"service": "sanpo-gw-studio", "version": VERSION,
                                  "platform": f"{platform.system()} {platform.machine()}".strip(),
                                  "python": platform.python_version(), "dev_dir": str(s.dev_dir),
                                  "ports": [{"name": n, "path": str(s.dev_dir / n)} for n in s.ports()],
                                  "connected": s.port},
            "/api/ports": lambda: {"ports": [{"name": n, "path": str(s.dev_dir / n)} for n in s.ports()]},
            "/api/identity": lambda: s.run(lambda d: gp.decode_identity(d.request("GET_IDENTITY"))),
            "/api/status": lambda: s.run(lambda d: gp.decode_status(d.request("GET_STATUS"))),
            "/api/config": lambda: s.run(op_read_config),
            "/api/telemetry": lambda: s.run(op_telemetry),
            "/api/features": lambda: s.run(lambda d: {"payload": d.request("FEATURE_SETTINGS").hex()}),
            "/api/t2can/thermal": lambda: s.run(lambda d: {"payload": d.request("T2CAN_THERMAL").hex()}),
            "/api/t2can": lambda: s.run(lambda d: gp.decode_t2can(d.request("GET_T2CAN"))),
            "/api/faults": lambda: s.run(lambda d: gp.decode_faults(d.request("GET_FAULTS"))),
        })

    def do_POST(self):
        if not self.host_ok():
            return self.send(403, {"error": "forbidden host"})
        # CSRF guard: JSON content type forces a CORS preflight (never granted); a foreign Origin is refused outright.
        origin = self.headers.get("Origin")
        if origin and urlparse(origin).netloc != self.headers.get("Host"):
            return self.send(403, {"error": "cross-origin request refused"})
        if not (self.headers.get("Content-Type") or "").startswith("application/json"):
            return self.send(415, {"error": "Content-Type must be application/json"})
        try:
            n = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            n = -1
        if not 0 <= n <= MAX_BODY:
            return self.send(413, {"error": "body too large"})
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
            if not isinstance(body, dict):
                raise ValueError("JSON object expected")
        except ValueError as e:
            return self.send(400, {"error": "invalid JSON", "detail": str(e)})
        s = self.server.session
        self.dispatch({
            "/api/connect": lambda b: {"ok": True, "port": s.connect(b.get("port", ""))},
            "/api/disconnect": lambda b: (s.disconnect(), {"ok": True})[1],
            "/api/features": self.post_features,
            "/api/t2can/thermal": self.post_thermal,
            "/api/config": lambda b: s.run(op_write_config(parse_config_body(b))),
            "/api/blackbox": self.post_blackbox,
            "/api/capture": self.post_capture,
        }, body)

    def post_features(self, b):
        if set(b) != {"bit", "value"} or any(type(v) is not int for v in b.values()):
            raise ApiError(400, "expected integer bit and value")
        bit, value = b["bit"], b["value"]
        valid_bits = tuple(1 << i for i in range(15))
        if not ((bit == 0 and 20 <= value <= 50) or (bit == 0x6000 and value in (0, 1, 2, 3)) or
                (bit in valid_bits and value in (0, 1))):
            raise ApiError(400, "invalid feature setting")
        req = bytes([bit, value]) if bit <= 128 else struct.pack("<HB", bit, value)
        return self.server.session.run(lambda d: {"payload": d.request("FEATURE_SETTINGS", req).hex()})

    def post_thermal(self, b):
        if set(b) != {"enabled"} or type(b["enabled"]) is not bool:
            raise ApiError(400, "expected boolean enabled")
        return self.server.session.run(lambda d: {"payload": d.request("T2CAN_THERMAL", bytes([b["enabled"]])).hex()})

    def post_blackbox(self, b):
        op = b.get("op", "read")
        if op not in ("read", *gp.BB_OPS):
            raise ApiError(400, "invalid op", "use read | freeze | resume | clear")
        return self.server.session.run(op_blackbox(op))

    def post_capture(self, b):
        try:
            duration = float(b.get("duration", 3))
            ports = sorted({int(p) for p in b.get("ports", [1, 2, 3, 4])})
        except (TypeError, ValueError) as e:
            raise ApiError(400, "invalid capture request", str(e))
        if not 0 < duration <= MAX_CAPTURE_S or not ports or any(p not in (1, 2, 3, 4) for p in ports):
            raise ApiError(400, "invalid capture request", f"duration 0..{MAX_CAPTURE_S:g} s, ports subset of 1..4")
        return self.server.session.run(op_capture(duration, ports))


def make_server(host="127.0.0.1", port=8765, dev_dir="/dev"):
    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    server.session = Session(dev_dir)
    server.loopback_only = host in ("127.0.0.1", "localhost", "::1")
    return server


def lan_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))  # UDP connect sends nothing; it only picks the outgoing interface
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--lan", action="store_true", help="listen on 0.0.0.0 so phones on the same network can connect")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--dev-dir", default=os.environ.get("SANPO_GW_DEV_DIR", "/dev"))
    args = ap.parse_args(argv)
    host = "0.0.0.0" if args.lan else args.host
    server = make_server(host, args.port, args.dev_dir)
    port = server.server_address[1]
    local = f"http://127.0.0.1:{port}/"
    print(f"SANPO Gateway Studio bridge v{VERSION}: {local}")
    if host not in ("127.0.0.1", "localhost", "::1"):
        print(f"LAN: http://{lan_ip()}:{port}/  (open this on the phone; anyone on this network can reach it)")
    print(f"serial ports in {args.dev_dir}: {', '.join(server.session.ports()) or 'none yet'}  (Ctrl+C to stop)")
    if not args.no_browser:
        webbrowser.open(local)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        server.session.disconnect()
    return 0


if __name__ == "__main__":
    sys.exit(main())
