#!/usr/bin/env python3
"""SANPO SPINE gateway Mac USB CLI: identity, status, cfg-write, cfg-read, capture.

Examples:
  sanpo_gw_cli.py --port /dev/cu.usbmodem206C387F4B4B1 identity
  sanpo_gw_cli.py --serial 206C387F4B4B status
  sanpo_gw_cli.py --serial 206C387F4B4B cfg-write gateway/host/example_config.json
  sanpo_gw_cli.py --serial 206C387F4B4B capture --duration 10 --ports 1,2,3,4 --out run1
  sanpo_gw_cli.py --serial 206C387F4B4B capture --duration 30 --trigger-id 0x123 --pre-ms 2000 --post-ms 3000 --out ev
"""
import argparse
import datetime
import json
import os
from pathlib import Path
import struct
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gw_proto as gp  # noqa: E402


def resolve_port(args):
    if args.port:
        return args.port
    if not args.serial or not gp.SERIAL_RE.match(args.serial):
        raise SystemExit("Give --port or a 12-hex-char --serial")
    path = Path(args.dev_dir) / f"cu.usbmodem{args.serial}1"
    if not path.exists():
        raise SystemExit(f"{path} not found (gateway firmware exposes a single CDC port)")
    return str(path)


def cmd_identity(dev, args):
    info = gp.decode_identity(dev.request("GET_IDENTITY"))
    print(json.dumps(info, indent=2))
    return info


def cmd_status(dev, args):
    st = gp.decode_status(dev.request("GET_STATUS"))
    print(json.dumps(st, indent=2))
    return st


def read_config(dev):
    image = bytearray()
    total = gp.CFG_IMAGE_SIZE
    while len(image) < total:
        body = dev.request("CFG_READ_CHUNK", struct.pack("<HB", len(image), 0))
        if body[0] != 0:
            raise SystemExit(f"cfg-read failed: {gp.status_name(body[0])}")
        offset, total = struct.unpack_from("<HH", body, 1)
        if offset != len(image):
            raise SystemExit("cfg-read: unexpected offset")
        image.extend(body[5:])
    return bytes(image)


def cmd_cfg_read(dev, args):
    image = read_config(dev)
    cfg = gp.decode_config(image)
    if args.out:
        Path(args.out).write_bytes(image)
    print(gp.format_config(cfg))
    return image


def cmd_cfg_write(dev, args):
    src = Path(args.config)
    image = src.read_bytes() if src.suffix == ".bin" else gp.encode_config(gp.config_from_json(json.loads(src.read_text())))
    gp.decode_config(image)  # local sanity (firmware runs the authoritative static validator)
    if dev.request("CFG_BEGIN", struct.pack("<H", len(image)))[0] != 0:
        raise SystemExit("CFG_BEGIN rejected")
    for off in range(0, len(image), gp.CFG_CHUNK):
        st = dev.request("CFG_WRITE_CHUNK", struct.pack("<H", off) + image[off:off + gp.CFG_CHUNK])[0]
        if st != 0:
            dev.request("CFG_ABORT")
            raise SystemExit(f"CFG_WRITE_CHUNK @{off} failed: {gp.status_name(st)}")
    body = dev.request("CFG_COMMIT")
    if body[0] != 0:
        detail = gp.CFG_ERRORS[body[1]] if body[1] < len(gp.CFG_ERRORS) else body[1]
        raise SystemExit(f"CFG_COMMIT failed: {gp.status_name(body[0])} (validator: {detail})")
    hash_dev = struct.unpack_from("<I", body, 2)[0]
    readback = read_config(dev)
    if readback != image:
        raise SystemExit("cfg-write: read-back differs from the written image")
    if hash_dev != gp.decode_config(readback)["hash"]:
        raise SystemExit("cfg-write: device config_hash mismatch")
    print(f"cfg-write OK: {len(image)} bytes committed, read back byte-for-byte, config_hash 0x{hash_dev:08X}")
    print(gp.format_config(gp.decode_config(readback)))
    return hash_dev


def unwrap(frames):
    """Unwrap the 32-bit µs device clock into a continuous timeline (handles out-of-order late frames across wrap)."""
    ref, out = None, []
    for f in frames:
        ts = f["ts_us"] & 0xFFFFFFFF
        if ref is None:
            tu = ref = ts
        else:
            delta = ((ts - (ref & 0xFFFFFFFF) + 0x80000000) & 0xFFFFFFFF) - 0x80000000
            tu = ref + delta
            if tu > ref:
                ref = tu
        out.append(dict(f, tu=tu, t=tu / 1e6))
    return out


def slice_event(frames, trigger_id, trigger_port, pre_us, post_us):
    for f in frames:
        if f["id"] == trigger_id and (trigger_port is None or f["port"] == trigger_port):
            t0 = f["tu"]  # integer µs: exact window edges
            return [g for g in frames if t0 - pre_us <= g["tu"] <= t0 + post_us], f["t"]
    return None, None


def write_asc(path, frames, start):
    t0 = frames[0]["t"] if frames else 0.0
    stamp = start.strftime("%a %b %d %I:%M:%S.000 %p %Y").replace("AM", "am").replace("PM", "pm")
    lines = [f"date {stamp}", "base hex  timestamps absolute", "internal events logged", "// version 9.0.0",
             f"Begin Triggerblock {stamp}", "   0.000000 Start of measurement"]
    for f in frames:
        cid = f"{f['id']:X}x" if f["ext"] else f"{f['id']:X}"
        data = " ".join(f["data"][i:i + 2].upper() for i in range(0, len(f["data"]), 2))
        kind = "r" if f["rtr"] else "d"
        lines.append(f"{f['t'] - t0:11.6f} {f['port']}  {cid:<15} Rx   {kind} {f['dlc']:X} {data}".rstrip())
    lines.append("End TriggerBlock")
    Path(path).write_text("\n".join(lines) + "\n")


def cmd_capture(dev, args):
    mask = 0
    for p in args.ports.split(","):
        mask |= 1 << int(p)
    body = dev.request("SET_CAPTURE", bytes([1, mask]))
    if body[0] != 0:
        raise SystemExit("SET_CAPTURE rejected")
    start = datetime.datetime.now()
    trigger = int(args.trigger_id, 0) if args.trigger_id else None
    deadline = time.monotonic() + args.duration
    records, post_deadline = [], None
    try:
        while time.monotonic() < deadline and (post_deadline is None or time.monotonic() < post_deadline):
            dev.poll_events(0.05)
            for ev in dev.events:
                for i in range(ev[0]):
                    rec = gp.decode_record(ev[1 + i * gp.RECORD_SIZE:1 + (i + 1) * gp.RECORD_SIZE])
                    records.append(rec)
                    if trigger is not None and post_deadline is None and rec["id"] == trigger and \
                            (args.trigger_port is None or rec["port"] == args.trigger_port):
                        post_deadline = time.monotonic() + args.post_ms / 1000.0 + 0.2
            dev.events.clear()
    finally:
        dev.request("SET_CAPTURE", bytes([0, 0]))
        for ev in dev.events:  # frames that arrived while stopping
            records += [gp.decode_record(ev[1 + i * gp.RECORD_SIZE:1 + (i + 1) * gp.RECORD_SIZE]) for i in range(ev[0])]
    frames = unwrap(records)
    if trigger is not None:
        sliced, t0 = slice_event(frames, trigger, args.trigger_port, args.pre_ms * 1000, args.post_ms * 1000)
        if sliced is None:
            print(f"warning: trigger id 0x{trigger:X} not seen; writing the full capture", file=sys.stderr)
        else:
            frames = sliced
            print(f"event: id 0x{trigger:X} at t={t0:.6f}s, kept PRE {args.pre_ms} ms / POST {args.post_ms} ms")
    with open(f"{args.out}.jsonl", "w") as fh:
        for f in frames:
            fh.write(json.dumps({k: f[k] for k in ("t", "ts_us", "port", "id", "ext", "rtr", "dlc", "data")}) + "\n")
    write_asc(f"{args.out}.asc", frames, start)
    print(f"captured {len(frames)} frames -> {args.out}.jsonl, {args.out}.asc")
    return frames


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--serial")
    ap.add_argument("--dev-dir", default=os.environ.get("SANPO_GW_DEV_DIR", "/dev"))
    ap.add_argument("--timeout", type=float, default=2.0)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("identity")
    sub.add_parser("status")
    w = sub.add_parser("cfg-write")
    w.add_argument("config", help="Config JSON (see example_config.json) or a raw 984-byte .bin image")
    r = sub.add_parser("cfg-read")
    r.add_argument("--out")
    c = sub.add_parser("capture")
    c.add_argument("--duration", type=float, default=10.0)
    c.add_argument("--ports", default="1,2,3,4", help="comma separated CAN port numbers 1..4")
    c.add_argument("--out", required=True, help="output prefix for .jsonl and .asc")
    c.add_argument("--trigger-id")
    c.add_argument("--trigger-port", type=int)
    c.add_argument("--pre-ms", type=int, default=1000)
    c.add_argument("--post-ms", type=int, default=1000)
    args = ap.parse_args(argv)
    dev = gp.Device(resolve_port(args), timeout=args.timeout)
    try:
        {"identity": cmd_identity, "status": cmd_status, "cfg-write": cmd_cfg_write, "cfg-read": cmd_cfg_read,
         "capture": cmd_capture}[args.cmd](dev, args)
    finally:
        dev.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
