#!/usr/bin/env python3
"""SANPO SPINE gateway Mac USB CLI: identity, status, cfg-write, cfg-read, capture, telemetry, blackbox, faults.

Phase 3: status reports reverse-path counters (rev_forwarded / rev_remapped / rev_drops / rev_rejected) and
car_tx_ports (car ports currently in normal, TX-capable mode); cfg-write accepts "reverse_tx_enabled".

MCU1 (gateway, CAN3 + CAN4=C3) = 2077308F4D4D, MCU2 (collector, CAN1 + CAN2) = 206C387F4B4B.
Examples:
  sanpo_gw_cli.py --port /dev/cu.usbmodem2077308F4D4D1 identity
  sanpo_gw_cli.py --serial 2077308F4D4D status
  sanpo_gw_cli.py --serial 2077308F4D4D cfg-write gateway/host/hw4_modely_2024_config.json
  sanpo_gw_cli.py --serial 2077308F4D4D capture --duration 10 --ports 1,2,3,4 --out run1
  sanpo_gw_cli.py --serial 2077308F4D4D capture --duration 30 --trigger-id 0x123 --pre-ms 2000 --post-ms 3000 --out ev
  sanpo_gw_cli.py --serial 2077308F4D4D telemetry
  sanpo_gw_cli.py --serial 2077308F4D4D blackbox --freeze --out bb1
  sanpo_gw_cli.py --serial 2077308F4D4D faults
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
    verdict = gp.validate_config(gp.decode_config(image))  # local mirror; firmware runs the authoritative validator
    if verdict != "OK":
        raise SystemExit(f"cfg-write: config rejected locally by the static validator: {verdict}")
    if gp.decode_config(image)["reverse_tx_enabled"]:
        print("cfg-write: reverse_tx_enabled = true -> car ports become TX-capable in BIDIR_ACTIVE "
              "(reverse-rule exits only)", file=sys.stderr)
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


def cmd_telemetry(dev, args):
    pages, start = [], 0
    while True:
        body = dev.request("GET_TELEMETRY", bytes([start]))
        pages.append(body)
        start += body[3]
        if body[0] != 0 or body[3] == 0 or start >= body[1]:
            break
    entries = gp.decode_telemetry(pages)
    print(f"{'bus':<14} {'id':<6} dlc {'data':<17} {'rx':>8} {'age_ms':>8}")
    for e in entries:
        age = "-" if e["age_ms"] is None else e["age_ms"]
        print(f"{e['logical_bus']:<14} {e['can_id']:<6} {e['dlc']:>3} {e['data']:<17} {e['rx_count']:>8} {age:>8}")
    return entries


def cmd_blackbox(dev, args):
    for op in ("freeze", "resume", "clear"):
        if getattr(args, op):
            state = gp.decode_blackbox_state(dev.request("BLACKBOX_CTRL", bytes([gp.BB_OPS[op]])))
            break
    else:
        state = gp.decode_blackbox_page(dev.request("BLACKBOX_READ", struct.pack("<H", 0xFFFF)))[0]
    print(json.dumps(state))
    if not args.out:
        return state
    if not state["frozen"]:
        print("warning: blackbox is live (not frozen); readout may shift while reading", file=sys.stderr)
    records, start = [], 0
    while True:
        st, off, recs = gp.decode_blackbox_page(dev.request("BLACKBOX_READ", struct.pack("<H", start)))
        if off != start or not recs:
            break
        records += recs
        start += len(recs)
    frames = unwrap(records)
    with open(f"{args.out}.jsonl", "w") as fh:
        for f in frames:
            fh.write(json.dumps({k: f.get(k, False) for k in ("t", "ts_us", "port", "id", "ext", "rtr", "tx", "dlc", "data")}) + "\n")
    write_asc(f"{args.out}.asc", frames, datetime.datetime.now())
    print(f"blackbox: {len(frames)} frames -> {args.out}.jsonl, {args.out}.asc")
    return frames


def cmd_can1_errors(dev, args):
    body = dev.request("GET_CAN1_ERRORS")
    if len(body) < 2 or body[0] or body[1] > 3 or len(body) != 2 + 19 * body[1].bit_count():
        raise ValueError("invalid GET_CAN1_ERRORS response")
    records = {}
    offset = 2
    for i, name in enumerate(("first_error_passive", "first_bus_off")):
        if body[1] & (1 << i):
            ms, psr, ecr, pending, *ids = struct.unpack_from("<IIIB3H", body, offset)
            records[name] = {"uptime_ms": ms, "PSR": hex(psr), "ECR": hex(ecr),
                             "LEC": psr & 7, "TEC": ecr & 255, "REC": (ecr >> 8) & 127,
                             "pending_slots": {str(j): hex(v) for j, v in enumerate(ids) if pending & (1 << j)}}
            offset += 19
    print(json.dumps(records, indent=2))
    return records


def cmd_faults(dev, args):
    rep = gp.decode_faults(dev.request("GET_FAULTS"))
    print(json.dumps(rep, indent=2))
    return rep


def cmd_t2can(dev, args):
    status = gp.decode_t2can(dev.request("GET_T2CAN"))
    print(json.dumps(status, indent=2))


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
        direction = "Tx" if f.get("tx") else "Rx"
        lines.append(f"{f['t'] - t0:11.6f} {f['port']}  {cid:<15} {direction}   {kind} {f['dlc']:X} {data}".rstrip())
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
            fh.write(json.dumps({k: f.get(k, False) for k in ("t", "ts_us", "port", "id", "ext", "rtr", "tx", "dlc", "data")}) + "\n")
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
    w.add_argument("config", help="Config v4 JSON (see hw4_modely_2024_config.json) or a raw 984-byte .bin image")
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
    sub.add_parser("telemetry", help="R1-R4 latest frame of each key forward ID (MCU1)")
    b = sub.add_parser("blackbox", help="R5 narrow-ID blackbox (MCU1)")
    g = b.add_mutually_exclusive_group()
    g.add_argument("--freeze", action="store_true")
    g.add_argument("--resume", action="store_true")
    g.add_argument("--clear", action="store_true")
    b.add_argument("--out", help="output prefix for .jsonl and .asc readout")
    sub.add_parser("can1-errors", help="CAN1 first passive and bus-off snapshots since boot (MCU2)")
    sub.add_parser("faults", help="R6 fault / bus-off snapshots from Flash A/B (MCU1)")
    sub.add_parser("t2can", help="read-only T2CAN observations (MCU1)")
    args = ap.parse_args(argv)
    dev = gp.Device(resolve_port(args), timeout=args.timeout)
    try:
        {"identity": cmd_identity, "status": cmd_status, "cfg-write": cmd_cfg_write, "cfg-read": cmd_cfg_read,
         "capture": cmd_capture, "telemetry": cmd_telemetry, "blackbox": cmd_blackbox,
         "can1-errors": cmd_can1_errors, "faults": cmd_faults, "t2can": cmd_t2can}[args.cmd](dev, args)
    finally:
        dev.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
