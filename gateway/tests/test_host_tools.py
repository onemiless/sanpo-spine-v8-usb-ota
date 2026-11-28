"""Host tool tests: PTY mock MCU1/MCU2 devices + mock dfu-util. Also builds/runs the native C suite."""
import json
import os
from pathlib import Path
import pty
import random
import select
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import tty
import unittest

GW = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(GW / "host"))
import gw_proto as gp  # noqa: E402

OTA = GW / "host/sanpo_gw_ota.py"
HW4 = GW / "host/hw4_modely_2024_config.json"
CLI = GW / "host/sanpo_gw_cli.py"
SN1, SN2 = "206C387F4B4B", "2077308F4D4D"
FLASH = 256 * 1024


class MockDevice(threading.Thread):
    """Gateway (or V83) firmware stand-in on a PTY master."""

    def __init__(self, role=1, serial=SN1, v83=False, state_dir=None, streamed=(), role_after_flash=None):
        super().__init__(daemon=True)
        self.role_after_flash = role_after_flash
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        self.path = os.ttyname(slave)
        os.close(slave)
        self.role, self.serial, self.v83, self.state_dir = role, serial, v83, state_dir
        self.streamed = list(streamed)
        self.image, self.session, self.readback_override = None, None, None
        self.bench = bytearray([0, 0, 40, 1, 0, 0, 0, 0])
        self.thermal = False
        self.t2can = bytes([0, 1, 1]) + struct.pack("<HIH", 25, 2, 0) + struct.pack("<HIH", 0xFFFF, 0, 0) * 4
        self.capture = False
        self.ota_requested = False
        self.stop = False
        self.start()

    def flashed(self):
        return bool(self.state_dir and (Path(self.state_dir) / "left").exists())

    def fw_is_v83(self):
        # After a mock DFU "leave", the board runs the newly flashed gateway image.
        return self.v83 and not self.flashed()

    def fw_role(self):
        return self.role_after_flash if self.role_after_flash and self.flashed() else self.role

    def send(self, data):
        os.write(self.master, data)

    def reply(self, cmd, seq, payload):
        self.send(gp.encode_frame(cmd | gp.RSP_FLAG, seq, payload))

    def handle(self, cmd, seq, p):
        if cmd == gp.CMD["GET_IDENTITY"]:
            prod = f"SANPO SPINE GW MCU{self.role}".encode()
            body = bytes([self.role, 1, 2, 0, 3, 1 if self.image else 0]) + self.serial.encode() + \
                struct.pack("<I", gp.decode_config(self.image)["hash"] if self.image else 0) + bytes([0, len(prod)]) + prod
            self.reply(cmd, seq, body)
        elif cmd == gp.CMD["GET_STATUS"]:
            st = bytearray(88)
            st[0], st[1], st[2] = self.role, 2 if self.image else 0, 2 if self.image else 0
            st[3:6] = bytes([3, 1, 2])
            struct.pack_into("<4I", st, 18, 10, 20, 30, 40)
            struct.pack_into("<I", st, 51, 7)
            struct.pack_into("<3I", st, 59, 9, 4, 1)
            struct.pack_into("<4I", st, 71, 5, 2, 3, 6)
            st[87] = 0x04 if self.role == 2 else 0x0C
            self.reply(cmd, seq, bytes(st))
        elif cmd in (gp.CMD["GET_TELEMETRY"], gp.CMD["BLACKBOX_CTRL"], gp.CMD["BLACKBOX_READ"], gp.CMD["GET_FAULTS"]):
            if self.role != 1:
                return self.reply(cmd, seq, bytes([6]))
            self.reply(cmd, seq, self.diag(cmd, p))
        elif cmd == gp.CMD["GET_CAN1_ERRORS"]:
            record = struct.pack("<IIIB3H", 1234, 0xA3, 0x0280, 5, 0x331, 0, 0x3FD)
            self.reply(cmd, seq, b"\0\2" + record if self.role == 2 else bytes([6]))
        elif cmd == gp.CMD["FEATURE_SETTINGS"]:
            if self.role != 1:
                return self.reply(cmd, seq, bytes([6]))
            if len(p) in (2, 3):
                mask = p[0] if len(p) == 2 else struct.unpack_from("<H", p)[0]
                val = p[-1]
                if mask == 0:
                    self.bench[2] = val
                else:
                    cur = self.bench[1] | (self.bench[7] << 8)
                    cur = (cur | mask) if val else (cur & ~mask)
                    self.bench[1], self.bench[7] = cur & 0xFF, (cur >> 8) & 0xFF
            self.reply(cmd, seq, bytes(self.bench))
        elif cmd == gp.CMD["T2CAN_THERMAL"]:
            if self.role != 1:
                return self.reply(cmd, seq, bytes([6]))
            if p:
                self.thermal = bool(p[0])
            self.reply(cmd, seq, bytes([0, 1, 1, self.thermal]) + struct.pack("<HIH", 0xffff, 0, 0) * 6)
        elif cmd == gp.CMD["GET_T2CAN"]:
            if self.t2can is None:
                self.send(gp.encode_frame(gp.RSP_ERROR, seq, bytes([3, cmd])))
            else:
                self.reply(cmd, seq, self.t2can if self.role == 1 else bytes([6]))
        elif cmd == gp.CMD["SET_CAPTURE"]:
            self.capture = bool(p[0])
            self.reply(cmd, seq, bytes([0, p[1] if p[0] else 0]))
            if self.capture:
                for i in range(0, len(self.streamed), 20):
                    chunk = self.streamed[i:i + 20]
                    self.send(gp.encode_frame(gp.EVT_CAN_FRAME, 0, bytes([len(chunk)]) +
                                              b"".join(gp.encode_record(f) for f in chunk)))
        elif cmd == gp.CMD["CFG_BEGIN"]:
            if self.role != 1:
                return self.reply(cmd, seq, bytes([6]))
            self.session = bytearray()
            self.reply(cmd, seq, bytes([0]))
        elif cmd == gp.CMD["CFG_WRITE_CHUNK"]:
            ok = self.session is not None and struct.unpack_from("<H", p)[0] == len(self.session)
            if ok:
                self.session += p[2:]
            self.reply(cmd, seq, bytes([0 if ok else 12]))
        elif cmd == gp.CMD["CFG_COMMIT"]:
            try:
                cfg = gp.decode_config(bytes(self.session))
                self.image = bytes(self.session)
                self.reply(cmd, seq, bytes([0, 0]) + struct.pack("<I", cfg["hash"]))
            except ValueError:
                self.reply(cmd, seq, bytes([9, 5, 0, 0, 0, 0]))
        elif cmd == gp.CMD["CFG_READ_CHUNK"]:
            if not self.image:
                return self.reply(cmd, seq, bytes([11]))
            off = struct.unpack_from("<H", p)[0]
            image = self.readback_override if self.readback_override is not None else self.image
            self.reply(cmd, seq, bytes([0]) + struct.pack("<HH", off, len(image)) + image[off:off + 256])
        elif cmd == gp.CMD["ENTER_OTA"]:
            if len(p) != 3:
                return self.reply(cmd, seq, bytes([2]))
            if p[0] != 0xA5 or p[1] != 0x5A:
                return self.reply(cmd, seq, bytes([3]))
            if p[2] != self.fw_role():
                return self.reply(cmd, seq, bytes([4]))
            self.ota_requested = True
            self.reply(cmd, seq, bytes([0]))

    bb_frames = [{"ts_us": 1000 * i, "port": 1 + i % 3, "id": 0x24A, "ext": False, "rtr": False, "dlc": 8,
                  "data": f"{i:02x}00000000000000"} for i in range(30)]
    bb_frozen = 0

    def diag(self, cmd, p):
        if cmd == gp.CMD["GET_TELEMETRY"]:
            entries = [(0x11, 8, 0x24A, bytes(range(8)), 4000, 12), (0x12, 1, 0x24A, b"\x05" + bytes(7), 4500, 3)]
            body = bytes([0, len(entries), 0, len(entries)]) + struct.pack("<I", 5000)
            return body + b"".join(struct.pack("<BBH", b, d, i) + data + struct.pack("<II", seen, n)
                                   for b, d, i, data, seen, n in entries)
        if cmd == gp.CMD["BLACKBOX_CTRL"]:
            self.bb_frozen = {1: 1, 2: 0, 3: 0}[p[0]]
            if p[0] == 3:
                self.bb_frames = []
            return bytes([0, self.bb_frozen, 0x10 if self.bb_frozen else 0]) + struct.pack("<H", len(self.bb_frames))
        if cmd == gp.CMD["BLACKBOX_READ"]:
            start = struct.unpack_from("<H", p)[0]
            recs = self.bb_frames[start:start + 24] if start < len(self.bb_frames) else []
            return bytes([0, self.bb_frozen, 0x10 if self.bb_frozen else 0]) + struct.pack("<HHB", len(self.bb_frames), start, len(recs)) + \
                b"".join(gp.encode_record(f) for f in recs)
        rec = bytearray(184)
        struct.pack_into("<IIBBBBIIIIIB", rec, 0, 0x31465747, 2, 1, 2, 0x08, 0, 61000, 3, 4, 5, 6, 1)
        rec[36:54] = gp.encode_record(self.bb_frames[0] if self.bb_frames else {"ts_us": 0, "port": 3, "id": 1, "dlc": 0})
        struct.pack_into("<I", rec, 180, gp.crc32(rec[:180]))
        return bytes([0, 1]) + struct.pack("<H", 2) + bytes(rec) + bytes(184)

    def run(self):
        buf, parser = bytearray(), gp.FrameParser()
        while not self.stop:
            try:
                ready, _, _ = select.select([self.master], [], [], 0.05)
                if not ready:
                    continue
                data = os.read(self.master, 4096)
            except OSError:  # no slave open right now (tool closed the port)
                threading.Event().wait(0.02)
                continue
            buf.extend(data)
            for line in (b"AT+VER\r\n", b"AT+OTA\r\n"):
                while line in buf:
                    del buf[:buf.index(line) + len(line)]
                    if line == b"AT+OTA\r\n":
                        self.ota_requested = True
                        self.send(b"OTA\r\n")
                    elif self.fw_is_v83():
                        self.send(b"V83 SANPO SPINE\r\n")
                    else:
                        self.send(f"SANPO-GW MCU{self.fw_role()} V1.2.0 PHASE3 SN={self.serial}\r\n".encode())
            for kind, item in parser.feed(data):
                if kind == "frame":
                    self.handle(*item)
                    buf.clear()

    def close(self):
        self.stop = True
        self.join(1)
        os.close(self.master)


def fake_bin(size, role="MCU1"):
    data = bytearray(random.Random(size).randbytes(size))
    struct.pack_into("<II", data, 0, 0x20024000, 0x080000C1)
    marker = f"SANPO-GW GW_ROLE={role}".encode()
    data[0x200:0x200 + len(marker)] = marker
    return bytes(data)


def base_config_json():
    return {"revision": 7,
            "fingerprints": [{"logical_bus": "LOGICAL_BUS_1", "can_id": "0x101", "dlc": 8},
                             {"logical_bus": "LOGICAL_BUS_2", "can_id": "0x202", "dlc": 8},
                             {"logical_bus": "LOGICAL_BUS_3", "can_id": "0x303", "dlc": 4}],
            "rules": [{"dir": "forward", "src": "LOGICAL_BUS_1", "dst": "C3", "can_id": "0x120", "dlc": 0},
                      {"dir": "forward", "src": "LOGICAL_BUS_2", "dst": "CAN4", "can_id": "0x121", "dlc": 8},
                      {"dir": "reverse", "src": "C3", "dst": "LOGICAL_BUS_3", "can_id": "0x500", "dlc": 8}]}


class Env:
    def __init__(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.dev_dir = self.tmp / "dev"
        self.dfu_dir = self.tmp / "dfu"
        self.dev_dir.mkdir()
        self.dfu_dir.mkdir()
        self.manifest = self.tmp / "devices.json"
        self.dfu = self.tmp / "dfu-util"
        self.dfu.write_text(f"#!/bin/sh\nexec {sys.executable} {GW / 'tests/mock_dfu_util.py'} \"$@\"\n")
        self.dfu.chmod(0o755)
        self.flash = bytes(random.Random(1).randbytes(FLASH))
        (self.dfu_dir / "flash.bin").write_bytes(self.flash)

    def link(self, dev, serial, suffix):
        os.symlink(dev.path, self.dev_dir / f"cu.usbmodem{serial}{suffix}")

    def ota(self, *args, serial=SN1, extra_env=None):
        env = dict(os.environ, MOCK_DFU_DIR=str(self.dfu_dir), MOCK_DFU_SERIAL=serial, **(extra_env or {}))
        return subprocess.run([sys.executable, str(OTA), "--manifest", str(self.manifest), "--dev-dir", str(self.dev_dir),
                               "--dfu-util", str(self.dfu), *args], capture_output=True, text=True, env=env, timeout=60)

    def dfu_log(self):
        p = self.dfu_dir / "log.txt"
        return p.read_text() if p.exists() else ""

    def cleanup(self):
        shutil.rmtree(self.tmp, ignore_errors=True)


class OtaToolTests(unittest.TestCase):
    def setUp(self):
        self.env = Env()
        self.devices = []

    def tearDown(self):
        for d in self.devices:
            d.close()
        self.env.cleanup()

    def device(self, **kw):
        d = MockDevice(state_dir=self.env.dfu_dir, **kw)
        self.devices.append(d)
        return d

    def test_v83_to_gateway_preserves_reserved_and_factory_areas(self):
        dev = self.device(role=1, v83=True)
        self.env.link(dev, SN1, 2)  # V83 management CDC
        r = self.env.ota("calibrate", "--port", str(self.env.dev_dir / f"cu.usbmodem{SN1}2"), "--role", "mcu1")
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertEqual(json.loads(self.env.manifest.read_text())["devices"], {SN1: "mcu1"})

        image = fake_bin(31988)
        (self.env.tmp / "gw.bin").write_bytes(image)
        r = self.env.ota("flash", "--role", "mcu1", "--bin", str(self.env.tmp / "gw.bin"),
                         "--backup-dir", str(self.env.tmp / "backup"))
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertTrue(dev.ota_requested)
        after = (self.env.dfu_dir / "flash.bin").read_bytes()
        pages = (len(image) + 2047) // 2048
        self.assertEqual(after[:len(image)], image)
        self.assertEqual(after[len(image):], self.env.flash[len(image):])  # incl. 0x0801A000.. and >= 0x0801C000
        self.assertEqual(int((self.env.dfu_dir / "downloaded").read_text()), pages * 2048)
        self.assertEqual((self.env.tmp / "backup/before.bin").read_bytes(), self.env.flash)
        log = self.env.dfu_log()
        self.assertIn("0x08000000:262144 -U", log)
        self.assertIn("0x08000000:leave", log)  # rc=74 leave accepted
        self.assertIn("restarted: SANPO-GW MCU1", r.stdout)

    def test_isolated_collector_update_restores_master_on_success_and_failure(self):
        master = self.device(role=1, serial=SN1)
        target = self.device(role=2, serial=SN2)
        self.env.link(master, SN1, 1)
        self.env.link(target, SN2, 1)
        self.env.manifest.write_text(json.dumps({"devices": {SN1: "mcu1", SN2: "mcu2"}}))
        image = self.env.tmp / "mcu2.bin"
        image.write_bytes(fake_bin(16000, "MCU2"))
        for corrupt in (False, True):
            with self.subTest(corrupt=corrupt):
                env = {"MOCK_PARKED_MASTER": SN1}
                if corrupt:
                    env["MOCK_DFU_CORRUPT"] = "1"
                result = self.env.ota("flash", "--role", "mcu2", "--park-mcu1", "--bin", str(image),
                                      "--backup-dir", str(self.env.tmp / f"backup-{corrupt}"), serial=SN2, extra_env=env)
                self.assertEqual(result.returncode == 0, not corrupt, result.stderr + result.stdout)
                self.assertTrue(master.ota_requested and target.ota_requested)
                self.assertIn("returned to its original application", result.stdout)
                master_ops = [line for line in self.env.dfu_log().splitlines() if f"-S {SN1} " in line]
                self.assertTrue(all(line.endswith("0x08000000:leave") for line in master_ops))
                self.assertEqual(len(master_ops), 1 + int(corrupt))

    def test_master_dfu_appears_after_initial_timeout(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        import sanpo_gw_ota as ota

        args = SimpleNamespace(_serial=SN2, dev_dir=self.env.dev_dir)
        master_id = ("gateway", "mcu1", SN1, b"")
        with patch.object(ota, "find_port", side_effect=["master", "stale", "restored"]) as ports, \
             patch.object(ota, "identify", side_effect=[master_id, OSError("CDC detached"), master_id]) as identity, \
             patch.object(ota, "enter_gateway_ota"), \
             patch.object(ota, "wait_for_dfu", side_effect=[ota.OtaError("initial timeout"), None]), \
             patch.object(ota, "run_dfu") as leave:
            with self.assertRaisesRegex(ota.OtaError, "initial timeout"):
                with ota.parked_spi_master(args, {SN1: "mcu1", SN2: "mcu2"}, "collector"):
                    self.fail("collector must stay in application")
            master, flag, command = leave.call_args.args
            self.assertEqual((master._serial, flag, command), (SN1, "-s", "0x08000000:leave"))
            self.assertEqual(ports.call_args.args[1], SN1)
            identity.assert_called_with("restored")

    def test_oversized_bin_rejected_before_any_usb_action(self):
        dev = self.device(role=1)
        self.env.link(dev, SN1, 1)
        self.env.manifest.write_text(json.dumps({"devices": {SN1: "mcu1"}}))
        (self.env.tmp / "big.bin").write_bytes(fake_bin(106497))
        r = self.env.ota("flash", "--role", "mcu1", "--bin", str(self.env.tmp / "big.bin"))
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("104 KiB", r.stderr)
        self.assertFalse(dev.ota_requested)
        self.assertEqual(self.env.dfu_log(), "")

    def test_role_serial_mismatch_rejected(self):
        dev = self.device(role=2, serial=SN1)  # firmware says MCU2 on the serial bound to MCU1
        self.env.link(dev, SN1, 1)
        self.env.manifest.write_text(json.dumps({"devices": {SN1: "mcu1", SN2: "mcu2"}}))
        (self.env.tmp / "gw.bin").write_bytes(fake_bin(30000, "MCU1"))
        r = self.env.ota("flash", "--role", "mcu1", "--bin", str(self.env.tmp / "gw.bin"))
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("refusing", r.stderr)
        self.assertFalse(dev.ota_requested)
        # wrong-role image
        (self.env.tmp / "mcu2.bin").write_bytes(fake_bin(30000, "MCU2"))
        r = self.env.ota("flash", "--role", "mcu1", "--bin", str(self.env.tmp / "mcu2.bin"))
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("MCU2 gateway image", r.stderr)
        # calibrate refuses conflicting bindings
        r = self.env.ota("calibrate", "--port", str(self.env.dev_dir / f"cu.usbmodem{SN1}1"), "--role", "mcu1")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("firmware reports MCU2", r.stderr)
        self.assertEqual(self.env.dfu_log(), "")

    def test_calibrate_refuses_rebinding(self):
        dev = self.device(role=1, serial=SN2, v83=True)
        self.env.link(dev, SN2, 2)
        self.env.manifest.write_text(json.dumps({"devices": {SN1: "mcu1"}}))
        r = self.env.ota("calibrate", "--port", str(self.env.dev_dir / f"cu.usbmodem{SN2}2"), "--role", "mcu1")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("already bound", r.stderr)

    def test_factory_change_detected(self):
        dev = self.device(role=1)
        self.env.link(dev, SN1, 1)
        self.env.manifest.write_text(json.dumps({"devices": {SN1: "mcu1"}}))
        (self.env.tmp / "gw.bin").write_bytes(fake_bin(20000))
        r = self.env.ota("flash", "--role", "mcu1", "--bin", str(self.env.tmp / "gw.bin"),
                         "--backup-dir", str(self.env.tmp / "b"), extra_env={"MOCK_DFU_CORRUPT": "1"})
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("readback mismatch at 0x0801C005", r.stderr)
        self.assertNotIn(":leave", self.env.dfu_log())  # stays in DFU for recovery


    def test_role_change_requires_explicit_flag(self):
        # 2077308F4D4D ran the Phase 1 provisional MCU2 image; Phase 2 makes it MCU1 (CAN4 = C3).
        dev = self.device(role=2, serial=SN2, role_after_flash=1)
        self.env.link(dev, SN2, 1)
        self.env.manifest.write_text(json.dumps({"devices": {SN1: "mcu1", SN2: "mcu2"}}))
        port = str(self.env.dev_dir / f"cu.usbmodem{SN2}1")
        r = self.env.ota("calibrate", "--port", port, "--role", "mcu1", serial=SN2)
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("firmware reports MCU2", r.stderr)
        self.assertIn("--allow-role-change", r.stderr)
        self.assertEqual(json.loads(self.env.manifest.read_text())["devices"], {SN1: "mcu1", SN2: "mcu2"})

        r = self.env.ota("calibrate", "--port", port, "--role", "mcu1", "--allow-role-change", serial=SN2)
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertIn(f"unbinding {SN1} from MCU1", r.stdout)
        self.assertEqual(json.loads(self.env.manifest.read_text())["devices"], {SN2: "mcu1"})

        (self.env.tmp / "mcu1.bin").write_bytes(fake_bin(30000, "MCU1"))
        r = self.env.ota("flash", "--role", "mcu1", "--bin", str(self.env.tmp / "mcu1.bin"), serial=SN2)
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("runs MCU2", r.stderr)
        self.assertFalse(dev.ota_requested)
        self.assertEqual(self.env.dfu_log(), "")
        # still refuses an image for the wrong target role, flag or not
        (self.env.tmp / "mcu2.bin").write_bytes(fake_bin(30000, "MCU2"))
        r = self.env.ota("flash", "--role", "mcu1", "--bin", str(self.env.tmp / "mcu2.bin"), "--allow-role-change", serial=SN2)
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("MCU2 gateway image", r.stderr)
        # still refuses > 104 KiB
        (self.env.tmp / "big.bin").write_bytes(fake_bin(106497, "MCU1"))
        r = self.env.ota("flash", "--role", "mcu1", "--bin", str(self.env.tmp / "big.bin"), "--allow-role-change", serial=SN2)
        self.assertIn("104 KiB", r.stderr)
        self.assertEqual(self.env.dfu_log(), "")

        r = self.env.ota("flash", "--role", "mcu1", "--bin", str(self.env.tmp / "mcu1.bin"), "--allow-role-change",
                         "--backup-dir", str(self.env.tmp / "b"), serial=SN2)
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertTrue(dev.ota_requested)  # ENTER_OTA carried the running firmware's role (MCU2)
        self.assertIn("readback OK", r.stdout)
        self.assertIn(f"restarted: SANPO-GW MCU1 V1.2.0 PHASE3 SN={SN2}", r.stdout)
        after = (self.env.dfu_dir / "flash.bin").read_bytes()
        self.assertEqual(after[0x1A000:], self.env.flash[0x1A000:])

    def test_role_change_post_flash_role_still_verified(self):
        dev = self.device(role=2, serial=SN2)  # keeps reporting MCU2 after the flash
        self.env.link(dev, SN2, 1)
        self.env.manifest.write_text(json.dumps({"devices": {SN2: "mcu1"}}))
        (self.env.tmp / "mcu1.bin").write_bytes(fake_bin(30000, "MCU1"))
        r = self.env.ota("flash", "--role", "mcu1", "--bin", str(self.env.tmp / "mcu1.bin"), "--allow-role-change",
                         "--backup-dir", str(self.env.tmp / "b"), serial=SN2)
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("post-flash check failed", r.stderr)


class CliTests(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.devices = []

    def tearDown(self):
        for d in self.devices:
            d.close()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def cli(self, dev, *args):
        return subprocess.run([sys.executable, str(CLI), "--port", dev.path, *args],
                              capture_output=True, text=True, timeout=30)

    def device(self, **kw):
        d = MockDevice(**kw)
        self.devices.append(d)
        return d

    def test_golden_config_hash_matches_c(self):
        img = gp.encode_config(gp.config_from_json(base_config_json()))
        self.assertEqual(len(img), 984)
        self.assertEqual(gp.decode_config(img)["hash"], 0x43EB6368)  # same constant as test_gateway.c
        self.assertEqual(gp.crc16(b"123456789"), 0x29B1)
        self.assertEqual(gp.crc32(b"123456789"), 0xCBF43926)

    def test_identity_and_status_mcu1_mcu2(self):
        for role, sn in ((1, SN1), (2, SN2)):
            dev = self.device(role=role, serial=sn)
            r = self.cli(dev, "identity")
            self.assertEqual(r.returncode, 0, r.stderr)
            info = json.loads(r.stdout)
            self.assertEqual((info["role"], info["serial"], info["product"]), (f"MCU{role}", sn, f"SANPO SPINE GW MCU{role}"))
            r = self.cli(dev, "status")
            self.assertEqual(r.returncode, 0, r.stderr)
            st = json.loads(r.stdout)
            self.assertEqual(st["rx_frames"], {"CAN1": 10, "CAN2": 20, "CAN3": 30, "CAN4": 40})
            self.assertEqual((st["tx_frames"], st["forwarded"], st["remapped"], st["tx_drops"]), (7, 9, 4, 1))
            self.assertEqual(st["port_of_bus"], {"LOGICAL_BUS_1": "CAN3", "LOGICAL_BUS_2": "CAN1", "LOGICAL_BUS_3": "CAN2"})
            self.assertEqual((st["rev_forwarded"], st["rev_remapped"], st["rev_drops"], st["rev_rejected"]), (5, 2, 3, 6))
            self.assertEqual(st["car_tx_ports"], ["CAN2"] if role == 2 else ["CAN2", "CAN3"])

    def test_cfg_write_reads_back_and_prints_table(self):
        dev = self.device(role=1)
        cfg = self.tmp / "cfg.json"
        cfg.write_text(json.dumps(base_config_json()))
        r = self.cli(dev, "cfg-write", str(cfg))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("read back byte-for-byte, config_hash 0x43EB6368", r.stdout)
        self.assertIn("Routing table (3 rules", r.stdout)
        self.assertIn("Reverse TX: disabled", r.stdout)
        self.assertIn("reverse  C3             -> LOGICAL_BUS_3  C3:0x500 -> 0x500", r.stdout)
        r = self.cli(dev, "cfg-read", "--out", str(self.tmp / "back.bin"))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual((self.tmp / "back.bin").read_bytes(), dev.image)
        # MCU2 keeps a RAM mirror only: config writes are refused there
        dev2 = self.device(role=2, serial=SN2)
        r = self.cli(dev2, "cfg-write", str(cfg))
        self.assertNotEqual(r.returncode, 0)

    def test_can1_errors_cli(self):
        r = self.cli(self.device(role=2, serial=SN2), "can1-errors")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(json.loads(r.stdout), {"first_bus_off": {"uptime_ms": 1234, "PSR": "0xa3",
                         "ECR": "0x280", "LEC": 3, "TEC": 128, "REC": 2,
                         "pending_slots": {"0": "0x331", "2": "0x3fd"}}})

    def test_t2can_cli(self):
        dev = self.device(role=1, serial=SN1)
        r = self.cli(dev, "t2can")
        self.assertEqual(r.returncode, 0, r.stderr)
        report = json.loads(r.stdout)
        self.assertTrue(report["available"])
        self.assertEqual(report["signals"]["behavior"]["raw"], 2)
        self.assertIsNone(report["signals"]["visualization"])

    def test_capture_jsonl_asc_and_event_slicing(self):
        frames = [{"ts_us": 1000 * i, "port": 2 + i % 3, "id": 0x100 + (i % 5), "ext": False, "rtr": False,
                   "dlc": 8, "data": "0102030405060708"} for i in range(100)]
        frames[50].update(id=0x7AB)
        frames[60].update(id=0x1ABCDE, ext=True, dlc=2, data="aabb")
        dev = self.device(role=1, streamed=frames)
        out = self.tmp / "cap"
        r = self.cli(dev, "capture", "--duration", "1", "--out", str(out))
        self.assertEqual(r.returncode, 0, r.stderr)
        lines = (out.with_suffix(".jsonl")).read_text().splitlines()
        self.assertEqual(len(lines), 100)
        asc = out.with_suffix(".asc").read_text()
        self.assertIn("base hex  timestamps absolute", asc)
        self.assertIn("1ABCDEx", asc)
        self.assertIn(" 2  100             Rx   d 8 01 02 03 04 05 06 07 08", asc)
        r = self.cli(dev, "capture", "--duration", "1", "--out", str(out), "--trigger-id", "0x7AB",
                     "--pre-ms", "5", "--post-ms", "3")
        self.assertEqual(r.returncode, 0, r.stderr)
        kept = [json.loads(x) for x in out.with_suffix(".jsonl").read_text().splitlines()]
        self.assertEqual([k["ts_us"] for k in kept], [1000 * i for i in range(45, 54)])

    def test_hw4_config_cfg_write_shows_remaps(self):
        dev = self.device(role=1)
        r = self.cli(dev, "cfg-write", str(HW4))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("read back byte-for-byte", r.stdout)
        self.assertIn("forward  LOGICAL_BUS_2  -> C3             0x24A -> C3:0x64A    1", r.stdout)
        self.assertIn("forward  LOGICAL_BUS_1  -> C3             0x24A -> C3:0x24A    8", r.stdout)
        self.assertEqual(gp.decode_config(dev.image)["rules"][3]["remap_id"], 0x64A)
        self.assertIn("Reverse TX: ENABLED", r.stdout)
        self.assertIn("reverse  C3             -> LOGICAL_BUS_2  C3:0x679 -> 0x679    7", r.stdout)
        self.assertIn("reverse_tx_enabled = true", r.stderr)

    def test_cfg_write_rejects_collision_locally(self):
        dev = self.device(role=1)
        doc = base_config_json()
        doc["rules"].append({"dir": "forward", "src": "LOGICAL_BUS_3", "dst": "C3", "can_id": "0x300",
                             "remap_id": "0x121", "dlc": 8})
        cfg = self.tmp / "bad.json"
        cfg.write_text(json.dumps(doc))
        r = self.cli(dev, "cfg-write", str(cfg))
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("FWD_OUT_COLLISION", r.stderr)
        self.assertIsNone(dev.image)

    def test_telemetry_blackbox_faults(self):
        dev = self.device(role=1)
        r = self.cli(dev, "telemetry")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("LOGICAL_BUS_1  0x24A    8 0001020304050607        12     1000", r.stdout)
        self.assertIn("LOGICAL_BUS_2  0x24A    1 05                       3      500", r.stdout)
        r = self.cli(dev, "blackbox", "--freeze", "--out", str(self.tmp / "bb"))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn('"frozen": true, "reason": "MANUAL", "count": 30', r.stdout)
        lines = (self.tmp / "bb.jsonl").read_text().splitlines()
        self.assertEqual(len(lines), 30)
        self.assertEqual(json.loads(lines[29])["data"], "1d00000000000000")
        r = self.cli(dev, "blackbox", "--clear")
        self.assertIn('"count": 0', r.stdout)
        r = self.cli(dev, "faults")
        self.assertEqual(r.returncode, 0, r.stderr)
        rep = json.loads(r.stdout)
        self.assertEqual((rep["valid_slots"], rep["suppressed_writes"]), (1, 2))
        snap = rep["snapshots"][0]
        self.assertEqual((snap["reason"], snap["line_state"], snap["bus_off"], snap["uptime_ms"]),
                         ("BUS_OFF", "IDENTIFIED", ["CAN3"], 61000))
        # MCU2 has no diagnostics store
        dev2 = self.device(role=2, serial=SN2)
        r = self.cli(dev2, "telemetry")
        self.assertNotEqual(r.returncode, 0)

    def test_unwrap_handles_late_pre_wrap_frames(self):
        import sanpo_gw_cli as cli
        raw = [{"ts_us": 0xFFFFFF00}, {"ts_us": 0x00000100}, {"ts_us": 0xFFFFFF80}, {"ts_us": 0x00000200}]
        unwrapped = cli.unwrap(raw)
        self.assertEqual([f["tu"] for f in unwrapped], [0xFFFFFF00, 0x100000100, 0xFFFFFF80, 0x100000200])


class ConfigV4Tests(unittest.TestCase):
    def test_hw4_config_python(self):
        doc = json.loads(HW4.read_text())
        cfg = gp.config_from_json(doc)
        self.assertEqual(gp.validate_config(cfg), "OK")
        self.assertEqual(cfg["expected_port_map"], [1, 2, 3])
        self.assertEqual(cfg["flags"], gp.CFG_FLAG_ENABLE_REVERSE_TX)
        self.assertEqual(len(cfg["fingerprints"]), 24)
        for bus in (0x11, 0x12, 0x13):
            self.assertEqual(sum(f["logical_bus"] == bus for f in cfg["fingerprints"]), 8)
        fwd = [r for r in cfg["rules"] if r["dir"] == 1]
        rev = [r for r in cfg["rules"] if r["dir"] == 2]
        self.assertEqual((len(fwd), len(rev)), (41, 3))
        self.assertTrue(all(r["dst"] == 4 for r in fwd))
        # rev 4 appends read-only Chassis diagnostics after the cached telemetry slots
        self.assertEqual([(r["src"], r["can_id"], r["dlc"], r["remap_id"]) for r in fwd[-3:]],
                         [(0x11, 0x5D9, 8, 0), (0x11, 0x389, 8, 0), (0x11, 0x5E9, 8, 0)])
        # dev-sp-npu Bus 1 reverse exits: Vehicle only, each a same-bus pair with its forward rule
        self.assertEqual(sorted((r["can_id"], r["dlc"]) for r in rev), [(0x249, 4), (0x3C2, 8), (0x679, 7)])
        for r in rev:
            self.assertEqual((r["src"], r["dst"], r["remap_id"]), (4, 0x12, 0))
            self.assertTrue(any(f["src"] == r["dst"] and f["can_id"] == r["can_id"] and gp.c3_id(f) == gp.c3_id(r)
                                for f in fwd))
        remaps = {(r["src"], r["can_id"], r["dlc"]): r["remap_id"] for r in fwd}
        self.assertEqual(remaps[(0x11, 0x24A, 8)], 0)
        self.assertEqual(remaps[(0x12, 0x24A, 1)], 0x64A)
        self.assertEqual(remaps[(0x12, 0x399, 3)], 0x699)
        self.assertEqual(remaps[(0x12, 0x219, 7)], 0x619)
        self.assertEqual(remaps[(0x11, 0x25D, 6)], 0x65D)
        self.assertEqual(remaps[(0x11, 0x32B, 8)], 0x62B)
        outs = [gp.c3_id(r) for r in fwd]
        self.assertEqual(len(outs), len(set(outs)))
        img = gp.encode_config(cfg)
        self.assertEqual(struct.unpack_from("<H", img, 12)[0], 1)
        back = gp.decode_config(img)
        self.assertTrue(back["reverse_tx_enabled"])
        self.assertEqual([gp.c3_id(r) for r in back["rules"] if r["dir"] == 1], outs)
        self.assertEqual(gp.validate_config(back), "OK")

    def test_hw4_rev5_bench_template(self):
        doc = json.loads((GW / "host/hw4_modely_2024_config_rev5_bench.json").read_text())
        cfg = gp.config_from_json(doc)
        self.assertEqual(gp.validate_config(cfg), "OK")
        self.assertEqual(cfg["flags"], gp.CFG_FLAG_BENCH_CAN4)
        self.assertTrue(gp.decode_config(gp.encode_config(cfg))["bench_can4"])
        base = gp.config_from_json(json.loads(HW4.read_text()))
        self.assertEqual(cfg["rules"][:-2], [r for r in base["rules"] if r["dir"] == 1])
        self.assertEqual([(r["dir"], r["can_id"], r["dlc"]) for r in cfg["rules"][-2:]],
                         [(1, 0x3FD, 8), (1, 0x331, 6)])
        self.assertEqual(cfg["fingerprints"], base["fingerprints"])

    def test_validator_mirror(self):
        base = gp.config_from_json(base_config_json())

        def verdict(*rules):
            cfg = dict(base, rules=[dict(zip(("dir", "src", "dst", "dlc", "can_id", "remap_id"), r)) for r in rules])
            return gp.validate_config(cfg)
        F, R = 1, 2
        self.assertEqual(verdict((F, 0x11, 4, 8, 0x24A, 0), (F, 0x12, 4, 1, 0x24A, 0x64A)), "OK")
        self.assertEqual(verdict((F, 0x11, 4, 8, 0x24A, 0), (F, 0x12, 4, 1, 0x24A, 0)), "FWD_OUT_COLLISION")
        self.assertEqual(verdict((F, 0x11, 4, 8, 0x24A, 0), (F, 0x11, 4, 0, 0x24A, 0x64A)), "FWD_CONFLICT")
        self.assertEqual(verdict((R, 4, 0x11, 8, 0x100, 0x700), (R, 4, 0x12, 8, 0x700, 0)), "REV_MULTI_EXIT")
        self.assertEqual(verdict((F, 0x11, 4, 8, 0x24A, 0), (R, 4, 0x11, 8, 0x24A, 0)), "OK")  # same-bus pair
        self.assertEqual(verdict((R, 4, 0x12, 4, 0x24A, 0x64A), (F, 0x12, 4, 0, 0x24A, 0x64A)), "OK")
        self.assertEqual(verdict((F, 0x11, 4, 8, 0x24A, 0), (R, 4, 0x12, 8, 0x24A, 0)), "LOOP")
        self.assertEqual(verdict((F, 0x11, 4, 8, 0x24B, 0x64A), (R, 4, 0x11, 8, 0x24A, 0x64A)), "LOOP")
        self.assertEqual(verdict((R, 4, 0x11, 8, 0x24A, 0), (R, 4, 0x13, 8, 0x111, 0x24A), (F, 0x11, 4, 8, 0x24A, 0)),
                         "REV_MULTI_EXIT")
        self.assertEqual(verdict((R, 4, 0x11, 8, 0, 0x100)), "RULE_ID")
        self.assertEqual(verdict((R, 4, 0x11, 0, 0x100, 0)), "RULE_DLC")
        self.assertEqual(gp.validate_config(dict(base, flags=1)), "OK")
        self.assertEqual(gp.validate_config(dict(base, flags=3)), "RESERVED")
        self.assertEqual(verdict((F, 0x11, 4, 8, 0x24A, 0), (R, 4, 0x11, 8, 0x24A, 0x64A)), "OK")
        self.assertEqual(verdict((F, 0x11, 4, 8, 0x24A, 0x800)), "REMAP_ID")
        self.assertEqual(verdict((F, 0x11, 1, 8, 0x24A, 0)), "RULE_BUS")  # forward never targets a car port
        self.assertEqual(gp.validate_config(dict(base, expected_port_map=[4, 0, 0])), "PORT_MAP")

    def test_reverse_tx_flag_backward_compatible(self):
        doc = base_config_json()
        phase2 = gp.encode_config(gp.config_from_json(doc))
        doc["reverse_tx_enabled"] = False
        self.assertEqual(gp.encode_config(gp.config_from_json(doc)), phase2)  # byte-identical Phase 2 image
        self.assertFalse(gp.decode_config(phase2)["reverse_tx_enabled"])
        doc["reverse_tx_enabled"] = True
        img = gp.encode_config(gp.config_from_json(doc))
        self.assertEqual(len(img), 984)
        self.assertEqual(img[12:14], b"\x01\x00")
        self.assertEqual(img[:12] + img[14:980], phase2[:12] + phase2[14:980])
        self.assertTrue(gp.decode_config(img)["reverse_tx_enabled"])
        doc["reverse_tx_enabled"] = "yes"
        with self.assertRaises(ValueError):
            gp.config_from_json(doc)

    def test_tx_direction_record(self):
        rec = gp.encode_record({"ts_us": 5, "port": 2, "id": 0x123, "dlc": 4, "data": "01020304", "tx": True})
        self.assertEqual(struct.unpack_from("<I", rec, 4)[0], 0x20000123)
        f = gp.decode_record(rec)
        self.assertEqual((f["id"], f["tx"], f["ext"]), (0x123, True, False))
        self.assertFalse(gp.decode_record(gp.encode_record(dict(f, tx=False)))["tx"])

    def test_expected_port_map_forms(self):
        doc = base_config_json()
        doc["expected_port_map"] = ["CAN3", "NONE", "CAN1"]
        self.assertEqual(gp.config_from_json(doc)["expected_port_map"], [3, 0, 1])
        doc["expected_port_map"] = {"LOGICAL_BUS_2": "CAN2"}
        self.assertEqual(gp.config_from_json(doc)["expected_port_map"], [0, 2, 0])


class NativeCSuite(unittest.TestCase):
    @unittest.skipUnless(shutil.which("gcc"), "gcc not installed")
    def test_ch_gps_forward_rules(self):
        doc = json.loads(HW4.read_text())
        rules = json.loads((GW / "host/ch_gps_forward_rules.json").read_text())
        self.assertEqual(len(rules), 2)
        doc["rules"].extend(rules)
        cfg = gp.config_from_json(doc)
        self.assertEqual(gp.validate_config(cfg), "OK")
        with tempfile.TemporaryDirectory() as temp:
            exe = Path(temp) / "gps"
            image = Path(temp) / "config.bin"
            image.write_bytes(gp.encode_config(cfg))
            subprocess.run(["gcc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-I", str(GW / "protocol"),
                            str(GW / "tests/test_ch_gps_forward.c"), *sorted((GW / "protocol").glob("*.c")),
                            "-o", exe], check=True)
            subprocess.run([exe, image], check=True)

    @unittest.skipUnless(shutil.which("gcc"), "gcc not installed")
    def test_rev5_without_c3(self):
        hook = GW / "firmware/mcu1_gateway"
        with tempfile.TemporaryDirectory() as temp:
            exe = Path(temp) / "bench"
            image = exe.with_suffix(".bin")
            doc = json.loads((GW / "host/hw4_modely_2024_config_rev5_bench.json").read_text())
            image.write_bytes(gp.encode_config(gp.config_from_json(doc)))
            subprocess.run(["gcc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                            "-DGW_PHASE=3", "-I", str(hook), "-I", str(GW / "protocol"), str(GW / "tests/test_rev5_bench.c"),
                            str(hook / "gateway_hook.c"), *sorted((GW / "protocol").glob("*.c")), "-o", exe], check=True)
            subprocess.run([exe, image], check=True, timeout=5)

    @unittest.skipUnless(shutil.which("gcc"), "gcc not installed")
    def test_rev5_car_tx_with_c3(self):
        hook = GW / "firmware/mcu1_gateway"
        with tempfile.TemporaryDirectory() as temp:
            exe = Path(temp) / "car_tx"
            image = exe.with_suffix(".bin")
            doc = json.loads((GW / "host/hw4_modely_2024_config_rev5_car_tx.json").read_text())
            cfg = gp.config_from_json(doc)
            self.assertEqual(gp.validate_config(cfg), "OK")
            self.assertEqual(cfg["flags"], gp.CFG_FLAG_ENABLE_REVERSE_TX)
            image.write_bytes(gp.encode_config(cfg))
            subprocess.run(["gcc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                            "-DGW_PHASE=3", "-I", str(hook), "-I", str(GW / "protocol"), str(GW / "tests/test_rev5_car_tx.c"),
                            str(hook / "gateway_hook.c"), *sorted((GW / "protocol").glob("*.c")), "-o", exe], check=True)
            subprocess.run([exe, image], check=True, timeout=5)

    @unittest.skipUnless(shutil.which("gcc"), "gcc not installed")
    def test_can1_isolation(self):
        with tempfile.TemporaryDirectory() as temp:
            exe = Path(temp) / "can1_isolation"
            image = exe.with_suffix(".bin")
            doc = json.loads((GW / "host/hw4_modely_2024_config_rev5_car_tx.json").read_text())
            image.write_bytes(gp.encode_config(gp.config_from_json(doc)))
            subprocess.run(["gcc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-O2", "-ffunction-sections",
                            "-fdata-sections", "-Wl,-dead_strip" if sys.platform == "darwin" else "-Wl,--gc-sections",
                            "-DGW_MCU_ROLE=1", "-I", str(GW / "tests/stubs"), "-I", str(GW / "firmware/common"),
                            "-I", str(GW / "protocol"), str(GW / "tests/test_can1_isolation.c"),
                            str(GW / "firmware/mcu1_gateway/gateway_hook.c"), *sorted((GW / "protocol").glob("*.c")),
                            "-o", exe], check=True)
            subprocess.run([exe, image], check=True, timeout=5)

    @unittest.skipUnless(shutil.which("gcc"), "gcc not installed")
    def test_c_unit_and_dual_mcu_simulation(self):
        build = tempfile.TemporaryDirectory()
        self.addCleanup(build.cleanup)
        exe = Path(build.name) / "test_gateway"
        cmd = ["gcc", "-std=gnu11", "-g", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
               "-fno-sanitize-recover=all", "-I", str(GW / "protocol"), str(GW / "tests/test_gateway.c"),
               *map(str, sorted((GW / "protocol").glob("*.c"))), "-o", str(exe)]
        subprocess.run(cmd, check=True)
        r = subprocess.run([str(exe)], capture_output=True, text=True, timeout=120)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn(" 0 failures", r.stdout)
        # the JSON vehicle config, encoded by the Python host tool, parses + identifies in C as well
        img = gp.encode_config(gp.config_from_json(json.loads(HW4.read_text())))
        path = exe.with_name("hw4_modely_2024_config.bin")
        path.write_bytes(img)
        r = subprocess.run([str(exe), str(path)], capture_output=True, text=True, timeout=60)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("real config: rev4 diagnostics checked=3\n", r.stdout)  # gated block must not be skipped
        self.assertIn("real config: OK rules=44 forward=41 reverse=3 remapped=5 fps=24 reverse_tx=1 car_tx_mask=0x04 "
                      f"hash=0x{gp.decode_config(img)['hash']:08X}", r.stdout)


    @unittest.skipUnless(shutil.which("gcc"), "gcc not installed")
    def test_mcu2_tx_revocation_and_recovery(self):
        build = tempfile.TemporaryDirectory()
        self.addCleanup(build.cleanup)
        exe = Path(build.name) / "test_mcu2_tx"
        cmd = ["gcc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-DGW_MCU_ROLE=2",
               "-I", str(GW / "tests/stubs"), "-I", str(GW / "firmware/common"), "-I", str(GW / "protocol"),
               str(GW / "tests/test_mcu2_tx.c"), *map(str, sorted((GW / "protocol").glob("*.c"))), "-o", str(exe)]
        subprocess.run(cmd, check=True)
        for scenario in ("withdraw", "epoch", "dma", "crc", "rapid", "rapid-dma", "rapid-valid", "rapid-map", "crc-rev", "crc-recover"):
            with self.subTest(scenario=scenario):
                subprocess.run([str(exe), scenario], check=True, timeout=5)

    @unittest.skipUnless(shutil.which("gcc"), "gcc not installed")
    def test_usb_backpressure_and_dfu_ack(self):
        build = tempfile.TemporaryDirectory()
        self.addCleanup(build.cleanup)
        exe = Path(build.name) / "test_mgmt"
        common = GW / "firmware/common"
        cmd = ["gcc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-DGW_MCU_ROLE=1",
               "-I", str(GW / "tests/stubs"), "-I", str(common), "-I", str(GW / "protocol"),
               str(GW / "tests/test_mgmt_backpressure.c"), str(common / "gw_mgmt.c"),
               *map(str, sorted((GW / "protocol").glob("*.c"))), "-o", str(exe)]
        if sys.platform == "darwin":  # Mach-O cannot compile the target ELF section marker
            cmd.insert(1, "-D__attribute__(x)=")
        subprocess.run(cmd, check=True)
        for args in ([], ["binary"], ["stalled-in"], ["disconnect"], ["reset-during-command"]):
            subprocess.run([str(exe), *args], check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()
