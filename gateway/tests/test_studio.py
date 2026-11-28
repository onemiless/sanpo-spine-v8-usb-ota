"""SANPO Gateway Studio tests: JS protocol engine <-> gw_proto.py parity (via node) + HTTP bridge end-to-end on MockDevice."""
import json
import os
from pathlib import Path
import random
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import unittest
import urllib.error
import urllib.request

GW = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(GW / "host"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import gw_proto as gp  # noqa: E402
import sanpo_gw_cli as cli  # noqa: E402
import sanpo_gw_studio as studio  # noqa: E402
from test_host_tools import HW4, SN1, SN2, MockDevice, base_config_json  # noqa: E402

HTML = GW / "host/sanpo_gw_studio.html"
NODE = shutil.which("node")


def proto_block():
    m = re.search(r"/\* GW_PROTO_START \*/(.*?)/\* GW_PROTO_END \*/", HTML.read_text(), re.S)
    assert m, "GW_PROTO block missing"
    return m.group(1)


# Runs inside node: GW is the extracted protocol engine; reads one JSON job from stdin, prints JSON results.
HARNESS = r"""
const job = JSON.parse(require('fs').readFileSync(0, 'utf8'));
const hex = GW.toHex, unhex = GW.fromHex, out = {};
const canon = c => GW.configFromJson(c);
out.crc16 = GW.crc16('123456789');
out.crc32 = GW.crc32('123456789');
out.images = job.docs.map(d => hex(GW.encodeConfig(canon(d))));
out.roundtrip = job.docs.map(d => { const img = GW.encodeConfig(canon(d)); const back = GW.decodeConfig(img);
  return [hex(GW.encodeConfig(back)), hex(GW.encodeConfig(canon(GW.configToJson(canon(d))))), back.hash, back.reverse_tx_enabled]; });
out.decoded = job.images.map(h => { const d = GW.decodeConfig(unhex(h)); return d; });
out.verdicts = job.cfgs.map(c => { const v = GW.validateConfig(c); return [v.code, v.kind, v.index, v.other, v.msg]; });
out.fromJsonErrors = job.badDocs.map(d => { try { GW.configFromJson(d); return 'ok'; } catch (e) { return 'error'; } });
out.status = job.status.map(h => GW.decodeStatus(unhex(h)));
out.identity = job.identity.map(h => GW.decodeIdentity(unhex(h)));
out.telemetry = GW.decodeTelemetry(job.telemetry.map(unhex));
out.bbState = GW.decodeBlackboxState(unhex(job.bbState));
out.bbPage = GW.decodeBlackboxPage(unhex(job.bbPage));
out.faults = GW.decodeFaults(unhex(job.faults));
out.records = job.records.map(h => GW.decodeRecord(unhex(h)));
out.encRecords = job.frames.map(f => hex(GW.encodeRecord(f)));
out.frames = job.encFrames.map(([t, s, p]) => hex(GW.encodeFrame(t, s, unhex(p))));
const parser = new GW.FrameParser();
out.parsed = job.chunks.map(c => parser.feed(unhex(c)).map(it => it.kind === 'text' ? ['text', hex(it.data)] : ['frame', it.type, it.seq, hex(it.payload)]));
out.unwrap = GW.unwrap(job.unwrap).map(f => f.tu);
out.summary = GW.summarizeFrames(job.summaryFrames, 1.0);
out.conflicts = [...GW.crossBusConflicts(out.summary)];
out.suggest = job.suggest.map(([d, id]) => GW.suggestRemapId(canon(d).rules, id));
out.embedded = hex(GW.encodeConfig(canon(job.embedded)));
out.cmds = GW.CMD;
out.jsonl = GW.parseJsonl(job.jsonl);
process.stdout.write(JSON.stringify(out));
"""


def rules(*rows):
    return [dict(zip(("dir", "src", "dst", "dlc", "can_id", "remap_id"), r)) for r in rows]


@unittest.skipUnless(NODE, "node not installed")
class JsParityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        base = gp.config_from_json(base_config_json())
        hw4_doc = json.loads(HW4.read_text())
        cls.base, cls.hw4_doc = base, hw4_doc
        F, R = 1, 2
        cfg = lambda **kw: dict(base, **kw)  # noqa: E731
        cls.cfgs = [
            base, gp.config_from_json(hw4_doc), cfg(flags=1), cfg(flags=2), cfg(flags=0x8001),
            cfg(rules=rules((F, 0x11, 4, 8, 0x24A, 0), (F, 0x12, 4, 1, 0x24A, 0x64A))),
            cfg(rules=rules((F, 0x11, 4, 8, 0x24A, 0), (F, 0x12, 4, 1, 0x24A, 0))),            # FWD_OUT_COLLISION
            cfg(rules=rules((F, 0x11, 4, 8, 0x24A, 0), (F, 0x11, 4, 0, 0x24A, 0x64A))),        # FWD_CONFLICT
            cfg(rules=rules((F, 0x11, 4, 8, 0x24A, 0), (F, 0x11, 4, 7, 0x24A, 0x64A))),        # OK: disjoint DLC
            cfg(rules=rules((R, 4, 0x11, 8, 0x100, 0x700), (R, 4, 0x12, 8, 0x700, 0))),        # REV_MULTI_EXIT
            cfg(rules=rules((F, 0x11, 4, 8, 0x24A, 0), (R, 4, 0x11, 8, 0x24A, 0))),            # same-bus pair OK
            cfg(rules=rules((R, 4, 0x12, 4, 0x24A, 0x64A), (F, 0x12, 4, 0, 0x24A, 0x64A))),    # OK
            cfg(rules=rules((F, 0x11, 4, 8, 0x24A, 0), (R, 4, 0x12, 8, 0x24A, 0))),            # cross-bus LOOP
            cfg(rules=rules((F, 0x11, 4, 8, 0x24B, 0x64A), (R, 4, 0x11, 8, 0x24A, 0x64A))),    # LOOP (car id differs)
            cfg(rules=rules((R, 4, 0x11, 8, 0x24A, 0), (R, 4, 0x13, 8, 0x111, 0x24A), (F, 0x11, 4, 8, 0x24A, 0))),
            cfg(rules=rules((R, 4, 0x11, 8, 0, 0x100))),                                       # RULE_ID (reverse 0)
            cfg(rules=rules((F, 0x11, 4, 8, 0x800, 0))),                                       # RULE_ID range
            cfg(rules=rules((R, 4, 0x11, 0, 0x100, 0))),                                       # RULE_DLC reverse
            cfg(rules=rules((F, 0x11, 4, 9, 0x100, 0))),                                       # RULE_DLC forward
            cfg(rules=rules((F, 0x11, 4, 8, 0x24A, 0), (R, 4, 0x11, 8, 0x24A, 0x64A))),
            cfg(rules=rules((F, 0x11, 4, 8, 0x24A, 0x800))),                                   # REMAP_ID
            cfg(rules=rules((F, 0x11, 1, 8, 0x24A, 0))),                                       # RULE_BUS
            cfg(rules=rules((R, 0x11, 4, 8, 0x24A, 0))),                                       # RULE_BUS reverse
            cfg(rules=rules((3, 0x11, 4, 8, 0x24A, 0))),                                       # RULE_DIR
            cfg(rules=rules(*[(F, 0x11, 4, 8, i + 1, 0) for i in range(97)])),                 # COUNT
            cfg(fingerprints=[{"logical_bus": 0x11, "dlc": 8, "can_id": i} for i in range(49)]),
            cfg(fingerprints=base["fingerprints"] + [{"logical_bus": 0x13, "dlc": 8, "can_id": 0x101}]),  # FP_CONFLICT
            cfg(fingerprints=[{"logical_bus": 4, "dlc": 8, "can_id": 1}]),                     # FP_BUS
            cfg(fingerprints=[{"logical_bus": 0x11, "dlc": 8, "can_id": 0x800}]),              # FP_ID
            cfg(fingerprints=[{"logical_bus": 0x11, "dlc": 0, "can_id": 1}]),                  # FP_DLC
            cfg(expected_port_map=[4, 0, 0]), cfg(expected_port_map=[1, 1, 0]), cfg(expected_port_map=[3, 0, 1]),
        ]
        cls.docs = [base_config_json(), hw4_doc, json.loads(HW4.with_name("hw4_modely_2024_config_rev5_bench.json").read_text()), dict(base_config_json(), reverse_tx_enabled=True,
                                                      expected_port_map={"LOGICAL_BUS_2": "CAN2"})]
        cls.images = [gp.encode_config(gp.config_from_json(d)) for d in cls.docs]

        # status payloads: MockDevice-style 88 B, its 71 B Phase 2 prefix, and random bytes
        st = bytearray(88)
        st[0], st[1], st[2], st[3:6] = 1, 3, 2, bytes([3, 1, 2])
        struct.pack_into("<III", st, 6, 0x4B78CBF9, 5, 123456)
        struct.pack_into("<4I", st, 18, 10, 20, 30, 40)
        st[38], st[39], st[50], st[48], st[87] = 0x08, 0x12, 0x1E, 1, 0x04
        struct.pack_into("<II", st, 51, 7, 2)
        struct.pack_into("<3I", st, 59, 9, 4, 1)
        struct.pack_into("<4I", st, 71, 5, 2, 3, 6)
        rnd = random.Random(7)
        cls.status = [bytes(st), bytes(st[:71]), bytes(st[:59])] + [rnd.randbytes(88) for _ in range(4)]

        dev = MockDevice(role=1)
        try:
            prod = b"SANPO SPINE GW MCU1"
            cls.identity = [bytes([1, 1, 2, 0, 3, 3]) + SN1.encode() + struct.pack("<I", 0x4B78CBF9) + bytes([0x0C, len(prod)]) + prod]
            cls.telemetry = [dev.diag(gp.CMD["GET_TELEMETRY"], b"\0")]
            cls.bb_state = dev.diag(gp.CMD["BLACKBOX_CTRL"], b"\x01")
            cls.bb_page = dev.diag(gp.CMD["BLACKBOX_READ"], struct.pack("<H", 6))
            cls.faults = dev.diag(gp.CMD["GET_FAULTS"], b"")
        finally:
            dev.close()

        cls.frames = [{"ts_us": 5, "port": 2, "id": 0x123, "dlc": 4, "data": "01020304", "tx": True},
                      {"ts_us": 0xFFFFFFFF, "port": 4, "id": 0x1ABCDE, "ext": True, "dlc": 8, "data": "0011223344556677"},
                      {"ts_us": 77, "port": 1, "id": 0x7FF, "rtr": True, "dlc": 0, "data": ""}]
        cls.records = [gp.encode_record(f) for f in cls.frames]

        # byte stream: text, response, CAN event, bad CRC frame, oversize length header, response; split oddly
        evt = gp.encode_frame(gp.EVT_CAN_FRAME, 0, bytes([2]) + cls.records[0] + cls.records[1])
        bad = bytearray(gp.encode_frame(0x82, 9, b"\x01\x02"))
        bad[-1] ^= 0xFF
        stream = (b"SANPO-GW MCU1 V1.2.0 PHASE3 SN=206C387F4B4B\r\n" + gp.encode_frame(0x81, 1, cls.identity[0]) + evt +
                  bytes(bad) + b"\xAA\x55\x02\x03\xFF\x7F" + b"junk" + gp.encode_frame(0x92, 200, bytes(range(256)) * 1) +
                  gp.encode_frame(gp.RSP_ERROR, 3, b"\x06\x04"))
        cuts = sorted(rnd.sample(range(1, len(stream)), 12))
        cls.chunks = [stream[a:b] for a, b in zip([0] + cuts, cuts + [len(stream)])]
        cls.unwrap = [{"ts_us": 0xFFFFFF00}, {"ts_us": 0x00000100}, {"ts_us": 0xFFFFFF80}, {"ts_us": 0x00000200}]
        cls.summary_frames = [{"port": 1 + i % 3, "id": 0x24A if i % 2 else 0x100 + i % 4, "ext": False, "dlc": 8 - i % 2,
                               "data": f"{i:02x}"} for i in range(40)] + [{"port": 4, "id": 0x1ABCDE, "ext": True, "dlc": 2, "data": "aabb"}]
        jsonl = "\n".join(json.dumps(dict(f, t=i / 10, ts_us=i * 100000)) for i, f in enumerate(cls.summary_frames[:5])) + "\n"
        job = {
            "docs": cls.docs, "images": [i.hex() for i in cls.images], "cfgs": cls.cfgs,
            "badDocs": [dict(base_config_json(), reverse_tx_enabled="yes"),
                        dict(base_config_json(), expected_port_map=["CAN1", "CAN2"]),
                        {"rules": [{"dir": "sideways", "src": "C3", "dst": "LOGICAL_BUS_1", "can_id": 1}]},
                        {"rules": [{"dir": "forward", "src": "LOGICAL_BUS_9", "dst": "C3", "can_id": 1}]},
                        {"rules": [{"dir": "forward", "src": "LOGICAL_BUS_1", "dst": "C3", "can_id": "0xZZ"}]}],
            "status": [s.hex() for s in cls.status], "identity": [i.hex() for i in cls.identity],
            "telemetry": [p.hex() for p in cls.telemetry], "bbState": cls.bb_state.hex(), "bbPage": cls.bb_page.hex(),
            "faults": cls.faults.hex(), "records": [r.hex() for r in cls.records], "frames": cls.frames,
            "encFrames": [[0x01, 0, ""], [0x11, 255, "00" * 258], [0x14, 300, "000100"]],
            "chunks": [c.hex() for c in cls.chunks], "unwrap": cls.unwrap, "summaryFrames": cls.summary_frames,
            "suggest": [[base_config_json(), 0x120], [hw4_doc, 0x24A], [hw4_doc, 0x399]],
            "embedded": json.loads(re.search(r'<script type="application/json" id="defaultConfig">(.*?)</script>',
                                             HTML.read_text(), re.S).group(1)),
            "jsonl": jsonl,
        }
        script = "'use strict';\n" + proto_block() + "\n" + HARNESS
        r = subprocess.run([NODE, "-e", script], input=json.dumps(job), capture_output=True, text=True, timeout=60)
        if r.returncode != 0:
            raise AssertionError("node failed:\n" + r.stderr)
        cls.js = json.loads(r.stdout)

    def test_crc_golden(self):
        self.assertEqual(self.js["crc16"], 0x29B1)
        self.assertEqual(self.js["crc32"], 0xCBF43926)

    def test_encode_config_matches_python_and_c_hashes(self):
        for doc, img, js in zip(self.docs, self.images, self.js["images"]):
            self.assertEqual(js, img.hex())
        self.assertEqual(gp.decode_config(bytes.fromhex(self.js["images"][0]))["hash"], 0x43EB6368)
        self.assertEqual(gp.decode_config(bytes.fromhex(self.js["images"][1]))["hash"], 0x97675ED4)
        # the template embedded in the HTML is the HW4 rev 4 config on disk
        self.assertEqual(self.js["embedded"], self.images[1].hex())

    def test_embedded_default_config_matches_template_json(self):
        # parsed-JSON equality also catches _comment/_note drift that the encoded image ignores
        embedded = re.search(r'<script type="application/json" id="defaultConfig">(.*?)</script>',
                             HTML.read_text(), re.S).group(1)
        self.assertEqual(json.loads(embedded), json.loads(HW4.read_text()))

    def test_decode_round_trip(self):
        for img, (re_enc, via_json, h, rev), dec in zip(self.images, self.js["roundtrip"], self.js["decoded"]):
            self.assertEqual(re_enc, img.hex())
            self.assertEqual(via_json, img.hex())  # configToJson -> configFromJson is lossless
            py = gp.decode_config(img)
            self.assertEqual((h, rev), (py["hash"], py["reverse_tx_enabled"]))
            self.assertEqual(dec, py)

    def test_validator_matches_python_on_all_vectors(self):
        got = [v[0] for v in self.js["verdicts"]]
        want = [gp.validate_config(c) for c in self.cfgs]
        self.assertEqual(got, want)
        for code in ("OK", "LOOP", "REV_MULTI_EXIT", "FWD_OUT_COLLISION", "FWD_CONFLICT", "RULE_DLC", "RULE_ID",
                     "REMAP_ID", "PORT_MAP", "RESERVED", "FP_CONFLICT", "COUNT", "RULE_BUS", "RULE_DIR", "FP_BUS",
                     "FP_ID", "FP_DLC"):
            self.assertIn(code, want)
        # offending index + human explanation
        v = dict(zip(want, self.js["verdicts"]))
        self.assertEqual(v["FWD_OUT_COLLISION"][1:4], ["rule", 1, 0])
        self.assertIn("规则 #2（与规则 #1）", v["FWD_OUT_COLLISION"][4])
        self.assertIn("remap_id", v["FWD_OUT_COLLISION"][4])
        self.assertEqual(v["FP_CONFLICT"][1:4], ["fp", 3, 0])
        self.assertEqual(v["PORT_MAP"][1:3], ["map", 1])  # last PORT_MAP vector: [1, 1, 0] -> second entry
        self.assertIn("环路", v["LOOP"][4])

    def test_config_from_json_rejects_like_python(self):
        self.assertEqual(self.js["fromJsonErrors"], ["error"] * 5)
        for d in [dict(base_config_json(), reverse_tx_enabled="yes"), dict(base_config_json(), expected_port_map=["CAN1", "CAN2"])]:
            with self.assertRaises(ValueError):
                gp.config_from_json(d)

    def test_status_identity_and_diagnostics_decode_like_python(self):
        for raw, js in zip(self.status, self.js["status"]):
            self.assertEqual(js, gp.decode_status(raw), len(raw))
        self.assertIn("rev_rejected", self.js["status"][0])
        self.assertNotIn("rev_rejected", self.js["status"][1])
        self.assertEqual(self.js["status"][1]["forwarded"], 9)
        self.assertEqual(self.js["status"][0]["car_tx_ports"], ["CAN2"])
        self.assertEqual(self.js["identity"], [gp.decode_identity(i) for i in self.identity])
        self.assertEqual(self.js["telemetry"], gp.decode_telemetry(self.telemetry))
        self.assertEqual(self.js["bbState"], gp.decode_blackbox_state(self.bb_state))
        st, start, recs = gp.decode_blackbox_page(self.bb_page)
        self.assertEqual(self.js["bbPage"], [st, start, recs])
        self.assertEqual(self.js["faults"], gp.decode_faults(self.faults))
        self.assertEqual(self.js["faults"]["snapshots"][0]["bus_off"], ["CAN3"])

    def test_records_and_frames(self):
        self.assertEqual(self.js["records"], [gp.decode_record(r) for r in self.records])
        self.assertEqual(self.js["encRecords"], [r.hex() for r in self.records])
        self.assertEqual(self.js["frames"], [gp.encode_frame(t, s, bytes.fromhex(p)).hex() for t, s, p in
                                             [[0x01, 0, ""], [0x11, 255, "00" * 258], [0x14, 300, "000100"]]])

    def test_frame_parser_split_stream(self):
        parser = gp.FrameParser()
        want = [[["text", d.hex()] if k == "text" else ["frame", d[0], d[1], d[2].hex()] for k, d in parser.feed(c)]
                for c in self.chunks]
        self.assertEqual(self.js["parsed"], want)
        flat = [x for chunk in want for x in chunk if x[0] == "frame"]
        self.assertEqual([f[1] for f in flat], [0x81, gp.EVT_CAN_FRAME, 0x92, gp.RSP_ERROR])  # bad CRC dropped

    def test_unwrap_summary_suggest(self):
        self.assertEqual(self.js["unwrap"], [f["tu"] for f in cli.unwrap(self.unwrap)])
        frames = [dict(f, ext=f.get("ext", False)) for f in self.summary_frames]
        self.assertEqual(self.js["summary"], studio.summarize(frames, 1.0))
        self.assertEqual(sorted(self.js["conflicts"]), [0x100, 0x102, 0x24A])  # same std ID on >1 car port
        base_s, hw4_24a, hw4_399 = self.js["suggest"]
        self.assertEqual(base_s, 0x620)
        used = {gp.c3_id(r) for r in gp.config_from_json(self.hw4_doc)["rules"]}
        for s in (hw4_24a, hw4_399):
            self.assertTrue(0x600 <= s <= 0x7DF and s not in used, hex(s))
        self.assertEqual(len(self.js["jsonl"]["frames"]), 5)
        self.assertAlmostEqual(self.js["jsonl"]["duration"], 0.4)

    def test_no_ota_command_in_js_engine(self):
        self.assertNotIn("ENTER_OTA", self.js["cmds"])
        self.assertNotIn(0x20, self.js["cmds"].values())

    def test_t2can_direct_and_ui_states(self):
        page = HTML.read_text()
        classes = page[page.index("class FrameLink"):page.index("async function connectSerial")]
        conn = page[page.index("function updateConn()"):page.index("// ============================================================ status tab")]
        render = page[page.index("async function refreshT2can"):page.index("// ============================================================ tabs + wiring")]
        harness = r"""
const assert = require('node:assert/strict');
const nodes = new Map(), S = {api: null}, CAPS = {}, esc = String;
function $(id) {
  if (!nodes.has(id)) nodes.set(id, {textContent: '', disabled: false, children: [],
    replaceChildren() {this.children = [];}, append(...v) {this.children.push(...v);} });
  return nodes.get(id);
}
const document = {createElement: () => ({})}, hx = GW.hexId;
const status = $('#t2canStatus'), values = $('#t2canValues');
let mode = 'good';
const link = new FrameLink(packet => {
  const [{type, seq, payload}] = new GW.FrameParser().feed(packet);
  let reply = [0], kind = type | GW.RSP_FLAG;
  if (type === GW.CMD.GET_T2CAN) {
    if (mode === 'old') {kind = GW.RSP_ERROR; reply = [3, type];}
    else if (mode === 'mcu2') reply = [6];
    else if (mode === 'malformed') reply = [0, 2, 1];
    else {
      reply = new Uint8Array(43);
      reply.set([0, 1, mode === 'blocked' ? 0 : 1, 25, 0, 2]);
      for (let i = 1; i < 5; ++i) reply.set([255, 255], 3 + 8*i);
    }
  } else if (type === GW.CMD.CFG_COMMIT) {
    reply = mode === 'commit-error' ? [10, 0, 0, 0, 0, 0] : [0, 0, 0, 0, 0, 0];
  } else if (type === GW.CMD.CFG_READ_CHUNK) {
    const pos = GW.rd16(payload, 0);
    reply = GW.concat([0], GW.u16le(pos), GW.u16le(984), new Uint8Array(Math.min(256, 984 - pos)));
  }
  const response = GW.encodeFrame(kind, seq, reply);
  link.feed(response.slice(0, 4));
  link.feed(response.slice(4));
});
(async () => {
  await refreshT2can();
  assert.equal(values.children.length, 0);
  updateConn();
  assert.equal(status.textContent, '未连接网关');
  let resolveRead, reads = 0;
  S.api = {t2can() { reads++; return new Promise(resolve => { resolveRead = resolve; }); }};
  updateConn();
  assert.match(status.textContent, /已连接/);
  const pending = refreshT2can();
  updateConn();
  assert.equal($('#btnT2can').disabled, true);
  await refreshT2can();
  assert.equal(reads, 1);
  resolveRead({supported: false});
  await pending;
  assert.equal($('#btnT2can').disabled, false);
  S.api = new DirectApi(link, 'USB');
  await refreshT2can();
  assert.equal(status.textContent, '已读取快照');
  assert.match(values.children[1].textContent, /^2 · 25 ms/);
  assert.equal(values.children[3].textContent, '无新鲜样本');
  for (const [next, expected] of [['blocked', /模板端口/], ['old', /没有 GET_T2CAN/],
                                 ['mcu2', /不支持/], ['malformed', /读取失败/]]) {
    mode = next;
    await refreshT2can();
    assert.match(status.textContent, expected);
    assert.equal(values.children.length, 0);
  }
  S.api = {features: async inputs => {assert.deepEqual(inputs, [4, 1]); return [0, 4, 40, 2, 0, 0, 0, 0];}};
  await refreshFeatures([4, 1]);
  assert.equal($('#hilReq2').checked, true);
  assert.equal($('#hilReq7').checked, false);
  assert.equal($('#benchTarget').value, '40');
  assert.match($('#benchStatus').textContent, /Flash 已保存.*2/);
  S.api = {features: async inputs => {assert.deepEqual(inputs, [256, 1]); return [0, 0x80, 40, 3, 0, 0, 0, 0x03];}};
  await refreshFeatures([256, 1]);
  assert.equal($('#hilReq7').checked, true);
  assert.equal($('#hilReq8').checked, true);
  assert.equal($('#hilReq9').checked, true);
  const payload = new Uint8Array(52);
  payload.set([0, 1, 1, 1]);
  S.api = {thermal: async enabled => { assert.equal(enabled, true); return payload; }};
  await refreshThermal(true);
  assert.equal($('#thermalEnabled').checked, true);
  assert.equal($('#thermalValues').children.length, 12);
  assert.match($('#thermalValues').children[5].textContent, /0 W/);
  S.api = {thermal: async () => {throw new Error('UNKNOWN_CMD');}};
  await refreshThermal();
  assert.equal($('#thermalEnabled').disabled, true);
  assert.equal($('#thermalValues').children.length, 0);
  S.api = new DirectApi(link, 'USB');
  const image = new Uint8Array(984).fill(1);
  mode = 'commit-error';
  await assert.rejects(S.api.writeConfig(image), /CFG_COMMIT 失败/);
  mode = 'readback-mismatch';
  await assert.rejects(S.api.writeConfig(image), /回读镜像与写入镜像不一致/);
})().catch(e => { console.error(e); process.exitCode = 1; });
"""
        r = subprocess.run([NODE, "-e", proto_block() + classes + conn + render + harness],
                           capture_output=True, text=True, timeout=20)
        self.assertEqual(r.returncode, 0, r.stderr)

    def test_full_page_script_parses(self):
        scripts = re.findall(r"<script>(.*?)</script>", HTML.read_text(), re.S)
        self.assertEqual(len(scripts), 1)
        self.assertNotRegex(HTML.read_text(), r"""(?:src|href)=["']https?://""")  # zero external resources
        with tempfile.NamedTemporaryFile("w", suffix=".js", delete=False) as fh:
            fh.write(scripts[0])
        try:
            r = subprocess.run([NODE, "--check", fh.name], capture_output=True, text=True, timeout=30)
            self.assertEqual(r.returncode, 0, r.stderr)
        finally:
            os.unlink(fh.name)


class BridgeTests(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.dev_dir = self.tmp / "dev"
        self.dev_dir.mkdir()
        frames = [{"ts_us": 1000 * i, "port": 1 + i % 4, "id": 0x24A if i % 4 < 2 else 0x100 + i % 3, "ext": False,
                   "rtr": False, "dlc": 8, "data": "0102030405060708"} for i in range(60)]
        self.dev = MockDevice(role=1, streamed=frames)
        self.dev2 = MockDevice(role=2, serial=SN2)
        os.symlink(self.dev.path, self.dev_dir / f"cu.usbmodem{SN1}1")
        os.symlink(self.dev2.path, self.dev_dir / f"cu.usbmodem{SN2}1")
        (self.dev_dir / "null").touch()  # not a serial port pattern: never listed
        self.server = studio.make_server("127.0.0.1", 0, str(self.dev_dir))
        self.base = f"http://127.0.0.1:{self.server.server_address[1]}"
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.server.session.disconnect()
        self.dev.close()
        self.dev2.close()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def call(self, path, body=None, headers=None, raw=False):
        data = None if body is None else (body if isinstance(body, bytes) else json.dumps(body).encode())
        req = urllib.request.Request(self.base + path, data=data, method="GET" if body is None else "POST",
                                     headers={"Content-Type": "application/json", **(headers or {})} if body is not None else (headers or {}))
        try:
            with urllib.request.urlopen(req, timeout=30) as r:
                payload = r.read()
                return r.status, payload if raw else json.loads(payload)
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read() or b"{}")

    def test_end_to_end(self):
        code, page = self.call("/", raw=True)
        self.assertEqual(code, 200)
        self.assertIn(b"GW_PROTO_START", page)
        self.assertEqual(self.call("/index.html", raw=True)[1], page)
        code, doc = self.call("/api/default-config")
        self.assertEqual((code, doc["revision"]), (200, 4))

        code, info = self.call("/api/info")
        self.assertEqual(code, 200)
        self.assertEqual(info["service"], "sanpo-gw-studio")
        self.assertEqual([p["name"] for p in info["ports"]], sorted([f"cu.usbmodem{SN2}1", f"cu.usbmodem{SN1}1"]))
        self.assertIsNone(info["connected"])
        self.assertEqual(self.call("/api/ports")[1]["ports"], info["ports"])
        self.assertEqual(self.call("/api/status")[0], 409)  # not connected yet

        self.assertEqual(self.call("/api/connect", {"port": "/etc/passwd"})[0], 400)
        self.assertEqual(self.call("/api/connect", {"port": "null"})[0], 400)
        code, r = self.call("/api/connect", {"port": f"cu.usbmodem{SN1}1"})
        self.assertEqual((code, r["port"]), (200, f"cu.usbmodem{SN1}1"))
        self.assertEqual(self.call("/api/info")[1]["connected"], f"cu.usbmodem{SN1}1")

        code, ident = self.call("/api/identity")
        self.assertEqual((code, ident["role"], ident["serial"], ident["config_hash"]), (200, "MCU1", SN1, "0x00000000"))
        code, st = self.call("/api/status")
        self.assertEqual(code, 200)
        self.assertEqual((st["rev_forwarded"], st["rev_rejected"], st["car_tx_ports"]), (5, 6, ["CAN2", "CAN3"]))
        self.assertEqual(st["port_of_bus"], {"LOGICAL_BUS_1": "CAN3", "LOGICAL_BUS_2": "CAN1", "LOGICAL_BUS_3": "CAN2"})
        self.assertEqual(self.call("/api/config")[1]["error"], "device error")  # NO_CONFIG yet

        # invalid: two forward rules onto one C3 ID -> 400, device untouched
        doc = base_config_json()
        doc["rules"].append({"dir": "forward", "src": "LOGICAL_BUS_3", "dst": "C3", "can_id": "0x300", "remap_id": "0x121", "dlc": 8})
        code, r = self.call("/api/config", doc)
        self.assertEqual((code, r["error"]), (400, "FWD_OUT_COLLISION"))
        self.assertIsNone(self.dev.image)
        self.assertEqual(self.call("/api/config", {"image": "00" * 984})[0], 400)
        bad = bytearray(gp.encode_config(gp.config_from_json(base_config_json())))
        bad[30] ^= 1
        self.assertEqual(self.call("/api/config", {"image": bad.hex()})[0], 400)  # CRC
        self.assertIsNone(self.dev.image)

        # valid HW4 rev 4 (human JSON) with byte-for-byte read-back
        hw4 = json.loads(HW4.read_text())
        code, r = self.call("/api/config", hw4)
        self.assertEqual(code, 200, r)
        self.assertEqual((r["hash"], r["verified"], r["bytes"], r["reverse_tx_enabled"]), ("0x97675ED4", True, 984, True))
        self.assertIn("Reverse TX: ENABLED", r["summary"])
        self.assertEqual(self.dev.image, gp.encode_config(gp.config_from_json(hw4)))
        code, r = self.call("/api/config")
        self.assertEqual((code, r["hash"]), (200, "0x97675ED4"))
        self.assertEqual(bytes.fromhex(r["image"]), self.dev.image)
        self.assertEqual(len(r["config"]["rules"]), 44)
        # the UI path: raw image hex
        img = gp.encode_config(gp.config_from_json(base_config_json()))
        code, r = self.call("/api/config", {"image": img.hex()})
        self.assertEqual((code, r["hash"]), (200, "0x43EB6368"))
        self.assertEqual(self.dev.image, img)

        code, tel = self.call("/api/telemetry")
        self.assertEqual(code, 200)
        self.assertEqual(tel["entries"][0], {"logical_bus": "LOGICAL_BUS_1", "can_id": "0x24A", "dlc": 8,
                                             "data": "0001020304050607", "rx_count": 12, "age_ms": 1000})
        code, f = self.call("/api/faults")
        self.assertEqual((code, f["valid_slots"], f["snapshots"][0]["reason"]), (200, 1, "BUS_OFF"))

        code, bb = self.call("/api/blackbox", {"op": "freeze"})
        self.assertEqual((code, bb["state"]), (200, {"frozen": True, "reason": "MANUAL", "count": 30}))
        code, bb = self.call("/api/blackbox", {"op": "read"})
        self.assertEqual((code, len(bb["frames"]), bb["frames"][29]["data"]), (200, 30, "1d00000000000000"))
        self.assertEqual(self.call("/api/blackbox", {"op": "resume"})[1]["state"]["frozen"], False)
        self.assertEqual(self.call("/api/blackbox", {"op": "clear"})[1]["state"]["count"], 0)
        self.assertEqual(self.call("/api/blackbox", {"op": "ota"})[0], 400)

        code, cap = self.call("/api/capture", {"duration": 0.5, "ports": [1, 2, 3, 4]})
        self.assertEqual(code, 200, cap)
        self.assertEqual((cap["total"], len(cap["frames"]), cap["truncated"]), (60, 60, False))
        rows = {(r["port"], r["id"]): r for r in cap["summary"]}
        self.assertEqual(rows[(1, 0x24A)]["count"], 15)
        self.assertEqual(rows[(2, 0x24A)]["dlcs"], [8])
        self.assertFalse(self.dev.capture)  # capture stopped afterwards
        self.assertEqual(self.call("/api/capture", {"duration": 99})[0], 400)
        self.assertEqual(self.call("/api/capture", {"duration": 1, "ports": [5]})[0], 400)

        # MCU2 has no diagnostics store / config writes: device errors are reported, not crashes
        self.assertEqual(self.call("/api/connect", {"port": f"cu.usbmodem{SN2}1"})[0], 200)
        self.assertEqual(self.call("/api/identity")[1]["role"], "MCU2")
        self.assertEqual(self.call("/api/telemetry")[0], 502)
        self.assertEqual(self.call("/api/config", hw4)[0], 502)

        code, r = self.call("/api/disconnect", {})
        self.assertEqual((code, r["ok"]), (200, True))
        self.assertEqual(self.call("/api/status")[0], 409)
        self.assertFalse(self.dev.ota_requested or self.dev2.ota_requested)

    def test_t2can_and_config_readback_errors(self):
        self.assertEqual(self.call("/api/t2can")[0], 409)
        self.assertEqual(self.call("/api/connect", {"port": f"cu.usbmodem{SN1}1"})[0], 200)
        code, status = self.call("/api/t2can")
        self.assertEqual(code, 200)
        self.assertEqual(status["signals"]["behavior"], {"age_ms": 25, "raw": 2, "detail": 0})
        self.assertIsNone(status["signals"]["visualization"])
        self.assertEqual(self.call("/api/t2can", {"enabled": True})[0], 404)
        bench = "/api/features"
        self.assertEqual(self.call(bench, {"inputs": [7, True]})[0], 400)
        code, state = self.call(bench, {"bit": 4, "value": 1})
        self.assertEqual((code, bytes.fromhex(state["payload"])[1]), (200, 4))
        self.assertEqual(self.call(bench), (200, state))
        path = "/api/t2can/thermal"
        self.assertEqual(self.call(path, {"enabled": 1})[0], 400)
        code, result = self.call(path, {"enabled": True})
        self.assertEqual((code, bytes.fromhex(result["payload"])[3]), (200, 1))
        self.assertEqual(self.call(path), (200, result))
        self.assertEqual(self.call(path, {"enabled": False})[1]["payload"][6:8], "00")
        self.dev.t2can = None
        self.assertIn("UNKNOWN_CMD", self.call("/api/t2can")[1]["detail"])
        self.dev.t2can = bytes([0, 2, 1])
        self.assertEqual(self.call("/api/t2can")[0], 502)

        doc = base_config_json()
        previous = gp.encode_config(gp.config_from_json(doc))
        self.dev.readback_override = previous
        code, failure = self.call("/api/config", dict(doc, revision=doc["revision"] + 1))
        self.assertEqual((code, failure["error"]), (502, "readback mismatch"))
        self.assertEqual(self.call("/api/connect", {"port": f"cu.usbmodem{SN2}1"})[0], 200)
        self.assertEqual(self.call("/api/t2can"), (200, {"supported": False, "available": False, "signals": {}}))

    def test_no_ota_and_request_guards(self):
        self.call("/api/connect", {"port": f"cu.usbmodem{SN1}1"})
        for path in ("/api/ota", "/api/enter_ota", "/api/dfu", "/api/shell", "/api/exec"):
            self.assertEqual(self.call(path, {"role": 1})[0], 404, path)
            self.assertEqual(self.call(path)[0], 404, path)
        self.assertFalse(self.dev.ota_requested)
        src = (GW / "host/sanpo_gw_studio.py").read_text()
        self.assertNotIn('request("ENTER_OTA"', src)
        self.assertNotIn("AT+OTA", src)
        # CSRF / DNS-rebinding guards
        self.assertEqual(self.call("/api/disconnect", b"{}", headers={"Content-Type": "text/plain"})[0], 415)
        self.assertEqual(self.call("/api/disconnect", {}, headers={"Origin": "http://evil.example"})[0], 403)
        self.assertEqual(self.call("/api/info", headers={"Host": "evil.example:8765"})[0], 403)
        self.assertEqual(self.call("/api/info", headers={"Origin": self.base})[0], 200)


if __name__ == "__main__":
    unittest.main()
