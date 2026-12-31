"""Standalone unit & integration tests for rosbag2_to_hull6.py (zero external deps)."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import sqlite3
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import rosbag2_to_hull6 as conv  # noqa: E402


ROBOT_URDF = b"""<?xml version="1.0"?>
<robot name="public_test_hand">
  <link name="base_link"/>
  <link name="arm_link"/>
  <link name="jaw_link"/>
  <joint name="arm_pitch" type="revolute">
    <parent link="base_link"/><child link="arm_link"/>
    <limit lower="-1.5" upper="1.5" effort="20.0" velocity="3.0"/>
  </joint>
  <joint name="jaw_slide" type="prismatic">
    <parent link="arm_link"/><child link="jaw_link"/>
    <limit lower="0.0" upper="0.08" effort="50.0" velocity="0.5"/>
  </joint>
</robot>
"""


def _cdr_joint_state(stamp_ns, names, pos, vel=None, eff=None):
    buf = bytearray(struct.pack(">HH", 0x0001, 0))
    def align(n):
        rem = (len(buf) - 4) % n
        if rem:
            buf.extend(b"\x00" * (n - rem))
    def u32(v):
        align(4)
        buf.extend(struct.pack("<I", v))
    def s(text):
        raw = text.encode("utf-8") + b"\x00"
        u32(len(raw))
        buf.extend(raw)
    align(4)
    buf.extend(struct.pack("<iI", stamp_ns // 1_000_000_000, stamp_ns % 1_000_000_000))
    s("base_link")
    u32(len(names))
    for n in names:
        s(n)
    for seq in (pos, vel or [], eff or []):
        u32(len(seq))
        if seq:
            align(8)
            for v in seq:
                buf.extend(struct.pack("<d", v))
    return bytes(buf)


def _mcap_str(s):
    b = s.encode("utf-8")
    return struct.pack("<I", len(b)) + b


def _mcap_rec(op, payload):
    return bytes([op]) + struct.pack("<Q", len(payload)) + payload


class Rosbag2ConverterTests(unittest.TestCase):
    def test_mcap_and_db3_roundtrip(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            urdf = root / "robot.urdf"
            urdf.write_bytes(ROBOT_URDF)

            t0 = 1_700_000_000_000_000_000
            inner = bytearray()
            inner.extend(_mcap_rec(0x03, struct.pack("<H", 1) + _mcap_str("sensor_msgs/msg/JointState") + _mcap_str("ros2msg") + struct.pack("<I", 0)))
            inner.extend(_mcap_rec(0x04, struct.pack("<HH", 1, 1) + _mcap_str("/joint_states") + _mcap_str("cdr") + struct.pack("<I", 0)))
            for i in range(5):
                ts = t0 + i * 20_000_000
                payload = _cdr_joint_state(ts, ["arm_pitch", "jaw_slide"], [0.0 if i == 0 else (math.nan if i == 2 else 0.1 * i), 0.02 + 0.001 * i], [0.2, 0.01], [1.5, 4.0])
                inner.extend(_mcap_rec(0x05, struct.pack("<HIQQ", 1, i + 1, ts, ts) + payload))
            raw_inner = bytes(inner)
            crc = zlib.crc32(raw_inner) & 0xFFFFFFFF
            chunk = struct.pack("<QQQI", t0, t0 + 80_000_000, len(raw_inner), crc) + _mcap_str("") + struct.pack("<Q", len(raw_inner)) + raw_inner
            mcap = root / "sample.mcap"
            mcap.write_bytes(conv.MCAP_MAGIC + _mcap_rec(0x06, chunk) + _mcap_rec(0x0C, struct.pack("<I", 0)) + conv.MCAP_MAGIC)

            out_mcap = root / "out_mcap"
            summary = conv.convert_rosbag2(bag_path=mcap, urdf_path=urdf, out_dir=out_mcap)
            self.assertEqual(summary["samples"], 5)
            self.assertEqual(summary["missing_positions"], {"arm_pitch": 1, "jaw_slide": 0})
            manifest = json.loads((out_mcap / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["schema_version"], "hull6.recorded_joint_positions/v1")
            self.assertEqual(manifest["robot_urdf_sha256"], hashlib.sha256(ROBOT_URDF).hexdigest())
            self.assertEqual(manifest["trace_sha256"], hashlib.sha256((out_mcap / "trace.jsonl").read_bytes()).hexdigest())
            self.assertEqual(manifest["joints"]["arm_pitch"]["position"]["unit"], "rad")
            self.assertEqual(manifest["joints"]["jaw_slide"]["position"]["unit"], "m")

            # Also verify .db3 CLI execution
            db3 = root / "sample.db3"
            conn = sqlite3.connect(db3)
            conn.execute("CREATE TABLE topics (id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT, offered_qos_profiles TEXT)")
            conn.execute("CREATE TABLE messages (id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB)")
            conn.execute("INSERT INTO topics VALUES (1, '/joint_states', 'sensor_msgs/msg/JointState', 'cdr', '')")
            for i in range(3):
                ts = t0 + i * 10_000_000
                conn.execute("INSERT INTO messages (topic_id, timestamp, data) VALUES (1, ?, ?)", (ts, _cdr_joint_state(ts, ["arm_pitch"], [0.05 * i])))
            conn.commit()
            conn.close()

            out_db3 = root / "out_db3"
            res = subprocess.run(
                [sys.executable, str(ROOT / "rosbag2_to_hull6.py"), str(db3), "--urdf", str(urdf), "--out-dir", str(out_db3), "--json"],
                check=True, capture_output=True, text=True,
            )
            self.assertEqual(json.loads(res.stdout)["samples"], 3)

    def test_local_audit_mode_clean_and_defects(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            urdf = root / "robot.urdf"
            urdf.write_bytes(ROBOT_URDF)

            t0 = 1_700_000_000_000_000_000
            db_bad = root / "defects.db3"
            conn = sqlite3.connect(db_bad)
            conn.execute("CREATE TABLE topics (id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT, offered_qos_profiles TEXT)")
            conn.execute("CREATE TABLE messages (id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB)")
            conn.execute("INSERT INTO topics VALUES (1, '/joint_states', 'sensor_msgs/msg/JointState', 'cdr', '')")
            rows = [
                (0, 0.1, 0.01),
                (20, 0.2, 0.02),
                (20, 0.25, 0.02),   # non-monotonic
                (40, 0.3, 0.02),    # freeze 1..5
                (60, 0.3, 0.02),
                (80, 0.3, 0.02),
                (100, 0.3, 0.02),
                (120, 0.3, 0.02),
                (140, 45.0, 0.03),  # degrees instead of radians + > URDF upper limit
            ]
            for ms, p1, p2 in rows:
                ts = t0 + ms * 1_000_000
                conn.execute("INSERT INTO messages (topic_id, timestamp, data) VALUES (1, ?, ?)", (ts, _cdr_joint_state(ts, ["arm_pitch", "jaw_slide"], [p1, p2])))
            conn.commit()
            conn.close()

            res = subprocess.run(
                [sys.executable, str(ROOT / "rosbag2_to_hull6.py"), str(db_bad), "--audit", "--urdf", str(urdf), "--json"],
                check=False, capture_output=True, text=True,
            )
            self.assertEqual(res.returncode, 1)
            report = json.loads(res.stdout)
            self.assertEqual(report["status"], "issues_found")
            codes = {item["code"] for item in report["issues"]}
            self.assertTrue({"non_monotonic_timestamps", "sensor_freeze", "suspected_degree_units", "urdf_position_limit_exceeded"} <= codes)

            # Human output must never leak private URLs or prices
            res_txt = subprocess.run(
                [sys.executable, str(ROOT / "rosbag2_to_hull6.py"), str(db_bad), "--audit", "--urdf", str(urdf)],
                check=False, capture_output=True, text=True,
            )
            self.assertEqual(res_txt.returncode, 1)
            self.assertIn("https://hull6.com", res_txt.stdout)
            self.assertNotRegex(res_txt.stdout.lower(), r"[a-z0-9-]+\.hull6\.com")
            self.assertNotIn("$", res_txt.stdout)


if __name__ == "__main__":
    unittest.main()
