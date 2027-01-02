#!/usr/bin/env python3
"""Convert ROS 2 rosbag2 recordings (.mcap, .db3, or bag directory) to HULL6 format.

Zero external dependencies: pure Python 3.10+ standard library.
Produces a validated ``manifest.json`` (schema ``hull6.recorded_joint_positions/v1``)
and ``trace.jsonl`` bound to the user's ``robot.urdf``, ready for upload to HULL6.

Supported ROS 2 inputs:
- Single ``.mcap`` file (MCAP v0: uncompressed, ``zstd``, or ``lz4`` chunks)
- Single ``.db3`` file (rosbag2 SQLite3 storage)
- ``rosbag2`` recording directory (with ``metadata.yaml`` or split ``.mcap``/``.db3`` files)

Supported ROS 2 CDR messages:
- ``sensor_msgs/msg/JointState`` (joint positions, velocities, efforts, setpoints)
- ``geometry_msgs/msg/WrenchStamped`` (optional force/torque sensor channels)
- ``std_msgs/msg/Bool``, ``std_msgs/msg/Int32``, ``std_msgs/msg/Float64``, ``std_msgs/msg/Float32``
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from decimal import Decimal
import hashlib
import io
import json
import math
from pathlib import Path
import re
import shutil
import sqlite3
import struct
import subprocess
import sys
from typing import Iterator
from xml.etree import ElementTree
import zlib


SCHEMA_VERSION = "hull6.recorded_joint_positions/v1"
MAX_TRACE_BYTES = 32 * 1024 * 1024
MAX_SAMPLES = 250_000
MAX_JOINT_VALUES = 2_000_000
MAX_URDF_BYTES = 16 * 1024 * 1024
MAX_XML_NODES = 32_768
MAX_XML_DEPTH = 64
MAX_JOINTS = 512

MCAP_MAGIC = b"\x89MCAP0\r\n"
MCAP_OP_HEADER = 0x01
MCAP_OP_FOOTER = 0x02
MCAP_OP_SCHEMA = 0x03
MCAP_OP_CHANNEL = 0x04
MCAP_OP_MESSAGE = 0x05
MCAP_OP_CHUNK = 0x06
MCAP_OP_DATA_END = 0x0C

MAX_MCAP_CHUNK_UNCOMPRESSED = 256 * 1024 * 1024
MAX_MCAP_TOTAL_UNCOMPRESSED = 1024 * 1024 * 1024
MOVING_JOINT_TYPES = {"revolute", "continuous", "prismatic"}
ALL_JOINT_TYPES = MOVING_JOINT_TYPES | {"fixed"}


class RosbagConversionError(ValueError):
    """Raised when the input bag, URDF, or mapping violates contract constraints."""


# ---------------------------------------------------------------------------
# Minimal hardened URDF reader (matches HULL6 urdf_input.py units & limits)
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class UrdfJointInfo:
    name: str
    kind: str
    lower: float | None = None
    upper: float | None = None
    effort: float | None = None
    velocity: float | None = None

    @property
    def units(self) -> tuple[str, str, str]:
        return ("m", "m/s", "N") if self.kind == "prismatic" else ("rad", "rad/s", "N*m")


class _SafeUrdfBuilder(ElementTree.TreeBuilder):
    def __init__(self) -> None:
        super().__init__()
        self.nodes = 0
        self.depth = 0
        self.joints = 0

    def start(self, tag: str, attrs: dict[str, str]):
        self.nodes += 1
        self.depth += 1
        if self.nodes > MAX_XML_NODES or self.depth > MAX_XML_DEPTH:
            raise RosbagConversionError("urdf_xml_structure_limit")
        if tag == "joint" and self.depth == 2:
            self.joints += 1
            if self.joints > MAX_JOINTS:
                raise RosbagConversionError("urdf_joint_limit")
        return super().start(tag, attrs)

    def end(self, tag: str):
        self.depth -= 1
        return super().end(tag)

    def doctype(self, name: str, public_id: str | None, system_id: str | None) -> None:
        raise RosbagConversionError("urdf_document_type_forbidden")


def parse_urdf_moving_joints(urdf_bytes: bytes) -> dict[str, UrdfJointInfo]:
    if len(urdf_bytes) > MAX_URDF_BYTES:
        raise RosbagConversionError("urdf_input_too_large")
    try:
        root = ElementTree.fromstring(
            urdf_bytes, parser=ElementTree.XMLParser(target=_SafeUrdfBuilder())
        )
    except ElementTree.ParseError as exc:
        raise RosbagConversionError(f"urdf_xml_invalid: {exc}") from exc
    if root.tag != "robot":
        raise RosbagConversionError("urdf_robot_root_required")
    moving: dict[str, UrdfJointInfo] = {}
    seen: set[str] = set()
    for node in root.findall("joint"):
        name = (node.get("name") or "").strip()
        kind = (node.get("type") or "").strip()
        if not name or any(ch.isspace() for ch in name):
            raise RosbagConversionError("urdf_joint_name_invalid")
        if name in seen:
            raise RosbagConversionError(f"urdf_duplicate_joint: {name}")
        seen.add(name)
        if kind not in ALL_JOINT_TYPES:
            raise RosbagConversionError(f"urdf_joint_type_unsupported: {name}:{kind}")
        if kind in MOVING_JOINT_TYPES:
            limit_node = node.find("limit")
            def _opt_float(attr: str) -> float | None:
                if limit_node is None:
                    return None
                raw_val = limit_node.get(attr)
                if raw_val is None or not raw_val.strip():
                    return None
                try:
                    num = float(raw_val)
                    return num if math.isfinite(num) else None
                except ValueError:
                    return None
            moving[name] = UrdfJointInfo(
                name=name,
                kind=kind,
                lower=_opt_float("lower"),
                upper=_opt_float("upper"),
                effort=_opt_float("effort"),
                velocity=_opt_float("velocity"),
            )
    if not moving:
        raise RosbagConversionError("urdf_no_moving_joints")
    return moving


# ---------------------------------------------------------------------------
# ROS 2 CDR (XCDR1 & XCDR2) binary message decoders
# ---------------------------------------------------------------------------


class _CdrReader:
    """Zero-dependency ROS 2 CDR1/CDR2 little-endian & big-endian reader."""

    def __init__(self, payload: bytes) -> None:
        if len(payload) < 4:
            raise RosbagConversionError("cdr_payload_too_short")
        rep_id = (payload[0] << 8) | payload[1]
        if rep_id == 0x0001:  # CDR_LE (standard ROS 2)
            self.endian = "<"
            self.max_align = 8
        elif rep_id == 0x0000:  # CDR_BE
            self.endian = ">"
            self.max_align = 8
        elif rep_id in (0x0007, 0x0009):  # XCDR2_LE / D_CDR2_LE
            self.endian = "<"
            self.max_align = 4
        elif rep_id in (0x0006, 0x0008):  # XCDR2_BE / D_CDR2_BE
            self.endian = ">"
            self.max_align = 4
        else:
            raise RosbagConversionError(f"cdr_unsupported_encapsulation: 0x{rep_id:04x}")
        self.buf = memoryview(payload)
        self.base = 4
        self.pos = 4

    def _align(self, size: int) -> None:
        align = min(size, self.max_align)
        if align <= 1:
            return
        rel = self.pos - self.base
        rem = rel % align
        if rem:
            self.pos += align - rem
            if self.pos > len(self.buf):
                raise RosbagConversionError("cdr_truncated_alignment")

    def _take(self, n: int) -> memoryview:
        end = self.pos + n
        if end > len(self.buf):
            raise RosbagConversionError("cdr_truncated_payload")
        chunk = self.buf[self.pos : end]
        self.pos = end
        return chunk

    def read_u8(self) -> int:
        return self._take(1)[0]

    def read_i32(self) -> int:
        self._align(4)
        return struct.unpack_from(self.endian + "i", self.buf, self._advance(4))[0]

    def read_u32(self) -> int:
        self._align(4)
        return struct.unpack_from(self.endian + "I", self.buf, self._advance(4))[0]

    def read_f32(self) -> float:
        self._align(4)
        return struct.unpack_from(self.endian + "f", self.buf, self._advance(4))[0]

    def read_f64(self) -> float:
        self._align(8)
        return struct.unpack_from(self.endian + "d", self.buf, self._advance(8))[0]

    def _advance(self, n: int) -> int:
        start = self.pos
        end = start + n
        if end > len(self.buf):
            raise RosbagConversionError("cdr_truncated_scalar")
        self.pos = end
        return start

    def read_string(self) -> str:
        length = self.read_u32()
        if length == 0:
            return ""
        raw = bytes(self._take(length))
        if raw.endswith(b"\x00"):
            raw = raw[:-1]
        return raw.decode("utf-8", errors="replace")

    def read_string_seq(self) -> list[str]:
        count = self.read_u32()
        if count > 100_000:
            raise RosbagConversionError("cdr_sequence_too_large")
        return [self.read_string() for _ in range(count)]

    def read_f64_seq(self) -> list[float]:
        count = self.read_u32()
        if count == 0:
            return []
        if count > 100_000:
            raise RosbagConversionError("cdr_sequence_too_large")
        self._align(8)
        start = self._advance(count * 8)
        return list(struct.unpack_from(f"{self.endian}{count}d", self.buf, start))

    def read_header(self) -> tuple[int, str]:
        sec = self.read_i32()
        nanosec = self.read_u32()
        frame_id = self.read_string()
        return sec * 1_000_000_000 + nanosec, frame_id


@dataclass(frozen=True)
class JointStateMsg:
    header_stamp_ns: int
    frame_id: str
    names: list[str]
    positions: list[float]
    velocities: list[float]
    efforts: list[float]


@dataclass(frozen=True)
class WrenchMsg:
    header_stamp_ns: int
    frame_id: str
    force: tuple[float, float, float]
    torque: tuple[float, float, float]


def decode_joint_state(payload: bytes) -> JointStateMsg:
    r = _CdrReader(payload)
    stamp_ns, frame_id = r.read_header()
    names = r.read_string_seq()
    positions = r.read_f64_seq()
    velocities = r.read_f64_seq()
    efforts = r.read_f64_seq()
    return JointStateMsg(stamp_ns, frame_id, names, positions, velocities, efforts)


def decode_wrench_stamped(payload: bytes) -> WrenchMsg:
    r = _CdrReader(payload)
    stamp_ns, frame_id = r.read_header()
    fx, fy, fz = r.read_f64(), r.read_f64(), r.read_f64()
    tx, ty, tz = r.read_f64(), r.read_f64(), r.read_f64()
    return WrenchMsg(stamp_ns, frame_id, (fx, fy, fz), (tx, ty, tz))


def decode_scalar_flag(payload: bytes, msg_type: str) -> float | None:
    norm = _normalize_ros_type(msg_type)
    r = _CdrReader(payload)
    if norm == "std_msgs/msg/Bool":
        return 1.0 if r.read_u8() != 0 else 0.0
    if norm == "std_msgs/msg/Int32":
        return float(r.read_i32())
    if norm == "std_msgs/msg/Float64":
        return r.read_f64()
    if norm == "std_msgs/msg/Float32":
        return float(r.read_f32())
    raise RosbagConversionError(f"unsupported_scalar_type: {msg_type}")


def _normalize_ros_type(raw_type: str) -> str:
    text = raw_type.strip()
    if "/msg/" in text:
        return text
    parts = text.split("/")
    if len(parts) == 2:
        return f"{parts[0]}/msg/{parts[1]}"
    return text


# ---------------------------------------------------------------------------
# MCAP v0 and SQLite3 (.db3) readers
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class TopicInfo:
    name: str
    msg_type: str
    encoding: str


@dataclass(frozen=True)
class RawBagMessage:
    topic: str
    msg_type: str
    log_time_ns: int
    data: bytes


def _read_mcap_string(buf: memoryview, pos: int) -> tuple[str, int]:
    if pos + 4 > len(buf):
        raise RosbagConversionError("mcap_truncated_string_len")
    (length,) = struct.unpack_from("<I", buf, pos)
    pos += 4
    if pos + length > len(buf):
        raise RosbagConversionError("mcap_truncated_string")
    return bytes(buf[pos : pos + length]).decode("utf-8", errors="replace"), pos + length


def _decompress_zstd_ctypes(compressed: bytes, expected_size: int) -> bytes | None:
    """Bounded in-process zstd decode via system libzstd.so.1 (works in Landlock sandboxes)."""
    import ctypes

    for lib_name in ("libzstd.so.1", "libzstd.so"):
        try:
            lib = ctypes.CDLL(lib_name)
            break
        except OSError:
            lib = None
    if lib is None:
        return None
    lib.ZSTD_decompress.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_size_t]
    lib.ZSTD_decompress.restype = ctypes.c_size_t
    lib.ZSTD_isError.argtypes = [ctypes.c_size_t]
    lib.ZSTD_isError.restype = ctypes.c_uint
    dst = ctypes.create_string_buffer(expected_size)
    rc = lib.ZSTD_decompress(dst, expected_size, compressed, len(compressed))
    if lib.ZSTD_isError(rc):
        raise RosbagConversionError("mcap_zstd_decode_failed")
    if rc != expected_size:
        raise RosbagConversionError(f"mcap_zstd_size_mismatch: got {rc}, expected {expected_size}")
    return dst.raw


def _decompress_bounded(codec: str, compressed: bytes, expected_size: int) -> bytes:
    if expected_size > MAX_MCAP_CHUNK_UNCOMPRESSED:
        raise RosbagConversionError(
            f"mcap_chunk_too_large: {expected_size} > {MAX_MCAP_CHUNK_UNCOMPRESSED}"
        )
    if codec in ("", "none"):
        if len(compressed) != expected_size:
            raise RosbagConversionError("mcap_chunk_size_mismatch")
        return compressed
    if codec == "zstd":
        try:
            import zstandard  # type: ignore

            dctx = zstandard.ZstdDecompressor()
            with dctx.stream_reader(io.BytesIO(compressed)) as reader:
                out = reader.read(expected_size + 1)
        except ImportError:
            ctypes_out = _decompress_zstd_ctypes(compressed, expected_size)
            if ctypes_out is not None:
                return ctypes_out
            zstd_bin = shutil.which("zstd")
            if not zstd_bin:
                raise RosbagConversionError(
                    "mcap_zstd_unavailable: install `zstd` CLI or `pip install zstandard`"
                )
            proc = subprocess.Popen(
                [zstd_bin, "-dc", "--no-progress"],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
            assert proc.stdin is not None and proc.stdout is not None and proc.stderr is not None
            try:
                proc.stdin.write(compressed)
                proc.stdin.close()
                out = proc.stdout.read(expected_size + 1)
                if len(out) > expected_size:
                    proc.kill()
                    proc.wait(timeout=5)
                    raise RosbagConversionError("mcap_zstd_size_overflow")
                err = proc.stderr.read(4096)
                rc = proc.wait(timeout=30)
            except Exception:
                proc.kill()
                proc.wait(timeout=5)
                raise
            if rc != 0:
                raise RosbagConversionError(
                    f"mcap_zstd_decode_failed: {err.decode('utf-8', errors='replace').strip()}"
                )
        if len(out) != expected_size:
            raise RosbagConversionError(
                f"mcap_zstd_size_mismatch: got {len(out)}, expected {expected_size}"
            )
        return out
    if codec == "lz4":
        try:
            import lz4.frame  # type: ignore

            dctx = lz4.frame.LZ4FrameDecompressor()
            out = dctx.decompress(compressed, max_length=expected_size + 1)
            if len(out) > expected_size or not dctx.eof:
                raise RosbagConversionError("mcap_lz4_size_overflow")
        except ImportError:
            lz4_bin = shutil.which("lz4")
            if not lz4_bin:
                raise RosbagConversionError(
                    "mcap_lz4_unavailable: install `lz4` CLI or `pip install lz4`"
                )
            proc = subprocess.Popen(
                [lz4_bin, "-dc"],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
            assert proc.stdin is not None and proc.stdout is not None and proc.stderr is not None
            try:
                proc.stdin.write(compressed)
                proc.stdin.close()
                out = proc.stdout.read(expected_size + 1)
                if len(out) > expected_size:
                    proc.kill()
                    proc.wait(timeout=5)
                    raise RosbagConversionError("mcap_lz4_size_overflow")
                err = proc.stderr.read(4096)
                rc = proc.wait(timeout=30)
            except Exception:
                proc.kill()
                proc.wait(timeout=5)
                raise
            if rc != 0:
                raise RosbagConversionError(
                    f"mcap_lz4_decode_failed: {err.decode('utf-8', errors='replace').strip()}"
                )
        if len(out) != expected_size:
            raise RosbagConversionError(
                f"mcap_lz4_size_mismatch: got {len(out)}, expected {expected_size}"
            )
        return out
    raise RosbagConversionError(f"mcap_unsupported_compression: {codec}")


def _parse_mcap_records_buffer(
    buf: memoryview,
    schemas: dict[int, tuple[str, str]],
    channels: dict[int, TopicInfo],
) -> Iterator[RawBagMessage]:
    pos = 0
    total = len(buf)
    while pos < total:
        if pos + 9 > total:
            raise RosbagConversionError("mcap_truncated_record_header")
        opcode = buf[pos]
        (length,) = struct.unpack_from("<Q", buf, pos + 1)
        pos += 9
        if pos + length > total:
            raise RosbagConversionError("mcap_truncated_record_body")
        rec = buf[pos : pos + length]
        pos += length
        if opcode == MCAP_OP_SCHEMA:
            if len(rec) < 2:
                raise RosbagConversionError("mcap_invalid_schema")
            (schema_id,) = struct.unpack_from("<H", rec, 0)
            name, cur = _read_mcap_string(rec, 2)
            encoding, _ = _read_mcap_string(rec, cur)
            schemas[schema_id] = (name, encoding)
        elif opcode == MCAP_OP_CHANNEL:
            if len(rec) < 4:
                raise RosbagConversionError("mcap_invalid_channel")
            channel_id, schema_id = struct.unpack_from("<HH", rec, 0)
            topic, cur = _read_mcap_string(rec, 4)
            msg_encoding, _ = _read_mcap_string(rec, cur)
            schema_name = schemas.get(schema_id, ("", ""))[0]
            channels[channel_id] = TopicInfo(
                name=topic,
                msg_type=_normalize_ros_type(schema_name),
                encoding=msg_encoding,
            )
        elif opcode == MCAP_OP_MESSAGE:
            if len(rec) < 22:
                raise RosbagConversionError("mcap_invalid_message")
            channel_id, _seq, log_time_ns, _pub_time_ns = struct.unpack_from("<HIQQ", rec, 0)
            info = channels.get(channel_id)
            if info is None:
                continue
            yield RawBagMessage(
                topic=info.name,
                msg_type=info.msg_type,
                log_time_ns=log_time_ns,
                data=bytes(rec[22:]),
            )


def iter_mcap_messages(path: Path) -> Iterator[RawBagMessage]:
    schemas: dict[int, tuple[str, str]] = {}
    channels: dict[int, TopicInfo] = {}
    total_decompressed = 0
    with path.open("rb") as fh:
        magic = fh.read(8)
        if magic != MCAP_MAGIC:
            raise RosbagConversionError(f"mcap_invalid_magic: {path.name}")
        while True:
            hdr = fh.read(9)
            if not hdr:
                break
            if len(hdr) == 8 and hdr == MCAP_MAGIC:
                break
            if len(hdr) < 9:
                raise RosbagConversionError("mcap_truncated_record_header")
            opcode = hdr[0]
            (length,) = struct.unpack("<Q", hdr[1:9])
            if opcode in (MCAP_OP_DATA_END, MCAP_OP_FOOTER):
                break
            if opcode == MCAP_OP_CHUNK:
                if length > MAX_MCAP_CHUNK_UNCOMPRESSED + 1024:
                    raise RosbagConversionError("mcap_chunk_record_too_large")
                body = fh.read(length)
                if len(body) != length:
                    raise RosbagConversionError("mcap_truncated_chunk")
                mv = memoryview(body)
                if len(mv) < 28:
                    raise RosbagConversionError("mcap_chunk_header_truncated")
                _start_t, _end_t, uncompressed_size, uncompressed_crc = struct.unpack_from(
                    "<QQQI", mv, 0
                )
                compression, cur = _read_mcap_string(mv, 28)
                if cur + 8 > len(mv):
                    raise RosbagConversionError("mcap_chunk_records_len_truncated")
                (records_len,) = struct.unpack_from("<Q", mv, cur)
                cur += 8
                if cur + records_len > len(mv):
                    raise RosbagConversionError("mcap_chunk_records_truncated")
                total_decompressed += uncompressed_size
                if total_decompressed > MAX_MCAP_TOTAL_UNCOMPRESSED:
                    raise RosbagConversionError("mcap_total_uncompressed_limit_exceeded")
                raw_records = _decompress_bounded(
                    compression, bytes(mv[cur : cur + records_len]), uncompressed_size
                )
                if uncompressed_crc != 0:
                    actual_crc = zlib.crc32(raw_records) & 0xFFFFFFFF
                    if actual_crc != uncompressed_crc:
                        raise RosbagConversionError(
                            f"mcap_chunk_crc_mismatch: 0x{actual_crc:08x} != 0x{uncompressed_crc:08x}"
                        )
                yield from _parse_mcap_records_buffer(memoryview(raw_records), schemas, channels)
            elif opcode in (MCAP_OP_SCHEMA, MCAP_OP_CHANNEL, MCAP_OP_MESSAGE):
                if length > MAX_MCAP_CHUNK_UNCOMPRESSED:
                    raise RosbagConversionError("mcap_record_too_large")
                body = fh.read(length)
                if len(body) != length:
                    raise RosbagConversionError("mcap_truncated_record")
                rec_buf = bytes([opcode]) + struct.pack("<Q", length) + body
                yield from _parse_mcap_records_buffer(memoryview(rec_buf), schemas, channels)
            else:
                fh.seek(length, io.SEEK_CUR)


def iter_db3_messages(path: Path) -> Iterator[RawBagMessage]:
    uri = f"file:{path.resolve()}?mode=ro"
    conn = sqlite3.connect(uri, uri=True)
    try:
        cur = conn.cursor()
        topics: dict[int, TopicInfo] = {}
        for tid, name, msg_type, ser_fmt in cur.execute(
            "SELECT id, name, type, serialization_format FROM topics"
        ):
            topics[int(tid)] = TopicInfo(
                name=str(name),
                msg_type=_normalize_ros_type(str(msg_type)),
                encoding=str(ser_fmt or "cdr"),
            )
        for tid, ts_ns, data in cur.execute(
            "SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp ASC, id ASC"
        ):
            info = topics.get(int(tid))
            if info is None:
                continue
            yield RawBagMessage(
                topic=info.name,
                msg_type=info.msg_type,
                log_time_ns=int(ts_ns),
                data=bytes(data),
            )
    except sqlite3.Error as exc:
        raise RosbagConversionError(f"db3_read_error: {exc}") from exc
    finally:
        conn.close()


def resolve_bag_files(bag_path: Path) -> list[Path]:
    if not bag_path.exists():
        raise RosbagConversionError(f"bag_path_not_found: {bag_path}")
    if bag_path.is_file():
        suffix = bag_path.suffix.lower()
        if suffix not in (".mcap", ".db3"):
            raise RosbagConversionError(f"bag_extension_unsupported: {bag_path.name}")
        return [bag_path]
    if not bag_path.is_dir():
        raise RosbagConversionError(f"bag_path_invalid: {bag_path}")
    base = bag_path.resolve()
    metadata = base / "metadata.yaml"
    files: list[Path] = []
    if metadata.is_file():
        in_paths = False
        for line in metadata.read_text(encoding="utf-8", errors="replace").splitlines():
            stripped = line.strip()
            if stripped.startswith("relative_file_paths:"):
                in_paths = True
                continue
            if in_paths:
                if stripped.startswith("- "):
                    rel = stripped[2:].strip().strip('"').strip("'")
                    candidate = (base / rel).resolve()
                    try:
                        candidate.relative_to(base)
                    except ValueError as exc:
                        raise RosbagConversionError(f"bag_metadata_path_escape: {rel}") from exc
                    if candidate.is_file() and candidate.suffix.lower() in (".mcap", ".db3"):
                        files.append(candidate)
                elif stripped and not stripped.startswith("#"):
                    in_paths = False
    if not files:
        files = sorted(
            [p for p in base.iterdir() if p.is_file() and p.suffix.lower() in (".mcap", ".db3")]
        )
    if not files:
        raise RosbagConversionError(f"bag_directory_contains_no_mcap_or_db3: {bag_path}")
    return files


def iter_bag_messages(bag_path: Path) -> Iterator[RawBagMessage]:
    for file_path in resolve_bag_files(bag_path):
        if file_path.suffix.lower() == ".mcap":
            yield from iter_mcap_messages(file_path)
        else:
            yield from iter_db3_messages(file_path)


# ---------------------------------------------------------------------------
# Inspection & Conversion to HULL6 hull6.recorded_joint_positions/v1
# ---------------------------------------------------------------------------


def _finite_or_none(value: float) -> float | None:
    if not math.isfinite(value):
        return None
    return 0.0 if value == 0.0 else float(value)


def _safe_col_token(name: str) -> str:
    return re.sub(r"[^A-Za-z0-9_]+", "_", name).strip("_") or "axis"


def _ns_to_decimal_s(delta_ns: int) -> Decimal:
    return Decimal(delta_ns) / Decimal(1_000_000_000)


def _format_decimal_s(value: Decimal) -> str:
    text = format(value.normalize(), "f")
    if "." in text:
        text = text.rstrip("0").rstrip(".")
    return text or "0"


def _select_wrench_component(wrench: WrenchMsg, axis: str) -> float | None:
    fx, fy, fz = wrench.force
    if not (math.isfinite(fx) and math.isfinite(fy) and math.isfinite(fz)):
        return None
    if axis == "norm":
        return math.sqrt(fx * fx + fy * fy + fz * fz)
    mapping = {"x": fx, "y": fy, "z": fz, "-x": -fx, "-y": -fy, "-z": -fz}
    if axis not in mapping:
        raise RosbagConversionError(f"invalid_wrench_axis: {axis}")
    return mapping[axis]


def inspect_bag(bag_path: Path) -> dict:
    files = resolve_bag_files(bag_path)
    topics: dict[str, dict] = {}
    sample_joints: dict[str, list[str]] = {}
    for msg in iter_bag_messages(bag_path):
        entry = topics.get(msg.topic)
        if entry is None:
            entry = {
                "topic": msg.topic,
                "type": msg.msg_type,
                "count": 0,
                "first_ns": msg.log_time_ns,
                "last_ns": msg.log_time_ns,
            }
            topics[msg.topic] = entry
        entry["count"] += 1
        entry["first_ns"] = min(entry["first_ns"], msg.log_time_ns)
        entry["last_ns"] = max(entry["last_ns"], msg.log_time_ns)
        if msg.msg_type == "sensor_msgs/msg/JointState" and msg.topic not in sample_joints:
            try:
                js = decode_joint_state(msg.data)
                sample_joints[msg.topic] = js.names
            except RosbagConversionError:
                sample_joints[msg.topic] = []
    summary_topics = []
    for name in sorted(topics):
        item = topics[name]
        dur = (item["last_ns"] - item["first_ns"]) / 1e9
        hz = (item["count"] - 1) / dur if dur > 0 and item["count"] > 1 else None
        out = {
            "topic": item["topic"],
            "type": item["type"],
            "count": item["count"],
            "duration_s": round(dur, 6),
            "approx_hz": round(hz, 3) if hz is not None else None,
        }
        if name in sample_joints:
            out["joint_names"] = sample_joints[name]
        summary_topics.append(out)
    return {
        "bag": str(bag_path),
        "files": [p.name for p in files],
        "topics": summary_topics,
    }


def _nearest_sample(
    sorted_series: list[tuple[int, object]],
    target_ns: int,
    max_skew_ns: int,
    cursor: list[int],
) -> object | None:
    if not sorted_series:
        return None
    n = len(sorted_series)
    idx = cursor[0]
    while idx + 1 < n and sorted_series[idx + 1][0] <= target_ns:
        idx += 1
    cursor[0] = idx
    best_val = None
    best_dist = max_skew_ns + 1
    for candidate in (idx, idx + 1):
        if 0 <= candidate < n:
            dist = abs(sorted_series[candidate][0] - target_ns)
            if dist <= max_skew_ns and dist < best_dist:
                best_dist = dist
                best_val = sorted_series[candidate][1]
    return best_val


def convert_rosbag2(
    *,
    bag_path: Path,
    urdf_path: Path,
    out_dir: Path,
    joint_topic: str | None = None,
    command_topic: str | None = None,
    command_quantity: str = "position",
    wrench_topics: list[str] | None = None,
    wrench_axis: str = "norm",
    hold_topic: str | None = None,
    source_kind: str = "hardware_state",
    trial_id: str | None = None,
    clock_basis: str = "recording_local",
    clock_domain: str = "rosbag2_log_time",
    time_source: str = "bag",
    joint_filter: list[str] | None = None,
    joint_rename: dict[str, str] | None = None,
    stride: int = 1,
    max_samples: int | None = None,
    max_sync_skew_s: float = 0.02,
    pressure_loaded_min: float | None = None,
    pressure_unloaded_max: float | None = None,
    pressure_confirm_s: float | None = None,
    pressure_max_gap_s: float | None = None,
    pressure_source: str | None = None,
    overwrite: bool = False,
) -> dict:
    if source_kind not in ("hardware_state", "simulator_state", "analytic_reference"):
        raise RosbagConversionError(f"invalid_source_kind: {source_kind}")
    if command_quantity not in ("position", "velocity", "effort"):
        raise RosbagConversionError(f"invalid_command_quantity: {command_quantity}")
    if clock_basis not in ("recording_local", "shared_acquisition"):
        raise RosbagConversionError(f"invalid_clock_basis: {clock_basis}")
    if time_source not in ("bag", "header"):
        raise RosbagConversionError(f"invalid_time_source: {time_source}")
    if stride < 1:
        raise RosbagConversionError("stride_must_be_positive")
    if max_sync_skew_s < 0 or not math.isfinite(max_sync_skew_s):
        raise RosbagConversionError("invalid_max_sync_skew_s")

    urdf_bytes = urdf_path.read_bytes()
    urdf_sha256 = hashlib.sha256(urdf_bytes).hexdigest()
    urdf_joints = parse_urdf_moving_joints(urdf_bytes)
    rename_map = dict(joint_rename or {})
    wrench_list = list(wrench_topics or [])

    # Single streaming pass over bag to collect target topics (bounded by MAX_SAMPLES)
    discovered_joint_topics: list[str] = []
    joint_msgs_by_topic: dict[str, list[tuple[int, JointStateMsg]]] = {}
    command_series: list[tuple[int, JointStateMsg]] = []
    wrench_series: dict[str, list[tuple[int, float | None]]] = {t: [] for t in wrench_list}
    hold_series: list[tuple[int, float | None]] = []

    for msg in iter_bag_messages(bag_path):
        if msg.msg_type == "sensor_msgs/msg/JointState":
            if joint_topic is None and msg.topic != command_topic:
                if msg.topic not in discovered_joint_topics:
                    discovered_joint_topics.append(msg.topic)
                if msg.topic == discovered_joint_topics[0] or msg.topic == "/joint_states":
                    js = decode_joint_state(msg.data)
                    ts = msg.log_time_ns if time_source == "bag" else js.header_stamp_ns
                    joint_msgs_by_topic.setdefault(msg.topic, []).append((ts, js))
            elif msg.topic == joint_topic:
                js = decode_joint_state(msg.data)
                ts = msg.log_time_ns if time_source == "bag" else js.header_stamp_ns
                joint_msgs_by_topic.setdefault(msg.topic, []).append((ts, js))
            if command_topic and msg.topic == command_topic:
                js = decode_joint_state(msg.data)
                ts = msg.log_time_ns if time_source == "bag" else js.header_stamp_ns
                command_series.append((ts, js))
        elif msg.topic in wrench_series:
            if msg.msg_type != "geometry_msgs/msg/WrenchStamped":
                raise RosbagConversionError(
                    f"wrench_topic_type_mismatch: {msg.topic} has {msg.msg_type}"
                )
            w = decode_wrench_stamped(msg.data)
            ts = msg.log_time_ns if time_source == "bag" else w.header_stamp_ns
            wrench_series[msg.topic].append((ts, _select_wrench_component(w, wrench_axis)))
        elif hold_topic and msg.topic == hold_topic:
            val = decode_scalar_flag(msg.data, msg.msg_type)
            hold_series.append((msg.log_time_ns, val))

    if joint_topic is None:
        if "/joint_states" in joint_msgs_by_topic:
            selected_joint_topic = "/joint_states"
        elif discovered_joint_topics:
            selected_joint_topic = discovered_joint_topics[0]
        else:
            raise RosbagConversionError("no_joint_state_topic_found")
    else:
        selected_joint_topic = joint_topic
        if selected_joint_topic not in joint_msgs_by_topic:
            raise RosbagConversionError(f"joint_topic_not_found: {selected_joint_topic}")

    raw_joint_series = joint_msgs_by_topic[selected_joint_topic]
    raw_joint_series.sort(key=lambda item: item[0])
    command_series.sort(key=lambda item: item[0])
    for series in wrench_series.values():
        series.sort(key=lambda item: item[0])
    hold_series.sort(key=lambda item: item[0])

    # Enforce strictly increasing timestamps (keep latest observation for duplicate ns)
    dedup_joint_series: list[tuple[int, JointStateMsg]] = []
    skipped_non_monotonic = 0
    for ts, js in raw_joint_series:
        if dedup_joint_series and ts <= dedup_joint_series[-1][0]:
            skipped_non_monotonic += 1
            if ts == dedup_joint_series[-1][0]:
                dedup_joint_series[-1] = (ts, js)
            continue
        dedup_joint_series.append((ts, js))

    sampled = dedup_joint_series[::stride]
    if max_samples is not None:
        if max_samples < 1:
            raise RosbagConversionError("max_samples_must_be_positive")
        sampled = sampled[:max_samples]
    if not sampled:
        raise RosbagConversionError("no_samples_after_filtering")
    if len(sampled) > MAX_SAMPLES:
        raise RosbagConversionError(
            f"too_many_samples: {len(sampled)} > {MAX_SAMPLES} (use --stride)"
        )

    # Discover matched URDF joints and which signals exist
    bag_to_urdf: dict[str, str] = {}
    matched_urdf_order: list[str] = []
    filter_set = set(joint_filter) if joint_filter else None
    has_velocity: dict[str, bool] = {}
    has_effort: dict[str, bool] = {}
    for _, js in sampled:
        for i, ros_name in enumerate(js.names):
            urdf_name = rename_map.get(ros_name, ros_name)
            if urdf_name not in urdf_joints:
                continue
            if filter_set is not None and urdf_name not in filter_set:
                continue
            if ros_name not in bag_to_urdf:
                bag_to_urdf[ros_name] = urdf_name
                if urdf_name not in matched_urdf_order:
                    matched_urdf_order.append(urdf_name)
                    has_velocity[urdf_name] = False
                    has_effort[urdf_name] = False
            if i < len(js.velocities) and _finite_or_none(js.velocities[i]) is not None:
                has_velocity[urdf_name] = True
            if i < len(js.efforts) and _finite_or_none(js.efforts[i]) is not None:
                has_effort[urdf_name] = True

    if not matched_urdf_order:
        bag_names = sorted({n for _, js in sampled[:5] for n in js.names})
        raise RosbagConversionError(
            f"no_matching_urdf_joints: bag={bag_names[:10]} urdf={sorted(urdf_joints)[:10]}"
        )
    if len(sampled) * len(matched_urdf_order) > MAX_JOINT_VALUES:
        raise RosbagConversionError(
            f"too_many_joint_values: {len(sampled) * len(matched_urdf_order)} > {MAX_JOINT_VALUES} (use --stride)"
        )

    # Check which matched joints appear in command_series
    has_cmd_pos: dict[str, bool] = {j: False for j in matched_urdf_order}
    has_cmd_vel: dict[str, bool] = {j: False for j in matched_urdf_order}
    has_cmd_eff: dict[str, bool] = {j: False for j in matched_urdf_order}
    for _, cjs in command_series:
        for i, ros_name in enumerate(cjs.names):
            urdf_name = rename_map.get(ros_name, ros_name)
            if urdf_name not in has_cmd_pos:
                continue
            if i < len(cjs.positions) and _finite_or_none(cjs.positions[i]) is not None:
                has_cmd_pos[urdf_name] = True
            if i < len(cjs.velocities) and _finite_or_none(cjs.velocities[i]) is not None:
                has_cmd_vel[urdf_name] = True
            if i < len(cjs.efforts) and _finite_or_none(cjs.efforts[i]) is not None:
                has_cmd_eff[urdf_name] = True

    # Allocate unique column names
    used_cols: set[str] = {"t"}

    def alloc_col(prefix: str, label: str) -> str:
        base = f"{prefix}_{_safe_col_token(label)}"
        col = base
        idx = 2
        while col in used_cols:
            col = f"{base}_{idx}"
            idx += 1
        used_cols.add(col)
        return col

    col_pos: dict[str, str] = {}
    col_setpoint: dict[str, str] = {}
    col_vel: dict[str, str] = {}
    col_eff: dict[str, str] = {}
    col_cmd_delivered: dict[str, str] = {}
    for j in matched_urdf_order:
        col_pos[j] = alloc_col("q", j)
        if has_cmd_pos[j]:
            col_setpoint[j] = alloc_col("sp", j)
        if has_velocity[j]:
            col_vel[j] = alloc_col("dq", j)
        if has_effort[j]:
            col_eff[j] = alloc_col("tau", j)
        if command_quantity == "velocity" and has_cmd_vel[j]:
            col_cmd_delivered[j] = alloc_col("cmd_vel", j)
        elif command_quantity == "effort" and has_cmd_eff[j]:
            col_cmd_delivered[j] = alloc_col("cmd_eff", j)

    col_wrench: dict[str, str] = {
        topic: alloc_col("wrench_N", topic) for topic in wrench_list
    }
    col_hold = alloc_col("hold", hold_topic) if hold_topic else None

    # Validate drive observation budget
    drive_col_count = sum(
        int(j in col_vel) + int(j in col_eff) + int(j in col_cmd_delivered)
        for j in matched_urdf_order
    )
    if len(sampled) * drive_col_count > MAX_JOINT_VALUES:
        raise RosbagConversionError(
            f"too_many_drive_observations: {len(sampled) * drive_col_count} > {MAX_JOINT_VALUES} (use --stride)"
        )

    # Stream rows to trace.jsonl
    t0_ns = sampled[0][0]
    max_skew_ns = int(round(max_sync_skew_s * 1_000_000_000))
    cmd_cursor = [0]
    wrench_cursors = {t: [0] for t in wrench_list}
    hold_cursor = [0]

    lines_buf = io.BytesIO()
    missing_positions = {j: 0 for j in matched_urdf_order}

    for ts_ns, js in sampled:
        t_literal = _format_decimal_s(_ns_to_decimal_s(ts_ns - t0_ns))
        row: dict[str, object] = {}
        pos_by_j: dict[str, float | None] = {}
        vel_by_j: dict[str, float | None] = {}
        eff_by_j: dict[str, float | None] = {}
        for i, ros_name in enumerate(js.names):
            urdf_name = rename_map.get(ros_name, ros_name)
            if urdf_name not in col_pos:
                continue
            pos_by_j[urdf_name] = (
                _finite_or_none(js.positions[i]) if i < len(js.positions) else None
            )
            if urdf_name in col_vel:
                vel_by_j[urdf_name] = (
                    _finite_or_none(js.velocities[i]) if i < len(js.velocities) else None
                )
            if urdf_name in col_eff:
                eff_by_j[urdf_name] = (
                    _finite_or_none(js.efforts[i]) if i < len(js.efforts) else None
                )

        cmd_msg = (
            _nearest_sample(command_series, ts_ns, max_skew_ns, cmd_cursor)
            if command_series
            else None
        )
        cmd_pos_by_j: dict[str, float | None] = {}
        cmd_del_by_j: dict[str, float | None] = {}
        if isinstance(cmd_msg, JointStateMsg):
            for i, ros_name in enumerate(cmd_msg.names):
                urdf_name = rename_map.get(ros_name, ros_name)
                if urdf_name not in col_pos:
                    continue
                if urdf_name in col_setpoint and i < len(cmd_msg.positions):
                    cmd_pos_by_j[urdf_name] = _finite_or_none(cmd_msg.positions[i])
                if urdf_name in col_cmd_delivered:
                    src_vec = (
                        cmd_msg.velocities
                        if command_quantity == "velocity"
                        else cmd_msg.efforts
                    )
                    if i < len(src_vec):
                        cmd_del_by_j[urdf_name] = _finite_or_none(src_vec[i])

        for j in matched_urdf_order:
            q = pos_by_j.get(j)
            if q is None:
                missing_positions[j] += 1
            row[col_pos[j]] = q
            if j in col_setpoint:
                row[col_setpoint[j]] = cmd_pos_by_j.get(j)
            if j in col_vel:
                row[col_vel[j]] = vel_by_j.get(j)
            if j in col_eff:
                row[col_eff[j]] = eff_by_j.get(j)
            if j in col_cmd_delivered:
                row[col_cmd_delivered[j]] = cmd_del_by_j.get(j)

        for topic in wrench_list:
            w_val = _nearest_sample(
                wrench_series[topic], ts_ns, max_skew_ns, wrench_cursors[topic]
            )
            if isinstance(w_val, float) and w_val < 0 and pressure_loaded_min is not None:
                raise RosbagConversionError(
                    f"pressure_negative_force_sample: topic={topic} value={w_val} "
                    f"(use --wrench-axis norm or sign-aligned axis)"
                )
            row[col_wrench[topic]] = w_val if isinstance(w_val, float) else None

        if col_hold is not None:
            h_val = _nearest_sample(hold_series, ts_ns, max_skew_ns, hold_cursor)
            if isinstance(h_val, float):
                row[col_hold] = 1 if h_val != 0.0 else 0
            else:
                row[col_hold] = None

        rest = json.dumps(row, ensure_ascii=False, separators=(",", ":"))
        line = (f'{{"t":{t_literal},{rest[1:]}\n').encode("utf-8")
        lines_buf.write(line)
        if lines_buf.tell() > MAX_TRACE_BYTES:
            raise RosbagConversionError(
                f"trace_exceeds_32mib_limit (increase --stride or lower --max-samples)"
            )

    trace_bytes = lines_buf.getvalue()
    trace_sha256 = hashlib.sha256(trace_bytes).hexdigest()

    # Build strict HULL6 manifest
    joints_manifest: dict[str, dict] = {}
    for j in matched_urdf_order:
        pos_u, vel_u, eff_u = urdf_joints[j].units
        entry: dict[str, object] = {
            "position": {"column": col_pos[j], "unit": pos_u},
        }
        if j in col_setpoint:
            entry["setpoint"] = {"column": col_setpoint[j], "unit": pos_u}
        drive_cfg: dict[str, object] = {}
        if j in col_vel:
            drive_cfg["velocity"] = {"column": col_vel[j], "unit": vel_u}
        if j in col_eff:
            drive_cfg["effort"] = {"column": col_eff[j], "unit": eff_u}
        if j in col_cmd_delivered:
            cmd_u = vel_u if command_quantity == "velocity" else eff_u
            drive_cfg["command_delivered"] = {"column": col_cmd_delivered[j], "unit": cmd_u}
        if drive_cfg:
            entry["drive"] = {"command_quantity": command_quantity, **drive_cfg}
        joints_manifest[j] = entry

    resolved_trial = trial_id or bag_path.stem or "rosbag2_trial"
    manifest: dict[str, object] = {
        "schema_version": SCHEMA_VERSION,
        "source_kind": source_kind,
        "trial_id": resolved_trial,
        "encoding": "jsonl",
        "expected_samples": len(sampled),
        "robot_urdf_sha256": urdf_sha256,
        "trace_sha256": trace_sha256,
        "clock": {
            "column": "t",
            "unit": "s",
            "basis": clock_basis,
            "domain": clock_domain if time_source == "bag" else "ros_header_stamp",
        },
        "joints": joints_manifest,
    }

    # Optional pressure_loss_rule ONLY when caller supplies explicit calibration thresholds
    pressure_params = (
        pressure_loaded_min,
        pressure_unloaded_max,
        pressure_confirm_s,
        pressure_max_gap_s,
    )
    if any(p is not None for p in pressure_params):
        if not all(p is not None for p in pressure_params):
            raise RosbagConversionError(
                "pressure_loss_rule_incomplete: supply --pressure-loaded-min, "
                "--pressure-unloaded-max, --pressure-confirm-s, --pressure-max-gap-s"
            )
        if not wrench_list or col_hold is None:
            raise RosbagConversionError(
                "pressure_loss_rule_requires_wrench_and_hold_topics"
            )
        manifest["pressure_loss_rule"] = {
            "source": pressure_source or f"ROS 2 wrench topics {', '.join(wrench_list)}",
            "unit": "N",
            "channels": [{"column": col_wrench[t], "unit": "N"} for t in wrench_list],
            "hold_required": {"column": col_hold, "unit": "1"},
            "loaded_min": pressure_loaded_min,
            "unloaded_max": pressure_unloaded_max,
            "confirm_s": pressure_confirm_s,
            "max_gap_s": pressure_max_gap_s,
        }

    out_dir.mkdir(parents=True, exist_ok=True)
    trace_out = out_dir / "trace.jsonl"
    manifest_out = out_dir / "manifest.json"
    if not overwrite:
        for target in (trace_out, manifest_out):
            if target.exists():
                raise RosbagConversionError(
                    f"output_exists: {target} (pass --overwrite to replace)"
                )

    trace_out.write_bytes(trace_bytes)
    manifest_bytes = (
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n"
    ).encode("utf-8")
    manifest_out.write_bytes(manifest_bytes)

    duration_s = float(_ns_to_decimal_s(sampled[-1][0] - sampled[0][0]))
    approx_hz = (len(sampled) - 1) / duration_s if duration_s > 0 and len(sampled) > 1 else None
    return {
        "schema_version": SCHEMA_VERSION,
        "bag": str(bag_path),
        "urdf": str(urdf_path),
        "joint_topic": selected_joint_topic,
        "command_topic": command_topic,
        "wrench_topics": wrench_list,
        "hold_topic": hold_topic,
        "matched_joints": matched_urdf_order,
        "samples": len(sampled),
        "skipped_non_monotonic": skipped_non_monotonic,
        "duration_s": round(duration_s, 6),
        "approx_hz": round(approx_hz, 3) if approx_hz is not None else None,
        "trace_bytes": len(trace_bytes),
        "trace_sha256": trace_sha256,
        "robot_urdf_sha256": urdf_sha256,
        "missing_positions": missing_positions,
        "outputs": {
            "manifest": str(manifest_out),
            "trace": str(trace_out),
        },
    }


def _parse_joint_rename(items: list[str] | None) -> dict[str, str]:
    mapping: dict[str, str] = {}
    for item in items or []:
        if "=" not in item:
            raise RosbagConversionError(f"invalid_joint_map: {item} (expected ros_name=urdf_name)")
        src, dst = item.split("=", 1)
        mapping[src.strip()] = dst.strip()
    return mapping


def _median(values: list[float]) -> float:
    ordered = sorted(values)
    n = len(ordered)
    mid = n // 2
    if n % 2 == 1:
        return ordered[mid]
    return 0.5 * (ordered[mid - 1] + ordered[mid])


def audit_bag(
    *,
    bag_path: Path,
    urdf_path: Path | None = None,
    joint_topic: str | None = None,
    command_topic: str | None = None,
    time_source: str = "bag",
    joint_rename: dict[str, str] | None = None,
    max_sync_skew_s: float = 0.02,
) -> dict:
    """Run a zero-dependency local recording quality & URDF sanity audit."""
    if time_source not in ("bag", "header"):
        raise RosbagConversionError(f"invalid_time_source: {time_source}")
    if max_sync_skew_s < 0 or not math.isfinite(max_sync_skew_s):
        raise RosbagConversionError("invalid_max_sync_skew_s")

    urdf_joints: dict[str, UrdfJointInfo] | None = None
    if urdf_path is not None:
        urdf_joints = parse_urdf_moving_joints(urdf_path.read_bytes())
    rename_map = dict(joint_rename or {})

    discovered_joint_topics: list[str] = []
    joint_msgs_by_topic: dict[str, list[tuple[int, JointStateMsg]]] = {}
    command_series: list[tuple[int, JointStateMsg]] = []
    wrench_topics: set[str] = set()

    for msg in iter_bag_messages(bag_path):
        if msg.msg_type == "sensor_msgs/msg/JointState":
            if joint_topic is None and msg.topic != command_topic:
                if msg.topic not in discovered_joint_topics:
                    discovered_joint_topics.append(msg.topic)
                if msg.topic == discovered_joint_topics[0] or msg.topic == "/joint_states":
                    js = decode_joint_state(msg.data)
                    ts = msg.log_time_ns if time_source == "bag" else js.header_stamp_ns
                    joint_msgs_by_topic.setdefault(msg.topic, []).append((ts, js))
            elif msg.topic == joint_topic:
                js = decode_joint_state(msg.data)
                ts = msg.log_time_ns if time_source == "bag" else js.header_stamp_ns
                joint_msgs_by_topic.setdefault(msg.topic, []).append((ts, js))
            if command_topic and msg.topic == command_topic:
                js = decode_joint_state(msg.data)
                ts = msg.log_time_ns if time_source == "bag" else js.header_stamp_ns
                command_series.append((ts, js))
        elif msg.msg_type == "geometry_msgs/msg/WrenchStamped":
            wrench_topics.add(msg.topic)

    selected_topic = joint_topic
    if selected_topic is None:
        selected_topic = "/joint_states" if "/joint_states" in joint_msgs_by_topic else (
            discovered_joint_topics[0] if discovered_joint_topics else None
        )
    if not selected_topic or not joint_msgs_by_topic.get(selected_topic):
        raise RosbagConversionError("no_joint_state_messages_found")
    if command_topic and not command_series:
        raise RosbagConversionError(f"command_topic_not_found: {command_topic}")
    command_series.sort(key=lambda item: item[0])
    max_skew_ns = int(round(max_sync_skew_s * 1_000_000_000))
    cmd_cursor = [0]

    series = joint_msgs_by_topic[selected_topic]
    issues: list[dict[str, object]] = []
    warnings: list[dict[str, object]] = []

    # 1. Timestamp regularity, monotonicity, jitter & gaps
    non_monotonic = 0
    dts_s: list[float] = []
    prev_ts: int | None = None
    for ts, _ in series:
        if prev_ts is not None:
            diff = ts - prev_ts
            if diff <= 0:
                non_monotonic += 1
            else:
                dts_s.append(diff / 1e9)
        prev_ts = ts

    duration_s = (series[-1][0] - series[0][0]) / 1e9 if len(series) > 1 else 0.0
    approx_hz = (len(series) - 1) / duration_s if duration_s > 0 and len(series) > 1 else None
    dt_min_ms = min(dts_s) * 1000.0 if dts_s else None
    dt_med_ms = _median(dts_s) * 1000.0 if dts_s else None
    dt_max_ms = max(dts_s) * 1000.0 if dts_s else None
    dt_cv: float | None = None
    large_gaps = 0
    if dts_s:
        mean_dt = sum(dts_s) / len(dts_s)
        var_dt = sum((x - mean_dt) ** 2 for x in dts_s) / len(dts_s)
        dt_cv = math.sqrt(var_dt) / mean_dt if mean_dt > 0 else 0.0
        med_dt = _median(dts_s)
        if med_dt > 0:
            large_gaps = sum(1 for x in dts_s if x > 3.0 * med_dt)

    if non_monotonic > 0:
        issues.append({"code": "non_monotonic_timestamps", "count": non_monotonic, "detail": f"{non_monotonic} non-increasing timestamps"})
    if large_gaps > 0:
        warnings.append({"code": "timestamp_gaps", "count": large_gaps, "detail": f"{large_gaps} sample gaps > 3x median dt"})
    if dt_cv is not None and dt_cv > 0.25:
        warnings.append({"code": "high_timestamp_jitter", "dt_cv": round(dt_cv, 4), "detail": f"timestamp jitter dt_cv={dt_cv:.3f} (>0.25)"})
    elif dt_cv is not None and len(dts_s) >= 20 and dt_cv < 1e-4:
        warnings.append({"code": "uniform_synthetic_timestamps", "dt_cv": round(dt_cv, 6), "detail": "uniform low-variance timestamp grid (verify hardware clock)"})

    # 2. Joint values, non-finite check, sensor freezes, jumps, URDF limits & unit sanity
    non_finite_count = 0
    has_velocity = False
    has_effort = False
    bag_joint_names: list[str] = []
    seen_bag_joints: set[str] = set()
    joint_pos_min: dict[str, float] = {}
    joint_pos_max: dict[str, float] = {}
    joint_abs_eff_max: dict[str, float] = {}
    joint_speed_samples: dict[str, list[float]] = {}
    limit_violations: dict[str, int] = {}
    effort_violations: dict[str, int] = {}
    velocity_violations: dict[str, int] = {}

    prev_vec: list[float] | None = None
    prev_sample_ts: int | None = None
    prev_pos_by_j: dict[str, float] = {}
    freeze_streak = 0
    freeze_runs = 0
    max_freeze_len = 0
    total_motion = 0.0
    joint_total_motion: dict[str, float] = {}
    active_joint_runs: dict[str, dict[str, object]] = {}
    per_joint_cmd_freezes: dict[str, dict[str, object]] = {}
    per_joint_unverified_freezes: dict[str, dict[str, object]] = {}

    def _finalize_joint_run(jname: str, state: dict[str, object]) -> None:
        run_len = int(state["len"])
        if run_len < 4:
            return
        kind = urdf_joints[jname].kind if (urdf_joints and jname in urdf_joints) else "revolute"
        cmd_tol = 1e-4 if kind == "prismatic" else 1e-3
        cmd_count = int(state["cmd_count"])
        cmd_min = state["cmd_min"]
        cmd_max = state["cmd_max"]
        if cmd_count >= 2 and isinstance(cmd_min, float) and isinstance(cmd_max, float):
            cmd_span = cmd_max - cmd_min
            if cmd_span > cmd_tol:
                rec = per_joint_cmd_freezes.setdefault(
                    jname, {"runs": 0, "max_samples": 0, "max_command_span": 0.0}
                )
                rec["runs"] = int(rec["runs"]) + 1
                rec["max_samples"] = max(int(rec["max_samples"]), run_len)
                rec["max_command_span"] = round(max(float(rec["max_command_span"]), cmd_span), 6)
            return
        if bool(state["other_moved"]):
            rec = per_joint_unverified_freezes.setdefault(
                jname, {"runs": 0, "max_samples": 0}
            )
            rec["runs"] = int(rec["runs"]) + 1
            rec["max_samples"] = max(int(rec["max_samples"]), run_len)

    for ts, js in series:
        cur_pos_by_j: dict[str, float] = {}
        for idx, raw_name in enumerate(js.names):
            jname = rename_map.get(raw_name, raw_name)
            if jname not in seen_bag_joints:
                seen_bag_joints.add(jname)
                bag_joint_names.append(jname)
            if idx < len(js.positions):
                val = js.positions[idx]
                if not math.isfinite(val):
                    non_finite_count += 1
                else:
                    cur_pos_by_j[jname] = val
                    joint_pos_min[jname] = min(joint_pos_min.get(jname, val), val)
                    joint_pos_max[jname] = max(joint_pos_max.get(jname, val), val)
                    if urdf_joints and jname in urdf_joints:
                        uinfo = urdf_joints[jname]
                        if uinfo.kind in ("revolute", "prismatic"):
                            if (uinfo.lower is not None and val < uinfo.lower - 1e-4) or (
                                uinfo.upper is not None and val > uinfo.upper + 1e-4
                            ):
                                limit_violations[jname] = limit_violations.get(jname, 0) + 1
            if idx < len(js.velocities):
                vval = js.velocities[idx]
                if not math.isfinite(vval):
                    non_finite_count += 1
                else:
                    has_velocity = True
            if idx < len(js.efforts):
                eval_ = js.efforts[idx]
                if not math.isfinite(eval_):
                    non_finite_count += 1
                else:
                    has_effort = True
                    joint_abs_eff_max[jname] = max(joint_abs_eff_max.get(jname, 0.0), abs(eval_))
                    if urdf_joints and jname in urdf_joints:
                        eff_lim = urdf_joints[jname].effort
                        if eff_lim is not None and eff_lim > 0 and abs(eval_) > eff_lim * 1.05:
                            effort_violations[jname] = effort_violations.get(jname, 0) + 1

        # Speed & jump tracking
        moved_this_step: set[str] = set()
        if prev_sample_ts is not None:
            for jname, val in cur_pos_by_j.items():
                if jname in prev_pos_by_j:
                    dq = abs(val - prev_pos_by_j[jname])
                    if val != prev_pos_by_j[jname]:
                        moved_this_step.add(jname)
                    total_motion += dq
                    joint_total_motion[jname] = joint_total_motion.get(jname, 0.0) + dq
                    if ts > prev_sample_ts:
                        dt = (ts - prev_sample_ts) / 1e9
                        spd = dq / dt
                        joint_speed_samples.setdefault(jname, []).append(spd)
                        if urdf_joints and jname in urdf_joints:
                            vlim = urdf_joints[jname].velocity
                            if vlim is not None and vlim > 0 and spd > vlim * 1.05:
                                velocity_violations[jname] = velocity_violations.get(jname, 0) + 1

        # Pair optional commanded JointState for per-joint dead-encoder verification
        cmd_pos_by_j: dict[str, float] = {}
        if command_series:
            if prev_sample_ts is not None and ts < prev_sample_ts:
                cmd_cursor[0] = 0
            cmd_msg = _nearest_sample(command_series, ts, max_skew_ns, cmd_cursor)
            if isinstance(cmd_msg, JointStateMsg):
                for idx, raw_name in enumerate(cmd_msg.names):
                    jname = rename_map.get(raw_name, raw_name)
                    if idx < len(cmd_msg.positions):
                        cval = _finite_or_none(cmd_msg.positions[idx])
                        if cval is not None:
                            cmd_pos_by_j[jname] = cval

        # Per-joint freeze tracking (catches a single dead encoder while other joints move)
        for missing_j in list(active_joint_runs):
            if missing_j not in cur_pos_by_j:
                _finalize_joint_run(missing_j, active_joint_runs.pop(missing_j))
        for jname, val in cur_pos_by_j.items():
            cval = cmd_pos_by_j.get(jname)
            other_moved_now = bool(moved_this_step - {jname})
            st = active_joint_runs.get(jname)
            if st is not None and st["val"] == val:
                st["len"] = int(st["len"]) + 1
                if other_moved_now:
                    st["other_moved"] = True
                if cval is not None:
                    st["cmd_count"] = int(st["cmd_count"]) + 1
                    st["cmd_min"] = cval if st["cmd_min"] is None else min(float(st["cmd_min"]), cval)
                    st["cmd_max"] = cval if st["cmd_max"] is None else max(float(st["cmd_max"]), cval)
            else:
                if st is not None:
                    _finalize_joint_run(jname, st)
                active_joint_runs[jname] = {
                    "val": val,
                    "len": 1,
                    "other_moved": False,
                    "cmd_min": cval,
                    "cmd_max": cval,
                    "cmd_count": 1 if cval is not None else 0,
                }

        # Freeze detection (consecutive identical full joint position vectors)
        cur_vec = [cur_pos_by_j[j] for j in bag_joint_names if j in cur_pos_by_j]
        if prev_vec is not None and cur_vec and len(cur_vec) == len(prev_vec) and cur_vec == prev_vec:
            freeze_streak += 1
            if freeze_streak == 3:  # 4 identical samples in a row (prev + 3 repeats)
                freeze_runs += 1
            if freeze_streak + 1 > max_freeze_len:
                max_freeze_len = freeze_streak + 1
        else:
            freeze_streak = 0
        prev_vec = cur_vec
        prev_sample_ts = ts
        prev_pos_by_j = cur_pos_by_j

    for jname, st in list(active_joint_runs.items()):
        _finalize_joint_run(jname, st)

    for jname, rec in per_joint_cmd_freezes.items():
        rec["ever_moved"] = joint_total_motion.get(jname, 0.0) > 1e-6
    for jname, rec in per_joint_unverified_freezes.items():
        rec["ever_moved"] = joint_total_motion.get(jname, 0.0) > 1e-6

    if total_motion <= 1e-6:
        # Whole recording is static — don't falsely flag full-vector freeze runs on a static hold,
        # flag as a single static_recording warning instead (command-checked dead encoders still report).
        freeze_runs = 0
        max_freeze_len = 0
        per_joint_unverified_freezes.clear()
        if len(series) >= 4 and not per_joint_cmd_freezes:
            warnings.append({"code": "static_joint_positions", "detail": "joint positions did not move across recording"})
    elif freeze_runs > 0:
        issues.append({"code": "sensor_freeze", "runs": freeze_runs, "max_samples": max_freeze_len, "detail": f"{freeze_runs} sensor freeze(s), longest {max_freeze_len} consecutive identical samples"})

    if per_joint_cmd_freezes:
        summary_txt = ", ".join(
            f"{j} (max {info['max_samples']} samples, cmd delta={info['max_command_span']})"
            for j, info in list(per_joint_cmd_freezes.items())[:8]
        )
        issues.append({
            "code": "single_joint_freeze_vs_command",
            "joints": per_joint_cmd_freezes,
            "detail": f"joint encoder(s) stayed flat while commanded to move: {summary_txt}",
        })
    if per_joint_unverified_freezes:
        summary_txt = ", ".join(
            f"{j} (max {info['max_samples']} samples)"
            for j, info in list(per_joint_unverified_freezes.items())[:8]
        )
        warnings.append({
            "code": "single_joint_freeze",
            "joints": per_joint_unverified_freezes,
            "detail": (
                f"per-joint flatline(s) while other joints moved "
                f"(pass --command-topic to separate dead encoders from idle joints): {summary_txt}"
            ),
        })

    if non_finite_count > 0:
        issues.append({"code": "non_finite_values", "count": non_finite_count, "detail": f"{non_finite_count} NaN/Inf joint values"})

    # Jump detection (spikes > max(10x median speed, floor))
    jump_count = 0
    for jname, speeds in joint_speed_samples.items():
        if len(speeds) < 5:
            continue
        med_spd = _median(speeds)
        kind = urdf_joints[jname].kind if (urdf_joints and jname in urdf_joints) else "revolute"
        floor = 1.0 if kind == "prismatic" else 5.0
        thresh = max(10.0 * med_spd, floor)
        jump_count += sum(1 for s in speeds if s > thresh)
    if jump_count > 0:
        warnings.append({"code": "sudden_position_jumps", "count": jump_count, "detail": f"{jump_count} sudden position jump sample(s)"})

    # Unit sanity: revolute joints exceeding 2*pi + 0.5 strongly suggest degrees instead of radians
    unit_suspect_joints: list[str] = []
    for jname in bag_joint_names:
        kind = urdf_joints[jname].kind if (urdf_joints and jname in urdf_joints) else "revolute"
        if kind == "revolute":
            max_abs = max(abs(joint_pos_min.get(jname, 0.0)), abs(joint_pos_max.get(jname, 0.0)))
            if max_abs > (2.0 * math.pi + 0.5):
                unit_suspect_joints.append(jname)
    if unit_suspect_joints:
        issues.append({
            "code": "suspected_degree_units",
            "joints": unit_suspect_joints,
            "detail": f"revolute joint(s) exceed 2*pi rad (degrees instead of radians?): {', '.join(unit_suspect_joints[:8])}",
        })

    matched_joints: list[str] = []
    unmatched_bag_joints: list[str] = []
    missing_urdf_joints: list[str] = []
    if urdf_joints is not None:
        matched_joints = [j for j in urdf_joints if j in seen_bag_joints]
        unmatched_bag_joints = [j for j in bag_joint_names if j not in urdf_joints]
        missing_urdf_joints = [j for j in urdf_joints if j not in seen_bag_joints]
        if not matched_joints:
            issues.append({"code": "urdf_no_matched_joints", "detail": "zero bag joints matched URDF moving joints (check --joint-map)"})
        if limit_violations:
            issues.append({"code": "urdf_position_limit_exceeded", "joints": limit_violations, "detail": f"position limit exceeded on {len(limit_violations)} joint(s)"})
        if effort_violations:
            warnings.append({"code": "urdf_effort_limit_exceeded", "joints": effort_violations, "detail": f"effort limit exceeded on {len(effort_violations)} joint(s)"})
        if velocity_violations:
            warnings.append({"code": "urdf_velocity_limit_exceeded", "joints": velocity_violations, "detail": f"velocity limit exceeded on {len(velocity_violations)} joint(s)"})

    missing_channels: list[str] = []
    if not has_velocity:
        missing_channels.append("velocity")
    if not has_effort:
        missing_channels.append("effort")
    if not wrench_topics:
        missing_channels.append("wrench_force_torque")

    status = "issues_found" if issues else ("warnings" if warnings else "clean")
    return {
        "schema_version": "hull6.local_trace_audit/v1",
        "status": status,
        "bag": str(bag_path),
        "urdf": str(urdf_path) if urdf_path is not None else None,
        "joint_topic": selected_topic,
        "command_topic": command_topic,
        "samples": len(series),
        "duration_s": round(duration_s, 6),
        "approx_hz": round(approx_hz, 3) if approx_hz is not None else None,
        "timing": {
            "non_monotonic_count": non_monotonic,
            "large_gap_count": large_gaps,
            "dt_min_ms": round(dt_min_ms, 3) if dt_min_ms is not None else None,
            "dt_median_ms": round(dt_med_ms, 3) if dt_med_ms is not None else None,
            "dt_max_ms": round(dt_max_ms, 3) if dt_max_ms is not None else None,
            "dt_cv": round(dt_cv, 6) if dt_cv is not None else None,
        },
        "signal_quality": {
            "non_finite_count": non_finite_count,
            "sensor_freeze_runs": freeze_runs,
            "sensor_freeze_max_samples": max_freeze_len,
            "per_joint_freeze_vs_command": per_joint_cmd_freezes,
            "per_joint_freezes": per_joint_unverified_freezes,
            "sudden_position_jumps": jump_count,
            "unit_suspect_joints": unit_suspect_joints,
        },
        "channels": {
            "position": bool(bag_joint_names),
            "velocity": has_velocity,
            "effort": has_effort,
            "wrench_topics": sorted(wrench_topics),
            "missing_for_full_contact_audit": missing_channels,
        },
        "urdf_binding": (
            {
                "matched_joints": matched_joints,
                "unmatched_bag_joints": unmatched_bag_joints,
                "missing_urdf_joints": missing_urdf_joints,
                "position_limit_violations": limit_violations,
                "effort_limit_violations": effort_violations,
                "velocity_limit_violations": velocity_violations,
            }
            if urdf_joints is not None
            else None
        ),
        "issues": issues,
        "warnings": warnings,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Convert ROS 2 rosbag2 (.mcap / .db3 / directory) to HULL6 manifest.json + trace.jsonl."
    )
    parser.add_argument("bag", type=Path, help="Path to .mcap file, .db3 file, or rosbag2 directory.")
    parser.add_argument(
        "--inspect",
        action="store_true",
        help="List discovered topics, types, message counts, and joint names, then exit.",
    )
    parser.add_argument(
        "--audit",
        action="store_true",
        help="Run a free local recording quality & URDF sanity audit (jitter, freezes, jumps, limits, units) and exit.",
    )
    parser.add_argument("--urdf", type=Path, help="Path to robot.urdf matching the recording.")
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=Path("./hull6_recording"),
        help="Directory where manifest.json and trace.jsonl will be written (default: ./hull6_recording).",
    )
    parser.add_argument("--joint-topic", help="JointState topic (auto-detects /joint_states if omitted).")
    parser.add_argument("--command-topic", help="Optional JointState command/setpoint topic.")
    parser.add_argument(
        "--command-quantity",
        choices=("position", "velocity", "effort"),
        default="position",
        help="Drive command quantity (default: position).",
    )
    parser.add_argument(
        "--wrench-topic",
        action="append",
        default=[],
        help="Optional WrenchStamped topic (repeatable for multiple force pads).",
    )
    parser.add_argument(
        "--wrench-axis",
        choices=("norm", "x", "y", "z", "-x", "-y", "-z"),
        default="norm",
        help="Force component extracted from WrenchStamped (default: norm).",
    )
    parser.add_argument("--hold-topic", help="Optional Bool/Int32 hold-required flag topic.")
    parser.add_argument(
        "--source-kind",
        choices=("hardware_state", "simulator_state", "analytic_reference"),
        default="hardware_state",
        help="Recording origin (default: hardware_state).",
    )
    parser.add_argument("--trial-id", help="Trial identifier stored in manifest.json.")
    parser.add_argument(
        "--clock-basis",
        choices=("recording_local", "shared_acquisition"),
        default="recording_local",
    )
    parser.add_argument("--clock-domain", default="rosbag2_log_time")
    parser.add_argument(
        "--time-source",
        choices=("bag", "header"),
        default="bag",
        help="Timestamp source: bag log_time (default) or ROS message header.stamp.",
    )
    parser.add_argument(
        "--joints",
        help="Comma-separated list of URDF joint names to include (default: all matched moving joints).",
    )
    parser.add_argument(
        "--joint-map",
        action="append",
        default=[],
        help="Rename ROS joint to URDF joint as ros_name=urdf_name (repeatable).",
    )
    parser.add_argument("--stride", type=int, default=1, help="Keep every N-th sample (default: 1).")
    parser.add_argument("--max-samples", type=int, help="Optional cap on exported samples.")
    parser.add_argument(
        "--max-sync-skew-s",
        type=float,
        default=0.02,
        help="Max timestamp skew in seconds when pairing command/wrench/hold topics (default: 0.02).",
    )
    parser.add_argument("--pressure-loaded-min", type=float, help="Optional loaded force threshold (N).")
    parser.add_argument("--pressure-unloaded-max", type=float, help="Optional unloaded force threshold (N).")
    parser.add_argument("--pressure-confirm-s", type=float, help="Optional load/unload confirmation window (s).")
    parser.add_argument("--pressure-max-gap-s", type=float, help="Optional max sample gap for pressure rule (s).")
    parser.add_argument("--pressure-source", help="Calibration/source note for pressure_loss_rule.")
    parser.add_argument("--overwrite", action="store_true", help="Overwrite existing manifest.json/trace.jsonl.")
    parser.add_argument("--json", action="store_true", dest="as_json", help="Print JSON summary.")

    args = parser.parse_args(argv)
    try:
        if args.inspect:
            info = inspect_bag(args.bag)
            if args.as_json:
                print(json.dumps(info, ensure_ascii=False, indent=2))
            else:
                print(f"Bag: {info['bag']} ({', '.join(info['files'])})")
                for t in info["topics"]:
                    hz_str = f" ~{t['approx_hz']} Hz" if t["approx_hz"] is not None else ""
                    print(f"  {t['topic']} [{t['type']}]  {t['count']} msgs  {t['duration_s']}s{hz_str}")
                    if "joint_names" in t:
                        print(f"    joints: {', '.join(t['joint_names'])}")
            return 0

        if args.audit:
            report = audit_bag(
                bag_path=args.bag,
                urdf_path=args.urdf,
                joint_topic=args.joint_topic,
                command_topic=args.command_topic,
                time_source=args.time_source,
                joint_rename=_parse_joint_rename(args.joint_map),
                max_sync_skew_s=args.max_sync_skew_s,
            )
            if args.as_json:
                print(json.dumps(report, ensure_ascii=False, indent=2))
            else:
                hz_txt = f"{report['approx_hz']} Hz" if report["approx_hz"] is not None else "n/a"
                t = report["timing"]
                print(f"HULL6 local trace audit [{report['status'].upper()}]: {report['bag']}")
                cmd_txt = f", cmd={report['command_topic']}" if report.get("command_topic") else ""
                print(f"  Topic:   {report['joint_topic']}{cmd_txt} ({report['samples']} samples, {report['duration_s']}s, ~{hz_txt})")
                print(f"  Timing:  dt_med={t['dt_median_ms']} ms, dt_cv={t['dt_cv']}, gaps={t['large_gap_count']}, non_monotonic={t['non_monotonic_count']}")
                sq = report["signal_quality"]
                pj_cmd = len(sq.get("per_joint_freeze_vs_command") or {})
                pj_warn = len(sq.get("per_joint_freezes") or {})
                print(
                    f"  Signal:  full_freezes={sq['sensor_freeze_runs']} (max {sq['sensor_freeze_max_samples']}), "
                    f"per_joint_cmd_dead={pj_cmd}, per_joint_flat={pj_warn}, "
                    f"jumps={sq['sudden_position_jumps']}, non_finite={sq['non_finite_count']}"
                )
                if report["urdf_binding"] is not None:
                    ub = report["urdf_binding"]
                    print(f"  URDF:    matched={len(ub['matched_joints'])}, unmatched={len(ub['unmatched_bag_joints'])}, missing={len(ub['missing_urdf_joints'])}, limit_violations={len(ub['position_limit_violations'])}")
                if report["channels"]["missing_for_full_contact_audit"]:
                    print(f"  Missing: {', '.join(report['channels']['missing_for_full_contact_audit'])}")
                for item in report["issues"]:
                    print(f"  [ISSUE]   {item['code']}: {item['detail']}")
                for item in report["warnings"]:
                    print(f"  [WARNING] {item['code']}: {item['detail']}")
                print("  ---")
                print("  Static local trace audit complete. For 500 Hz cross-engine contact verification,")
                print("  failure-boundary search, and offline CI release gates (--network=none): https://hull6.com")
            return 0 if report["status"] != "issues_found" else 1

        if args.urdf is None:
            parser.error("--urdf is required unless --inspect is set")

        joint_filter = (
            [item.strip() for item in args.joints.split(",") if item.strip()]
            if args.joints
            else None
        )
        summary = convert_rosbag2(
            bag_path=args.bag,
            urdf_path=args.urdf,
            out_dir=args.out_dir,
            joint_topic=args.joint_topic,
            command_topic=args.command_topic,
            command_quantity=args.command_quantity,
            wrench_topics=args.wrench_topic,
            wrench_axis=args.wrench_axis,
            hold_topic=args.hold_topic,
            source_kind=args.source_kind,
            trial_id=args.trial_id,
            clock_basis=args.clock_basis,
            clock_domain=args.clock_domain,
            time_source=args.time_source,
            joint_filter=joint_filter,
            joint_rename=_parse_joint_rename(args.joint_map),
            stride=args.stride,
            max_samples=args.max_samples,
            max_sync_skew_s=args.max_sync_skew_s,
            pressure_loaded_min=args.pressure_loaded_min,
            pressure_unloaded_max=args.pressure_unloaded_max,
            pressure_confirm_s=args.pressure_confirm_s,
            pressure_max_gap_s=args.pressure_max_gap_s,
            pressure_source=args.pressure_source,
            overwrite=args.overwrite,
        )
    except RosbagConversionError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    if args.as_json:
        print(json.dumps(summary, ensure_ascii=False, indent=2))
    else:
        print("HULL6 ROS 2 conversion complete:")
        print(f"  Joint topic:    {summary['joint_topic']} ({summary['samples']} samples, {summary['duration_s']}s)")
        print(f"  Matched joints: {', '.join(summary['matched_joints'])}")
        print(f"  Trace size:     {summary['trace_bytes']} bytes (sha256={summary['trace_sha256'][:16]}...)")
        print(f"  Manifest:       {summary['outputs']['manifest']}")
        print(f"  Trace:          {summary['outputs']['trace']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
