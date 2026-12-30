#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Offline checker for the plant protocol v1 hex vectors (PLANT_PROTOCOL.md).

Usage: validate_vectors.py [VECTORS_JSON [SPEC_MD]]   (defaults: the files next to this script)

Standard library only, so the sim repository can run it on its vendored snapshot without
installing anything. It is deliberately independent of generate_vectors.py (no shared code),
so a mistake in one shows up as a mismatch in the other. It checks:

* the document structure (keys, types, hex syntax) before anything else;
* that the layouts this checker decodes with equal the byte tables of the spec (section 5
  header and bodies, section 6.1 RT packets, message type and REJECT reason codes, the
  section 5.4 check order and canonical detail texts);
* for every vector, the CRC-8 and length rules of its framing, and that the decoded fields
  equal the hand-written ``fields`` recorded by the generator;
* every REJECT carries a canonical (reason, detail) pair, every RT state is torque- or
  legacy-marked (section 6.2);
* that no RBYS datagram is accepted as an RT packet by the scanner of Core <= 0.12.0, and
  that the 4bb8828 plant parser would return None for it;
* for every scenario whose input is a HELLO, an independent evaluation of the section 5.4
  check order and the section 9.2 link rules against the scenario's ``core_config``: drop,
  ACK or REJECT(reason, detail), the echo of (plant_instance_id, epoch), REJECT expected_*
  and ACK enums equal to that Core, and the exit behaviour of section 12.

Exit codes follow DEC-08: 0 all checks passed, 3 an input file is missing or not JSON,
4 at least one check failed, 70 internal error (a bug in this checker).
"""
from __future__ import annotations

import hashlib
import json
import re
import string
import struct
import sys
import traceback
from pathlib import Path
from typing import Any, Callable

# CRC-8/NRSC-5 (poly 0x31, init 0xFF, no reflection, xorout 0), the rby1-sdk kCRC8Table.
CRC8_CHECK_INPUT = b"123456789"
CRC8_CHECK_VALUE = 0xF7

MAGIC = b"RBYS"
HEADER_SIZE = 10
CRC_SIZE = 1
FROZEN_PREFIX_SIZE = 12
PROTO_MAJOR = 1
PROTO_MINOR = 0
MAX_DATAGRAM = 4096

MSG_HELLO, MSG_ACK, MSG_REJECT, MSG_PAUSE, MSG_RESUME = 0x01, 0x02, 0x03, 0x04, 0x05
MSG_NAMES = {MSG_HELLO: "HELLO", MSG_ACK: "ACK", MSG_REJECT: "REJECT", MSG_PAUSE: "PAUSE", MSG_RESUME: "RESUME"}
REASONS = {"MODEL": 1, "VERSION": 2, "DOF": 3, "JOINTS": 4, "DT": 5, "PROTO": 6}
REASON_NAMES = {code: name for name, code in REASONS.items()}

CAP_TORQUE_PLANT, CAP_ENGINE_FRICTION = 1 << 0, 1 << 1
CAP_KNOWN = CAP_TORQUE_PLANT | CAP_ENGINE_FRICTION
R_TORQUE_MARK, R_RESERVED = 1 << 7, 0b0111_1000

SERVO_MODELS = ("v1", "firmware")
FRICTION_MODELS = ("engine", "torque", "none")
OBSERVATION_CURRENTS = ("firmware", "ideal")

# Header and body layouts of protocol 1.0: (field, offset, kind, size). Header offsets are absolute,
# body offsets are relative to the body (absolute = 10 + offset). Kinds: u8/u16/u32/u64 little-endian,
# ascii (NUL-padded printable ASCII), hex (raw bytes as lowercase hex), zero (reserved, must be 0).
HEADER_LAYOUT: list[tuple[str, int, str, int]] = [
    ("magic", 0, "hex", 4),
    ("proto_major", 4, "u8", 1),
    ("proto_minor", 5, "u8", 1),
    ("msg_type", 6, "u8", 1),
    ("flags", 7, "u8", 1),
    ("body_len", 8, "u16", 2),
]
BODY_LAYOUTS: dict[int, list[tuple[str, int, str, int]]] = {
    MSG_HELLO: [
        ("plant_instance_id", 0, "u64", 8),
        ("epoch", 8, "u32", 4),
        ("dt_ns", 12, "u32", 4),
        ("capabilities", 16, "u32", 4),
        ("dof", 20, "u8", 1),
        ("model_version_major", 21, "u8", 1),
        ("model_version_minor", 22, "u8", 1),
        ("robot", 23, "ascii", 4),
        ("reserved0", 27, "zero", 1),
        ("joint_names_sha256", 28, "hex", 32),
        ("control_json_sha256", 60, "hex", 32),
        ("plant_kind", 92, "ascii", 16),
    ],
    MSG_ACK: [
        ("plant_instance_id", 0, "u64", 8),
        ("epoch", 8, "u32", 4),
        ("core_instance_id", 12, "u64", 8),
        ("mode", 20, "u8", 1),
        ("servo_model", 21, "u8", 1),
        ("friction_model", 22, "u8", 1),
        ("observation_current", 23, "u8", 1),
        ("protection_enabled", 24, "u8", 1),
        ("reserved0", 25, "zero", 3),
        ("control_json_sha256", 28, "hex", 32),
        ("core_version", 60, "ascii", 16),
    ],
    MSG_REJECT: [
        ("plant_instance_id", 0, "u64", 8),
        ("epoch", 8, "u32", 4),
        ("reason", 12, "u8", 1),
        ("core_proto_major", 13, "u8", 1),
        ("core_proto_minor", 14, "u8", 1),
        ("expected_dof", 15, "u8", 1),
        ("expected_model_version_major", 16, "u8", 1),
        ("expected_model_version_minor", 17, "u8", 1),
        ("expected_robot", 18, "ascii", 4),
        ("reserved0", 22, "zero", 2),
        ("expected_dt_ns", 24, "u32", 4),
        ("expected_joint_names_sha256", 28, "hex", 32),
        ("core_version", 60, "ascii", 16),
        ("detail", 76, "ascii", 64),
    ],
    MSG_PAUSE: [
        ("plant_instance_id", 0, "u64", 8),
        ("epoch", 8, "u32", 4),
        ("seq", 12, "u32", 4),
    ],
}
BODY_LAYOUTS[MSG_RESUME] = BODY_LAYOUTS[MSG_PAUSE]
BODY_SIZES = {msg: max(off + size for _, off, _, size in layout) for msg, layout in BODY_LAYOUTS.items()}

# RT packet layouts (section 6.1): (field, (offset const, offset per N), (size const, size per N)).
RtLayout = list[tuple[str, tuple[int, int], tuple[int, int]]]
RT_STATE_LAYOUT: RtLayout = [
    ("header", (0, 0), (2, 0)), ("len", (2, 0), (2, 0)), ("N", (4, 0), (1, 0)), ("t", (5, 0), (8, 0)),
    ("R", (13, 0), (0, 1)), ("P", (13, 1), (0, 8)), ("V", (13, 9), (0, 8)), ("C", (13, 17), (0, 8)),
    ("T", (13, 25), (0, 8)), ("crc", (13, 33), (1, 0)), ("footer", (14, 33), (2, 0)),
]
RT_COMMAND_LAYOUT: RtLayout = [
    ("header", (0, 0), (2, 0)), ("len", (2, 0), (2, 0)), ("N", (4, 0), (1, 0)), ("Mode", (5, 0), (0, 1)),
    ("Target", (5, 1), (0, 8)), ("FBG", (5, 9), (0, 4)), ("FF", (5, 13), (0, 8)), ("Finished", (5, 21), (1, 0)),
    ("crc", (6, 21), (1, 0)), ("footer", (7, 21), (2, 0)),
]

# Section 5.4 check order: (check number, reason, canonical detail).
HELLO_CHECKS: list[tuple[int, str, str]] = [
    (1, "PROTO", "protocol major version mismatch"),
    (2, "PROTO", "protocol minor version newer than core"),
    (3, "PROTO", "reserved field not zero"),
    (4, "PROTO", "unknown capability bit"),
    (5, "PROTO", "torque plant capability missing"),
    (6, "PROTO", "core runs legacy plant protocol"),
    (7, "MODEL", "robot model mismatch"),
    (8, "VERSION", "model version mismatch"),
    (9, "DOF", "dof mismatch"),
    (10, "JOINTS", "joint name list mismatch"),
    (11, "DT", "timestep mismatch"),
    (12, "PROTO", "engine friction capability missing"),
]
CANONICAL_REJECTS = {(reason, detail) for _, reason, detail in HELLO_CHECKS}

# Vector expectations: 'bad_crc' and 'bad_length' are dropped silently; 'reserved_not_zero' and
# 'body_len_mismatch' are protocol errors that Core answers with REJECT(PROTO) when the datagram is a HELLO.
EXPECTS = ("valid", "bad_crc", "bad_length", "reserved_not_zero", "body_len_mismatch")
KINDS = ("control", "rt_state", "rt_command")

_INT_FORMATS = {"u8": "<B", "u16": "<H", "u32": "<I", "u64": "<Q"}

_CRC8_TABLE: list[int] = []
for _byte in range(256):
    _crc = _byte
    for _ in range(8):
        _crc = ((_crc << 1) ^ 0x31) & 0xFF if _crc & 0x80 else (_crc << 1) & 0xFF
    _CRC8_TABLE.append(_crc)


def crc8(data: bytes) -> int:
    crc = 0xFF
    for b in data:
        crc = _CRC8_TABLE[crc ^ b]
    return crc


# --------------------------------------------------------------------------------------------------------
# Control datagrams
# --------------------------------------------------------------------------------------------------------

def _decode_ascii(raw: bytes) -> str:
    text, _, padding = raw.partition(b"\x00")
    if any(padding):
        raise ValueError("bytes after the NUL terminator are not all NUL")
    if any(c < 0x20 or c > 0x7E for c in text):
        raise ValueError("non-printable ASCII")
    return text.decode("ascii")


def _decode_field(raw: bytes, kind: str) -> Any:
    if kind in _INT_FORMATS:
        return struct.unpack(_INT_FORMATS[kind], raw)[0]
    if kind == "ascii":
        return _decode_ascii(raw)
    if kind in ("hex", "zero"):
        return raw.hex()
    raise AssertionError(kind)


def check_framing(datagram: bytes) -> dict[str, Any]:
    """Header and framing rules of section 4/5.1. Raises ValueError for datagrams that are dropped silently."""
    if len(datagram) < HEADER_SIZE + CRC_SIZE:
        raise ValueError("bad_length: shorter than header + CRC")
    if len(datagram) > MAX_DATAGRAM:
        raise ValueError("bad_length: longer than 4096")
    header = {name: _decode_field(datagram[off:off + size], kind) for name, off, kind, size in HEADER_LAYOUT}
    if bytes.fromhex(header["magic"]) != MAGIC:
        raise ValueError("bad_magic")
    if len(datagram) != HEADER_SIZE + header["body_len"] + CRC_SIZE:
        raise ValueError("bad_length: datagram length != 11 + body_len")
    if datagram[-1] != crc8(datagram[:-1]):
        raise ValueError("bad_crc")
    if header["body_len"] < FROZEN_PREFIX_SIZE:
        raise ValueError("bad_length: body_len < 12, identity prefix unreadable")
    header["plant_instance_id"], header["epoch"] = struct.unpack_from("<QI", datagram, HEADER_SIZE)
    return header


def decode_control(datagram: bytes) -> dict[str, Any]:
    """Decode an RBYS datagram strictly. Raises ValueError whose prefix is the vector expectation class."""
    header = check_framing(datagram)
    major, minor, msg_type = header["proto_major"], header["proto_minor"], header["msg_type"]
    out: dict[str, Any] = {
        "proto_major": major, "proto_minor": minor, "msg_type": MSG_NAMES.get(msg_type, f"0x{msg_type:02x}"),
        "flags": header["flags"], "body_len": header["body_len"],
        "plant_instance_id": header["plant_instance_id"], "epoch": header["epoch"],
    }
    if major != PROTO_MAJOR or minor > PROTO_MINOR or msg_type not in BODY_LAYOUTS:
        # Only the frozen prefix (instance id, epoch) is readable across versions.
        return out
    if header["flags"] != 0:
        raise ValueError("reserved_not_zero: flags")
    if header["body_len"] != BODY_SIZES[msg_type]:
        raise ValueError(f"body_len_mismatch: {header['body_len']} != {BODY_SIZES[msg_type]}")
    body = datagram[HEADER_SIZE:HEADER_SIZE + header["body_len"]]
    for name, off, kind, size in BODY_LAYOUTS[msg_type]:
        value = _decode_field(body[off:off + size], kind)
        if kind == "zero":
            if any(body[off:off + size]):
                raise ValueError(f"reserved_not_zero: {name}")
            continue
        out[name] = value
    return out


# --------------------------------------------------------------------------------------------------------
# RT packets
# --------------------------------------------------------------------------------------------------------

def sdk_validate_rt(packet: bytes) -> tuple[bool, int]:
    """Python transcription of rb::ValidateRTProtocol (real_time_control_protocol.cpp:90-123)."""
    size = len(packet)
    if size < 2:
        return False, 0
    if not (packet[0] == 0x24 and packet[1] == 0x24):
        return False, 2
    if size < 4:
        return False, 0
    length = packet[2] | (packet[3] << 8)
    total = 4 + length
    if size < total:
        return False, 0
    if total < 3 or not (packet[total - 1] == 0x25 and packet[total - 2] == 0x25):
        return False, total
    if packet[total - 3] != crc8(packet[:total - 3]):
        return False, total
    return True, total


def old_core_scan_hits(datagram: bytes) -> list[int]:
    """Offsets where the Core <= 0.12.0 byte scanner (spec [C05]) would accept an RT packet."""
    return [i for i in range(len(datagram)) if sdk_validate_rt(datagram[i:])[0]]


def old_plant_parser_accepts(datagram: bytes) -> bool:
    """Header guards of the 4bb8828 parse_robot_command_packet (spec [P03]); True means it would parse on."""
    if len(datagram) < 6 or datagram[0] != 0x24 or datagram[1] != 0x24:
        return False
    if datagram[-1] != 0x25 or datagram[-2] != 0x25:
        return False
    return datagram[-3] == crc8(datagram[:-3])


def _rt_offsets(layout: RtLayout, n: int) -> dict[str, tuple[int, int]]:
    return {name: (oc + ok * n, sc + sk * n) for name, (oc, ok), (sc, sk) in layout}


def _decode_rt(packet: bytes, layout: RtLayout, arrays: dict[str, str]) -> dict[str, Any]:
    ok, total = sdk_validate_rt(packet)
    if not ok or total != len(packet):
        raise ValueError("bad_rt_framing")
    n = packet[4]
    off = _rt_offsets(layout, n)
    if off["footer"][0] + off["footer"][1] != len(packet):
        raise ValueError("bad_length: len field does not match N")
    out: dict[str, Any] = {"N": n}
    for name, fmt in arrays.items():
        start = off[name][0]
        out[name] = list(struct.unpack_from(f"<{n}{fmt}", packet, start)) if fmt != "B" else list(packet[start:start + n])
    return out


def decode_rt_state(packet: bytes) -> dict[str, Any]:
    """Decode an SDK RobotState RT packet, keeping R as raw bytes (section 6.4)."""
    out = _decode_rt(packet, RT_STATE_LAYOUT, {"R": "B", "P": "d", "V": "d", "C": "d", "T": "d"})
    out["t"] = struct.unpack_from("<d", packet, _rt_offsets(RT_STATE_LAYOUT, out["N"])["t"][0])[0]
    return out


def decode_rt_command(packet: bytes) -> dict[str, Any]:
    """Decode an SDK RobotCommand RT packet, keeping Mode and Finished as raw bytes (section 6.4)."""
    out = _decode_rt(packet, RT_COMMAND_LAYOUT, {"Mode": "B", "Target": "d", "FBG": "I", "FF": "d"})
    out["Finished"] = packet[_rt_offsets(RT_COMMAND_LAYOUT, out["N"])["Finished"][0]]
    return out


def r_marking(r: list[int]) -> str:
    """Section 6.2: 'torque' if every R has bit 7, 'legacy' if every R is 0 or 1, else 'malformed'."""
    if all(b & R_TORQUE_MARK and not b & R_RESERVED for b in r):
        return "torque"
    if all(b in (0, 1) for b in r):
        return "legacy"
    return "malformed"


# --------------------------------------------------------------------------------------------------------
# Independent HELLO evaluator (sections 5.4, 8, 9.2)
# --------------------------------------------------------------------------------------------------------

def evaluate_hello(datagram: bytes, core: dict[str, Any], joint_digest: str) -> tuple[str, str, str]:
    """What a Core in state `core` does with `datagram`: ('drop', why, ''), ('ack', 'new'|'same', '')
    or ('reject', reason, detail). Reads raw bytes itself instead of reusing decode_control."""
    try:
        header = check_framing(datagram)
    except ValueError as err:
        return "drop", str(err), ""
    if header["msg_type"] != MSG_HELLO:
        return "drop", "not a HELLO", ""

    def reject(number: int) -> tuple[str, str, str]:
        _, reason, detail = HELLO_CHECKS[number - 1]
        return "reject", reason, detail

    body = datagram[HEADER_SIZE:-CRC_SIZE]
    core_major, core_minor = core["proto"]
    if header["proto_major"] != core_major:
        return reject(1)
    if header["proto_minor"] > core_minor:
        return reject(2)
    if header["flags"] != 0 or len(body) != 108 or body[27] != 0:
        return reject(3)
    dt_ns, caps, dof, ver_major, ver_minor = struct.unpack_from("<IIBBB", body, 12)
    if caps & ~CAP_KNOWN:
        return reject(4)
    if not caps & CAP_TORQUE_PLANT:
        return reject(5)
    if core["mode"] == "legacy" or core["plant_protocol"] == "legacy":
        return reject(6)
    if body[23:27] != core["robot"].encode("ascii").ljust(4, b"\x00"):
        return reject(7)
    if [ver_major, ver_minor] != list(core["model_version"]):
        return reject(8)
    if dof != core["dof"]:
        return reject(9)
    if body[28:60].hex() != joint_digest:
        return reject(10)
    if dt_ns != core["dt_ns"]:
        return reject(11)
    if core["friction_model"] == "engine" and not caps & CAP_ENGINE_FRICTION:
        return reject(12)
    link = core.get("link")
    if link is None or link["plant_instance_id"] != header["plant_instance_id"]:
        return "ack", "new", ""
    if header["epoch"] > link["epoch"]:
        return "ack", "new", ""
    if header["epoch"] == link["epoch"]:
        return "ack", "same", ""
    return "drop", "stale epoch", ""


# --------------------------------------------------------------------------------------------------------
# Spec tables
# --------------------------------------------------------------------------------------------------------

_SPEC_TYPE_TO_KIND = {"u8": "u8", "u16": "u16", "u32": "u32", "u64": "u64", "ascii": "ascii", "bytes": "hex"}


def _table_after(lines: list[str], marker: str) -> list[list[str]]:
    """Data rows of the first markdown table after the first line that starts with `marker`."""
    start = next((i for i, line in enumerate(lines) if line.startswith(marker)), None)
    if start is None:
        raise ValueError(f"spec: no line starting with {marker!r}")
    i = start + 1
    while i < len(lines) and not lines[i].startswith("|"):
        i += 1
    rows = []
    while i < len(lines) and lines[i].startswith("|"):
        rows.append([cell.strip() for cell in lines[i].strip().strip("|").split("|")])
        i += 1
    if len(rows) < 3:
        raise ValueError(f"spec: no table after {marker!r}")
    return rows[2:]  # skip the header row and the |---| row


def _first_code(cell: str) -> str:
    match = re.search(r"`([^`]*)`", cell)
    return match.group(1) if match else cell.split()[0]


def _linear(expr: str) -> tuple[int, int]:
    """'13 + 9N' -> (13, 9); 'N' -> (0, 1); '8N' -> (0, 8); '5' -> (5, 0)."""
    const, per_n = 0, 0
    for term in expr.replace(" ", "").split("+"):
        if term.endswith("N"):
            per_n += int(term[:-1] or "1")
        else:
            const += int(term)
    return const, per_n


def check_spec(checker: "Checker", md: str) -> None:
    lines = md.splitlines()

    def guarded(what: str, fn: Callable[[], None]) -> None:
        try:
            fn()
        except (ValueError, IndexError, KeyError) as err:
            checker.check(False, f"spec {what}: cannot parse ({err})")

    def header() -> None:
        rows = _table_after(lines, "### 5.1 Header")
        spec = [(_first_code(r[3]), int(r[0]), r[2], int(r[1])) for r in rows if r[0].isdigit() and r[1].isdigit()]
        mine = [(name, off, "bytes" if name == "magic" else kind, size) for name, off, kind, size in HEADER_LAYOUT]
        checker.check(spec == mine, f"spec 5.1 header table {spec} != checker layout {mine}")
        crc_row = next(r for r in rows if _first_code(r[3]) == "crc")
        checker.check(crc_row[0] == "10 + `body_len`" and crc_row[1] == "1", "spec 5.1: crc row not at 10 + body_len")
        codes = dict((int(c, 16), n) for c, n in re.findall(r"(0x[0-9A-Fa-f]{2}) (\w+)", rows[3][4]))
        checker.check(codes == MSG_NAMES, f"spec 5.1 msg_type codes {codes} != {MSG_NAMES}")

    def bodies() -> None:
        for msg, marker in ((MSG_HELLO, "### 5.2 HELLO"), (MSG_ACK, "### 5.3 ACK"), (MSG_REJECT, "### 5.4 REJECT"),
                            (MSG_PAUSE, "### 5.5 PAUSE and RESUME")):
            heading = next(line for line in lines if line.startswith(marker))
            sizes = re.search(r"body (\d+) bytes, datagram (\d+) bytes", heading)
            checker.check(sizes is not None and int(sizes.group(1)) == BODY_SIZES[msg]
                          and int(sizes.group(2)) == BODY_SIZES[msg] + HEADER_SIZE + CRC_SIZE,
                          f"spec {marker}: heading sizes do not match body size {BODY_SIZES[msg]}")
            rows = _table_after(lines, marker)
            spec_fields = []
            for r in rows:
                name, off, size, typ = _first_code(r[3]), int(r[0]) - HEADER_SIZE, int(r[1]), r[2]
                if name == "crc":
                    checker.check(off == BODY_SIZES[msg] and size == 1, f"spec {marker}: crc row offset")
                    continue
                kind = "zero" if name.startswith("reserved") else _SPEC_TYPE_TO_KIND.get(typ, typ)
                spec_fields.append((name, off, kind, size))
            checker.check(spec_fields == BODY_LAYOUTS[msg],
                          f"spec {marker}: table {spec_fields} != checker layout {BODY_LAYOUTS[msg]}")
        reason_row = next(r for r in _table_after(lines, "### 5.4 REJECT") if _first_code(r[3]) == "reason")
        codes = {name: int(code) for code, name in re.findall(r"(\d+) `(\w+)`", reason_row[4])}
        checker.check(codes == REASONS, f"spec 5.4 reason codes {codes} != {REASONS}")

    def check_order() -> None:
        rows = _table_after(lines, "Core checks a HELLO in this order")
        spec = [(int(r[0]), _first_code(r[2]), _first_code(r[3])) for r in rows]
        checker.check(spec == HELLO_CHECKS, f"spec 5.4 check order {spec} != checker {HELLO_CHECKS}")

    def rt_tables() -> None:
        names = {"24 24": "header", "25 25": "footer", "R[N]": "R", "P[N]": "P", "V[N]": "V", "C[N]": "C",
                 "T[N]": "T", "Mode[N]": "Mode", "Target[N]": "Target", "FBG[N]": "FBG", "FF[N]": "FF"}
        for marker, layout in (("**State packet", RT_STATE_LAYOUT), ("**Command packet", RT_COMMAND_LAYOUT)):
            spec = []
            for r in _table_after(lines, marker):
                code = _first_code(r[2])
                name = "crc" if r[2].startswith("CRC") else names.get(code, code)
                spec.append((name, _linear(r[0]), _linear(r[1])))
            checker.check(spec == layout, f"spec 6.1 {marker}: table {spec} != checker layout {layout}")

    def r_bits() -> None:
        rows = _table_after(lines, "Torque-mode `R` bits")
        bits = {int(r[0]): _first_code(r[1]) for r in rows if r[0].isdigit()}
        checker.check(bits.get(7) == "TORQUE_MARK" and set(bits) == {0, 1, 2, 7}
                      and R_RESERVED == sum(1 << b for b in range(3, 7)),
                      f"spec 6.2 R bits {bits} do not match TORQUE_MARK = bit 7, reserved bits 3-6")

    for what, fn in (("5.1", header), ("5.2-5.5", bodies), ("5.4 order", check_order), ("6.1", rt_tables),
                     ("6.2", r_bits)):
        guarded(what, fn)


# --------------------------------------------------------------------------------------------------------
# Document checks
# --------------------------------------------------------------------------------------------------------

def _same(expected: Any, actual: Any) -> bool:
    # Floats are compared bit for bit so -0.0, NaN payloads and rounding are caught.
    if isinstance(expected, float) or isinstance(actual, float):
        try:
            return struct.pack("<d", float(expected)) == struct.pack("<d", float(actual))
        except (TypeError, ValueError):
            return False
    if isinstance(expected, list) and isinstance(actual, list):
        return len(expected) == len(actual) and all(_same(e, a) for e, a in zip(expected, actual))
    return type(expected) is type(actual) and expected == actual


class Checker:
    def __init__(self) -> None:
        self.failures: list[str] = []
        self.passed = 0

    def check(self, condition: bool, message: str) -> bool:
        if condition:
            self.passed += 1
        else:
            self.failures.append(message)
        return condition


_VECTOR_KEYS = {"id": str, "kind": str, "direction": str, "expect": str, "length": int, "hex": str,
                "fields": dict, "notes": str}
_SCENARIO_KEYS = {"id": str, "core": str, "core_config": dict, "core_state": str, "input": str, "action": str}
_CORE_KEYS = {"robot": str, "model_version": list, "dof": int, "dt_ns": int, "joint_list": str, "proto": list,
              "core_version": str, "plant_protocol": str, "friction_model": str, "servo_model": str,
              "observation_current": str, "protection_enabled": bool, "mode": str}


def _has_keys(checker: Checker, where: str, obj: Any, keys: dict[str, type]) -> bool:
    if not checker.check(isinstance(obj, dict), f"{where}: not an object"):
        return False
    bad = [k for k, t in keys.items() if not isinstance(obj.get(k), t) or (t is int and isinstance(obj.get(k), bool))]
    return checker.check(not bad, f"{where}: missing or mistyped keys {bad}")


def check_structure(checker: Checker, doc: Any) -> bool:
    """Shape of the file. Returns False if the top level is unusable; marks bad items with '_bad'."""
    if not _has_keys(checker, "document", doc, {"crc": dict, "joint_lists": dict, "vectors": list, "scenarios": list}):
        return False
    for model, entry in doc["joint_lists"].items():
        if _has_keys(checker, f"joint list {model}", entry, {"dof": int, "names": list, "sha256": str}):
            checker.check(all(isinstance(n, str) for n in entry["names"]), f"joint list {model}: names not strings")
    for i, vec in enumerate(doc["vectors"]):
        ok = _has_keys(checker, f"vector #{i}", vec, _VECTOR_KEYS)
        if ok:
            ok = checker.check(vec["kind"] in KINDS, f"vector {vec['id']}: kind {vec['kind']!r} not in {KINDS}")
            ok &= checker.check(vec["expect"] in EXPECTS, f"vector {vec['id']}: expect {vec['expect']!r} not in {EXPECTS}")
            ok &= checker.check(len(vec["hex"]) % 2 == 0 and all(c in string.hexdigits.lower() for c in vec["hex"]),
                                f"vector {vec['id']}: hex is not even-length lowercase hex")
        if not ok and isinstance(vec, dict):
            vec["_bad"] = True
    for i, sc in enumerate(doc["scenarios"]):
        ok = _has_keys(checker, f"scenario #{i}", sc, _SCENARIO_KEYS)
        ok = ok and checker.check("reply" in sc and (sc["reply"] is None or isinstance(sc["reply"], str)),
                                  f"scenario {sc['id']}: reply must be a vector id or null")
        ok = ok and _has_keys(checker, f"scenario {sc['id']} core_config", sc["core_config"], _CORE_KEYS)
        if not ok and isinstance(sc, dict):
            sc["_bad"] = True
    return True


def _check_fields(checker: Checker, vid: str, expected: dict[str, Any], decoded: dict[str, Any]) -> None:
    for key, value in expected.items():
        checker.check(key in decoded and _same(value, decoded[key]),
                      f"{vid}: field {key} expected {value!r}, decoded {decoded.get(key)!r}")
    checker.check(set(decoded) <= set(expected), f"{vid}: decoded fields not recorded: {sorted(set(decoded) - set(expected))}")


def check_vector(checker: Checker, vec: dict[str, Any]) -> None:
    vid, expect, kind = vec["id"], vec["expect"], vec["kind"]
    data = bytes.fromhex(vec["hex"])
    checker.check(len(data) == vec["length"], f"{vid}: length {len(data)} != declared {vec['length']}")
    checker.check(len(data) <= MAX_DATAGRAM, f"{vid}: longer than {MAX_DATAGRAM} bytes")

    if kind == "control":
        checker.check(old_core_scan_hits(data) == [], f"{vid}: Core <= 0.12.0 scanner would accept an RT packet")
        checker.check(not old_plant_parser_accepts(data), f"{vid}: 4bb8828 plant parser would not return None")
        decoder: Callable[[bytes], dict[str, Any]] = decode_control
    else:
        decoder = decode_rt_state if kind == "rt_state" else decode_rt_command
    try:
        decoded = decoder(data)
    except ValueError as err:
        checker.check(str(err).split(":")[0] == expect, f"{vid}: expected {expect}, got {err}")
        return
    if not checker.check(expect == "valid", f"{vid}: expected {expect}, but it decoded"):
        return
    checker.check(bool(vec["fields"]), f"{vid}: valid vector without recorded fields")
    _check_fields(checker, vid, vec["fields"], decoded)

    if kind == "control" and decoded["msg_type"] == "REJECT":
        pair = (REASON_NAMES.get(decoded["reason"], "?"), decoded["detail"])
        checker.check(pair in CANONICAL_REJECTS, f"{vid}: (reason, detail) {pair} is not a canonical 5.4 pair")
    if kind == "control" and decoded["msg_type"] in ("ACK", "REJECT", "HELLO"):
        checker.check(decoded["plant_instance_id"] != 0, f"{vid}: plant_instance_id is 0")
    if kind == "control" and decoded["msg_type"] == "ACK":
        checker.check(decoded["core_instance_id"] != 0, f"{vid}: core_instance_id is 0")
    if kind == "rt_state":
        checker.check(r_marking(decoded["R"]) != "malformed", f"{vid}: R bytes are neither torque- nor legacy-marked")


def check_scenario(checker: Checker, sc: dict[str, Any], by_id: dict[str, dict[str, Any]],
                   joint_lists: dict[str, Any]) -> None:
    sid, core = sc["id"], sc["core_config"]
    inp, reply = by_id.get(sc["input"]), by_id.get(sc["reply"]) if sc["reply"] else None
    if not checker.check(inp is not None, f"{sid}: unknown or malformed input {sc['input']}"):
        return
    if not checker.check(sc["reply"] is None or reply is not None, f"{sid}: unknown or malformed reply {sc['reply']}"):
        return
    joint_list = joint_lists.get(core["joint_list"])
    if not checker.check(isinstance(joint_list, dict) and joint_list.get("dof") == core["dof"],
                         f"{sid}: core joint_list {core['joint_list']} missing or its dof != core dof"):
        return
    data = bytes.fromhex(inp["hex"])
    is_hello = inp["kind"] == "control" and len(data) > 6 and data[:4] == MAGIC and data[6] == MSG_HELLO
    reply_msg = None
    if reply is not None and reply["kind"] == "control":
        if not checker.check(reply["expect"] == "valid", f"{sid}: reply {reply['id']} is not a valid datagram"):
            return
        try:
            reply_msg = decode_control(bytes.fromhex(reply["hex"]))
        except ValueError as err:
            checker.check(False, f"{sid}: reply {reply['id']} does not decode ({err})")
            return

    if not is_hello:
        # Section 8: Core sends a control datagram only as the answer to a HELLO.
        checker.check(reply_msg is None, f"{sid}: Core answers a non-HELLO input with a control datagram")
        return

    verdict, reason, detail = evaluate_hello(data, core, joint_list["sha256"])
    if verdict == "drop":
        checker.check(reply is None, f"{sid}: evaluator drops the HELLO ({reason}), scenario replies {sc['reply']}")
        return
    if not checker.check(reply_msg is not None, f"{sid}: evaluator says {verdict.upper()}, scenario has no control reply"):
        return
    hello = check_framing(data)
    checker.check((reply_msg["plant_instance_id"], reply_msg["epoch"]) == (hello["plant_instance_id"], hello["epoch"]),
                  f"{sid}: reply does not echo the HELLO's (plant_instance_id, epoch)")
    checker.check(reply_msg.get("core_version") == core["core_version"], f"{sid}: reply core_version != core")
    linked_or_legacy = core.get("link") is not None or core["mode"] == "legacy" or core["plant_protocol"] == "legacy"

    if verdict == "ack":
        if not checker.check(reply_msg["msg_type"] == "ACK", f"{sid}: evaluator says ACK, reply is {reply_msg['msg_type']}"):
            return
        checker.check(reply_msg["mode"] == 1, f"{sid}: ACK mode != 1 (torque)")
        checker.check(reply_msg["friction_model"] == FRICTION_MODELS.index(core["friction_model"]),
                      f"{sid}: ACK friction_model != core {core['friction_model']}")
        checker.check(reply_msg["servo_model"] == SERVO_MODELS.index(core["servo_model"]),
                      f"{sid}: ACK servo_model != core {core['servo_model']}")
        checker.check(reply_msg["observation_current"] == OBSERVATION_CURRENTS.index(core["observation_current"]),
                      f"{sid}: ACK observation_current != core {core['observation_current']}")
        checker.check(reply_msg["protection_enabled"] == int(core["protection_enabled"]),
                      f"{sid}: ACK protection_enabled != core")
        wants = "no reset" if reason == "same" else "Reset hook"
        checker.check(wants in sc["action"], f"{sid}: {reason} link, action should say '{wants}'")
        return

    if not checker.check(reply_msg["msg_type"] == "REJECT", f"{sid}: evaluator says REJECT({reason}), reply is {reply_msg['msg_type']}"):
        return
    checker.check((REASON_NAMES.get(reply_msg["reason"]), reply_msg["detail"]) == (reason, detail),
                  f"{sid}: evaluator says REJECT({reason}, {detail!r}), reply has "
                  f"({REASON_NAMES.get(reply_msg['reason'])}, {reply_msg['detail']!r})")
    expected = {
        "core_proto_major": core["proto"][0], "core_proto_minor": core["proto"][1], "expected_dof": core["dof"],
        "expected_model_version_major": core["model_version"][0],
        "expected_model_version_minor": core["model_version"][1], "expected_robot": core["robot"],
        "expected_dt_ns": core["dt_ns"], "expected_joint_names_sha256": joint_list["sha256"],
    }
    for key, value in expected.items():
        checker.check(reply_msg[key] == value, f"{sid}: REJECT {key} = {reply_msg[key]!r}, core has {value!r}")
    # Section 12: exit 4 only for an undecided or unlinked Core; a legacy or linked Core keeps running.
    wants = "no exit" if linked_or_legacy else "exit 4"
    checker.check(wants in sc["action"], f"{sid}: REJECT by this Core should say '{wants}' in the action")


def check_file(doc: Any, spec_md: str) -> tuple[Checker, int, int]:
    checker = Checker()
    checker.check(crc8(CRC8_CHECK_INPUT) == CRC8_CHECK_VALUE, "CRC-8 check value is not 0xF7")
    check_spec(checker, spec_md)
    if not check_structure(checker, doc):
        return checker, 0, 0
    checker.check(doc["crc"].get("check") == f"0x{CRC8_CHECK_VALUE:02X}", "crc.check in file != 0xF7")

    for model, entry in doc["joint_lists"].items():
        if isinstance(entry, dict) and isinstance(entry.get("names"), list) and all(isinstance(n, str) for n in entry["names"]):
            digest = hashlib.sha256("\n".join(entry["names"]).encode("ascii", "replace")).hexdigest()
            checker.check(digest == entry.get("sha256"), f"joint list {model}: sha256 mismatch")
            checker.check(len(entry["names"]) == entry.get("dof"), f"joint list {model}: dof mismatch")

    good = [v for v in doc["vectors"] if isinstance(v, dict) and not v.get("_bad")]
    ids = [v["id"] for v in good]
    checker.check(len(ids) == len(set(ids)), "duplicate vector ids")
    for vec in good:
        check_vector(checker, vec)

    by_id = {v["id"]: v for v in good}
    scenarios = [s for s in doc["scenarios"] if isinstance(s, dict) and not s.get("_bad")]
    for sc in scenarios:
        check_scenario(checker, sc, by_id, doc["joint_lists"])
    return checker, len(doc["vectors"]), len(doc["scenarios"])


def main(argv: list[str]) -> int:
    here = Path(__file__).resolve().parent
    vectors_path = Path(argv[1]) if len(argv) > 1 else here / "plant_protocol_v1_vectors.json"
    spec_path = Path(argv[2]) if len(argv) > 2 else here / "PLANT_PROTOCOL.md"
    try:
        doc = json.loads(vectors_path.read_text(encoding="utf-8"))
        spec_md = spec_path.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError, json.JSONDecodeError) as err:
        print(f"error: cannot read input: {err}", file=sys.stderr)
        return 3
    checker, n_vectors, n_scenarios = check_file(doc, spec_md)
    for failure in checker.failures:
        print(f"FAIL {failure}")
    print(f"{n_vectors} vectors, {n_scenarios} scenarios: {checker.passed} checks passed, {len(checker.failures)} failed")
    return 0 if not checker.failures else 4


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv))
    except Exception:  # noqa: BLE001 - DEC-08 maps any unexpected exception to 70, not Python's default 1.
        traceback.print_exc()
        sys.exit(70)
