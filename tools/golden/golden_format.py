# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""DEC-19 golden container: a JSON header plus a raw little-endian float64 payload.

`<stem>.json` holds the header, `<stem>.f64` the payload. Columns are stored one
after another (column-major); inside a column the values are tick-major, so a
column of width w is a C-ordered (ticks, w) block.
"""
from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

SCHEMA = "rby1.servo.golden"
SCHEMA_VERSION = "1.0"


@dataclass(frozen=True)
class Column:
    name: str
    width: int
    unit: str

    def as_header(self) -> dict:
        return {"name": self.name, "width": self.width, "unit": self.unit}


def dumps_json(document: dict) -> str:
    """Canonical JSON text: fixed key order from the caller, shortest round-trip floats, no NaN."""
    return json.dumps(document, indent=1, ensure_ascii=False, allow_nan=False) + "\n"


def encode_payload(columns: list[Column], data: dict[str, np.ndarray], ticks: int) -> bytes:
    blocks = []
    for column in columns:
        block = np.asarray(data[column.name], dtype=np.float64).reshape(ticks, column.width)
        blocks.append(np.ascontiguousarray(block, dtype="<f8").tobytes())
    return b"".join(blocks)


def write_vector(stem: Path, header_before_payload: dict, columns: list[Column],
                 data: dict[str, np.ndarray], ticks: int, header_after_payload: dict) -> None:
    """Write `<stem>.json` and `<stem>.f64`. The payload hash sits between the two header parts."""
    payload = encode_payload(columns, data, ticks)
    header = {
        **header_before_payload,
        "ticks": ticks,
        "columns": [column.as_header() for column in columns],
        "byte_order": "little",
        "dtype": "float64",
        "layout": "column-major",
        "payload_sha256": hashlib.sha256(payload).hexdigest(),
        **header_after_payload,
    }
    stem.parent.mkdir(parents=True, exist_ok=True)
    _sibling(stem, ".f64").write_bytes(payload)
    _sibling(stem, ".json").write_text(dumps_json(header), encoding="utf-8")


def _sibling(stem: Path, suffix: str) -> Path:
    # not Path.with_suffix: a stem may contain dots of its own
    return stem.parent / (stem.name + suffix)


def read_vector(stem: Path, schema: str = SCHEMA) -> tuple[dict, dict[str, np.ndarray]]:
    """Read a DEC-19 container (by default a servo vector) and check its size and payload hash."""
    header = json.loads(_sibling(stem, ".json").read_text(encoding="utf-8"))
    if header.get("schema") != schema or header.get("schema_version", "").split(".")[0] != "1":
        raise ValueError(f"{stem}: not a {schema} 1.x vector")
    payload = _sibling(stem, ".f64").read_bytes()
    if hashlib.sha256(payload).hexdigest() != header["payload_sha256"]:
        raise ValueError(f"{stem}: payload sha256 mismatch")
    ticks = header["ticks"]
    expected_size = ticks * sum(column["width"] for column in header["columns"]) * 8
    if len(payload) != expected_size:
        raise ValueError(f"{stem}: payload is {len(payload)} bytes, header says {expected_size}")
    values = np.frombuffer(payload, dtype="<f8")
    data, offset = {}, 0
    for column in header["columns"]:
        count = ticks * column["width"]
        data[column["name"]] = values[offset:offset + count].reshape(ticks, column["width"])
        offset += count
    return header, data
