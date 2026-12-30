# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Python client for the batch driver built from ``main.cpp`` by ``run.sh``.

Requests are queued and sent to one driver process per :meth:`SdkHarness.run`,
so thousands of packets cost one process start.
"""
from __future__ import annotations

import struct
import subprocess
from dataclasses import dataclass
from pathlib import Path

import numpy as np

_OP_BUILD_STATE = 1
_OP_BUILD_COMMAND = 2
_OP_PARSE_STATE = 3
_OP_PARSE_COMMAND = 4

_F64 = np.dtype("<f8")
_U32 = np.dtype("<u4")
_U8 = np.dtype("u1")


@dataclass(frozen=True)
class SdkParse:
    """What the SDK reported for one datagram: ValidateRTProtocol, then the parsed fields."""

    valid: bool
    consumed: int
    fields: dict[str, object] | None


class SdkHarness:
    def __init__(self, executable: str | Path) -> None:
        self._executable = str(executable)
        self._requests: list[tuple[int, bytes]] = []

    # -- request builders ---------------------------------------------------

    def build_state(self, t, is_ready, position, velocity, current, torque) -> int:
        dof = len(position)
        body = b"".join((
            struct.pack("<Bd", dof, t),
            np.asarray(is_ready, dtype=_U8).tobytes(),
            *(np.asarray(a, dtype=_F64).tobytes() for a in (position, velocity, current, torque)),
        ))
        return self._queue(_OP_BUILD_STATE, body)

    def build_command(self, mode, target, feedback_gain, feedforward_torque, finished) -> int:
        dof = len(target)
        body = b"".join((
            struct.pack("<B", dof),
            np.asarray(mode, dtype=_U8).tobytes(),
            np.asarray(target, dtype=_F64).tobytes(),
            np.asarray(feedback_gain, dtype=_U32).tobytes(),
            np.asarray(feedforward_torque, dtype=_F64).tobytes(),
            struct.pack("<B", int(finished)),
        ))
        return self._queue(_OP_BUILD_COMMAND, body)

    def parse_state(self, packet: bytes) -> int:
        return self._queue(_OP_PARSE_STATE, bytes(packet))

    def parse_command(self, packet: bytes) -> int:
        return self._queue(_OP_PARSE_COMMAND, bytes(packet))

    # -- execution ----------------------------------------------------------

    def run(self) -> list[bytes | SdkParse]:
        """Run every queued request; results are in request order (the index each builder returned)."""
        requests, self._requests = self._requests, []
        stdin = b"".join(struct.pack("<BI", op, len(body)) + body for op, body in requests)
        completed = subprocess.run(
            [self._executable], input=stdin, capture_output=True, check=True, timeout=600
        )
        out = completed.stdout
        results: list[bytes | SdkParse] = []
        offset = 0
        for op, _ in requests:
            (size,) = struct.unpack_from("<I", out, offset)
            offset += 4
            body = out[offset : offset + size]
            offset += size
            if op in (_OP_PARSE_STATE, _OP_PARSE_COMMAND):
                results.append(_decode_parse(op, body))
            else:
                results.append(body)
        if offset != len(out):
            raise RuntimeError("driver wrote more responses than requested")
        return results

    def _queue(self, op: int, body: bytes) -> int:
        self._requests.append((op, body))
        return len(self._requests) - 1


def _decode_parse(op: int, body: bytes) -> SdkParse:
    valid, consumed = struct.unpack_from("<Bi", body, 0)
    if not valid:
        return SdkParse(False, consumed, None)
    offset = 5
    dof = body[offset]
    offset += 1

    def take(dtype: np.dtype, count: int) -> np.ndarray:
        nonlocal offset
        values = np.frombuffer(body, dtype=dtype, count=count, offset=offset).copy()
        offset += dtype.itemsize * count
        return values

    if op == _OP_PARSE_STATE:
        fields = {
            "dof": dof,
            "t": take(_F64, 1)[0],
            "is_ready": take(_U8, dof).astype(bool),
            "position": take(_F64, dof),
            "velocity": take(_F64, dof),
            "current": take(_F64, dof),
            "torque": take(_F64, dof),
        }
    else:
        fields = {
            "dof": dof,
            "mode": take(_U8, dof).astype(bool),
            "target": take(_F64, dof),
            "feedback_gain": take(_U32, dof),
            "feedforward_torque": take(_F64, dof),
            "finished": bool(take(_U8, 1)[0]),
        }
    return SdkParse(True, consumed, fields)
