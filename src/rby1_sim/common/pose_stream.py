# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Codec for the pose stream, contract version 1 (``docs/contracts/pose-stream.md``, plan task P5.02).

One frame carries the world pose of every body of a layout for one physics step::

    "RB61" | version:u8 = 1 | reserved:u8 = 0 | body_count:u16 | layout_id[16]
           | epoch:u64 | sequence:u64 | monotonic_ns:u64 | sim_time:f64 | poses[N][7]:f32

little-endian, 56 header bytes, a pose is ``px py pz qx qy qz qw`` (scalar last, the PhysX tensor order).

The physics loop publishes with :class:`PoseFrameEncoder`, which writes into a buffer allocated once and
returns a read-only view of it. Receivers call :func:`decode`, which checks every rule of the contract and
raises :class:`PoseStreamError` naming the broken one (``error.reason``), so a receive loop can count drops by
reason, and keep only fresh frames with :class:`FrameOrder`. :func:`encode` is the checked, allocating
counterpart for tools and tests.
"""
from __future__ import annotations

import enum
import hashlib
import json
import math
import struct
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

__all__ = [
    "HEADER_SIZE",
    "LAYOUT_ID_SIZE",
    "MAGIC",
    "MAX_BODY_COUNT",
    "POSE_FIELDS",
    "VERSION",
    "FrameOrder",
    "PoseFrame",
    "PoseFrameEncoder",
    "PoseStreamError",
    "Rejection",
    "UnsupportedPoseStreamVersion",
    "decode",
    "encode",
    "frame_size",
    "layout_id",
]

MAGIC = b"RB61"
VERSION = 1
LAYOUT_ID_SIZE = 16
POSE_FIELDS = 7  # px py pz qx qy qz qw
_HEADER = struct.Struct("<4sBBH16sQQQd")
HEADER_SIZE = _HEADER.size
_POSE_SIZE = POSE_FIELDS * 4
# Largest IPv4 UDP payload: a frame must fit one datagram.
_MAX_DATAGRAM = 65507
MAX_BODY_COUNT = (_MAX_DATAGRAM - HEADER_SIZE) // _POSE_SIZE
# float32 storage of a normalized quaternion is good to ~1e-7; anything further off is not a rotation.
QUATERNION_NORM_TOLERANCE = 1e-3
_U64_MAX = (1 << 64) - 1
_POSE_DTYPE = np.dtype("<f4")


class Rejection(enum.Enum):
    """The contract rule a frame breaks (section "Validity")."""

    SHORT = "short"
    MAGIC = "magic"
    VERSION = "version"
    RESERVED = "reserved"
    BODY_COUNT = "body_count"
    SIZE = "size"
    LAYOUT = "layout"
    SIM_TIME = "sim_time"
    NON_FINITE = "non_finite"
    QUATERNION = "quaternion"


class PoseStreamError(ValueError):
    """A frame that breaks the contract; ``reason`` names the rule."""

    def __init__(self, reason: Rejection, message: str):
        super().__init__(f"pose stream frame rejected ({reason.value}): {message}")
        self.reason = reason


class UnsupportedPoseStreamVersion(PoseStreamError):
    """A frame of another contract version (DEC-20: the message names both versions)."""

    def __init__(self, version: int):
        super().__init__(Rejection.VERSION, f"version {version}, this reader supports version {VERSION} only")
        self.version = version


@dataclass(frozen=True)
class PoseFrame:
    """One decoded frame. ``poses`` is a read-only ``(N, 7)`` float32 array, row ``i`` = body ``i`` of the layout."""

    layout_id: bytes
    epoch: int
    sequence: int
    monotonic_ns: int
    sim_time: float
    poses: np.ndarray

    def __post_init__(self) -> None:
        poses = np.array(self.poses, dtype=np.float32)  # an owned copy: a frozen frame must not change under us
        if poses.ndim != 2 or poses.shape[1] != POSE_FIELDS:
            raise ValueError(f"poses must be N x {POSE_FIELDS}, got shape {poses.shape}")
        poses.flags.writeable = False
        object.__setattr__(self, "poses", poses)

    @property
    def body_count(self) -> int:
        return int(self.poses.shape[0])

    @property
    def order(self) -> tuple[int, int]:
        """Receivers use a frame only when this is greater than the last used frame's (section "Order and loss").

        The comparison holds within one ``layout_id`` only: a restarted sender has a new layout and may start
        again at epoch 0, so a receiver forgets the last order when it accepts a new layout (:class:`FrameOrder`).
        """
        return self.epoch, self.sequence


class FrameOrder:
    """Receiver ordering state of section "Order and loss": which decoded frames are fresh enough to use.

    The state belongs to one layout. :meth:`use_layout` (called when the receiver accepts a layout it read) forgets
    the last order, so the first frame of a restarted sender counts even when its epoch starts again at 0.
    """

    def __init__(self, layout: bytes):
        self.use_layout(layout)

    @property
    def layout_id(self) -> bytes:
        return self._layout

    def use_layout(self, layout: bytes) -> None:
        """Accept ``layout`` and reset the ordering state (the contract's MUST)."""
        if len(layout) != LAYOUT_ID_SIZE:
            raise ValueError(f"layout_id must be {LAYOUT_ID_SIZE} bytes, got {len(layout)}")
        self._layout = bytes(layout)
        self._last: tuple[int, int] | None = None

    def accept(self, frame: PoseFrame) -> bool:
        """``True`` and remember the frame when it is of this layout and newer than the last used one."""
        if frame.layout_id != self._layout:
            return False
        if self._last is not None and frame.order <= self._last:
            return False
        self._last = frame.order
        return True


def layout_id(session_id: str, body_paths: Sequence[str]) -> bytes:
    """``SHA-256(UTF-8(JSON [session_id, [paths...]]))[:16]``, compact JSON without ``\\u`` escapes."""
    text = json.dumps([session_id, list(body_paths)], separators=(",", ":"), ensure_ascii=False)
    return hashlib.sha256(text.encode("utf-8")).digest()[:LAYOUT_ID_SIZE]


def frame_size(body_count: int) -> int:
    """Bytes of a frame of ``body_count`` poses."""
    _check_body_count(body_count)
    return HEADER_SIZE + body_count * _POSE_SIZE


def _check_body_count(body_count: int) -> None:
    if not 1 <= body_count <= MAX_BODY_COUNT:
        raise PoseStreamError(Rejection.BODY_COUNT, f"{body_count} bodies, 1 to {MAX_BODY_COUNT} fit one datagram")


def _check_header_values(layout: bytes, epoch: int, sequence: int, monotonic_ns: int, sim_time: float) -> None:
    if len(layout) != LAYOUT_ID_SIZE:
        raise ValueError(f"layout_id must be {LAYOUT_ID_SIZE} bytes, got {len(layout)}")
    for name, value in (("epoch", epoch), ("sequence", sequence), ("monotonic_ns", monotonic_ns)):
        if not 0 <= value <= _U64_MAX:
            raise ValueError(f"{name} {value} does not fit u64")
    if not (math.isfinite(sim_time) and sim_time >= 0.0):
        raise PoseStreamError(Rejection.SIM_TIME, f"sim_time {sim_time!r} is not a finite time >= 0")


def _check_poses(poses: np.ndarray) -> None:
    if not np.isfinite(poses).all():
        raise PoseStreamError(Rejection.NON_FINITE, "a pose value is NaN or infinite")
    # binary64 norm of the float32 values: the check must not add its own rounding
    norms = np.linalg.norm(poses[:, 3:].astype(np.float64), axis=1)
    bad = np.flatnonzero(np.abs(norms - 1.0) > QUATERNION_NORM_TOLERANCE)
    if bad.size:
        raise PoseStreamError(Rejection.QUATERNION,
                              f"body {int(bad[0])}: quaternion norm {float(norms[bad[0]])!r} is not 1 within "
                              f"{QUATERNION_NORM_TOLERANCE}")


def encode(frame: PoseFrame) -> bytes:
    """The frame as bytes, after every check :func:`decode` makes (a sender must not send an invalid frame)."""
    _check_body_count(frame.body_count)
    _check_header_values(frame.layout_id, frame.epoch, frame.sequence, frame.monotonic_ns, frame.sim_time)
    _check_poses(frame.poses)
    header = _HEADER.pack(MAGIC, VERSION, 0, frame.body_count, frame.layout_id, frame.epoch, frame.sequence,
                          frame.monotonic_ns, frame.sim_time)
    return header + frame.poses.astype(_POSE_DTYPE, copy=False).tobytes()


def decode(datagram: bytes | bytearray | memoryview, *, layout_id: bytes | None = None,
           body_count: int | None = None) -> PoseFrame:
    """Check and decode one frame; raises :class:`PoseStreamError` with the first broken rule.

    ``layout_id`` and ``body_count`` are the layout the receiver read; leave them ``None`` only in tools that
    inspect frames of any layout. The returned poses are an owned copy, so the receive buffer can be reused.
    """
    view = memoryview(datagram).cast("B")
    if len(view) < HEADER_SIZE:
        raise PoseStreamError(Rejection.SHORT, f"{len(view)} bytes, the header alone is {HEADER_SIZE}")
    magic, version, reserved, count, layout, epoch, sequence, monotonic_ns, sim_time = _HEADER.unpack_from(view)
    if magic != MAGIC:
        raise PoseStreamError(Rejection.MAGIC, f"magic {magic!r}, expected {MAGIC!r}")
    if version != VERSION:
        raise UnsupportedPoseStreamVersion(version)
    if reserved != 0:
        raise PoseStreamError(Rejection.RESERVED, f"reserved byte {reserved}, must be 0 in version {VERSION}")
    _check_body_count(count)
    if body_count is not None and count != body_count:
        raise PoseStreamError(Rejection.BODY_COUNT, f"{count} bodies, the layout has {body_count}")
    if len(view) != HEADER_SIZE + count * _POSE_SIZE:
        raise PoseStreamError(Rejection.SIZE, f"{len(view)} bytes, {count} bodies need {frame_size(count)}")
    if layout_id is not None and layout != layout_id:
        raise PoseStreamError(Rejection.LAYOUT, f"layout {layout.hex()}, expected {layout_id.hex()}")
    if not (math.isfinite(sim_time) and sim_time >= 0.0):
        raise PoseStreamError(Rejection.SIM_TIME, f"sim_time {sim_time!r} is not a finite time >= 0")
    poses = np.frombuffer(view, dtype=_POSE_DTYPE, count=count * POSE_FIELDS, offset=HEADER_SIZE)
    poses = poses.reshape(count, POSE_FIELDS)
    _check_poses(poses)
    return PoseFrame(layout, epoch, sequence, monotonic_ns, sim_time, poses)


class PoseFrameEncoder:
    """Frames of one layout for the physics loop: the buffer and its views are made once, here.

    :meth:`encode` checks only the shape (a contract-breaking pose is the receiver's to drop: checking finiteness
    and norms would allocate every step). The returned view is overwritten by the next call; send it before.
    """

    def __init__(self, layout: bytes, body_count: int):
        _check_body_count(body_count)
        _check_header_values(layout, 0, 0, 0, 0.0)
        self.layout_id = bytes(layout)
        self.body_count = body_count
        self._buffer = bytearray(frame_size(body_count))
        self._poses = np.frombuffer(self._buffer, dtype=_POSE_DTYPE, offset=HEADER_SIZE).reshape(body_count,
                                                                                                    POSE_FIELDS)
        self._frame = memoryview(self._buffer).toreadonly()
        self._poses_read_only = self._poses.view()
        self._poses_read_only.flags.writeable = False

    @property
    def poses(self) -> np.ndarray:
        """The pose block of the last encoded frame, as sent (a read-only view; the next encode overwrites it)."""
        return self._poses_read_only

    def encode(self, epoch: int, sequence: int, monotonic_ns: int, sim_time: float, poses: np.ndarray) -> memoryview:
        """Write one frame; ``poses`` is ``(N, 7)`` (float32 is copied as is, float64 is rounded)."""
        if poses.shape != self._poses.shape:
            raise ValueError(f"poses must be {self._poses.shape}, got {poses.shape}")
        _HEADER.pack_into(self._buffer, 0, MAGIC, VERSION, 0, self.body_count, self.layout_id, epoch, sequence,
                          monotonic_ns, sim_time)
        np.copyto(self._poses, poses, casting="same_kind")
        return self._frame
