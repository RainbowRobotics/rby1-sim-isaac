# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Receiver side of the pose stream (contract v1, ``docs/contracts/pose-stream.md``) for renderers and viewers.

Engine-neutral (numpy and the standard library), so the renderer container (P5.03), light viewers and tests share
it. :class:`PoseLayout` is a checked layout file; :class:`PoseReceiver` drains a UDP socket and keeps the newest
frame of that layout, applying the contract's order and loss rules (:class:`~rby1_sim.common.pose_stream.FrameOrder`)
and counting every dropped datagram by reason. :func:`pose_matrices` turns a frame's poses into the 4x4 transforms a
USD stage takes. :class:`StreamWatchdog` says when a stream that was flowing has stopped.
"""
from __future__ import annotations

import socket
import time
from collections import Counter
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from rby1_sim.common.pose_publisher import parse_target, read_layout
from rby1_sim.common.pose_stream import FrameOrder, PoseFrame, PoseStreamError, Rejection, decode

__all__ = ["PoseLayout", "PoseReceiver", "StreamWatchdog", "pose_matrices"]

_MAX_DATAGRAM = 65535
# Enough for a second of M v1.3 frames (66 bodies, 1904 bytes) at 500 Hz: a slow render frame loses nothing that the
# next frame would still use, and the drain keeps only the newest anyway.
_RECEIVE_BUFFER = 1 << 22


@dataclass(frozen=True)
class PoseLayout:
    """A layout file as :func:`~rby1_sim.common.pose_publisher.read_layout` checked it."""

    session_id: str
    layout_id: bytes
    bodies: tuple[str, ...]
    target: tuple[str, int]
    scene: Mapping[str, object] | None
    format_version: str

    @classmethod
    def read(cls, path: Path) -> "PoseLayout":
        """The layout at ``path``; ConfigError (exit 3) for a file that is not one, OSError when it is missing."""
        document = read_layout(path)
        return cls(session_id=str(document["session_id"]), layout_id=bytes.fromhex(str(document["layout_id"])),
                   bodies=tuple(document["bodies"]), target=parse_target(str(document["target"])),
                   scene=document["scene"], format_version=str(document["format_version"]))

    @property
    def body_count(self) -> int:
        return len(self.bodies)


class PoseReceiver:
    """The newest frame of one layout from a UDP socket bound to the layout's target; see the module docstring.

    :meth:`poll` never blocks. Frames of another layout are counted under ``layout`` and tell the owner to read the
    layout file again (:attr:`foreign_layout_seen`); :meth:`use_layout` then switches to the new one.
    """

    def __init__(self, layout: PoseLayout, *, bind: tuple[str, int] | None = None,
                 clock_ns: Callable[[], int] = time.monotonic_ns):
        self.layout = layout
        self._order = FrameOrder(layout.layout_id)
        self._clock_ns = clock_ns
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, _RECEIVE_BUFFER)
        self._socket.bind(bind or layout.target)
        self._socket.setblocking(False)
        self.address = self._socket.getsockname()
        self.received = 0
        self.accepted = 0
        self.stale = 0
        self.rejected: Counter[str] = Counter()
        self.foreign_layout_seen = False
        self.last_accepted_ns = -1  # receiver clock when the last accepted frame arrived

    def use_layout(self, layout: PoseLayout) -> None:
        """Accept a new layout (the contract's MUST: the frame order starts again)."""
        self.layout = layout
        self._order.use_layout(layout.layout_id)
        self.foreign_layout_seen = False

    def poll(self) -> PoseFrame | None:
        """Drain every queued datagram; the newest usable frame among them, or None when none was usable."""
        newest: PoseFrame | None = None
        layout = self.layout
        while True:
            try:
                datagram = self._socket.recv(_MAX_DATAGRAM)
            except (BlockingIOError, InterruptedError):
                break
            self.received += 1
            try:
                frame = decode(datagram, layout_id=layout.layout_id, body_count=layout.body_count)
            except PoseStreamError as error:
                self.rejected[error.reason.value] += 1
                if error.reason in (Rejection.LAYOUT, Rejection.BODY_COUNT, Rejection.SIZE):
                    self.foreign_layout_seen = True
                continue
            if self._order.accept(frame):
                newest = frame
                self.accepted += 1
            else:
                self.stale += 1
        if newest is not None:
            self.last_accepted_ns = self._clock_ns()
        return newest

    def counters(self) -> dict[str, object]:
        return {"received": self.received, "accepted": self.accepted, "stale": self.stale,
                "rejected": dict(sorted(self.rejected.items()))}

    def close(self) -> None:
        self._socket.close()


class StreamWatchdog:
    """Whether a pose stream that was flowing has been silent for ``timeout_s`` (0 = never).

    Silence before the first frame is not a stall: the physics process may still be starting (the caller bounds
    that wait on its own). A reset also pauses the stream, for the Core settle (``core.reset_settle_s``, up to 60 s)
    and the world reset, so ``timeout_s`` must cover both: ``rby1-sim run`` gives its renderer a stall allowance plus
    the session's settle.
    """

    def __init__(self, timeout_s: float):
        if timeout_s < 0:
            raise ValueError(f"timeout_s must be >= 0, not {timeout_s!r}")
        self.timeout_ns = int(timeout_s * 1e9)

    def expired(self, last_frame_ns: int, now_ns: int) -> bool:
        return self.timeout_ns > 0 and last_frame_ns >= 0 and now_ns - last_frame_ns > self.timeout_ns


def pose_matrices(poses: np.ndarray, out: np.ndarray | None = None) -> np.ndarray:
    """``(N, 7)`` poses (``px py pz qx qy qz qw``) as ``(N, 4, 4)`` float64 transforms in USD's convention.

    USD (``Gf.Matrix4d``) multiplies row vectors, so the rotation block is the transpose of the column-vector
    rotation matrix and the translation is the last row. Quaternions are normalised first: the contract allows
    ``|q|`` within 1e-3 of 1, which would otherwise scale the body.
    """
    poses = np.asarray(poses, dtype=np.float64)
    if poses.ndim != 2 or poses.shape[1] != 7:
        raise ValueError(f"poses must be (N, 7), got {poses.shape}")
    if out is None:
        out = np.zeros((len(poses), 4, 4))
    q = poses[:, 3:7] / np.linalg.norm(poses[:, 3:7], axis=1, keepdims=True)
    x, y, z, w = q.T
    # Column-vector rotation R; USD's block is R transposed, written directly.
    out[:, 0, 0] = 1 - 2 * (y * y + z * z)
    out[:, 1, 0] = 2 * (x * y - z * w)
    out[:, 2, 0] = 2 * (x * z + y * w)
    out[:, 0, 1] = 2 * (x * y + z * w)
    out[:, 1, 1] = 1 - 2 * (x * x + z * z)
    out[:, 2, 1] = 2 * (y * z - x * w)
    out[:, 0, 2] = 2 * (x * z - y * w)
    out[:, 1, 2] = 2 * (y * z + x * w)
    out[:, 2, 2] = 1 - 2 * (x * x + y * y)
    out[:, :3, 3] = 0.0
    out[:, 3, :3] = poses[:, :3]
    out[:, 3, 3] = 1.0
    return out
