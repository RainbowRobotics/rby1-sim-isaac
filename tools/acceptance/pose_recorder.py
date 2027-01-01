# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Record the world poses of some robot bodies from a session's pose stream, every frame of it.

``base_motion.py record`` sends this file's source into the session container (``docker exec --interactive
<container> kit_python.sh -c SOURCE --out ... --ready ... --body base``) because the stream
(docs/contracts/pose-stream.md) goes to ``127.0.0.1:5010`` of that container's network namespace, and sending the
source keeps it working with an engine image that is older than the tool. It uses the image's own ``rby1_sim`` and
NumPy.

- **One reader.** The plant sends each frame to one UDP address, so exactly one socket can receive it: this recorder
  or the renderer of a ``--split-renderer`` session, never both. A second one cannot bind the port and exits 3.
- **It cannot hold up the plant.** The sender's socket is unconnected and non-blocking: a send neither waits for a
  reader nor fails without one, and a slow reader loses frames instead of delaying a step. The recorder is a process
  of its own, so it does not take the plant's interpreter lock either.
- **Every frame.** ``rby1_sim.common.pose_receiver.PoseReceiver`` keeps only the newest queued frame, which is right
  for drawing; here each datagram is decoded and kept. A lost one shows as a gap in ``sequence``.

It records from the first frame until its stdin closes, so it also ends when the tool that started it dies. Output:
``--out`` (.npz) with ``epoch``, ``sequence``, ``monotonic_ns`` and ``sim_time`` per frame, ``poses`` (frames, bodies,
``px py pz qx qy qz qw``) and ``meta`` (JSON: the body names and paths, the layout id, the receive counters).
``--ready`` is created when the first frame has arrived.

Exit codes (DEC-08): 0 recorded, 2 usage, 3 no layout file, no such body, the port is taken or no frame arrives.
"""
from __future__ import annotations

import argparse
import json
import os
import select
import socket
import sys
import time
from collections import Counter
from collections.abc import Sequence
from pathlib import Path
from typing import BinaryIO

import numpy as np

from rby1_sim.common.pose_receiver import PoseLayout
from rby1_sim.common.pose_stream import FrameOrder, PoseFrame, PoseStreamError, decode

FORMAT = "rby1.sim.acceptance.body_poses"
FORMAT_VERSION = "1.0"
LAYOUT_FILE = Path("/tmp/rby1-sim/pose_layout.json")  # rby1_sim.isaac.physics_process.DEFAULT_POSE_LAYOUT
MAX_DATAGRAM = 65535
RECEIVE_BUFFER = 1 << 22  # seconds of frames: a stall of this process must not lose any


def body_rows(layout: PoseLayout, names: Sequence[str]) -> list[int]:
    """The layout row of each body, given by prim name; ValueError unless exactly one prim has that name."""
    rows = []
    for name in names:
        found = [row for row, path in enumerate(layout.bodies) if path.rpartition("/")[2] == name]
        if len(found) != 1:
            raise ValueError(f"{len(found)} bodies named {name!r} in the pose stream's layout, need exactly one")
        rows.append(found[0])
    return rows


class BodyPoseRecorder:
    """The chosen rows of every valid frame of one layout, in the stream's order."""

    def __init__(self, layout: PoseLayout, names: Sequence[str]):
        self.layout = layout
        self.names = tuple(names)
        self._rows = body_rows(layout, names)
        self._order = FrameOrder(layout.layout_id)
        self._heads: list[tuple[int, int, int, float]] = []
        self._poses: list[np.ndarray] = []
        self.received = 0
        self.stale = 0
        self.rejected: Counter[str] = Counter()

    def __len__(self) -> int:
        return len(self._heads)

    def take(self, datagram: bytes) -> None:
        self.received += 1
        try:
            frame = decode(datagram, layout_id=self.layout.layout_id, body_count=self.layout.body_count)
        except PoseStreamError as error:
            self.rejected[error.reason.value] += 1
            return
        if self._order.accept(frame):
            self._keep(frame)
        else:
            self.stale += 1

    def _keep(self, frame: PoseFrame) -> None:
        self._heads.append((frame.epoch, frame.sequence, frame.monotonic_ns, frame.sim_time))
        self._poses.append(frame.poses[self._rows])

    def counters(self) -> dict[str, object]:
        return {"received": self.received, "recorded": len(self), "stale": self.stale,
                "rejected": dict(sorted(self.rejected.items()))}

    def save(self, path: Path) -> None:
        """Write the .npz atomically: a file with that name is always complete."""
        epoch, sequence, monotonic_ns, sim_time = zip(*self._heads)
        meta = {"format": FORMAT, "format_version": FORMAT_VERSION, "bodies": list(self.names),
                "paths": [self.layout.bodies[row] for row in self._rows], "layout_id": self.layout.layout_id.hex(),
                "counters": self.counters()}
        partial = path.with_name(f".{path.name}.{os.getpid()}.tmp.npz")  # savez appends .npz to any other ending
        np.savez(partial, epoch=np.array(epoch, dtype=np.uint64), sequence=np.array(sequence, dtype=np.uint64),
                 monotonic_ns=np.array(monotonic_ns, dtype=np.uint64), sim_time=np.array(sim_time, dtype=np.float64),
                 poses=np.stack(self._poses), meta=np.array(json.dumps(meta)))
        os.replace(partial, path)


def open_stream(target: tuple[str, int]) -> socket.socket:
    stream = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    stream.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, RECEIVE_BUFFER)
    stream.bind(target)
    stream.setblocking(False)
    return stream


def _drain(stream: socket.socket, recorder: BodyPoseRecorder) -> None:
    while True:
        try:
            recorder.take(stream.recv(MAX_DATAGRAM))
        except BlockingIOError:
            return


def record(stream: socket.socket, stop: BinaryIO, recorder: BodyPoseRecorder, ready: Path,
           first_frame_timeout_s: float) -> None:
    """Record until ``stop`` ends; ValueError when no frame of the layout arrives in time."""
    deadline = time.monotonic() + first_frame_timeout_s
    started = False
    while True:
        readable, _, _ = select.select([stream, stop], [], [], 0.1)
        if stream in readable:
            _drain(stream, recorder)
        if not started and len(recorder):
            started = True
            ready.touch()
        elif not started and time.monotonic() > deadline:
            raise ValueError(f"no pose frame within {first_frame_timeout_s:g} s ({recorder.counters()}): the plant "
                             "sends them only with --physics-thread")
        if stop in readable and not os.read(stop.fileno(), 4096):
            _drain(stream, recorder)
            return


def main(argv: list[str] | None = None, stop: BinaryIO | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("--layout", type=Path, default=LAYOUT_FILE)
    parser.add_argument("--body", action="append", required=True, help="prim name of a body to record (repeatable)")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--ready", type=Path, required=True, help="created when the first frame has arrived")
    parser.add_argument("--first-frame-timeout", type=float, default=30.0, metavar="S")
    args = parser.parse_args(argv)
    try:
        layout = PoseLayout.read(args.layout)
        recorder = BodyPoseRecorder(layout, args.body)
        with open_stream(layout.target) as stream:
            record(stream, stop or sys.stdin.buffer, recorder, args.ready, args.first_frame_timeout)
        if not len(recorder):
            raise ValueError("stopped before the first pose frame")
        recorder.save(args.out)
    except (OSError, ValueError) as error:
        print(f"pose_recorder: {error}", file=sys.stderr)
        return 3
    print(f"pose_recorder: {json.dumps(recorder.counters())}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
