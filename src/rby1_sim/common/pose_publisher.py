# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Sender side of the pose stream (contract v1, ``docs/contracts/pose-stream.md``) for the physics owner thread.

:class:`PoseStreamPublisher` owns the frame buffer (:class:`~rby1_sim.common.pose_stream.PoseFrameEncoder`) and an
unconnected UDP socket, both made once, so :meth:`~PoseStreamPublisher.send` allocates no buffer per step. Being
unconnected matters: with nobody listening yet (the renderer starts later, P5.03) the kernel reports no
"connection refused" to the sender, and a send never blocks the physics step.

The layout file names the ordered body list once, out of band (contract section "Layout"), and how to compose a
visual copy of the scene (``scene``: the USD references of the physics stage). Its form is ``rby1.sim.pose-layout``
1.0, settled by the renderer container (P5.03); a reader of 1.x also reads the 0.1 draft of P5.01, which has no
``scene``.
"""
from __future__ import annotations

import json
import os
import socket
import uuid
from collections.abc import Mapping, Sequence
from pathlib import Path

import numpy as np

from rby1_sim.common.errors import ConfigError
from rby1_sim.common.pose_stream import PoseFrameEncoder, frame_size, layout_id

__all__ = [
    "LAYOUT_FORMAT",
    "LAYOUT_FORMAT_VERSION",
    "PoseStreamPublisher",
    "parse_target",
    "read_layout",
    "scene_reference",
]

LAYOUT_FORMAT = "rby1.sim.pose-layout"
# 1.0 (P5.03): `scene`. DEC-20: a new field is a minor version, so 1.0 readers accept 1.x; the 0.1 draft of P5.01 is
# read too (no scene), because a renderer may meet a physics process of that build.
LAYOUT_FORMAT_VERSION = "1.0"
_READABLE_MAJORS = frozenset({"0", "1"})


def parse_target(text: str) -> tuple[str, int]:
    """``HOST:PORT`` of a pose stream receiver; ConfigError (exit 3) when it is not one."""
    host, separator, port_text = text.rpartition(":")
    try:
        port = int(port_text)
    except ValueError:
        port = 0
    if not separator or not host or not 0 < port < 65536:
        raise ConfigError(f"pose stream target {text!r} is not HOST:PORT")
    return host, port


def scene_reference(prim: str, asset: str, target_prim: str | None = None) -> dict[str, str | None]:
    """One entry of the layout's ``scene.references``: ``prim`` references ``asset`` (``target_prim`` of it, or its
    default prim when None). Asset paths are those of the physics process; the session's containers share them."""
    return {"prim": prim, "asset": asset, "target_prim": target_prim}


class PoseStreamPublisher:
    """Frames of one layout to one UDP receiver; see the module docstring.

    ``scene`` is the layout file's scene description (``up_axis``, ``meters_per_unit``, ``references``); None when
    the sender has none (a reader then knows the bodies but not how to draw them).
    """

    def __init__(self, target: tuple[str, int], body_paths: Sequence[str], session_id: str | None = None,
                 scene: Mapping[str, object] | None = None):
        self.target = target
        self.scene = None if scene is None else dict(scene)
        self.body_paths = tuple(body_paths)
        self.session_id = session_id or uuid.uuid4().hex  # a new layout per sender start (contract "Layout")
        self.layout_id = layout_id(self.session_id, self.body_paths)
        self._encoder = PoseFrameEncoder(self.layout_id, len(self.body_paths))
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.setblocking(False)
        self.frames = 0
        self.send_errors = 0

    @property
    def body_count(self) -> int:
        return len(self.body_paths)

    def send(self, epoch: int, sequence: int, monotonic_ns: int, sim_time: float, poses: np.ndarray) -> bool:
        """Encode and send one frame; False (and counted) when the kernel refused it. Never blocks."""
        frame = self._encoder.encode(epoch, sequence, monotonic_ns, sim_time, poses)
        try:
            self._socket.sendto(frame, self.target)
        except OSError:  # a full socket buffer or no route: a lost frame, as on any UDP link
            self.send_errors += 1
            return False
        self.frames += 1
        return True

    @property
    def encoded_poses(self) -> np.ndarray:
        """The poses of the last frame exactly as encoded (read-only view, overwritten by the next send)."""
        return self._encoder.poses

    def layout_document(self) -> dict[str, object]:
        return {
            "format": LAYOUT_FORMAT,
            "format_version": LAYOUT_FORMAT_VERSION,
            "session_id": self.session_id,
            "layout_id": self.layout_id.hex(),
            "body_count": self.body_count,
            "frame_size": frame_size(self.body_count),
            "target": f"{self.target[0]}:{self.target[1]}",
            "bodies": list(self.body_paths),
            "scene": self.scene,
        }

    def write_layout(self, path: Path) -> None:
        """Write the layout file atomically (a reader never sees half of it)."""
        path.parent.mkdir(parents=True, exist_ok=True)
        partial = path.with_name(f".{path.name}.{os.getpid()}.tmp")
        partial.write_text(json.dumps(self.layout_document(), indent=1) + "\n", encoding="utf-8")
        os.replace(partial, path)

    def close(self) -> None:
        self._socket.close()


def read_layout(path: Path) -> dict[str, object]:
    """A layout file as written by :meth:`PoseStreamPublisher.write_layout`, checked for its format and layout id."""
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
    except ValueError as error:
        raise ConfigError(f"{path} is not JSON: {error}") from error
    if (not isinstance(document, dict) or document.get("format") != LAYOUT_FORMAT
            or str(document.get("format_version", "")).partition(".")[0] not in _READABLE_MAJORS):
        raise ConfigError(f"{path} is not a {LAYOUT_FORMAT} 0.x or 1.x file")
    expected = layout_id(document["session_id"], document["bodies"]).hex()
    if document.get("layout_id") != expected:
        raise ConfigError(f"{path}: layout_id {document.get('layout_id')} does not match its bodies ({expected})")
    document.setdefault("scene", None)  # the 0.1 draft has none
    return document
