# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Receiver side of the pose stream for the renderer container (P5.03): the layout file with its scene, the newest
frame of a drained socket, a restarted sender, the watchdog and the pose-to-transform conversion."""
from __future__ import annotations

import json
import socket
import time

import numpy as np
import pytest

from rby1_sim.common.errors import ConfigError
from rby1_sim.common.pose_publisher import LAYOUT_FORMAT_VERSION, PoseStreamPublisher, scene_reference
from rby1_sim.common.pose_receiver import PoseLayout, PoseReceiver, StreamWatchdog, pose_matrices
from rby1_sim.common.pose_stream import PoseFrame, encode

BODIES = ("/World/RBY1/base", "/World/RBY1/link_torso_1", "/World/RBY1/link_right_arm_6")
SCENE = {"up_axis": "Z", "meters_per_unit": 1.0,
         "references": [scene_reference("/World/RBY1", "/opt/rby1/sim/assets/robots/m/1.3/isaac/interface.usda")]}


def _free_port() -> int:
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.bind(("127.0.0.1", 0))
    port = probe.getsockname()[1]
    probe.close()
    return port


def _poses(offset: float) -> np.ndarray:
    poses = np.zeros((len(BODIES), 7), dtype=np.float32)
    poses[:, 0] = np.arange(len(BODIES)) + offset
    poses[:, 6] = 1.0
    return poses


def _wait_for(receiver: PoseReceiver, frames: int) -> PoseFrame | None:
    """Poll until ``frames`` datagrams arrived (loopback delivery is asynchronous); the newest frame seen."""
    newest, deadline = None, time.monotonic() + 2.0
    while receiver.received < frames and time.monotonic() < deadline:
        newest = receiver.poll() or newest
        time.sleep(0.005)
    return receiver.poll() or newest


@pytest.fixture
def stream(tmp_path):
    publisher = PoseStreamPublisher(("127.0.0.1", _free_port()), BODIES, scene=SCENE)
    publisher.write_layout(tmp_path / "pose_layout.json")
    layout = PoseLayout.read(tmp_path / "pose_layout.json")
    receiver = PoseReceiver(layout)
    yield publisher, receiver, tmp_path
    receiver.close()
    publisher.close()


def test_layout_file_carries_the_scene_and_binds_the_receiver_to_its_target(stream) -> None:
    publisher, receiver, _ = stream
    layout = receiver.layout
    assert layout.format_version == LAYOUT_FORMAT_VERSION == "1.0"
    assert (layout.bodies, layout.layout_id, layout.scene) == (BODIES, publisher.layout_id, SCENE)
    assert receiver.address == publisher.target


def test_poll_drains_the_socket_and_keeps_only_the_newest_frame(stream) -> None:
    publisher, receiver, _ = stream
    for sequence in range(1, 6):
        publisher.send(1, sequence, sequence, 0.002 * sequence, _poses(sequence))
    frame = _wait_for(receiver, 5)
    assert frame is not None and (frame.epoch, frame.sequence) == (1, 5)
    np.testing.assert_array_equal(frame.poses, _poses(5))
    assert receiver.poll() is None  # nothing new
    # A late, older frame is stale, never shown after a newer one.
    publisher.send(1, 3, 3, 0.006, _poses(3))
    assert _wait_for(receiver, 6) is None and receiver.stale == 1


def test_a_restarted_sender_is_followed_through_its_new_layout(stream) -> None:
    publisher, receiver, tmp_path = stream
    publisher.send(4, 100, 1, 0.2, _poses(0))
    assert _wait_for(receiver, 1) is not None
    restarted = PoseStreamPublisher(publisher.target, BODIES, scene=SCENE)  # new session id, new layout id
    try:
        restarted.send(0, 1, 2, 0.002, _poses(1))
        assert _wait_for(receiver, 2) is None
        assert receiver.foreign_layout_seen and receiver.rejected == {"layout": 1}
        restarted.write_layout(tmp_path / "pose_layout.json")
        receiver.use_layout(PoseLayout.read(tmp_path / "pose_layout.json"))
        # Epoch 0 after epoch 4: used, because the order state belongs to the old layout (contract MUST).
        restarted.send(0, 2, 3, 0.004, _poses(2))
        frame = _wait_for(receiver, 3)
        assert frame is not None and (frame.epoch, frame.sequence) == (0, 2) and not receiver.foreign_layout_seen
    finally:
        restarted.close()


def test_broken_datagrams_are_counted_by_rule(stream) -> None:
    publisher, receiver, _ = stream
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        good = encode(PoseFrame(publisher.layout_id, 1, 1, 1, 0.0, _poses(0)))
        bad_quaternion = bytearray(good)
        bad_quaternion[-4:] = np.float32(2.0).tobytes()  # qw of the last body: |q| = 2
        for datagram in (b"short", bytes(bad_quaternion), good):
            sender.sendto(datagram, publisher.target)
        assert _wait_for(receiver, 3) is not None
        assert dict(receiver.rejected) == {"short": 1, "quaternion": 1}
        assert receiver.counters()["accepted"] == 1
    finally:
        sender.close()


def test_a_draft_layout_without_scene_is_read_and_a_foreign_file_refused(tmp_path) -> None:
    publisher = PoseStreamPublisher(("127.0.0.1", 9), BODIES, session_id="draft")
    try:
        document = publisher.layout_document()
        document.pop("scene")
        document["format_version"] = "0.1"  # what the P5.01 build wrote
        (tmp_path / "draft.json").write_text(json.dumps(document))
        assert PoseLayout.read(tmp_path / "draft.json").scene is None
        document["format_version"] = "2.0"
        (tmp_path / "future.json").write_text(json.dumps(document))
        with pytest.raises(ConfigError, match="0.x or 1.x"):
            PoseLayout.read(tmp_path / "future.json")
        (tmp_path / "torn.json").write_text("{")
        with pytest.raises(ConfigError, match="not JSON"):
            PoseLayout.read(tmp_path / "torn.json")
    finally:
        publisher.close()


def test_watchdog_fires_only_after_a_stream_that_flowed_went_silent() -> None:
    watchdog = StreamWatchdog(10.0)
    assert not watchdog.expired(-1, 10**12)  # never started: the startup wait applies, not the watchdog
    assert not watchdog.expired(0, 10 * 10**9)
    assert watchdog.expired(0, 10 * 10**9 + 1)
    assert not StreamWatchdog(0).expired(0, 10**15)  # 0 = off
    with pytest.raises(ValueError):
        StreamWatchdog(-1)


def test_pose_matrices_follow_usd_row_vector_convention() -> None:
    angle = np.pi / 2  # 90 deg about z
    poses = np.array([[1.0, 2.0, 3.0, 0.0, 0.0, np.sin(angle / 2), np.cos(angle / 2)],
                      [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0002]])  # |q| off by 2e-4 (allowed): no scaling
    matrices = pose_matrices(poses)
    # Row vector times matrix: x axis maps to y, translation in the last row.
    np.testing.assert_allclose(np.array([1.0, 0.0, 0.0, 1.0]) @ matrices[0], [1.0, 3.0, 3.0, 1.0], atol=1e-12)
    np.testing.assert_allclose(matrices[1], np.eye(4), atol=1e-12)
    out = np.empty((2, 4, 4))
    assert pose_matrices(poses, out) is out
    with pytest.raises(ValueError):
        pose_matrices(np.zeros((2, 6)))


def test_pose_matrices_match_quaternion_rotation_for_arbitrary_orientations() -> None:
    # Random axes exercise every off-diagonal term of the transposed block, which a rotation about z alone does not.
    rng = np.random.default_rng(20261221)
    quaternions = rng.normal(size=(64, 4))
    quaternions /= np.linalg.norm(quaternions, axis=1, keepdims=True)
    poses = np.hstack([rng.uniform(-3.0, 3.0, size=(64, 3)), quaternions])
    vectors = rng.normal(size=(64, 3))
    matrices = pose_matrices(poses)
    for pose, matrix, vector in zip(poses, matrices, vectors, strict=True):
        axis, w = pose[3:6], pose[6]
        # q v q* written apart from the matrix formula, then the translation.
        expected = vector + 2.0 * w * np.cross(axis, vector) + 2.0 * np.cross(axis, np.cross(axis, vector)) + pose[:3]
        np.testing.assert_allclose(np.append(vector, 1.0) @ matrix, np.append(expected, 1.0), atol=1e-12)
