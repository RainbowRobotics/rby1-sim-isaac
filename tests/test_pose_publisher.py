# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Sender side of the pose stream (P5.01 over the P5.02 contract): frames a contract decoder accepts, the layout file
that names their bodies, sends that never block or fail the step, and the target syntax."""
from __future__ import annotations

import json
import socket

import numpy as np
import pytest

from rby1_sim.common.errors import ConfigError
from rby1_sim.common.pose_publisher import (
    LAYOUT_FORMAT,
    PoseStreamPublisher,
    parse_target,
    read_layout,
)
from rby1_sim.common.pose_stream import FrameOrder, decode, layout_id

BODIES = ("/World/RBY1/base", "/World/RBY1/link_torso_1", "/World/RBY1/link_right_arm_6")


def _poses(offset: float) -> np.ndarray:
    poses = np.zeros((len(BODIES), 7), dtype=np.float32)
    poses[:, 0] = np.arange(len(BODIES)) + offset
    poses[:, 6] = 1.0
    return poses


def test_frames_decode_with_the_layout_file_and_keep_their_order(tmp_path) -> None:
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    receiver.bind(("127.0.0.1", 0))
    receiver.settimeout(2.0)
    publisher = PoseStreamPublisher(receiver.getsockname(), BODIES, session_id="test-session")
    try:
        layout_path = tmp_path / "pose_layout.json"
        publisher.write_layout(layout_path)
        layout = read_layout(layout_path)
        assert layout["format"] == LAYOUT_FORMAT and layout["bodies"] == list(BODIES)
        assert bytes.fromhex(layout["layout_id"]) == layout_id("test-session", BODIES) == publisher.layout_id
        order = FrameOrder(bytes.fromhex(layout["layout_id"]))
        for sequence in (1, 2):
            assert publisher.send(3, sequence, 1_000 + sequence, 0.002 * sequence, _poses(sequence))
        frames = [decode(receiver.recv(65535), layout_id=publisher.layout_id, body_count=layout["body_count"])
                  for _ in range(2)]
        assert [order.accept(frame) for frame in frames] == [True, True]
        assert [(f.epoch, f.sequence) for f in frames] == [(3, 1), (3, 2)]
        np.testing.assert_array_equal(frames[1].poses, _poses(2))
        assert frames[1].sim_time == pytest.approx(0.004)
        assert (publisher.frames, publisher.send_errors) == (2, 0)
    finally:
        publisher.close()
        receiver.close()


def test_sending_with_nobody_listening_neither_blocks_nor_raises() -> None:
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.bind(("127.0.0.1", 0))
    unused = probe.getsockname()
    probe.close()  # nobody listens there now: an unconnected socket gets no "connection refused"
    publisher = PoseStreamPublisher(unused, BODIES)
    try:
        for sequence in range(1, 50):
            publisher.send(1, sequence, sequence, 0.0, _poses(0))
        assert publisher.frames + publisher.send_errors == 49
    finally:
        publisher.close()


def test_every_start_gets_a_new_layout_and_a_tampered_layout_file_is_refused(tmp_path) -> None:
    first, second = PoseStreamPublisher(("127.0.0.1", 9), BODIES), PoseStreamPublisher(("127.0.0.1", 9), BODIES)
    try:
        assert first.layout_id != second.layout_id
        path = tmp_path / "layout.json"
        first.write_layout(path)
        document = json.loads(path.read_text())
        document["bodies"] = list(reversed(BODIES))
        path.write_text(json.dumps(document))
        with pytest.raises(ConfigError, match="does not match"):
            read_layout(path)
        with pytest.raises(ValueError):
            first.send(1, 1, 1, 0.0, np.zeros((2, 7), dtype=np.float32))  # not this layout's body count
    finally:
        first.close()
        second.close()


@pytest.mark.parametrize("text, expected", [("127.0.0.1:5010", ("127.0.0.1", 5010)), ("renderer:7000", ("renderer", 7000))])
def test_targets_are_host_and_port(text, expected) -> None:
    assert parse_target(text) == expected


@pytest.mark.parametrize("text", ["5010", ":5010", "host:", "host:0", "host:70000", "host:port"])
def test_bad_targets_are_configuration_errors(text) -> None:
    with pytest.raises(ConfigError):
        parse_target(text)
