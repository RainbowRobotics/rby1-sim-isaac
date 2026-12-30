# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Pose stream contract v1 (P5.02): the reference codec against the spec vectors."""
from __future__ import annotations

import json
import struct
import sys
import tracemalloc
from pathlib import Path

import numpy as np
import pytest
from hypothesis import given, settings
from hypothesis import strategies as st

from rby1_sim.common import pose_stream as ps

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "tools" / "contracts"))
import pose_stream_vectors  # noqa: E402

VECTORS = json.loads(pose_stream_vectors.VECTORS.read_text(encoding="utf-8"))


def test_vectors_file_is_current() -> None:
    assert pose_stream_vectors.main(["--check"]) == 0


def test_header_layout_matches_the_spec_table() -> None:
    assert ps.HEADER_SIZE == 56
    assert ps.MAX_BODY_COUNT == 2337
    assert ps.frame_size(2337) <= 65507 < ps.frame_size(2337) + 28


@pytest.mark.parametrize("layout", VECTORS["layouts"], ids=lambda layout: layout["session_id"])
def test_layout_id(layout: dict) -> None:
    assert ps.layout_id(layout["session_id"], layout["paths"]).hex() == layout["layout_id"]


def test_layout_id_changes_with_the_session_and_the_body_order() -> None:
    paths = ["/World/RBY1/base", "/World/RBY1/link_torso_5"]
    assert ps.layout_id("a", paths) != ps.layout_id("b", paths)
    assert ps.layout_id("a", paths) != ps.layout_id("a", paths[::-1])


@pytest.mark.parametrize("case", VECTORS["valid"], ids=lambda case: case["name"])
def test_valid_vectors_decode(case: dict) -> None:
    datagram = bytes.fromhex(case["hex"])
    frame = ps.decode(datagram, layout_id=bytes.fromhex(case["layout_id"]), body_count=len(case["poses"]))
    assert (frame.epoch, frame.sequence, frame.monotonic_ns) == (case["epoch"], case["sequence"],
                                                                 case["monotonic_ns"])
    assert frame.sim_time == case["sim_time"]
    expected = np.array([[float(value) for value in pose] for pose in case["poses"]], dtype=np.float32)
    assert frame.poses.tobytes() == expected.tobytes()  # bit for bit, -0.0 included
    assert not frame.poses.flags.writeable


@pytest.mark.parametrize("case", VECTORS["valid"], ids=lambda case: case["name"])
def test_valid_vectors_encode_to_the_same_bytes(case: dict) -> None:
    poses = [[float(value) for value in pose] for pose in case["poses"]]
    frame = ps.PoseFrame(bytes.fromhex(case["layout_id"]), case["epoch"], case["sequence"], case["monotonic_ns"],
                         case["sim_time"], poses)
    assert ps.encode(frame).hex() == case["hex"]
    encoder = ps.PoseFrameEncoder(frame.layout_id, frame.body_count)
    view = encoder.encode(frame.epoch, frame.sequence, frame.monotonic_ns, frame.sim_time, frame.poses)
    assert bytes(view).hex() == case["hex"]


@pytest.mark.parametrize("case", VECTORS["invalid"], ids=lambda case: case["reason"])
def test_invalid_vectors_name_the_broken_rule(case: dict) -> None:
    with pytest.raises(ps.PoseStreamError) as error:
        ps.decode(bytes.fromhex(case["hex"]))
    assert error.value.reason.value == case["reason"]


@pytest.mark.parametrize("case", VECTORS["invalid_for_layout_one"], ids=lambda case: case["reason"])
def test_receiver_drops_frames_of_another_layout(case: dict) -> None:
    layout = bytes.fromhex(VECTORS["layouts"][0]["layout_id"])
    datagram = bytes.fromhex(case["hex"])
    ps.decode(datagram)  # valid on its own
    with pytest.raises(ps.PoseStreamError) as error:
        ps.decode(datagram, layout_id=layout, body_count=1)
    assert error.value.reason.value == case["reason"]


def _frame(layout: bytes, epoch: int, sequence: int) -> ps.PoseFrame:
    return ps.PoseFrame(layout, epoch, sequence, 0, 0.0, [[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]])


def test_frame_order_keeps_only_newer_frames_of_its_layout() -> None:
    layout = ps.layout_id("first", ["/World/RBY1/base"])
    order = ps.FrameOrder(layout)
    assert order.accept(_frame(layout, 5, 10))
    assert not order.accept(_frame(layout, 5, 10))  # duplicate
    assert not order.accept(_frame(layout, 5, 9))  # reordered
    assert not order.accept(_frame(layout, 4, 99))  # older epoch
    assert order.accept(_frame(layout, 6, 0))  # a reset may restart the sequence
    assert not order.accept(_frame(ps.layout_id("other", ["/World/RBY1/base"]), 7, 0))


def test_restarted_sender_is_not_dropped_as_stale_after_the_new_layout() -> None:
    # The sender restarts as a new process: new session_id, so a new layout_id, and its epoch starts at 0 again.
    old_layout = ps.layout_id("before-restart", ["/World/RBY1/base"])
    new_layout = ps.layout_id("after-restart", ["/World/RBY1/base"])
    order = ps.FrameOrder(old_layout)
    assert order.accept(_frame(old_layout, 5, 1000))
    assert not order.accept(_frame(new_layout, 0, 0))  # unknown layout: drop, then read the layout again
    order.use_layout(new_layout)
    assert order.accept(_frame(new_layout, 0, 0))
    assert order.accept(_frame(new_layout, 0, 1))
    assert not order.accept(_frame(old_layout, 5, 1001))  # a late frame of the old sender


def test_version_error_names_both_versions() -> None:
    datagram = bytearray.fromhex(VECTORS["valid"][0]["hex"])
    datagram[4] = 2
    with pytest.raises(ps.UnsupportedPoseStreamVersion, match="version 2.*version 1"):
        ps.decode(datagram)


def test_decode_copies_out_of_a_reused_receive_buffer() -> None:
    buffer = bytearray.fromhex(VECTORS["valid"][0]["hex"])
    frame = ps.decode(memoryview(buffer))
    buffer[ps.HEADER_SIZE:ps.HEADER_SIZE + 4] = struct.pack("<f", 9.0)
    assert frame.poses[0, 0] == 1.0


def test_encode_refuses_what_a_receiver_would_drop() -> None:
    layout = ps.layout_id("s", ["/a"])
    with pytest.raises(ps.PoseStreamError, match="quaternion"):
        ps.encode(ps.PoseFrame(layout, 0, 0, 0, 0.0, [[0, 0, 0, 0, 0, 0, 2]]))
    with pytest.raises(ps.PoseStreamError, match="sim_time"):
        ps.encode(ps.PoseFrame(layout, 0, 0, 0, float("nan"), [[0, 0, 0, 0, 0, 0, 1]]))
    with pytest.raises(ValueError, match="u64"):
        ps.encode(ps.PoseFrame(layout, -1, 0, 0, 0.0, [[0, 0, 0, 0, 0, 0, 1]]))
    with pytest.raises(ValueError, match="N x 7"):
        ps.PoseFrame(layout, 0, 0, 0, 0.0, [[0, 0, 0, 1]])


def test_encoder_refuses_another_shape_and_too_many_bodies() -> None:
    encoder = ps.PoseFrameEncoder(ps.layout_id("s", ["/a", "/b"]), 2)
    with pytest.raises(ValueError, match="poses must be"):
        encoder.encode(0, 0, 0, 0.0, np.zeros((3, 7), dtype=np.float32))
    with pytest.raises(ps.PoseStreamError, match="body_count"):
        ps.PoseFrameEncoder(bytes(16), ps.MAX_BODY_COUNT + 1)


def test_encoder_reuses_its_buffer() -> None:
    """The physics loop publishes every 2 ms: after the first frame, encode() allocates no frame buffer."""
    encoder = ps.PoseFrameEncoder(ps.layout_id("s", [f"/b{i}" for i in range(64)]), 64)
    poses = np.tile(np.array([0, 0, 0, 0, 0, 0, 1], dtype=np.float32), (64, 1))
    first = encoder.encode(0, 0, 0, 0.0, poses)
    tracemalloc.start()
    for step in range(1, 200):
        view = encoder.encode(1, step, step * 2_000_000, step * 0.002, poses)
    _, peak = tracemalloc.get_traced_memory()
    tracemalloc.stop()
    assert view.obj is first.obj and view.readonly
    assert peak < ps.frame_size(64)  # well below one frame: nothing per frame


_finite32 = st.floats(width=32, allow_nan=False, allow_infinity=False)


@settings(max_examples=200, deadline=None)
@given(epoch=st.integers(0, (1 << 64) - 1), sequence=st.integers(0, (1 << 64) - 1),
       monotonic_ns=st.integers(0, (1 << 64) - 1),
       sim_time=st.floats(min_value=0.0, allow_nan=False, allow_infinity=False),
       positions=st.lists(st.tuples(_finite32, _finite32, _finite32), min_size=1, max_size=40),
       angle=st.floats(-3.0, 3.0))
def test_round_trip(epoch, sequence, monotonic_ns, sim_time, positions, angle) -> None:
    quaternion = [0.0, 0.0, float(np.sin(angle / 2)), float(np.cos(angle / 2))]
    poses = [[*position, *quaternion] for position in positions]
    layout = ps.layout_id("hypothesis", [f"/b{i}" for i in range(len(poses))])
    frame = ps.PoseFrame(layout, epoch, sequence, monotonic_ns, sim_time, poses)
    decoded = ps.decode(ps.encode(frame), layout_id=layout, body_count=len(poses))
    assert decoded.order == (epoch, sequence)
    assert (decoded.monotonic_ns, decoded.sim_time) == (monotonic_ns, sim_time)
    assert decoded.poses.tobytes() == frame.poses.tobytes()
