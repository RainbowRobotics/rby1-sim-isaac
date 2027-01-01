# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""tools/acceptance/pose_recorder.py against a real pose stream publisher on the loopback interface."""
from __future__ import annotations

import json
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest

import pose_recorder
from rby1_sim.common.pose_publisher import PoseStreamPublisher

REPO = Path(__file__).resolve().parents[2]
PATHS = ["/World/RBY1/base", "/World/RBY1/link_torso_5", "/World/RBY1/wheel_fr_link"]
IDENTITY = [0.0, 0.0, 0.0, 1.0]


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


@pytest.fixture
def publisher(tmp_path):
    publisher = PoseStreamPublisher(("127.0.0.1", free_port()), PATHS)
    publisher.write_layout(tmp_path / "layout.json")
    yield publisher
    publisher.close()


def send(publisher: PoseStreamPublisher, sequence: int, epoch: int = 1) -> None:
    poses = np.array([[row + sequence, 0.0, 0.1, *IDENTITY] for row in range(len(PATHS))], dtype=np.float32)
    assert publisher.send(epoch, sequence, 1000 * sequence, 0.002 * sequence, poses)


def arguments(tmp_path: Path, *bodies: str) -> list[str]:
    return ["--layout", str(tmp_path / "layout.json"), "--out", str(tmp_path / "poses.npz"),
            "--ready", str(tmp_path / "ready"), *(text for body in bodies for text in ("--body", body))]


def start(tmp_path: Path, *bodies: str) -> subprocess.Popen:
    """The recorder as the session container runs it: its source as an argument, rby1_sim from the environment."""
    return subprocess.Popen([sys.executable, "-c", Path(pose_recorder.__file__).read_text(encoding="utf-8"),
                             *arguments(tmp_path, *bodies)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                            env={**os.environ, "PYTHONPATH": str(REPO / "src")})


def test_every_frame_is_kept_until_stdin_closes(tmp_path, publisher) -> None:
    recorder = start(tmp_path, "link_torso_5", "base")
    sequence = 0
    deadline = time.monotonic() + 30.0
    while not (tmp_path / "ready").exists():
        assert recorder.poll() is None and time.monotonic() < deadline
        sequence += 1
        send(publisher, sequence)
        time.sleep(0.01)
    lost = sequence + 1  # a frame the network lost: the recording names the steps it has
    for sequence in range(lost + 1, lost + 301):
        send(publisher, sequence)
    send(publisher, sequence)  # a duplicate
    output, _ = recorder.communicate(timeout=30.0)  # closes stdin; queued frames still count
    assert recorder.returncode == 0
    with np.load(tmp_path / "poses.npz") as data:
        meta = json.loads(str(data["meta"]))
        steps = data["sequence"].astype(int)
        assert lost not in steps and steps[-1] == lost + 300
        assert np.array_equal(steps[-300:], np.arange(lost + 1, lost + 301))
        assert np.array_equal(data["monotonic_ns"], 1000 * data["sequence"])
        assert set(data["epoch"]) == {1}
        assert meta["bodies"] == ["link_torso_5", "base"] and meta["paths"] == [PATHS[1], PATHS[0]]
        assert np.array_equal(data["poses"][:, 0, 0], steps + 1) and np.array_equal(data["poses"][:, 1, 0], steps)
        assert data["poses"].shape == (len(steps), 2, 7)
    assert meta["counters"]["stale"] == 1 and meta["counters"]["rejected"] == {}
    assert json.loads(output.partition(": ")[2]) == meta["counters"]


def test_the_stream_has_one_reader(tmp_path, publisher, capsys) -> None:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as other:
        other.bind(publisher.target)
        assert pose_recorder.main(arguments(tmp_path, "base")) == 3
    assert "Address already in use" in capsys.readouterr().err


def test_an_unknown_body_is_refused(tmp_path, publisher, capsys) -> None:
    assert pose_recorder.main(arguments(tmp_path, "head")) == 3
    assert "0 bodies named 'head'" in capsys.readouterr().err


def test_a_silent_stream_is_an_error(tmp_path, publisher, capsys) -> None:
    reader, writer = os.pipe()
    with os.fdopen(reader, "rb") as stop, os.fdopen(writer, "wb"):
        assert pose_recorder.main([*arguments(tmp_path, "base"), "--first-frame-timeout", "0.2"], stop) == 3
    assert "--physics-thread" in capsys.readouterr().err
    assert not (tmp_path / "ready").exists() and not (tmp_path / "poses.npz").exists()


def test_frames_of_another_session_are_counted_not_recorded(tmp_path, publisher) -> None:
    recorder = pose_recorder.BodyPoseRecorder(pose_recorder.PoseLayout.read(tmp_path / "layout.json"), ["base"])
    other = PoseStreamPublisher(publisher.target, PATHS)  # a restarted plant: the same bodies, a new layout id
    poses = np.array([[0.0, 0.0, 0.0, *IDENTITY]] * len(PATHS), dtype=np.float32)
    recorder.take(bytes(other._encoder.encode(1, 1, 0, 0.0, poses)))
    other.close()
    assert len(recorder) == 0 and recorder.counters()["rejected"] == {"layout": 1}
