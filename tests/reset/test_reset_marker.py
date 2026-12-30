# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The headless reset trigger: one marker file, one reset, polled at 30 Hz (P1.08)."""
from __future__ import annotations

import os
from pathlib import Path

import pytest

from rby1_sim.common.reset_marker import ResetMarker


class Clock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


def marker_at(tmp_path: Path, clock: Clock | None = None, log=None) -> ResetMarker:
    marker = ResetMarker(tmp_path / "rby1-sim" / "reset", clock=clock or Clock(), log=log or (lambda _line: None))
    marker.prepare()
    return marker


def test_prepare_creates_the_directory_so_touch_is_enough(tmp_path: Path) -> None:
    marker = marker_at(tmp_path)
    assert marker.path.parent.is_dir()
    assert not marker.poll()


def test_one_marker_is_one_reset(tmp_path: Path) -> None:
    clock = Clock()
    marker = marker_at(tmp_path, clock)
    marker.path.touch()
    assert marker.poll()
    assert not marker.path.exists()
    clock.now += 1.0
    assert not marker.poll()


def test_polls_at_most_30_times_a_second(tmp_path: Path) -> None:
    clock = Clock()
    marker = marker_at(tmp_path, clock)
    assert not marker.poll()  # takes this period's poll
    marker.path.touch()
    clock.now += 0.02
    assert not marker.poll() and marker.path.exists()  # still inside the 1/30 s period
    clock.now += 0.02
    assert marker.poll()


def test_a_stale_marker_does_not_reset_the_next_run(tmp_path: Path) -> None:
    lines: list[str] = []
    path = tmp_path / "rby1-sim" / "reset"
    path.parent.mkdir()
    path.touch()
    marker = marker_at(tmp_path, log=lines.append)
    assert not marker.poll()
    assert any("stale reset marker" in line for line in lines)


def test_a_marker_that_cannot_be_taken_turns_marker_resets_off_with_one_line(tmp_path: Path) -> None:
    lines: list[str] = []
    clock = Clock()
    marker = marker_at(tmp_path, clock, lines.append)
    marker.path.mkdir()  # unlink of a directory fails with an OSError other than FileNotFoundError
    for _ in range(3):
        assert not marker.poll()
        clock.now += 1.0
    assert sum("marker resets are off" in line for line in lines) == 1


def test_poll_rate_must_be_positive(tmp_path: Path) -> None:
    with pytest.raises(ValueError):
        ResetMarker(tmp_path / "reset", poll_hz=0.0)


def test_prepare_prints_the_marker_path(tmp_path: Path) -> None:
    lines: list[str] = []
    marker = marker_at(tmp_path, log=lines.append)
    assert lines == [f"[Simulation] headless reset: touch {marker.path}"]


def test_a_directory_the_plant_may_not_write_turns_marker_resets_off_at_start(tmp_path: Path, monkeypatch) -> None:
    """/tmp/rby1-sim made by another user on a shared host: said at start, not on each ignored touch."""
    lines: list[str] = []
    (tmp_path / "rby1-sim").mkdir()
    monkeypatch.setattr(os, "access", lambda path, mode: False)
    marker = marker_at(tmp_path, log=lines.append)
    assert len(lines) == 1 and "belongs to another user" in lines[0] and "Backspace still resets" in lines[0]
    monkeypatch.undo()
    marker.path.touch()
    assert not marker.poll()
