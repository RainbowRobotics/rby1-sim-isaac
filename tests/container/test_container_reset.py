# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``rby1-reset`` inside an engine image (DEC-93) [오프]."""
from __future__ import annotations

from pathlib import Path

import pytest

from rby1_sim.common.errors import ConfigError, PeerLostError
from rby1_sim.common.link_status import LinkPhase, LinkStatus, LinkStatusFile
from rby1_sim.container import reset


@pytest.fixture
def plant(tmp_path: Path):
    """The status file of a linked plant at epoch 1, and its reset marker."""
    marker = tmp_path / "reset"
    status = LinkStatusFile(tmp_path / "link.json", LinkStatus(LinkPhase.WAITING, reset_marker=str(marker)))
    status.publish(LinkPhase.LINKED, 1, "9.9")
    return status, marker


def _environ(status: LinkStatusFile) -> dict[str, str]:
    return {"RBY1_LINK_STATUS_FILE": str(status.path), "ROBOT_MODEL_NAME": "M", "ROBOT_MODEL_VERSION": "1.3"}


def _plant_takes_the_marker(status: LinkStatusFile, marker: Path, steps: list):
    """A ``sleep`` during which the plant acts: each call runs the next step."""
    def sleep(_seconds: float) -> None:
        if steps:
            assert marker.exists() or len(steps) < 2
            steps.pop(0)()
    return sleep


def test_the_reset_waits_for_the_new_link_not_only_for_the_new_epoch(plant) -> None:
    status, marker = plant
    steps = [lambda: status.publish(LinkPhase.WAITING, 2, ""), lambda: status.publish(LinkPhase.LINKED, 2, "9.9")]
    before, after = reset.request_reset(status.path, 10.0, sleep=_plant_takes_the_marker(status, marker, steps))
    assert (before.epoch, after.epoch, after.phase) == (1, 2, LinkPhase.LINKED) and not steps


@pytest.mark.parametrize("phase", [None, LinkPhase.WAITING, LinkPhase.CLOSED])
def test_without_a_linked_simulator_nothing_is_requested(plant, phase) -> None:
    status, marker = plant
    if phase is None:
        status.path.unlink()
    else:
        status.publish(phase, 1, "")
    with pytest.raises(ConfigError, match="no simulator to reset"):
        reset.request_reset(status.path, 1.0)
    assert not marker.exists()


def test_a_simulator_that_ends_or_stalls_is_a_lost_peer(plant) -> None:
    status, marker = plant
    with pytest.raises(PeerLostError, match="ended during the reset"):
        reset.request_reset(status.path, 1.0, sleep=lambda _s: status.publish(LinkPhase.CLOSED, 1, ""))
    status.publish(LinkPhase.LINKED, 1, "9.9")
    now = iter(range(100))
    with pytest.raises(PeerLostError, match="did not link"):
        reset.request_reset(status.path, 3.0, clock=lambda: next(now), sleep=lambda _s: None)


def test_a_window_gets_the_play_hint(tmp_path, capsys) -> None:
    status = LinkStatusFile(tmp_path / "l.json", LinkStatus(LinkPhase.WAITING, reset_marker=str(tmp_path / "r"),
                                                            headless=False))
    status.publish(LinkPhase.LINKED, 1, "")
    reset.request_reset(status.path, 5.0, sleep=lambda _s: status.publish(LinkPhase.LINKED, 2, ""))
    assert "press Play" in capsys.readouterr().out


@pytest.mark.parametrize(("power", "code", "text"), [
    ({"fault": False, "error": None, "after": {"control_manager": "Idle", "trips": {}}}, 0, "done (epoch 1 -> 2)"),
    ({"fault": True, "error": None, "after": {"control_manager": "MajorFault", "trips": {"right_arm_3": ["JAM"]}}}, 5,
     "right_arm_3: protection latch JAM"),
    ({"fault": True, "error": "no Core answered"}, 5, "no Core answered"),
])
def test_the_power_step_decides_the_exit_code(plant, monkeypatch, capsys, power, code, text) -> None:
    status, _ = plant
    calls = []
    monkeypatch.setattr(reset.time, "sleep", lambda _s: None)
    monkeypatch.setattr(reset, "request_reset", lambda path, timeout: (LinkStatus(LinkPhase.LINKED, 1),
                                                                       LinkStatus(LinkPhase.LINKED, 2)))
    monkeypatch.setattr(reset, "finish_session_reset", lambda *args: calls.append(args) or power)
    assert reset.main([], _environ(status)) == code
    printed = capsys.readouterr()
    assert text in printed.out + printed.err and calls == [("m", "1.3", True)]


def test_outside_a_simulator_it_exits_3() -> None:
    with pytest.raises(SystemExit) as stopped:
        reset.main([], {})
    assert stopped.value.code == 3
