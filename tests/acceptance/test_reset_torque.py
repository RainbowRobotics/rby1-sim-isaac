# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""tools/acceptance/reset_torque.py: the P3.10 torque acceptance against the fresh session (DEC-74), on synthetic
servo traces."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

import reset_torque as rt

NAMES = ["torso_1", "right_arm_3", "head_1"]
EPOCH_TICKS, ENABLE_TICK = 400, 300
# Peaks of the brake hold taking over and of the servo taking over [N*m].
RELINK_NM, ENABLE_NM = np.array([-15.0, 4.0, 0.0]), np.array([7.0, 2.0, 0.0])


def epoch(relink: np.ndarray = RELINK_NM, enable: np.ndarray = ENABLE_NM, *, enabled: bool = True,
          motion_after: int | None = None) -> dict[str, np.ndarray]:
    columns = {name: np.zeros((EPOCH_TICKS, len(NAMES))) for name in (*rt.COMMAND_COLUMNS, "tau_out")}
    columns["reset"] = np.zeros((EPOCH_TICKS, 1))
    columns["reset"][0] = 1.0
    columns["tau_out"][5] = relink
    if enabled:
        columns["cmd_target"][ENABLE_TICK:] = 1e-3
        columns["tau_out"][ENABLE_TICK + 2] = enable
    if motion_after is not None:
        ramp = 1e-4 * np.arange(EPOCH_TICKS - ENABLE_TICK - motion_after)
        columns["cmd_target"][ENABLE_TICK + motion_after:, 1] += ramp
    return columns


@pytest.fixture
def judge(monkeypatch):
    def run(*epochs: dict[str, np.ndarray], fresh: dict[str, np.ndarray] | None = None) -> dict:
        def read_vector(stem: Path, schema: str):
            parts = [fresh] if stem.name == "fresh" else list(epochs)
            return ({"ext": {"joint_names": NAMES}},
                    {name: np.concatenate([part[name] for part in parts]) for name in parts[0]})
        monkeypatch.setattr(rt.golden_format, "read_vector", read_vector)
        return rt.judge(Path("trace.json"), None if fresh is None else Path("fresh.json"))
    return run


def verdicts(result: dict) -> list[tuple]:
    return [tuple(reset[check]["passed"] for check in ("commands", "relink", "enable")) for reset in result["resets"]]


def test_a_reset_that_repeats_the_fresh_session_passes(judge) -> None:
    result = judge(epoch(), epoch(), epoch(1.04 * RELINK_NM, 0.5 * ENABLE_NM))
    assert result["passed"] and verdicts(result) == [(True, True, True)] * 2
    assert result["resets"][0]["epoch"] == "trace#2" and result["fresh"] == "trace#1"


@pytest.mark.parametrize("kicked, verdict, check", [
    (epoch(relink=1.06 * RELINK_NM), (True, False, True), "relink"),
    (epoch(enable=np.array([7.4, 2.0, 0.0])), (True, True, False), "enable"),
])
def test_a_peak_above_the_fresh_one_plus_5_percent_fails(judge, kicked, verdict, check) -> None:
    result = judge(epoch(), kicked)
    assert not result["passed"] and verdicts(result) == [verdict]
    assert "torso_1" in {row["joint"] for row in result["resets"][0][check]["over"]}


def test_a_nan_torque_fails(judge) -> None:
    assert verdicts(judge(epoch(), epoch(relink=np.array([np.nan, 0.0, 0.0])))) == [(True, False, True)]


def test_other_commands_at_the_start_of_the_epoch_fail(judge) -> None:
    changed = epoch()
    changed["cmd_ff"][20, 0] = 1e-9
    result = judge(epoch(), changed)
    assert not result["passed"] and result["resets"][0]["commands"]["differing_columns"] == ["cmd_ff"]


def test_a_motion_right_after_the_enable_leaves_no_verdict(judge) -> None:
    # The fresh window of the wave 6 trace: the arm moved a few ticks after the enable, so its peak was no hold.
    result = judge(epoch(motion_after=3), epoch())
    enable = result["resets"][0]["enable"]
    assert not result["passed"] and enable["passed"] is None and "trace#1" in enable["reason"]
    assert judge(epoch(motion_after=rt.WINDOW_TICKS), epoch())["passed"]


def test_a_reset_without_an_enable_leaves_no_verdict(judge) -> None:
    result = judge(epoch(), epoch(enabled=False))
    assert not result["passed"] and verdicts(result) == [(True, True, None)]


def test_another_trace_can_be_the_fresh_session(judge) -> None:
    # Its own first epoch had the kick already; only the separate fresh session shows it.
    kicked = epoch(relink=2.0 * RELINK_NM)
    assert judge(kicked, kicked)["passed"]
    assert not judge(kicked, kicked, fresh=epoch())["passed"]


def test_the_power_off_step_before_the_reset_is_reported_and_not_judged(judge) -> None:
    before = epoch()
    before["tau_out"][-5:-2, 0] = 12.0  # a servo hold; the brake takes over two ticks before the epoch ends
    before["tau_out"][-2:, 0] = -14.0
    result = judge(before, epoch())
    assert result["passed"]
    assert result["resets"][0]["power_off_before"] == {
        "judged": False, "ticks": rt.WINDOW_TICKS, "joint": "torso_1", "step_nm": 26.0, "from_nm": 12.0,
        "to_nm": -14.0, "ticks_before_reset": 2}


def test_main_exit_codes(judge, tmp_path, monkeypatch, capsys) -> None:
    assert judge(epoch(), epoch())["passed"]  # leaves the fake reader in place
    assert rt.main(["trace.json", "--json", str(tmp_path / "out.json")]) == 0
    assert json.loads((tmp_path / "out.json").read_text())["decision"] == "DEC-74"
    judge(epoch(), epoch(relink=2.0 * RELINK_NM))
    assert rt.main(["trace.json"]) == 4
    with pytest.raises(ValueError, match="one epoch"):
        judge(epoch())
    assert rt.main(["trace.json"]) == 3
    assert "not reset" in capsys.readouterr().err
