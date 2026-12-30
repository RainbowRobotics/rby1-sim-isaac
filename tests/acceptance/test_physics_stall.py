# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""tools/acceptance/physics_stall.py: the P5.01 stall gate without the reset gaps (DEC-77)."""
from __future__ import annotations

import json

import pytest

import physics_stall
from rby1_sim.common.step_stats import DEFAULT_STALL_NS
from rby1_sim.isaac import physics_process


def status(seconds: float, *, steps: int, stalls: int = 0, max_ms: float = 4.0, epochs: int = 1, **changes) -> dict:
    resets = epochs - 1
    return {"format": physics_stall.STATUS_FORMAT, "pid": 7, "monotonic_ns": int(seconds * 1e9),
            "stall_scope": "within-epoch", "epochs": epochs, "scheduler": {"policy": "SCHED_OTHER", "priority": 0},
            "load_average": [1.0, 1.0, 1.0],
            "total_stats": {"steps": steps, "stalls": stalls, "stall_ms": 50.0,
                            "period": {"count": max(steps - epochs, 0), "max_ms": max_ms}},
            "reset_gaps": {"count": resets, "max_ms": 1800.0 if resets else 0.0, "at_least_stall": resets}, **changes}


@pytest.fixture
def run(tmp_path, capsys):
    def judged(start: dict, end: dict) -> tuple[int, dict]:
        for name, document in (("start", start), ("end", end)):
            (tmp_path / name).write_text(json.dumps(document))
        code = physics_stall.main([str(tmp_path / "start"), str(tmp_path / "end")])
        out = capsys.readouterr().out
        return code, json.loads(out) if out else {}
    return judged


def test_reset_gaps_are_reported_and_do_not_fail_the_gate(run) -> None:
    code, result = run(status(0, steps=0), status(100, steps=49_000, epochs=5))
    assert code == 0 and result["passed"] and result["decision"] == "DEC-77"
    assert result["reported"]["resets"] == 4 and result["reported"]["reset_gaps"]["at_least_stall"] == 4
    assert result["reported"]["steps_per_s"] == 490.0


def test_a_stall_inside_an_epoch_fails(run) -> None:
    code, result = run(status(0, steps=0), status(100, steps=50_000, stalls=1, max_ms=61.0))
    assert code == 4 and not result["passed"] and result["period_max_ms"] == 61.0


def test_a_plant_that_never_stepped_does_not_pass(run) -> None:
    assert run(status(0, steps=0), status(100, steps=0))[0] == 4


@pytest.mark.parametrize("start, end", [
    ({}, {"stall_scope": "all"}),            # reset gaps mixed into the stalls
    ({}, {"format": "rby1.sim.status"}),
    ({}, {"pid": 8}),                        # another plant process
    ({"monotonic_ns": int(200e9)}, {}),      # the two files swapped
])
def test_files_that_cannot_be_judged_exit_3(run, start, end) -> None:
    assert run(status(0, steps=0) | start, status(100, steps=50_000) | end)[0] == 3


def test_the_tool_reads_what_the_physics_thread_writes() -> None:
    assert physics_stall.STATUS_FORMAT == physics_process.STATUS_FORMAT
    assert physics_stall.STALL_MS == DEFAULT_STALL_NS / 1e6
