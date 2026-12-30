# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The engine-less plant of ``link-check`` (P5.07): lockstep order, pacing and the report, with a scripted link."""
from __future__ import annotations

import numpy as np

from rby1_sim.isaac_pip import link_probe


class ScriptedLink:
    """Answers each state after ``answer_ns`` of the fake clock; records the order of calls."""

    def __init__(self, clock, answer_ns: int, dof: int = 3):
        self.clock = clock
        self.answer_ns = answer_ns
        self.events: list[tuple[str, float]] = []
        self.command = np.arange(dof, dtype=float)
        self.torques: list[np.ndarray] = []

    def send_state(self, t, position, velocity, torque):
        self.events.append(("state", t))
        self.torques.append(torque.copy())

    def wait_command(self):
        self.clock.now += self.answer_ns
        self.events.append(("command", 0.0))
        return self.command


class FakeClock:
    def __init__(self):
        self.now = 1_000_000_000
        self.slept: list[float] = []

    def __call__(self) -> int:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.slept.append(seconds)
        self.now += round(seconds * 1e9)


def test_states_and_commands_alternate_and_the_command_is_reported_as_applied():
    clock = FakeClock()
    link = ScriptedLink(clock, answer_ns=300_000)
    sent, round_trip = link_probe.measure(link, 3, 4, clock=clock, sleep=clock.sleep)
    assert [kind for kind, _ in link.events] == ["state", "command"] * 4 + ["state"]
    assert [t for kind, t in link.events if kind == "state"] == [0.0, 0.002, 0.004, 0.006, 0.008]
    assert np.array_equal(link.torques[0], np.zeros(3)) and np.array_equal(link.torques[-1], link.command)
    assert list(round_trip) == [300_000] * 4
    assert list(np.diff(sent)) == [2_000_000] * 4  # paced to the physics period


def test_a_late_step_does_not_wait_so_the_loop_catches_up():
    clock = FakeClock()
    link = ScriptedLink(clock, answer_ns=5_000_000)  # every answer later than the period
    sent, _ = link_probe.measure(link, 3, 3, clock=clock, sleep=clock.sleep)
    assert clock.slept == [] and list(np.diff(sent)) == [5_000_000] * 3


def test_summary():
    sent = np.array([0, 2_000_000, 4_000_000, 64_000_000], dtype=np.int64)
    report = link_probe.summarize(sent, np.array([400_000, 500_000, 600_000]), "0.12.0", (1.0, 2.0, 3.0))
    assert report.steps == 3 and abs(report.steps_per_s - 3 / 0.064) < 1e-9
    assert report.stalls == 1 and report.period_max_ms == 60.0 and report.round_trip_max_ms == 0.6
    assert report.missed_deadlines == 1 and report.missed_deadline_ms == 3.0


def test_late_steps_that_catch_up_keep_the_paced_rate_but_count_as_missed_deadlines():
    # One 7 ms step, then catch-up steps: the paced rate stays 500/s, the missed deadline shows the stall.
    periods = [2_000_000] * 10 + [7_000_000] + [1_500_000] * 10 + [2_000_000] * 9
    sent = np.concatenate(([0], np.cumsum(periods))).astype(np.int64)
    report = link_probe.summarize(sent, np.full(len(periods), 400_000), "0.12.0", (1.0, 2.0, 3.0))
    assert abs(report.steps_per_s - 500.0) < 1e-9
    assert report.missed_deadlines == 1 and report.stalls == 0
    document = report.document()
    assert document["format"] == "rby1.sim.link-probe" and document["core_version"] == "0.12.0"
