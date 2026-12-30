# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The ready timeout of the launchers, extended while the plant reports compile progress."""
from __future__ import annotations

from rby1_sim.common.compile_wait import (
    COMPILE_STALL_S,
    LAUNCHER_MARGIN_S,
    MAX_LINK_DEADLINE_S,
    MAX_READY_WAIT_S,
    READY_GRACE_S,
    ReadyDeadline,
    launcher_hang_limit_s,
)
from rby1_sim.isaac.compile_settle import DEFAULT_PROGRESS_EVERY_S

PROGRESS = "[Simulation] still compiling GPU code: waited 30 s; since the start Kit's cache grew 21 MB\n"


def test_without_progress_the_users_timeout_ends_the_wait() -> None:
    deadline = ReadyDeadline(100.0, 60.0)
    assert not deadline.on_plant_line("[Simulation] loading\n", 150.0)
    assert not deadline.expired(159.9) and deadline.expired(160.0)
    assert deadline.explain(160.0, "--ready-timeout") == "did not get ready within 60 s (--ready-timeout)"


def test_progress_extends_the_wait_and_is_announced_once() -> None:
    deadline = ReadyDeadline(0.0, 300.0)
    assert not deadline.on_plant_line(PROGRESS, 60.0)  # 240 s: the user's timeout still covers it
    assert deadline.on_plant_line(PROGRESS, 200.0)
    assert not deadline.on_plant_line(PROGRESS, 230.0)
    assert not deadline.expired(230.0 + READY_GRACE_S - 0.1) and deadline.expired(230.0 + READY_GRACE_S)
    assert "no more progress (410 s after the start)" in deadline.explain(410.0, "--ready-timeout")


def test_endless_progress_ends_at_the_hard_limit() -> None:
    deadline = ReadyDeadline(0.0, 300.0)
    for now in range(0, 3000, 30):
        if deadline.expired(now):
            break
        deadline.on_plant_line(PROGRESS, now)
    assert now == MAX_READY_WAIT_S
    assert "within 1500 s, the longest wait" in deadline.explain(now, "--ready-timeout")


def test_a_longer_timeout_of_the_user_is_kept() -> None:
    deadline = ReadyDeadline(0.0, 2400.0)
    assert not deadline.on_plant_line(PROGRESS, 100.0)
    assert not deadline.on_plant_line(PROGRESS, 2300.0)
    assert not deadline.expired(2399.0) and deadline.expired(2400.0)


def test_a_program_that_starts_a_launcher_outlasts_its_longest_wait() -> None:
    for timeout in (60.0, 900.0, 2400.0):
        assert launcher_hang_limit_s(timeout) == ReadyDeadline(0.0, timeout).limit_s + LAUNCHER_MARGIN_S


def test_the_plants_limits_fit_the_launchers() -> None:
    # A plant stuck right after a progress line links before the launcher gives up on it.
    assert COMPILE_STALL_S + DEFAULT_PROGRESS_EVERY_S + 30.0 <= READY_GRACE_S
    # And the plant's own longest wait ends well before the launcher's: the container start comes before it, Core after.
    assert MAX_LINK_DEADLINE_S + 120.0 <= MAX_READY_WAIT_S
