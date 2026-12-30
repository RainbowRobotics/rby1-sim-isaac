# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Lockstep start handshake, timeouts and Core loss of the UDP link against a fake Core (P1.07, DEC-07, DEC-08).

The fake Core answers state datagrams the way Core 0.12.0 does (one command per state of its joint count,
states of another count ignored) and can start late, stop, stall or answer for another joint count. Every
socket is on an ephemeral 127.0.0.1 port (see conftest.py). Timeouts are shortened, except the 3 s stall,
which the plan names.
"""
from __future__ import annotations

import socket
import threading
import time
from collections.abc import Iterator
from contextlib import contextmanager

import numpy as np
import pytest
from fake_core import DOF, answered_state_time, core_linked_plant

from rby1_sim.common import rt_protocol as rt
from rby1_sim.common.errors import ExitCode, PeerLostError
from rby1_sim.common.udp_link import WAITING_FOR_CORE_MARKER, LockstepTimeouts, RBY1UdpBridge

SHORT = LockstepTimeouts(resend_after_s=0.02, resend_max_interval_s=0.08, status_interval_s=5.0,
                         startup_timeout_s=0.6, core_lost_timeout_s=0.4)


@contextmanager
def plant_link(state_address, timeouts=SHORT, inline_recv=True) -> Iterator[RBY1UdpBridge]:
    link = RBY1UdpBridge(state_address[0], state_address[1], 0, inline_recv=inline_recv, cmd_recv_ip="127.0.0.1",
                         lockstep=timeouts)
    try:
        yield link
    finally:
        link.close()


@contextmanager
def silent_peer() -> Iterator[socket.socket]:
    """A bound socket nobody reads from, so states have a real destination that never answers."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    try:
        yield sock
    finally:
        sock.close()


def send_state(link: RBY1UdpBridge, k: int, dof: int = DOF) -> None:
    q = np.full(dof, 1e-3 * k)
    link.send_state(0.002 * k, np.ones(dof, dtype=bool), q, q, np.zeros(dof), q)


def run_plant(link: RBY1UdpBridge, ticks: int, dof: int = DOF, *, step_s: float = 0.0,
              idle_after_state_s: float = 0.0) -> tuple[list[float], list[int]]:
    """The task's lockstep: state k, then wait for its command, then step k+1 (``step_s`` of physics work).

    ``idle_after_state_s`` is work between a state and the next wait (rendering, pacing). Returns each wait's
    duration and each command's lag: k minus the index of the state it answers (only meaningful against a
    ``name_answered_state`` fake Core; 0 = aligned).
    """
    seq, started, waits, lags = 0, False, [], []
    for k in range(ticks):
        send_state(link, k, dof)
        time.sleep(idle_after_state_s)
        t0 = time.monotonic()
        command, new, seq = link.wait_for_lockstep_command(seq, stream_started=started)
        waits.append(time.monotonic() - t0)
        assert new and command is not None  # never returns without a new command
        lags.append(k - round(answered_state_time(command) / 0.002))
        started = True
        time.sleep(step_s)
    return waits, lags


def drain(sock: socket.socket) -> list[bytes]:
    sock.setblocking(False)
    out = []
    while True:
        try:
            out.append(sock.recv(65535))
        except BlockingIOError:
            return out


def test_core_never_starts_exits_5_after_the_startup_timeout(capsys) -> None:
    with silent_peer() as peer, plant_link(peer.getsockname()) as link:
        send_state(link, 0)
        t0 = time.monotonic()
        with pytest.raises(PeerLostError) as raised:
            link.wait_for_lockstep_command(0, stream_started=False)
        elapsed = time.monotonic() - t0
        datagrams = drain(peer)
    assert raised.value.exit_code == ExitCode.PEER_LOST == 5
    assert SHORT.startup_timeout_s <= elapsed < SHORT.startup_timeout_s + 0.3
    assert "Core did not start" in str(raised.value) and f"sends {DOF}" in str(raised.value)
    # State 0 and its resends, all the same bytes: the plant never builds a new state while it waits.
    assert len(datagrams) == 1 + link.state_resend_count and link.state_resend_count >= 5
    assert len(set(datagrams)) == 1
    assert link.stall_count == 1
    assert WAITING_FOR_CORE_MARKER in capsys.readouterr().out


def test_backoff_bounds_the_resends_of_a_long_wait() -> None:
    timeouts = LockstepTimeouts(startup_timeout_s=1.0, resend_after_s=0.02, resend_max_interval_s=0.16)
    with silent_peer() as peer, plant_link(peer.getsockname(), timeouts) as link:
        send_state(link, 0)
        with pytest.raises(PeerLostError):
            link.wait_for_lockstep_command(0, stream_started=False)
    # 20, 40, 80, 160, 160, ... ms: 0.02+0.04+0.08 then 160 ms steps up to 1 s -> about 8, never 50 (fixed 20 ms).
    assert 5 <= link.state_resend_count <= 10


@pytest.mark.parametrize("inline_recv", [True, False])
def test_late_core_gets_state_0_resent_and_the_stream_starts(inline_recv: bool) -> None:
    timeouts = LockstepTimeouts(startup_timeout_s=3.0)
    with core_linked_plant(timeouts, inline_recv=inline_recv, start_after_s=0.3) as (link, core):
        waits, _ = run_plant(link, 50)
        time.sleep(0.05)
    assert waits[0] >= 0.25  # held at state 0 until Core was up
    assert max(waits[1:]) < 0.5
    assert link.state_resend_count >= 1 and link.stall_count == 1
    # A late Core only sees resends of state 0, then each later state once.
    states = [rt.parse_robot_state_packet(d) for d in core.received]
    assert states[0].t == 0.0
    assert [s.t for s in states[-49:]] == pytest.approx([0.002 * k for k in range(1, 50)])


def test_core_that_stops_mid_stream_exits_5_after_the_core_lost_timeout() -> None:
    with core_linked_plant(SHORT, answer_states=20) as (link, core):
        seq, started, t0 = 0, False, 0.0
        with pytest.raises(PeerLostError) as raised:
            for k in range(100):
                send_state(link, k)
                t0 = time.monotonic()
                _, _, seq = link.wait_for_lockstep_command(seq, stream_started=started)
                started = True
        elapsed = time.monotonic() - t0
    assert core.answered == 20
    assert raised.value.exit_code == 5
    assert "core exited or DoF mismatch" in str(raised.value)
    assert SHORT.core_lost_timeout_s <= elapsed < SHORT.core_lost_timeout_s + 0.3


def test_a_3_s_core_stall_holds_physics_and_resumes(capsys) -> None:
    timeouts = LockstepTimeouts(status_interval_s=1.0)  # published resend and lost limits; status lines each second
    with core_linked_plant(timeouts, stall_after=30, stall_s=3.0, name_answered_state=True) as (link, core):
        waits, lags = run_plant(link, 60)
    long_waits = [w for w in waits if w > 1.0]
    assert len(long_waits) == 1 and 2.9 <= long_waits[0] < 4.0  # one held step, then the stream goes on
    assert link.stall_count == 1  # the miss counter
    # Backoff: about a dozen resends over 3 s, not 150 (Core 0.12.0 ticks once for each).
    assert 5 <= link.state_resend_count <= 16
    out = capsys.readouterr().out
    assert out.count(WAITING_FOR_CORE_MARKER) >= 2 and "rby1 core answered after" in out
    assert core.answered >= 60
    # Core answered every resend too (Core 0.12.0): the plant may run behind afterwards, never ahead and never by
    # more than one step per resend. Which commands it steps on: the next tests.
    assert 0 <= min(lags) and max(lags) <= link.state_resend_count


# Known limitation of the legacy protocol, pinned so that the protocol-v2 link (tick_echo, PLANT_PROTOCOL.md 6.3
# and 10.3: Core P2.15/P2.16, plant P3.01) can tighten both tests to "every lag is 0". Core answers every state
# datagram it receives, resends included (Core 0.12.0 with a tick each, P2.16 with the cached command), and a
# legacy command does not say which state it answers. An answer to a resent state that arrives after the plant took
# the first one is taken as the answer to the next state, so physics steps on a command that answered an older
# state. The plant catches up only when the answer to its latest state is already queued at its wait (it keeps the
# newest command); in the task's order (state, then wait at once) that rarely happens, so one Core tick longer than
# the first resend (20 ms) can leave the plant one step behind for good.
def test_answers_to_a_resent_state_leave_the_plant_one_step_behind() -> None:
    with core_linked_plant(LockstepTimeouts(), fall_behind_after=30, name_answered_state=True) as (link, _core):
        _, lags = run_plant(link, 60)
    assert link.state_resend_count >= 1
    assert lags[:31] == [0] * 31  # state 30 waited for its resend, then got its own answer
    assert lags[31:] == [1] * 29  # from then on each step uses the answer to the state before


# The same with a threaded Core that has tick time, in the three timing regimes measured in review: task order,
# rendering between state and wait (catches up), and a Core slower than the plant (stays behind). Thread timing
# decides how far behind, so only the bounds are asserted.
@pytest.mark.parametrize(
    "slow_tick_s, core_tick_s, step_s, idle_after_state_s",
    [(0.05, 0.002, 0.004, 0.0), (0.5, 0.002, 0.004, 0.0), (0.05, 0.002, 0.0, 0.004), (0.05, 0.003, 0.001, 0.0)],
    ids=["50ms-task-order", "500ms-task-order", "50ms-render-before-wait", "50ms-core-slower-than-plant"],
)
def test_a_core_tick_longer_than_the_first_resend_leaves_the_plant_behind_by_at_most_its_resends(
    slow_tick_s: float, core_tick_s: float, step_s: float, idle_after_state_s: float
) -> None:
    with core_linked_plant(LockstepTimeouts(), stall_after=30, stall_s=slow_tick_s, tick_s=core_tick_s,
                           name_answered_state=True) as (link, _core):
        _, lags = run_plant(link, 90, step_s=step_s, idle_after_state_s=idle_after_state_s)
    assert link.state_resend_count >= 1
    assert 0 <= min(lags) and max(lags) <= link.state_resend_count


def test_core_of_another_model_ignores_the_states_and_the_plant_exits_5() -> None:
    with core_linked_plant(SHORT, core_dof=24) as (link, core):
        send_state(link, 0)
        with pytest.raises(PeerLostError) as raised:
            link.wait_for_lockstep_command(0, stream_started=False)
    assert core.answered == 0 and core.received
    assert "another robot model" in str(raised.value)


def test_command_for_another_joint_count_reaches_the_consumer() -> None:
    # The task turns it into a MismatchError (exit 4): tests/link/test_task_lockstep.py.
    with core_linked_plant(SHORT, command_dof=24) as (link, _core):
        send_state(link, 0)
        command, new, _ = link.wait_for_lockstep_command(0, stream_started=False)
    assert new and len(command.target) == 24


def test_closed_link_raises_instead_of_stepping() -> None:
    with silent_peer() as peer, plant_link(peer.getsockname()) as link:
        send_state(link, 0)
        threading.Timer(0.1, link.close).start()
        with pytest.raises(PeerLostError, match="closed"):
            link.wait_for_lockstep_command(0, stream_started=True)


def test_resend_before_any_state_sends_nothing() -> None:
    with silent_peer() as peer, plant_link(peer.getsockname()) as link:
        assert link.resend_state() is False
        assert link.state_resend_count == 0 and drain(peer) == []


@pytest.mark.parametrize(
    "field, value",
    [("resend_after_s", 0.0), ("startup_timeout_s", -1.0), ("core_lost_timeout_s", float("inf")),
     ("status_interval_s", float("nan")), ("resend_max_interval_s", 0.001), ("core_lost_timeout_s", True)],
)
def test_invalid_timeouts_are_refused(field: str, value: float) -> None:
    with pytest.raises(ValueError, match=field):
        LockstepTimeouts(**{field: value})


def test_published_defaults_follow_dec_07() -> None:
    timeouts = LockstepTimeouts()
    assert timeouts.resend_after_s == 0.02
    assert timeouts.core_lost_timeout_s == 10.0
    assert timeouts.startup_timeout_s == 300.0
