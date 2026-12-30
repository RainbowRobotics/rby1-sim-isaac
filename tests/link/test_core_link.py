# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Plant protocol v1 link of the torque plant (P3.01) against a mock Core on ephemeral loopback ports.

The mock (mock_core_v1.py) answers the command for state k of a link with feedforward ff_of(epoch, k), so every
test can tell which state a command answers. Timeouts are scaled down from spec 10.1.
"""
from __future__ import annotations

import contextlib
import threading
import time

import numpy as np
import pytest
from mock_core_v1 import A12_JOINTS, M13_JOINTS, MockCoreV1, core_identity, ff_of

from rby1_sim.common import core_link as cl
from rby1_sim.common.core_link import CoreLink, CoreLinkTimeouts, LinkState, PlantIdentity
from rby1_sim.common.errors import ExitCode, MismatchError, PeerLostError
from rby1_sim.common.rt_protocol import PacketCheck
from rby1_sim.common.udp_link import WAITING_FOR_CORE_MARKER
from rby1_sim.vendor.plant_protocol import plant_protocol as pp

FAST = CoreLinkTimeouts(resend_s=0.01, relink_s=0.3, start_relink_s=0.6, link_hint_first_s=0.1,
                        link_hint_interval_s=0.2, pause_keepalive_s=0.1, plant_lost_s=0.5, stall_step_cap_s=0.05)
M13 = PlantIdentity(robot="M", model_version=(1, 3), joint_names=M13_JOINTS, plant_kind="mock")
DOF = len(M13_JOINTS)
_PLACEHOLDER = ("127.0.0.1", 9)  # replaced by the mock's address before anything is sent


@contextlib.contextmanager
def linked(identity: PlantIdentity = M13, timeouts: CoreLinkTimeouts = FAST, *, core_restart_ok=True, **core):
    link = CoreLink(identity, *_PLACEHOLDER, 0, timeouts=timeouts, core_restart_ok=core_restart_ok)
    try:
        with MockCoreV1(link.command_recv_address, **core) as mock:
            link.state_send_addr = mock.address
            yield link, mock
    finally:
        link.close()


def tick(link: CoreLink, t: float) -> float:
    """Send the state at time t and return joint 0 of the command that answers it."""
    zeros = np.zeros(link.identity.dof)
    link.send_state(t, zeros, zeros, zeros)
    return float(link.wait_command()[0])


def in_thread(function):
    """Run ``function`` in a thread; returns (thread, outcome list that receives the result or the exception)."""
    outcome: list = []

    def run():
        try:
            outcome.append(function())
        except BaseException as error:  # noqa: BLE001
            outcome.append(error)

    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    return thread, outcome


# --- handshake ----------------------------------------------------------------------------------------------------

def test_before_ack_the_plant_sends_only_hello_and_hints_at_an_old_core(capsys) -> None:
    """A Core 0.12.0 or older ignores HELLO: the plant never sends a state, never steps, never gives up."""
    with linked(answer_hello=False) as (link, mock):
        thread, outcome = in_thread(link.connect)
        time.sleep(0.45)
        assert thread.is_alive() and link.state is LinkState.LINK
        link.close()
        thread.join(2.0)
    assert isinstance(outcome[0], PeerLostError)  # only because the test closed the link
    kinds = {name for name, _ in mock.received.events}
    assert kinds == {"hello"}
    hellos = mock.received.of("hello")
    assert len(hellos) >= 10 and {h.epoch for h in hellos} == {1}
    assert {h.plant_instance_id for h in hellos} == {link.plant_instance_id}
    out = capsys.readouterr().out
    assert f"{WAITING_FOR_CORE_MARKER}: HELLO sent" in out
    assert out.count("no ACK from Core at") >= 2 and "older than plant protocol v1" in out
    assert "--plant-protocol legacy" in out


def test_rt_commands_before_the_ack_are_dropped() -> None:
    """Spec 9.1 LINK: commands are read and dropped (an old Core's, or one meant for a previous link)."""
    legacy = pp.encode_rt_command(pp.RtCommand([0] * DOF, [0.0] * DOF, [10] * DOF, [0.0] * DOF, 0))
    with linked(garbage_before=[legacy, legacy]) as (link, mock):
        link.connect()
        assert link.state is LinkState.START
        assert link.counters.commands_before_ack >= 2


@pytest.mark.parametrize(("plant", "core_kwargs", "reason", "detail"), [
    (PlantIdentity("A", (1, 2), A12_JOINTS), {}, "MODEL", "robot model mismatch"),
    (PlantIdentity("M", (1, 2), M13_JOINTS), {}, "VERSION", "model version mismatch"),
    (PlantIdentity("M", (1, 3), M13_JOINTS[:24]), {}, "DOF", "dof mismatch"),
    (PlantIdentity("M", (1, 3), M13_JOINTS, engine_friction=False), {}, "PROTO",
     "engine friction capability missing"),
    (M13, {"runs_legacy": True}, "PROTO", "core runs legacy plant protocol"),
])
def test_a_reject_ends_the_plant_with_exit_4_and_names_both_sides(plant, core_kwargs, reason, detail) -> None:
    with linked(plant, **core_kwargs) as (link, _mock), pytest.raises(MismatchError) as caught:
        link.connect()
    message = str(caught.value)
    assert caught.value.exit_code == ExitCode.MISMATCH
    assert f"({reason}: {detail})" in message
    assert "Core expects robot M v1.3, 26 joints" in message and f"this plant is robot {plant.robot}" in message
    if core_kwargs.get("runs_legacy"):
        assert "--plant-protocol legacy" in message


def test_a_reject_for_another_plant_or_epoch_is_ignored() -> None:
    stale = pp.encode(pp.make_reject(12345, 1, pp.HelloCheck.ROBOT, core_identity()))
    with linked(garbage_before=[stale, stale[:-3], b"RBYS"]) as (link, _mock):
        assert link.connect().epoch == 1
        assert link.counters.control_ignored >= 3


def test_an_ack_with_a_friction_model_the_plant_cannot_apply_exits_4() -> None:
    with linked(friction_model=pp.FrictionModel.TORQUE) as (link, _mock), pytest.raises(MismatchError) as caught:
        link.connect()
    assert "engine joint friction it cannot turn off" in str(caught.value)
    # A plant without engine friction follows a torque-friction Core.
    plain = PlantIdentity("M", (1, 3), M13_JOINTS, engine_friction=False)
    with linked(plain, friction_model=pp.FrictionModel.TORQUE) as (link, _mock):
        assert link.connect().friction_model == pp.FrictionModel.TORQUE


def test_a_friction_hook_decides_what_the_plant_can_apply() -> None:
    applied = []
    link = CoreLink(M13, *_PLACEHOLDER, 0, timeouts=FAST, configure_friction=applied.append)
    try:
        with MockCoreV1(link.command_recv_address, friction_model=pp.FrictionModel.NONE) as mock:
            link.state_send_addr = mock.address
            link.connect()
    finally:
        link.close()
    assert applied == [pp.FrictionModel.NONE]


# --- lockstep -----------------------------------------------------------------------------------------------------

def test_every_state_gets_the_command_that_names_it() -> None:
    with linked() as (link, mock):
        info = link.connect()
        answers = [tick(link, 0.002 * k) for k in range(300)]  # crosses the tick_echo wrap at 256
    assert answers == [ff_of(info.epoch, k) for k in range(300)]
    assert mock.ticks == 300 and mock.resets == 1 and not mock.faults


def test_answers_to_resent_states_never_shift_the_lockstep() -> None:
    """The P1 limit (tests/link/test_lockstep.py) is gone: a Core slower than T_RESEND answers every resend,
    and the plant still takes exactly the command of the state it waits on."""
    with linked(tick_s=0.025) as (link, mock):
        link.connect()
        answers = [tick(link, 0.002 * k) for k in range(30)]
    assert answers == [ff_of(1, k) for k in range(30)]
    assert link.counters.state_resends > 0 and mock.duplicates > 0
    assert link.counters.stale_commands > 0  # the duplicate answers were seen and dropped


def test_a_legacy_feedback_gain_after_the_ack_exits_4() -> None:
    with linked(feedback_gain=10) as (link, _mock):
        link.connect()
        with pytest.raises(MismatchError) as caught:
            tick(link, 0.0)
    assert caught.value.exit_code == ExitCode.MISMATCH and "legacy plant protocol" in str(caught.value)


def test_truncated_and_malformed_datagrams_are_dropped_and_counted() -> None:
    good = pp.encode_rt_command(pp.RtCommand([0] * DOF, [0.0] * DOF, [0] * DOF, [0.0] * DOF, 7))
    bad_crc = bytearray(good)
    bad_crc[-3] ^= 0xFF
    other_dof = pp.encode_rt_command(pp.RtCommand([0] * 24, [0.0] * 24, [0] * 24, [0.0] * 24, 0))
    junk = [good[:100], good[:-1], bytes(bad_crc), other_dof, b"\x24\x24", b"xyz", b"", good + b"\x00"]
    with linked(garbage_before=junk) as (link, _mock):
        link.connect()
        answers = [tick(link, 0.002 * k) for k in range(5)]
    assert answers == [ff_of(1, k) for k in range(5)]
    rejected = link.counters.rt_rejected
    assert {PacketCheck.LEN, PacketCheck.CRC, PacketCheck.DOF, PacketCheck.SHORT} <= rejected.keys()
    assert link.counters.unknown >= 5


# --- liveness, relink, restart ------------------------------------------------------------------------------------

def test_a_restarted_core_gets_a_new_handshake_and_the_unchanged_state() -> None:
    link = CoreLink(M13, *_PLACEHOLDER, 0, timeouts=FAST)
    try:
        first = MockCoreV1(link.command_recv_address, answer_states=10).__enter__()
        link.state_send_addr = first.address
        link.connect()
        answers = [tick(link, 0.002 * k) for k in range(10)]
        port = first.address[1]
        first.stop()  # Core exits
        zeros = np.zeros(DOF)
        link.send_state(0.02, zeros, zeros, zeros)  # state 10: nobody answers
        restart = threading.Timer(0.5, lambda: second.__enter__())
        second = MockCoreV1(link.command_recv_address, port=port)
        restart.start()
        answer = float(link.wait_command()[0])  # relinks inside, then gets command 0 of epoch 2
        more = [tick(link, 0.022 + 0.002 * k) for k in range(5)]
        restart.join()
    finally:
        link.close()
        with contextlib.suppress(Exception):
            second.stop()
    assert answers == [ff_of(1, k) for k in range(10)]
    assert link.epoch == 2 and link.link_info.core_restarted and link.counters.relinks == 1
    assert answer == ff_of(2, 0) and more == [ff_of(2, k) for k in range(1, 6)]
    first_state = second.received.of("state")[0]
    assert first_state.t == 0.02  # state 0 of the new link is the state the old Core never answered
    assert second.resets == 1 and not second.faults


def test_a_stalled_core_is_relinked_without_a_step_in_between() -> None:
    with linked(stall_after=5, stall_s=0.6) as (link, mock):
        link.connect()
        answers = [tick(link, 0.002 * k) for k in range(10)]
    assert link.epoch == 2 and not link.link_info.core_restarted  # the same Core instance
    assert answers[:5] == [ff_of(1, k) for k in range(5)]
    # State 5 was answered by the relinked Core as state 0 of epoch 2; no state was skipped or repeated.
    assert answers[5:] == [ff_of(2, k) for k in range(5)]
    assert mock.resets == 2


def test_without_core_restart_ok_a_lost_core_exits_5() -> None:
    with linked(core_restart_ok=False) as (link, mock):
        link.connect()
        for k in range(3):
            tick(link, 0.002 * k)
        mock.stop()  # Core exits: no command, then no ACK to the relink HELLO
        lost_at = time.monotonic()
        with pytest.raises(PeerLostError) as caught:
            tick(link, 0.006)
    waited = time.monotonic() - lost_at
    assert caught.value.exit_code == ExitCode.PEER_LOST and "--no-core-restart-ok" in str(caught.value)
    assert FAST.relink_s + FAST.plant_lost_s - 0.05 <= waited < 3.0


def test_reset_starts_a_new_epoch_and_core_runs_its_reset_hook() -> None:
    with linked() as (link, mock):
        link.reset()  # before any HELLO: still epoch 1 (the app resets the world once at start-up)
        assert link.connect().epoch == 1
        tick(link, 0.0)
        tick(link, 0.002)
        link.reset()
        assert link.state is LinkState.LINK
        info = link.connect()
        answers = [tick(link, 0.002 * k) for k in range(3)]  # t restarts from 0 in the new epoch
    assert info.epoch == 2 and answers == [ff_of(2, k) for k in range(3)]
    assert mock.resets == 2 and not mock.faults
    assert [h.epoch for h in mock.received.of("hello")][-1] == 2


def test_a_relink_hint_names_the_lost_core_not_the_legacy_protocol(capsys) -> None:
    """This Core spoke protocol v1 a moment ago: the first link's 'run --plant-protocol legacy' would mislead."""
    with linked(core_restart_ok=False) as (link, mock):
        link.connect()
        tick(link, 0.0)
        core_instance = link.link_info.core_instance_id
        capsys.readouterr()
        mock.stop()
        with pytest.raises(PeerLostError):
            tick(link, 0.002)
    out = capsys.readouterr().out
    assert f"instance {core_instance:016x}, epoch 1) lost" in out and "(HELLO epoch 2)" in out
    assert "--plant-protocol legacy" not in out and "older than plant protocol v1" not in out


def test_a_reset_handshake_is_not_a_relink(capsys) -> None:
    """Spec 12 exit 5 is only for a lost Core: a reset waits without limit even with --no-core-restart-ok, is
    logged as a reset and does not count as a relink. Here Core answers the reset HELLO only after 2x
    T_PLANT_LOST."""
    link = CoreLink(M13, *_PLACEHOLDER, 0, timeouts=FAST, core_restart_ok=False)
    second = None
    try:
        with MockCoreV1(link.command_recv_address) as first:
            link.state_send_addr = first.address
            link.connect()
            tick(link, 0.0)
            port = first.address[1]
        capsys.readouterr()
        link.reset()
        second = MockCoreV1(link.command_recv_address, port=port)
        restart = threading.Timer(2 * FAST.plant_lost_s, second.__enter__)
        restart.start()
        info = link.connect()
        restart.join()
        answers = [tick(link, 0.002 * k) for k in range(3)]
    finally:
        link.close()
        if second is not None:
            second.stop()
    out = capsys.readouterr().out
    assert info.epoch == 2 and answers == [ff_of(2, k) for k in range(3)]
    assert link.counters.relinks == 0 and link.counters.resets == 1
    assert "world reset: HELLO epoch 2" in out and "linked again after the world reset at epoch 2" in out
    assert "did not answer the reset" in out and "relink" not in out and "--plant-protocol legacy" not in out


@pytest.mark.parametrize("hold", [True, False], ids=["pause-holds", "no-hold-mutation"])
def test_a_gui_reset_paused_longer_than_plant_lost_keeps_core_alive(monkeypatch, hold) -> None:
    """GUI reset: world.reset() -> reset(), then the world stays paused until Play. Core answered the last state,
    so it waits for the next; without the PAUSE on the old link (the mutation) its T_PLANT_LOST fires (exit 5)."""
    plant_lost_s = 0.3
    if not hold:
        monkeypatch.setattr(CoreLink, "_send_pause", lambda self, epoch, seq, now: None)
    with linked(plant_lost_s=plant_lost_s) as (link, mock):
        link.connect()
        for k in range(3):
            tick(link, 0.002 * k)
        zeros = np.zeros(DOF)
        link.send_state(0.006, zeros, zeros, zeros)  # post_physics_step; Core answers and waits
        time.sleep(0.05)
        link.reset()
        deadline = time.monotonic() + 3 * plant_lost_s
        while time.monotonic() < deadline:  # paused after the reset: the loop calls pause() every pass
            link.pause()
            time.sleep(0.01)
        if hold:
            link.resume()  # Play: no-op, the pause belongs to the old link
            assert link.connect().epoch == 2
            answers = [tick(link, 0.002 * k) for k in range(3)]
    if hold:
        assert not mock.plant_lost and answers == [ff_of(2, k) for k in range(3)]
        held = [p for p in mock.received.of("pause") if p.epoch == 1]
        assert len(held) >= 3 and {p.seq for p in held} == {1}  # kept alive every T_PAUSE_KEEPALIVE, same seq
        assert not mock.received.of("resume")
    else:
        assert mock.plant_lost


@pytest.mark.parametrize("wait", ["wait_paused", "bare-sleep-mutation"])
def test_a_reset_settle_longer_than_plant_lost_survives_a_lost_pause(monkeypatch, wait) -> None:
    """Headless reset: reset(), then the Core settle (core.reset_settle_s) with no state. The reset's PAUSE is
    lost on the way; wait_paused resends it, so Core stops its T_PLANT_LOST. A bare sleep (the mutation, the
    settle before wave 8) leaves Core counting and it takes the plant for lost."""
    plant_lost_s = 0.3
    real_send_pause = CoreLink._send_pause
    sent: list[tuple[int, int]] = []

    def lose_the_first(self, epoch, seq, now):
        sent.append((epoch, seq))
        if len(sent) == 1:
            self._last_pause_send = now  # gone on the wire, but the plant believes it sent it
            return
        real_send_pause(self, epoch, seq, now)

    monkeypatch.setattr(CoreLink, "_send_pause", lose_the_first)
    with linked(plant_lost_s=plant_lost_s) as (link, mock):
        link.connect()
        for k in range(3):
            tick(link, 0.002 * k)
        zeros = np.zeros(DOF)
        link.send_state(0.006, zeros, zeros, zeros)  # Core answers and waits for the next state
        time.sleep(0.05)
        link.reset()
        if wait == "wait_paused":
            link.wait_paused(3 * plant_lost_s)
            assert link.connect().epoch == 2
            answers = [tick(link, 0.002 * k) for k in range(3)]
        else:
            time.sleep(3 * plant_lost_s)
    if wait == "wait_paused":
        assert not mock.plant_lost and answers == [ff_of(2, k) for k in range(3)]
        held = [(p.epoch, p.seq) for p in mock.received.of("pause")]
        assert len(held) >= 2 and set(held) == {(1, 1)}  # the resends carry the lost PAUSE's link and seq
    else:
        assert mock.plant_lost


def test_wait_paused_before_a_link_sends_nothing_and_still_waits() -> None:
    with linked() as (link, mock):
        started = time.monotonic()
        link.wait_paused(0.15)
        waited = time.monotonic() - started
    assert 0.15 <= waited < 1.0 and not mock.received.of("pause")


def test_wait_paused_on_a_running_link_is_refused_and_changes_nothing() -> None:
    """Outside LINK a pause would need a RESUME the wait never sends; it must not touch the link's pause state."""
    with linked() as (link, mock):
        link.connect()
        tick(link, 0.0)
        assert link.state is LinkState.RUN
        with pytest.raises(RuntimeError, match=r"wait_paused\(\) in state run; call reset\(\) first"):
            link.wait_paused(0.05)
        link.reset()  # a later reset announces the pause with its own seq, as without the refused call
        time.sleep(0.05)
    assert [(p.epoch, p.seq) for p in mock.received.of("pause")] == [(1, 1)]
    assert not mock.received.of("resume")


def test_a_reset_during_a_gui_pause_keeps_the_announced_seq() -> None:
    with linked() as (link, mock):
        link.connect()
        tick(link, 0.0)
        link.pause()
        link.reset()
        time.sleep(0.05)
    assert [(p.epoch, p.seq) for p in mock.received.of("pause")] == [(1, 1), (1, 1)]


# --- stalls, pause, fault -----------------------------------------------------------------------------------------

def _freeze_first_select(monkeypatch, seconds: float) -> list[str]:
    """From now on, the first select() of the link sleeps ``seconds`` first, as a frozen process would."""
    real_select = cl.select.select
    calls: list[str] = []

    def frozen_select(*args):
        calls.append("select")
        if len(calls) == 1:
            time.sleep(seconds)
        return real_select(*args)

    monkeypatch.setattr(cl.select, "select", frozen_select)
    return calls


@pytest.mark.parametrize("cap", [FAST.stall_step_cap_s, 100.0], ids=["guard", "no-guard"])
def test_a_gui_stall_of_the_plant_is_not_taken_for_a_lost_core(monkeypatch, cap) -> None:
    """The answer to state 1 is lost and the plant freezes for 3x T_RELINK before it can resend (renderer,
    debugger). With the stall cap the freeze counts one cap, the plant resends on waking and Core answers the
    duplicate. Without the cap (the mutation) the same freeze is taken for a lost Core and relinks."""
    timeouts = CoreLinkTimeouts(**{**FAST.__dict__, "stall_step_cap_s": cap})
    with linked(timeouts=timeouts, lose_answer_to={1}) as (link, mock):
        link.connect()
        tick(link, 0.0)
        calls = _freeze_first_select(monkeypatch, 3 * FAST.relink_s)
        answers = [tick(link, 0.002 * k) for k in range(1, 6)]
    assert calls
    if cap == FAST.stall_step_cap_s:
        assert link.epoch == 1 and link.counters.relinks == 0 and mock.resets == 1
        assert answers == [ff_of(1, k) for k in range(1, 6)]
    else:
        assert link.epoch == 2 and link.counters.relinks == 1 and mock.resets == 2
        assert answers == [ff_of(2, k) for k in range(5)]


def test_a_stall_between_ticks_is_not_counted_either() -> None:
    with linked() as (link, mock):
        link.connect()
        zeros = np.zeros(DOF)
        link.send_state(0.0, zeros, zeros, zeros)
        time.sleep(3 * FAST.relink_s)  # the plant did not call wait_command for a while
        assert float(link.wait_command()[0]) == ff_of(1, 0)
    assert link.counters.relinks == 0 and mock.resets == 1


def test_pause_is_announced_and_kept_alive_with_the_same_seq() -> None:
    with linked() as (link, mock):
        link.pause()  # not linked yet: nothing to announce
        link.connect()
        tick(link, 0.0)
        zeros = np.zeros(DOF)
        link.send_state(0.002, zeros, zeros, zeros)  # GUI pause right after a state went out
        deadline = time.monotonic() + 0.35
        while time.monotonic() < deadline:
            link.pause()
            time.sleep(0.01)
        link.resume()
        assert float(link.wait_command()[0]) == ff_of(1, 1)
        time.sleep(0.05)
    pauses, resumes = mock.received.of("pause"), mock.received.of("resume")
    assert len(pauses) >= 3 and {p.seq for p in pauses} == {1} and {p.epoch for p in pauses} == {1}
    assert [r.seq for r in resumes] == [2]
    assert link.counters.relinks == 0


def test_fault_resends_state_k_with_the_joint_bits_and_ignores_commands() -> None:
    joint = M13_JOINTS.index("right_arm_5")
    with linked() as (link, mock):
        link.connect()
        tick(link, 0.0)
        zeros = np.zeros(DOF)
        link.send_state(0.002, zeros, zeros, zeros)
        bits = np.zeros(DOF, dtype=np.uint8)
        bits[joint] = pp.STATUS_BOUND
        link.fault(bits)
        for _ in range(10):
            link.hold_fault()
        with pytest.raises(RuntimeError):
            link.wait_command()
        link.reset()
        assert link.state is LinkState.LINK
    marked = [s for s in mock.received.of("state") if s.status[joint] != 0x81]
    assert marked and all(s.status[joint] == 0x83 and s.t == 0.002 for s in marked)
    assert all(b == 0x81 for s in marked for i, b in enumerate(s.status) if i != joint)
    assert mock.faults


def test_timeouts_must_be_positive_seconds() -> None:
    for bad in (0, -1.0, float("nan"), True):
        with pytest.raises(ValueError, match="relink_s"):
            CoreLinkTimeouts(relink_s=bad)
