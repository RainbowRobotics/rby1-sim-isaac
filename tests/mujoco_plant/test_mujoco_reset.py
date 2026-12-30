# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""World reset of the MuJoCo plant (P3.10 for MuJoCo) and its test-only FAULT trigger, against the mock Core.

The Core half of a reset (rby1_sim.core.reset.CoreResetter) is replaced by a scripted :class:`FakeCoreReset`, so
nothing here talks gRPC; its own tests are tests/reset. What is checked here is the plant's side: physics keeps
stepping while Core resets, then the world goes back to its start and the link to LINK with epoch + 1, and a FAULT
ends there. The command-line tests run the plant as a process with the debug FAULT trigger; their Core reset finds
no Core it owns (the mock has no gRPC), so the world resets with a warning, as it would beside a foreign Core.
"""
from __future__ import annotations

import contextlib
import json
import signal
import subprocess
import threading
import time
from pathlib import Path

import numpy as np
import pytest
from mock_core_v1 import MockCoreV1, core_identity
from plant_rig import core_install, load_control, make_bound
from test_mujoco_runner import _fault_at_step_3, session, states
from test_mujoco_runner_cli import COMMAND, free_udp_port

from rby1_sim.common.reset_marker import ResetMarker
from rby1_sim.core.reset import CoreResetReport, ResetOutcome
from rby1_sim.models import registry
from rby1_sim.mujoco.reset import (
    DEBUG_FAULT_JOINT,
    DebugFaultMarker,
    DebugFaultTrigger,
    MujocoResetMarker,
    WorldReset,
    build_core_resetter,
)
from rby1_sim.vendor.plant_protocol import plant_protocol as pp

A12, M13 = registry.A_1_2, registry.M_1_3
# A port of this stream's harness block where nothing listens: the plant's Core reset must never reach a real Core.
UNUSED_GRPC = "127.0.0.1:50666"


class FakeCoreReset:
    """A BackgroundCoreReset stand-in: done after ``polls`` polls, with ``outcome``; records an abandon and when it
    reported the end (``done_at``, monotonic)."""

    def __init__(self, polls: int = 3, outcome: ResetOutcome = ResetOutcome.RESET):
        self.polls_left = polls
        self.outcome = outcome
        self.abandoned = False
        self.started = 0
        self.done_at: float | None = None

    def start(self, _resetter) -> FakeCoreReset:
        self.started += 1
        return self

    def poll(self) -> CoreResetReport | None:
        if self.polls_left > 0:
            self.polls_left -= 1
            return None
        self.done_at = time.monotonic()
        return CoreResetReport(self.outcome, f"fake Core reset: {self.outcome.value}")

    def abandon(self) -> None:
        self.abandoned = True


def quiet_marker(path: Path, cls: type[ResetMarker] = MujocoResetMarker) -> ResetMarker:
    marker = cls(path, poll_hz=1e9, log=lambda _line: None)
    marker.prepare()
    return marker


def world_reset(tmp_path: Path, fake: FakeCoreReset | None, settle_s: float = 0.0) -> WorldReset:
    """No settle unless asked: the runner tests that do not check it should not wait for it."""
    resetter = build_core_resetter(A12, UNUSED_GRPC, client_factory=_no_client) if fake is not None else None
    return WorldReset(quiet_marker(tmp_path / "reset"), resetter, settle_s=settle_s,
                      start_core_reset=fake.start if fake is not None else _never_started, log=lambda _line: None)


def _no_client(_address):
    raise AssertionError("the fake Core reset never builds a client")


def _never_started(_resetter):
    raise AssertionError("no Core reset without a resetter")


def run_in_thread(runner) -> tuple[threading.Thread, list]:
    result: list = []
    thread = threading.Thread(target=lambda: result.append(runner.run()), daemon=True)
    thread.start()
    return thread, result


def states_of_epoch(core, epoch: int) -> list:
    """The states the mock received on the link of ``epoch`` (after that epoch's HELLO)."""
    current, found = None, []
    for kind, value in core.received.events:
        if kind == "hello":
            current = value.epoch
        elif kind == "state" and current == epoch:
            found.append(value)
    return found


def wait_for(condition, timeout: float = 5.0) -> None:
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.005)


# --- WorldReset ---------------------------------------------------------------------------------------------------

def test_the_marker_starts_one_core_reset_and_its_end_lets_the_world_reset(tmp_path) -> None:
    fake = FakeCoreReset(polls=2)
    reset = world_reset(tmp_path, fake)
    assert reset.poll() is None and fake.started == 0  # no marker
    (tmp_path / "reset").touch()
    assert reset.poll() is None and reset.pending and fake.started == 1
    assert reset.poll() is None and reset.poll() is None
    ready = reset.poll()
    assert ready is not None and not ready.warning and "fake Core reset" in ready.detail
    assert not reset.pending and not (tmp_path / "reset").exists()


def test_a_core_reset_that_is_not_clean_is_a_warning(tmp_path) -> None:
    fake = FakeCoreReset(polls=0, outcome=ResetOutcome.NOT_OWNED)
    reset = world_reset(tmp_path, fake)
    (tmp_path / "reset").touch()
    reset.poll()
    ready = reset.poll()
    assert ready is not None and ready.warning


def test_without_rby1_sdk_the_world_resets_at_once_with_a_warning(tmp_path) -> None:
    reset = world_reset(tmp_path, None)
    (tmp_path / "reset").touch()
    ready = reset.poll()
    assert ready is not None and ready.warning and "rby1_sdk is not importable" in ready.detail


@pytest.mark.parametrize(("outcome", "settle"), [
    (ResetOutcome.RESET, 0.25), (ResetOutcome.RESET_WITH_FAULT, 0.25),  # Core took the power-off
    (ResetOutcome.NOT_OWNED, 0.0), (ResetOutcome.UNREACHABLE, 0.0), (ResetOutcome.FAILED, 0.0),
    (ResetOutcome.TIMED_OUT, 0.0),
])
def test_the_settle_follows_a_power_off_only(tmp_path, outcome, settle) -> None:
    """As the Isaac plant's settle_core_reset: core.reset_settle_s only when Core took the power-off."""
    reset = world_reset(tmp_path, FakeCoreReset(polls=0, outcome=outcome), settle_s=0.25)
    (tmp_path / "reset").touch()
    reset.poll()
    ready = reset.poll()
    assert ready is not None and ready.settle_s == settle


def test_the_default_settle_is_the_profile_s_and_a_reset_without_rby1_sdk_has_none(tmp_path) -> None:
    from rby1_sim.config.schema import KEY_BY_NAME

    marker = quiet_marker(tmp_path / "reset")
    assert WorldReset(marker, None).settle_s == KEY_BY_NAME["core.reset_settle_s"].default == 0.5
    (tmp_path / "reset").touch()
    ready = WorldReset(marker, None, settle_s=0.5).poll()
    assert ready is not None and ready.settle_s == 0.0  # no power-off went out


@pytest.mark.parametrize("settle", [-0.1, float("nan"), float("inf")])
def test_a_settle_that_is_not_a_time_is_refused(tmp_path, settle) -> None:
    with pytest.raises(ValueError, match="settle_s"):
        WorldReset(quiet_marker(tmp_path / "reset"), None, settle_s=settle)


def test_a_refused_core_names_the_plant_s_own_waiver(tmp_path) -> None:
    """The MuJoCo plant reads no profile: the refusal names its flag, not core.allow_shared_host in a profile."""

    class Foreign:
        def why_not_local(self, _address):
            return "its socket is not in this network namespace"

    resetter = build_core_resetter(M13, UNUSED_GRPC, client_factory=_no_client)
    resetter._probe = Foreign()
    report = resetter.reset()
    assert report.outcome is ResetOutcome.NOT_OWNED
    assert "--core-allow-shared-host" in report.detail and "in a profile" not in report.detail


def test_close_abandons_a_pending_core_reset(tmp_path) -> None:
    fake = FakeCoreReset(polls=100)
    reset = world_reset(tmp_path, fake)
    (tmp_path / "reset").touch()
    reset.poll()
    reset.close()
    assert fake.abandoned and not reset.pending


def test_the_core_reset_expects_the_plant_s_robot() -> None:
    resetter = build_core_resetter(M13, UNUSED_GRPC, client_factory=_no_client)
    assert (resetter.expected.model, resetter.expected.version, resetter.expected.dof) == ("m", "1.3", 26)
    assert str(resetter.address) == UNUSED_GRPC


# --- the runner -----------------------------------------------------------------------------------------------------

def test_a_reset_steps_during_the_core_reset_then_restarts_the_world_at_epoch_2(mujoco, sdk_root, tmp_path,
                                                                                 capsys) -> None:
    fake = FakeCoreReset(polls=5)
    with session(A12, sdk_root, max_steps=0) as (runner, core):
        start = runner.plant.position.copy()
        runner.world_reset = world_reset(tmp_path, fake)
        reset_calls = []
        runner.reset_observer = lambda plant: reset_calls.append(plant.steps)
        thread, result = run_in_thread(runner)
        wait_for(lambda: runner.steps >= 50)
        moved = runner.plant.position.copy()
        (tmp_path / "reset").touch()
        wait_for(lambda: runner.resets == 1)
        steps_at_reset = runner.steps
        wait_for(lambda: runner.steps >= steps_at_reset + 20)
        runner.request_stop()
        thread.join(timeout=5.0)
        report = runner.report(result[0], A12)
    assert not np.array_equal(moved, start)  # the random torques moved the robot before the reset
    assert steps_at_reset >= 50 + 5  # physics stepped while the (fake) Core reset ran
    assert reset_calls == [0]  # after the world reset, before any step of the new link
    assert (report.status, report.resets, report.faults, report.epoch) == ("ok", 1, 0, 2)
    assert report.steps == runner.steps > runner.plant.steps  # the run's count spans the reset
    # The first state of epoch 2 is the start pose again, at time 0 and with no torque.
    first = states_of_epoch(core, 2)[0]
    np.testing.assert_array_equal(first.position, start)
    assert first.t == 0.0 and not np.any(first.torque)
    assert "Reset; physics resumes with the next command from Core (epoch 2)" in capsys.readouterr().out


def test_after_a_power_off_the_reset_pauses_settles_then_relinks(mujoco, sdk_root, tmp_path, capsys) -> None:
    """The Isaac plant's order (advance_reset): PAUSE on the old link, the settle, then the world and epoch + 1.
    The relink and the settle are no rate window's: the next window starts once the new link is up."""
    settle = 0.3
    fake = FakeCoreReset(polls=2)
    with session(A12, sdk_root, max_steps=0) as (runner, core):
        runner.world_reset = world_reset(tmp_path, fake, settle_s=settle)
        world_reset_at: list[float] = []
        runner.reset_observer = lambda _plant: world_reset_at.append(time.monotonic())
        connect = runner.link.connect
        linked_at: list[float] = []

        def connect_and_note() -> None:
            connect()
            linked_at.append(time.monotonic())

        runner.link.connect = connect_and_note
        window_after_reset: list[float] = []

        def note_window(_plant) -> None:
            if runner.resets == 1 and not window_after_reset:
                window_after_reset.append(runner._rate_window_wall)

        runner.step_observer = note_window
        thread, result = run_in_thread(runner)
        wait_for(lambda: runner.steps >= 20)
        (tmp_path / "reset").touch()
        wait_for(lambda: bool(window_after_reset))
        runner.request_stop()
        thread.join(timeout=5.0)
    assert world_reset_at[0] - fake.done_at >= settle  # the settle came between the Core half and the world
    # PAUSE on epoch 1 before the first HELLO of epoch 2 (HELLOs may repeat until the ACK).
    link_events = [(kind, getattr(value, "epoch", None)) for kind, value in core.received.events
                   if kind in ("pause", "hello")]
    first_epoch_2 = link_events.index(("hello", 2))
    assert "pause" in [kind for kind, _ in link_events[:first_epoch_2]]
    assert ("hello", 1) in link_events[:first_epoch_2]
    assert window_after_reset[0] >= linked_at[-1]  # the window restarted after the new link's ACK
    assert f"Waiting {settle:.3f}s for the Core reset to settle." in capsys.readouterr().out


def test_a_reset_ends_a_fault_and_the_run_goes_on(mujoco, sdk_root, tmp_path, capsys) -> None:
    control = load_control(A12)
    fault_rule, index = _fault_at_step_3(control)

    def rule(epoch, k, joint):
        return fault_rule(epoch, k, joint) if epoch == 1 else 0.0  # only the first link faults

    fake = FakeCoreReset(polls=2)
    with session(A12, sdk_root, control=control, ff_rule=rule, max_steps=40, fault_hold_s=None) as (runner, core):
        runner.world_reset = world_reset(tmp_path, fake)
        thread, result = run_in_thread(runner)
        wait_for(lambda: runner.fault is not None)
        time.sleep(0.2)  # well past any hold a default run used to have: the FAULT holds until the reset
        assert thread.is_alive() and runner.steps == 3
        (tmp_path / "reset").touch()
        thread.join(timeout=5.0)
        report = runner.report(result[0], A12)
    assert result == ["step_limit"]
    assert (report.status, report.fault, report.resets, report.faults, report.epoch) == ("ok", None, 1, 1, 2)
    assert report.steps == 40
    assert any(state.status[index] & pp.STATUS_BOUND for state in states_of_epoch(core, 1))
    assert not any(state.status[index] & pp.STATUS_BOUND for state in states_of_epoch(core, 2))
    out = capsys.readouterr().out
    assert "physics holds until a reset (rby1-sim reset)" in out and "the reset ends the FAULT" in out


def test_a_stop_during_the_core_reset_is_no_failure_and_sends_core_nothing_more(mujoco, sdk_root, tmp_path) -> None:
    """Release ``test_reset_future_cancellation_during_stop_is_not_a_simulator_failure`` (P4.10): a stop while the
    Core reset runs ends the run normally and abandons the reset."""
    fake = FakeCoreReset(polls=10**9)
    with session(A12, sdk_root, max_steps=0) as (runner, _core):
        runner.world_reset = reset = world_reset(tmp_path, fake)
        thread, result = run_in_thread(runner)
        wait_for(lambda: runner.steps >= 10)
        (tmp_path / "reset").touch()
        wait_for(lambda: reset.pending)
        runner.request_stop()
        thread.join(timeout=5.0)
        reset.close()  # what the plant's ExitStack does on the way out
        report = runner.report(result[0], A12)
    assert result == ["stop"] and report.status == "ok" and report.resets == 0
    assert fake.abandoned


def test_by_default_a_fault_holds_until_a_stop_and_the_run_ends_as_a_fault(mujoco, sdk_root) -> None:
    control = load_control(A12)
    rule, _index = _fault_at_step_3(control)
    with session(A12, sdk_root, control=control, ff_rule=rule, max_steps=40, fault_hold_s=None) as (runner, _):
        thread, result = run_in_thread(runner)
        wait_for(lambda: runner.fault is not None)
        time.sleep(0.3)
        assert thread.is_alive()
        runner.request_stop()
        thread.join(timeout=5.0)
        report = runner.report(result[0], A12)
    assert result == ["stop"] and (report.status, report.faults, report.steps) == ("fault", 1, 3)


def test_the_debug_trigger_faults_its_joint_through_the_bound_check(mujoco, sdk_root, tmp_path, capsys) -> None:
    control = load_control(A12)
    bound = make_bound(A12, control)
    trigger = DebugFaultTrigger(quiet_marker(tmp_path / "debug-fault", DebugFaultMarker), bound)
    index = bound.joint_names.index(DEBUG_FAULT_JOINT)
    with session(A12, sdk_root, control=control, max_steps=0) as (runner, core):
        runner.command_filter = trigger
        thread, result = run_in_thread(runner)
        wait_for(lambda: runner.steps >= 20)
        assert runner.fault is None  # no marker, no change
        (tmp_path / "debug-fault").touch()
        wait_for(lambda: runner.fault is not None)
        runner.request_stop()
        thread.join(timeout=5.0)
    assert runner.fault.startswith(f"{DEBUG_FAULT_JOINT} {2.0 * float(bound.bounds[index])!r} N*m")
    assert states(core)[-1].status[index] & pp.STATUS_BOUND
    assert "TEST ONLY: debug FAULT trigger" in capsys.readouterr().err


def test_the_debug_trigger_needs_its_joint(mujoco, sdk_root, tmp_path) -> None:
    from rby1_sim.models.torque_plant import SafetyBound

    bound = SafetyBound(("torso_0",), np.array([1.0]))
    with pytest.raises(ValueError, match="right_arm_6"):
        DebugFaultTrigger(quiet_marker(tmp_path / "f", DebugFaultMarker), bound)


# --- the command line ------------------------------------------------------------------------------------------------

@contextlib.contextmanager
def plant_process(tmp_path: Path, sdk_root: Path, *extra: str, rule=None):
    """The plant as a process with both markers in ``tmp_path``, linked to a mock Core; yields (process, core)."""
    core_dir = core_install(tmp_path, sdk_root, M13)
    cmd_port = free_udp_port()
    joints = registry.model_config(M13).cpp_joint_names
    with MockCoreV1(("127.0.0.1", cmd_port), identity=core_identity("M", (1, 3), joints),
                    ff_rule=rule or (lambda epoch, k, joint: 0.0)) as core:
        process = subprocess.Popen(
            [*COMMAND, "--model", "m_1.3", "--core-dir", str(core_dir), "--state-port", str(core.address[1]),
             "--cmd-port", str(cmd_port), "--reset-marker", str(tmp_path / "reset"),
             "--debug-fault-marker", str(tmp_path / "debug-fault"), "--core-grpc-address", UNUSED_GRPC,
             "--output", str(tmp_path / "result.json"), *extra],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            yield process, core
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()


def _wait_until(process, condition, what: str, timeout: float = 30.0) -> None:
    deadline = time.monotonic() + timeout
    while not condition():
        assert process.poll() is None, f"the plant ended while waiting for {what}: {process.stderr.read()}"
        assert time.monotonic() < deadline, f"timed out waiting for {what}"
        time.sleep(0.05)


def test_the_process_holds_a_triggered_fault_until_a_reset_then_runs_on(mujoco, sdk_root, tmp_path) -> None:
    with plant_process(tmp_path, sdk_root) as (process, core):
        _wait_until(process, lambda: core.ticks >= 50, "50 ticks")
        (tmp_path / "debug-fault").touch()
        _wait_until(process, lambda: core.faults, "the fault bits")
        time.sleep(0.5)
        held_ticks = core.ticks
        time.sleep(0.3)
        assert core.ticks == held_ticks  # no step, no new state in FAULT
        (tmp_path / "reset").touch()
        _wait_until(process, lambda: core.link is not None and core.link[1] == 2 and core.ticks > held_ticks + 20,
                    "steps of epoch 2")
        process.send_signal(signal.SIGTERM)
        out, err = process.communicate(timeout=10.0)
    assert process.returncode == 0, err
    result = json.loads((tmp_path / "result.json").read_text())
    assert (result["status"], result["resets"], result["faults"], result["epoch"]) == ("ok", 1, 1, 2)
    assert "TEST ONLY: FAULT trigger armed" in out and "FAULT: rby1 core commanded" in out
    # The mock has no gRPC: the Core reset finds no Core it owns, says so, and the world still resets.
    assert "[MuJoCo plant] WARNING: " in err and "the reset ends the FAULT" in out


def test_a_triggered_fault_not_reset_within_the_hold_exits_5(mujoco, sdk_root, tmp_path) -> None:
    with plant_process(tmp_path, sdk_root, "--fault-hold-s", "0.3") as (process, core):
        _wait_until(process, lambda: core.ticks >= 20, "20 ticks")
        (tmp_path / "debug-fault").touch()
        out, err = process.communicate(timeout=20.0)
    assert process.returncode == 5, err
    result = json.loads((tmp_path / "result.json").read_text())
    assert (result["status"], result["stop_reason"], result["faults"]) == ("fault", "fault", 1)
    assert DEBUG_FAULT_JOINT in result["fault"] and "ended in FAULT" in err


def test_a_default_run_has_no_fault_trigger(mujoco, sdk_root, tmp_path) -> None:
    from rby1_sim.mujoco import runner

    args = runner.build_parser().parse_args([])
    assert args.debug_fault_marker is None and args.fault_hold_s is None
    assert "--debug-fault-marker" not in runner.build_parser().format_help()
