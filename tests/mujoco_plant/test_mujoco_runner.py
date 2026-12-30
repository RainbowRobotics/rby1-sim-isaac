# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The MuJoCo plant's lockstep runner (P4.03) against the mock Core of the link tests (plant protocol v1, torque).

The mock answers state ``k`` of a link with the torque ``ff_rule(epoch, k, joint)``, so a test knows which torque
each step must apply. The P4.03 offline acceptance is :func:`test_mock_core_torques_reach_qfrc_applied_unchanged`:
the torques of a mock Core sequence arrive in ``qfrc_applied`` bit for bit, step by step.

``test_no_physics_step_without_a_command`` replaces the release's
``tests/test_mujoco_simulation.py::test_paused_udp_loop_polls_shared_sequence_and_resumes`` (P4.10): the
release loop skipped a step while its bridge had no command; the torque link holds physics the same way.
"""
from __future__ import annotations

import contextlib
import os
import signal
import threading
import time

import numpy as np
import pytest
from mock_core_v1 import MockCoreV1, core_identity
from plant_rig import load_control, make_bound, make_plant

from rby1_sim.common import loop_runtime
from rby1_sim.common.core_link import CoreLink, CoreLinkTimeouts
from rby1_sim.common.errors import MismatchError
from rby1_sim.models import registry, torque_plant
from rby1_sim.mujoco.physics import load_plant_model
from rby1_sim.mujoco.runner import MujocoRunner, StopRequested, install_stop_signals
from rby1_sim.vendor.plant_protocol import plant_protocol as pp

A12, M13 = registry.A_1_2, registry.M_1_3
FAST = CoreLinkTimeouts(resend_s=0.01, relink_s=0.3, start_relink_s=0.6, link_hint_first_s=0.1,
                        link_hint_interval_s=0.2, pause_keepalive_s=0.1, plant_lost_s=0.5, stall_step_cap_s=0.05)
STEPS = 200


def torque_table(model, steps: int = STEPS, seed: int = 3) -> np.ndarray:
    """Small torques [N*m], well inside every joint's safety bound."""
    dof = len(registry.model_config(model).cpp_joint_names)
    return np.random.default_rng(seed).uniform(-2.0, 2.0, (steps + 50, dof))


def table_rule(table: np.ndarray):
    return lambda epoch, k, joint: float(table[k % len(table), joint])


@contextlib.contextmanager
def session(model, sdk_root, *, control=None, ff_rule=None, core_robot=None, max_steps=STEPS, observer=None,
            pacer=None, fault_hold_s=60.0, **mock):
    """A plant, its link and runner, and a mock Core linked over ephemeral loopback ports."""
    control = load_control(model) if control is None else control
    plant = make_plant(model, sdk_root, control)
    link = CoreLink(torque_plant.plant_identity(model, control, "mujoco"), "127.0.0.1", 9, 0, timeouts=FAST,
                    configure_friction=torque_plant.friction_model_check(control))
    joints = registry.model_config(model).cpp_joint_names
    major, minor = (int(part) for part in model.version.split("."))
    identity = core_identity(core_robot or model.robot.upper(), (major, minor), joints)
    try:
        with MockCoreV1(link.command_recv_address, identity=identity,
                        ff_rule=ff_rule or table_rule(torque_table(model)), **mock) as core:
            link.state_send_addr = core.address
            yield MujocoRunner(plant, link, make_bound(model, control), pacer=pacer, max_steps=max_steps,
                               step_observer=observer, rate_log=False, fault_hold_s=fault_hold_s), core
    finally:
        link.close()


def states(core) -> list:
    return core.received.of("state")


@pytest.mark.parametrize("model", [A12, M13], ids=str)
def test_mock_core_torques_reach_qfrc_applied_unchanged(mujoco, sdk_root, model) -> None:
    table = torque_table(model)
    applied = []

    def record(plant) -> None:
        dofs = [binding.dof_address for binding in plant.plant_model.bindings]
        applied.append(plant.data.qfrc_applied[dofs].copy())

    with session(model, sdk_root, ff_rule=table_rule(table), observer=record) as (runner, core):
        assert runner.run() == "step_limit"
        report = runner.report("step_limit", model)
    np.testing.assert_array_equal(np.array(applied), table[:STEPS])
    assert (report.steps, report.status, report.epoch, report.relinks) == (STEPS, "ok", 1, 0)
    assert report.simulation_time_s == pytest.approx(STEPS * 0.002)
    received = states(core)
    # Each state reports the torque applied in the step that produced it; state 0 reports none.
    np.testing.assert_array_equal(received[0].torque, 0.0)
    for k in range(1, STEPS):
        np.testing.assert_array_equal(received[k].torque, table[k - 1])
    times = np.array([state.t for state in received[:STEPS]])
    assert times[0] == 0.0 and np.all(np.diff(times) > 0.0)
    np.testing.assert_allclose(np.diff(times), 0.002, rtol=1e-9)
    assert core.duplicates == 0 and not core.faults


def test_the_runner_steps_the_trajectory_of_a_direct_simulation(mujoco, sdk_root) -> None:
    """The link changes nothing: the states Core sees equal a plain simulation of the same torques, bit for bit."""
    table = torque_table(M13)
    with session(M13, sdk_root, ff_rule=table_rule(table)) as (runner, core):
        runner.run()
        final = runner.plant.data.qpos.copy()
    reference = load_plant_model(M13, load_control(M13), root=sdk_root)
    m, d = reference.model, reference.data
    mujoco.mj_forward(m, d)
    dofs = [binding.dof_address for binding in reference.bindings]
    qpos = [binding.qpos_address for binding in reference.bindings]
    received = states(core)
    for k in range(STEPS):
        np.testing.assert_array_equal(received[k].position, d.qpos[qpos])
        mujoco.mj_step1(m, d)
        d.qfrc_applied[dofs] = table[k]
        mujoco.mj_step2(m, d)
    np.testing.assert_array_equal(final, d.qpos)


def test_state_zero_is_the_physics_state_before_any_step(mujoco, sdk_root) -> None:
    with session(A12, sdk_root, max_steps=1) as (runner, core):
        start = runner.plant.position.copy()
        runner.run()
    first = states(core)[0]
    assert first.t == 0.0
    np.testing.assert_array_equal(first.position, start)
    np.testing.assert_array_equal(first.velocity, 0.0)
    np.testing.assert_array_equal(first.current, 0.0)
    assert all(status == pp.STATUS_TORQUE_MARK | pp.STATUS_READY for status in first.status)


def test_no_physics_step_without_a_command(mujoco, sdk_root) -> None:
    """A Core that stops answering holds physics: the plant relinks and offers the unchanged state again."""
    epochs: list[int] = []
    holder: list[MujocoRunner] = []
    with session(A12, sdk_root, max_steps=0, answer_states=5,
                 observer=lambda plant: epochs.append(holder[0].link.epoch)) as (runner, core):
        holder.append(runner)
        thread = threading.Thread(target=runner.run, daemon=True)
        thread.start()
        deadline = time.monotonic() + 5.0
        while runner.link.counters.relinks < 1 and time.monotonic() < deadline:
            time.sleep(0.02)
        runner.request_stop()
        # The stop lands at the next loop pass; the mock answers five states of every new link, so the run ends.
        thread.join(timeout=5.0)
    assert not thread.is_alive()
    assert runner.link.counters.relinks >= 1
    assert epochs.count(1) == 5  # the five answered states stepped; nothing while Core was silent
    received = states(core)
    # The state the silent Core left unanswered was resent unchanged, then offered again after the relink.
    unanswered = [state for state in received if state.t == pytest.approx(5 * 0.002)]
    assert len(unanswered) >= 2
    for state in unanswered[1:]:
        np.testing.assert_array_equal(state.position, unanswered[0].position)


def _fault_at_step_3(control):
    """A torque rule that breaks right_arm_5's safety bound in command 3, and that joint's index."""
    bound = make_bound(A12, control)
    index = registry.model_config(A12).cpp_joint_names.index("right_arm_5")
    huge = float(bound.bounds[index]) * 1.01

    def rule(epoch, k, joint):
        return huge if (k == 3 and joint == index) else 0.0

    return rule, index


def test_a_torque_beyond_the_safety_bound_faults_without_a_step(mujoco, sdk_root, capsys) -> None:
    control = load_control(A12)
    rule, index = _fault_at_step_3(control)
    with session(A12, sdk_root, control=control, ff_rule=rule, max_steps=0) as (runner, core):
        thread = threading.Thread(target=runner.run, daemon=True)
        thread.start()
        deadline = time.monotonic() + 5.0
        while not core.faults and time.monotonic() < deadline:
            time.sleep(0.02)
        time.sleep(0.1)
        runner.request_stop()
        thread.join(timeout=5.0)
        report = runner.report("stop", A12)
    assert runner.plant.steps == 3  # commands 0-2 applied, command 3 refused
    assert report.status == "fault" and "right_arm_5" in report.fault
    assert core.faults, "Core saw no fault bits"
    bits = states(core)[-1].status[index]
    assert bits & pp.STATUS_BOUND
    assert "FAULT" in capsys.readouterr().out


def test_a_fault_ends_a_step_limited_run_after_the_hold(mujoco, sdk_root) -> None:
    """Physics no longer steps in FAULT, so --steps is never reached: the hold ends the run (exit 5 in main)."""
    control = load_control(A12)
    rule, index = _fault_at_step_3(control)
    with session(A12, sdk_root, control=control, ff_rule=rule, max_steps=STEPS, fault_hold_s=0.3) as (runner, core):
        started = time.monotonic()
        assert runner.run() == "fault"
        held = time.monotonic() - runner._fault_wall
        report = runner.report("fault", A12)
    assert 0.3 <= held < 0.3 + 0.2, held
    assert time.monotonic() - started < 5.0
    assert (report.steps, report.status, report.stop_reason) == (3, "fault", "fault")
    # Core kept receiving the faulted state while the plant held it.
    faulted = [state for state in states(core) if state.status[index] & pp.STATUS_BOUND]
    assert len(faulted) >= 2


def test_device_observers_run_after_the_state_went_out(mujoco, sdk_root) -> None:
    """The window and the gripper bridge must not delay Core's state: they run once it is sent."""
    seen = []
    with session(M13, sdk_root, max_steps=20) as (runner, _core):
        link, send_state = runner.link, runner.link.send_state

        def recorded_send_state(*args) -> None:
            seen.append(("state", runner.plant.steps))
            send_state(*args)

        link.send_state = recorded_send_state
        runner.step_observer = lambda plant: seen.append(("step", plant.steps))
        runner.device_observer = lambda plant: seen.append(("device", plant.steps))
        assert runner.run() == "step_limit"
    assert seen[0] == ("state", 0)  # state 0 of the link, before any step
    assert seen[1:] == [(kind, step) for step in range(1, 21) for kind in ("step", "state", "device")]


def test_the_fault_hold_keeps_the_devices_served_and_can_be_stopped(mujoco, sdk_root) -> None:
    """In FAULT physics no longer steps; the hold observer still runs (window refresh, gripper state) and a closed
    window ends the run before --fault-hold-s, still as a fault (exit 5 in main)."""
    control = load_control(A12)
    rule, _index = _fault_at_step_3(control)
    device_calls, held_steps = [], []
    with session(A12, sdk_root, control=control, ff_rule=rule, max_steps=STEPS, fault_hold_s=30.0) as (runner, _):
        runner.device_observer = lambda plant: device_calls.append(plant.steps)

        def held(plant) -> None:
            held_steps.append(plant.steps)
            if len(held_steps) == 5:
                runner.request_stop()  # what ViewerSync.while_held does when the window was closed

        runner.hold_observer = held
        started = time.monotonic()
        assert runner.run() == "stop"
        report = runner.report("stop", A12)
    assert time.monotonic() - started < 5.0
    assert device_calls == [1, 2, 3] and held_steps == [3] * 5
    assert report.status == "fault"


def test_the_fault_hold_must_be_a_finite_time(mujoco, sdk_root) -> None:
    control = load_control(A12)
    plant = make_plant(A12, sdk_root, control)
    link = CoreLink(torque_plant.plant_identity(A12, control, "mujoco"), "127.0.0.1", 9, 0)
    try:
        for hold in (-1.0, float("nan"), float("inf")):
            with pytest.raises(ValueError, match="fault_hold_s"):
                MujocoRunner(plant, link, make_bound(A12, control), fault_hold_s=hold)
    finally:
        link.close()


def test_a_core_of_another_robot_rejects_the_plant_with_exit_4(mujoco, sdk_root) -> None:
    with session(M13, sdk_root, core_robot="A") as (runner, _core):
        with pytest.raises(MismatchError, match="MODEL: robot model mismatch") as raised:
            runner.run()
    assert raised.value.exit_code == 4


def test_a_core_with_another_friction_model_ends_the_run_with_exit_4(mujoco, sdk_root) -> None:
    with session(M13, sdk_root, friction_model=pp.FrictionModel.TORQUE) as (runner, _core):
        with pytest.raises(MismatchError, match="runs friction model 'torque'"):
            runner.run()


def test_sigterm_ends_the_run_normally(mujoco, sdk_root) -> None:
    sent = []

    def terminate_once(plant) -> None:
        if plant.steps == 10 and not sent:
            sent.append(True)
            os.kill(os.getpid(), signal.SIGTERM)

    previous = install_stop_signals()
    try:
        with session(A12, sdk_root, max_steps=0, observer=terminate_once) as (runner, _core):
            assert runner.run() == "signal"
    finally:
        for signum, handler in previous.items():
            signal.signal(signum, handler)
    assert 10 <= runner.plant.steps <= 11
    assert issubclass(StopRequested, Exception)


def test_realtime_pacing_holds_one_step_per_physics_period(mujoco, sdk_root) -> None:
    steps = 600
    with session(A12, sdk_root, max_steps=steps, pacer=loop_runtime.RealtimePacer(0.002)) as (runner, _core):
        runner.run()
        report = runner.report("step_limit", A12)
    # 1.2 s of simulated time; a shared CI host may lag, never run ahead. The factor is measured over steps - 1
    # periods, so perfect pacing gives 1.0, not steps / (steps - 1) = 1.0017.
    assert report.realtime and report.realtime_factor is not None
    assert 0.7 < report.realtime_factor <= 1.0005, report
    assert report.wall_time_s == pytest.approx((steps - 1) * 0.002, rel=0.3)
    # One full rate window (steps 1-500), paced like the rest.
    assert report.realtime_factor_min is not None
    assert 0.7 < report.realtime_factor_min <= 1.0005, report


def test_the_runner_refuses_a_link_for_other_joints(mujoco, sdk_root) -> None:
    control = load_control(A12)
    plant = make_plant(A12, sdk_root, control)
    link = CoreLink(torque_plant.plant_identity(M13, load_control(M13), "mujoco"), "127.0.0.1", 9, 0)
    try:
        with pytest.raises(ValueError, match="same joints"):
            MujocoRunner(plant, link, make_bound(A12, control))
    finally:
        link.close()
