# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""G1-G8 against a fake session: what each scenario asks of Core, and the shape of its real-time schedules."""
from __future__ import annotations

from math import radians

import catalog
import numpy as np
import pytest
import run_scenario
from schedule import DEFAULT_MAX_TARGET_STEP, TORSO_MAX_TARGET_STEP, Timeline, ticks_for

JOINTS = {
    "a": ("right_wheel", "left_wheel"),
    "m": ("wheel_fr", "wheel_fl", "wheel_rr", "wheel_rl"),
}
BODY = (*(f"torso_{i}" for i in range(6)), *(f"right_arm_{i}" for i in range(7)),
        *(f"left_arm_{i}" for i in range(7)), "head_0", "head_1")


def joint_names(model: str) -> tuple[str, ...]:
    return (*JOINTS["a" if model == "a" else "m"], *BODY)


class FakeSession:
    def __init__(self, model: str):
        self.model = model
        self.joint_names = joint_names(model)
        self.calls: list[tuple] = []
        self.schedules = []

    def event(self, name, **detail):
        pass

    def bring_up(self):
        self.calls.append(("bring_up",))

    def sleep(self, seconds):
        self.calls.append(("sleep", seconds))

    def move_joints(self, posture, minimum_time):
        self.calls.append(("move_joints", dict(posture), minimum_time))

    def position(self):
        return np.zeros(len(self.joint_names))

    def gravity_torque(self, position):
        return np.arange(len(self.joint_names), dtype=float)

    def real_time(self, schedule):
        self.calls.append(("real_time", schedule.ticks))
        self.schedules.append(schedule)

    def impedance_steps(self, group, steps, stiffness, torque_limit, rate_hz):
        self.calls.append(("impedance_steps", group, [(s, dict(o)) for s, o in steps], rate_hz))

    def se2_velocity(self, linear, angular, seconds):
        self.calls.append(("se2_velocity", tuple(linear), angular, seconds))

    def power_cycle(self, off_seconds):
        self.calls.append(("power_cycle", off_seconds))

    def start_move_joints(self, posture, minimum_time):
        self.calls.append(("start_move_joints", dict(posture), minimum_time))

    def reset_plant(self, timeout):
        self.calls.append(("reset_plant", timeout))

    def expect_core_reset(self):
        self.calls.append(("expect_core_reset",))

    def hold_still(self, seconds, tolerance):
        self.calls.append(("hold_still", seconds, tolerance))


def run(name: str, model: str) -> FakeSession:
    session = FakeSession(model)
    catalog.get(name).run(session)
    return session


@pytest.mark.parametrize("name", list(catalog.SCENARIOS))
@pytest.mark.parametrize("model", catalog.MODELS)
def test_every_scenario_starts_with_bring_up_and_respects_limits(name, model):
    scenario = catalog.get(name)
    if model not in scenario.models:
        pytest.skip("not defined for this model")
    session = run(name, model)
    assert session.calls[0] == ("bring_up",)
    for schedule in session.schedules:
        body = ~schedule.velocity_mode
        steps = np.abs(np.diff(np.vstack([np.zeros(len(body)), schedule.offset]), axis=0))[:, body]
        limits = Timeline(schedule.joint_names).max_target_steps()[body]
        assert np.all(steps <= limits + 1e-15)
        assert np.all(schedule.feedback_gain <= 10)
        assert np.all(schedule.offset[:, schedule.velocity_mode] == 0.0)  # wheels stand still
        assert np.all(schedule.offset[-1, body] == 0.0)  # every loop ends at the posture it started from


def test_wheels_are_velocity_mode_on_both_bases():
    for model, count in (("a", 2), ("m", 4)):
        assert Timeline(joint_names(model)).velocity_mode.sum() == count


def test_g2_moves_the_listed_joints_and_their_mirrors():
    schedule = run("G2", "m_v1.3").schedules[0]
    moved = {name for name, column in zip(schedule.joint_names, schedule.offset.T) if np.any(column != 0.0)}
    assert moved == {"torso_1", "torso_4", "head_0", "right_arm_1", "right_arm_3", "right_arm_5", "right_arm_6",
                     "left_arm_1", "left_arm_3", "left_arm_5", "left_arm_6"}
    i_r1, i_l1 = schedule.joint_names.index("right_arm_1"), schedule.joint_names.index("left_arm_1")
    assert schedule.offset[:, i_r1].max() == pytest.approx(radians(1.0))
    assert schedule.offset[:, i_l1].min() == pytest.approx(radians(-1.0))  # shoulder roll mirrored
    assert np.all(schedule.feedback_gain == 10)


def test_g2_and_g3_start_from_the_ready_posture():
    for name in ("G2", "G3", "G4"):
        calls = run(name, "a").calls
        assert calls[1] == ("move_joints", catalog.READY_POSTURE, catalog.READY_SECONDS)


def test_g3_steps_right_arm_3_and_right_arm_6_in_impedance():
    (_, group, steps, rate) = run("G3", "a").calls[2]
    assert group == "right_arm" and rate == 50.0
    assert [s[0] for s in steps] == [1.0, 2.0, 2.0]
    assert steps[1][1] == {"right_arm_3": radians(2.0), "right_arm_6": radians(0.25)}
    assert catalog.G3_STIFFNESS["right_arm_3"] == 500.0 and catalog.G3_STIFFNESS["right_arm_6"] == 1000.0


def test_g4_blends_gravity_feedforward_with_fractional_gains():
    session = run("G4", "a")
    schedule = session.schedules[0]
    arm = session.joint_names.index("right_arm_2")
    torso = session.joint_names.index("torso_1")
    gravity = float(arm)  # FakeSession.gravity_torque returns the joint index
    gains = schedule.feedback_gain[:, arm]
    assert set(gains.tolist()) == {3, 5, 7, 10}
    expected = (1.0 - gains / 10.0) * gravity
    np.testing.assert_array_equal(schedule.feedforward[:, arm], expected)
    assert np.all(schedule.feedback_gain[:, torso] == 10) and np.all(schedule.feedforward[:, torso] == 0.0)


def test_g5_sideways_only_on_the_mecanum_base():
    a = [c for c in run("G5", "a").calls if c[0] == "se2_velocity"]
    m = [c for c in run("G5", "m").calls if c[0] == "se2_velocity"]
    assert len(a) == 2 and len(m) == 3
    assert m[2][1] == (0.0, 0.2)


def test_g6_power_cycles_and_g7_needs_the_gripper_helper():
    assert ("power_cycle", 2.0) in run("G6", "m").calls
    g7 = catalog.get("G7")
    assert g7.models == ("a",) and g7.gripper and g7.helper == "gripper_cycle.py"


def test_g8_resets_mid_move_then_brings_up_and_holds():
    calls = run("G8", "a").calls
    assert calls == [
        ("bring_up",),
        ("move_joints", catalog.READY_POSTURE, catalog.READY_SECONDS),
        ("start_move_joints", catalog.G8_MOVE_POSTURE, catalog.G8_MOVE_SECONDS),
        ("sleep", 0.5),  # still moving when the reset lands
        ("reset_plant", catalog.G8_RESET_TIMEOUT),
        ("expect_core_reset",),
        ("sleep", 1.0),
        ("bring_up",),
        ("hold_still", catalog.G8_HOLD_SECONDS, catalog.G8_HOLD_TOLERANCE),
    ]
    assert catalog.get("G8").needs_reset_trigger
    assert not any(s.needs_reset_trigger for name, s in catalog.SCENARIOS.items() if name != "G8")


def test_runner_refuses_g8_without_a_container(capsys):
    assert run_scenario.main(["G8", "--address", "127.0.0.1:50651", "--model", "a"]) == 2
    assert "--container" in capsys.readouterr().err


def test_scenario_digest_changes_with_its_definition(tmp_path):
    scenario = catalog.get("G1")
    for name in (*scenario.files, "gripper_cycle.py"):
        (tmp_path / name).write_text(name)
    before = scenario.sha256(tmp_path)
    (tmp_path / "catalog.py").write_text("changed")
    assert scenario.sha256(tmp_path) != before
    assert catalog.get("G2").sha256(tmp_path) != scenario.sha256(tmp_path)  # the name is part of it


def test_timeline_rate_limits_steps_per_joint_group():
    names = joint_names("a")
    schedule = Timeline(names).set(offsets={"torso_1": 0.01, "right_arm_3": 0.01}).hold(0.2).build()
    torso = schedule.offset[:, names.index("torso_1")]
    arm = schedule.offset[:, names.index("right_arm_3")]
    assert torso[0] == TORSO_MAX_TARGET_STEP and arm[0] == DEFAULT_MAX_TARGET_STEP
    assert arm[2] == 0.01 and torso[-1] == pytest.approx(0.01)
    assert schedule.ticks == ticks_for(0.2)


def test_timeline_refuses_wheel_offsets_and_bad_gains():
    timeline = Timeline(joint_names("a"))
    with pytest.raises(ValueError):
        timeline.set(offsets={"right_wheel": 0.1})
    with pytest.raises(ValueError):
        timeline.set(feedback_gain={"torso_1": 11})
    with pytest.raises(KeyError):
        timeline.set(offsets={"not_a_joint": 0.1})


def test_targets_add_the_start_posture_to_body_joints_only():
    names = joint_names("a")
    schedule = Timeline(names).set(offsets={"head_0": 0.001}).hold(0.01).build()
    start = np.full(len(names), 0.5)
    targets = schedule.targets(start)
    assert np.all(targets[:, :2] == 0.0)  # wheel velocity targets
    assert targets[-1, names.index("head_0")] == 0.501


@pytest.mark.parametrize("address", ["127.0.0.1:50651", "localhost:50669"])
def test_runner_accepts_harness_ports(address):
    run_scenario.check_address(address)


@pytest.mark.parametrize("address", ["127.0.0.1:50051", "127.0.0.1:50670", "example.invalid:50651", "50651"])
def test_runner_refuses_anything_else(address):
    with pytest.raises(ValueError):
        run_scenario.check_address(address)
