# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The SIL scenario catalog (P4.07) as data: real joint names, safe offsets, the control overrides of each run."""
from __future__ import annotations

import json
import math

import pytest
from sil import scenarios

from rby1_sim.models import registry

MODELS = [registry.parse_model(name) for name in ("m_1.3", "m_1.2", "a_1.2")]


@pytest.mark.parametrize("model", MODELS, ids=str)
def test_every_scenario_names_joints_the_robot_has(model):
    names = registry.model_config(model).cpp_joint_names
    catalog = scenarios.DEFAULT_CATALOG
    for pose in (catalog.base_pose, *(hold.pose for hold in catalog.holds)):
        assert len(pose.vector(names)) == len(names)
    stepped = {case.joint for case in (*catalog.steps, *catalog.chirps)}
    stepped |= {joint for case in catalog.impedance for joint in (*case.offsets, *case.stiffness)}
    assert stepped <= set(names)


def test_the_steps_are_the_plan_rows_one_joint_per_servo_group():
    assert [step.joint for step in scenarios.STEPS] == ["torso_1", "torso_4", "right_arm_1", "right_arm_3",
                                                        "right_arm_5", "right_arm_6", "head_0"]


def test_a_pose_with_an_unknown_joint_is_refused():
    with pytest.raises(KeyError, match="right_arm_9"):
        scenarios.Pose("bad", {"right_arm_9": 1.0}).vector(["right_arm_0"])


def test_a_pose_is_in_degrees_and_leaves_other_joints_at_zero():
    vector = scenarios.Pose("p", {"torso_1": 90.0}).vector(["torso_0", "torso_1"])
    assert vector == [0.0, pytest.approx(math.pi / 2)]


def test_the_chirp_stays_within_its_amplitude_and_starts_and_ends_at_rest():
    chirp = scenarios.Chirp("right_arm_3")
    samples = [chirp.target(index / 1000.0) for index in range(int(chirp.duration_s * 1000) + 1)]
    assert max(abs(value) for value in samples) <= chirp.amplitude_rad
    assert samples[0] == 0.0 and abs(samples[-1]) < 1e-12
    assert chirp.target(-1.0) == chirp.target(chirp.duration_s + 1.0) == 0.0
    # Chirp rows above 3 Hz are advisory (DEC-78): the CI chirp stays below.
    assert chirp.end_hz < 3.0


def test_the_gravity_run_removes_body_and_head_friction_only():
    names = registry.model_config(MODELS[0]).cpp_joint_names
    patch = json.loads(scenarios.control_override(scenarios.GRAVITY_RUN, names))
    assert patch["observation"] == {"current": "ideal"}
    frictionless = set(patch["joints"])
    assert {"torso_1", "right_arm_6", "left_arm_0", "head_1"} <= frictionless
    assert not any(name.startswith("wheel") for name in frictionless)
    assert all(joint["physics"] == {"static_friction": 0.0, "dynamic_friction": 0.0, "viscous_friction": 0.0}
               for joint in patch["joints"].values())


def test_the_trajectory_run_and_a_core_only_override_keep_the_friction():
    names = registry.model_config(MODELS[0]).cpp_joint_names
    for patch in (scenarios.control_override(scenarios.TRAJECTORY_RUN, names),
                  scenarios.control_override(scenarios.GRAVITY_RUN, names, plant_side=False)):
        assert json.loads(patch) == {"observation": {"current": "ideal"}}


def test_scenario_names_are_unique_per_run():
    catalog = scenarios.DEFAULT_CATALOG
    for run in scenarios.RUNS:
        names = catalog.scenario_names(run)
        assert names and len(names) == len(set(names))
