# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The MuJoCo torque plant (P4.03) on the real MJCF, without Core: what one step does with Core's torque.

Ported from the release's MuJoCo tests (P4.10, S0.06). The release plant ran its own servo, so its step and
friction tests are rewritten as pass-through tests; each test names its origin:

- ``tests/test_mujoco_simulation.py``: joint reads in Core order, torques at the named joints, the step and the
  reset, friction, the motor transmission (``*_simulation``);
- ``tests/test_mujoco_scene.py``: the mobile Model A without the SDK hands, joint physics on the joints and not on
  the free base, the Model M binding order (``*_scene``).
"""
from __future__ import annotations

import tracemalloc

import numpy as np
import pytest
from plant_rig import MODELS, load_control, make_plant, urdf_limits

from rby1_sim.common.errors import ConfigError, MismatchError
from rby1_sim.models import registry, torque_plant
from rby1_sim.mujoco.physics import load_plant_model
from rby1_sim.mujoco.plant import mujoco_safety_bound, safety_bound_velocity_limits

A12, M12, M13 = registry.A_1_2, registry.M_1_2, registry.M_1_3


def _core_index(model, name: str) -> int:
    return registry.model_config(model).cpp_joint_names.index(name)


# --- ported from the release (test_mujoco_simulation.py) ------------------------------------------------------------


def test_reset_and_joint_reads_use_core_order_without_free_base_coordinates(mujoco, sdk_root) -> None:
    """Release ``test_reset_and_joint_reads_use_sdk_order_without_free_base_coordinates``."""
    plant = make_plant(A12, sdk_root)
    free_base = plant.data.joint("world_j").qpos.copy()
    q = -np.arange(plant.dof, dtype=float) * 0.001
    plant.reset(joint_positions=q)
    np.testing.assert_array_equal(plant.position, q)
    np.testing.assert_array_equal(plant.velocity, np.zeros(plant.dof))
    assert plant.data.joint("right_arm_0").qpos[0] == -0.001 * _core_index(A12, "right_arm_0")
    assert plant.data.joint("left_arm_0").qpos[0] == -0.001 * _core_index(A12, "left_arm_0")
    assert plant.data.joint("head_1").qpos[0] == -0.001 * _core_index(A12, "head_1")
    np.testing.assert_array_equal(plant.data.joint("world_j").qpos, free_base)


def test_core_order_torques_reach_the_named_joints_in_nm(mujoco, sdk_root) -> None:
    """Release ``test_sdk_order_torques_reach_the_named_actuators_in_nm``: in torque mode on the joint's dof."""
    plant = make_plant(A12, sdk_root)
    torque = np.zeros(plant.dof)
    named = {"right_wheel": 1.0, "left_wheel": -2.0, "right_arm_0": 3.0, "left_arm_0": -4.0}
    for name, value in named.items():
        torque[_core_index(A12, name)] = value
    plant.step(torque)
    for name, value in named.items():
        dof = plant.model.jnt_dofadr[plant.model.joint(name).id]
        assert plant.data.qfrc_applied[dof] == value
    assert np.count_nonzero(plant.data.qfrc_applied) == len(named)
    np.testing.assert_array_equal(plant.data.ctrl, 0.0)  # the plant leaves the actuators alone
    np.testing.assert_array_equal(plant.applied_torque, torque)


def test_torque_beyond_the_mjcf_ctrlrange_reaches_the_joint_unclipped(mujoco, sdk_root) -> None:
    """Release ``test_actual_actuator_output_obeys_current_isaac_effort_limits``, rewritten: no plant clip.

    The release clipped at its effort limits; in torque mode Core's driver clips and the plant applies what it
    gets (DEC-03). 4e6 N*m is beyond the SDK MJCF's motor ctrlrange (+/-3e6), which the ctrl path would clip.
    """
    plant = make_plant(A12, sdk_root)
    index = _core_index(A12, "right_arm_3")
    actuator = plant.plant_model.bindings[index].actuator
    assert plant.model.actuator_ctrlrange[actuator, 1] < 4e6
    torque = np.zeros(plant.dof)
    torque[index] = 4e6
    plant.step(torque)
    dof = plant.plant_model.bindings[index].dof_address
    assert plant.data.qfrc_applied[dof] == 4e6
    # MuJoCo's own sum of the forces of the step holds the full torque: nothing clipped it on the way.
    data = plant.data
    assert data.qfrc_smooth[dof] - (data.qfrc_passive[dof] - data.qfrc_bias[dof]) == pytest.approx(4e6, rel=1e-12)


def test_step_advances_one_core_tick_and_reset_clears_it(mujoco, sdk_root) -> None:
    """Release ``test_step_advances_2ms_using_the_common_controller_and_reset_clears_it``, pass-through."""
    plant = make_plant(A12, sdk_root)
    start = plant.position.copy()
    torque = np.zeros(plant.dof)
    torque[_core_index(A12, "right_arm_1")] = 1.0
    plant.step(torque)
    assert plant.time == pytest.approx(0.002)
    assert plant.steps == 1
    for _ in range(99):
        plant.step(torque)
    assert plant.time == pytest.approx(0.2)
    assert np.isfinite(plant.position).all()
    plant.reset()
    assert plant.time == 0.0 and plant.steps == 0
    np.testing.assert_array_equal(plant.position, start)
    np.testing.assert_array_equal(plant.applied_torque, 0.0)
    np.testing.assert_array_equal(plant.velocity, 0.0)


def test_friction_model_torque_leaves_the_friction_to_core(mujoco, sdk_root) -> None:
    """Release ``test_explicit_friction_is_applied_once_and_outside_the_drive_limit``, rewritten.

    With friction model ``torque`` Core adds the joint friction to the command; the plant must neither add its own
    (no frictionloss, no damping on the Core joints) nor change the command.
    """
    control = load_control(A12, {"friction": {"model": "torque"}})
    plant = make_plant(A12, sdk_root, control)
    dofs = [binding.dof_address for binding in plant.plant_model.bindings]
    np.testing.assert_array_equal(plant.model.dof_frictionloss[dofs], 0.0)
    np.testing.assert_array_equal(plant.model.dof_damping[dofs], 0.0)
    torque = np.zeros(plant.dof)
    torque[_core_index(A12, "right_arm_0")] = 10.0 - 0.26131  # a drive torque with Core's friction in it
    plant.step(torque)
    np.testing.assert_array_equal(plant.data.qfrc_applied[dofs], torque)


def test_friction_model_engine_puts_the_control_json_friction_in_the_engine(mujoco, sdk_root) -> None:
    """Release friction test, the other half: with ``engine`` MuJoCo applies the control JSON's friction."""
    control = load_control(M13)
    assert control.friction_model == "engine"
    plant = make_plant(M13, sdk_root, control)
    for binding in plant.plant_model.bindings:
        joint = control.joint(binding.name)
        assert plant.model.dof_frictionloss[binding.dof_address] == joint.dynamic_friction
        assert plant.model.dof_damping[binding.dof_address] == joint.viscous_friction
        assert plant.model.dof_armature[binding.dof_address] == joint.armature


def test_motor_transmission_reads_the_joint_state(mujoco, sdk_root) -> None:
    """Release ``test_body_motor_transmission_has_joint_state_without_separate_activation``."""
    plant = make_plant(A12, sdk_root)
    model, data = plant.model, plant.data
    actuators = [binding.actuator for binding in plant.plant_model.bindings]
    plant.reset(joint_positions=np.linspace(-0.01, 0.01, plant.dof))
    data.qvel[[binding.dof_address for binding in plant.plant_model.bindings]] = np.linspace(-0.1, 0.1, plant.dof)
    mujoco.mj_forward(model, data)
    assert np.all(model.actuator_dyntype[actuators] == mujoco.mjtDyn.mjDYN_NONE)
    np.testing.assert_allclose(data.actuator_length[actuators], plant.position, atol=1e-12)
    np.testing.assert_allclose(data.actuator_velocity[actuators], np.linspace(-0.1, 0.1, plant.dof), atol=1e-12)


# --- ported from the release (test_mujoco_scene.py) -----------------------------------------------------------------


def test_model_a_without_sdk_hands_is_mobile_and_binds_every_core_joint(mujoco, sdk_root) -> None:
    """Release ``test_default_scene_is_mobile_model_a_without_gripper`` on the SDK MJCF Core installs."""
    plant = make_plant(A12, sdk_root, keep_sdk_hands=False)
    model = plant.model
    assert model.joint("world_j").type[0] == mujoco.mjtJoint.mjJNT_FREE
    assert not any("gripper" in model.joint(index).name for index in range(model.njnt))
    for name in ("EE_BODY_R", "EE_BODY_L", "ee_finger_r1", "ee_finger_l1"):
        assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name) == -1
    assert plant.joint_names == registry.model_config(A12).cpp_joint_names


def test_control_json_physics_reaches_the_core_joints_and_not_the_free_base(mujoco, sdk_root) -> None:
    """Release ``test_scene_uses_identified_joint_physics_and_official_link_inertia``: the values come from the
    control JSON now, and the free base keeps the MJCF's."""
    control = load_control(A12)
    plant = make_plant(A12, sdk_root, control)
    plain = mujoco.MjModel.from_xml_path(str(sdk_root / "models" / "rby1a" / "mujoco" / "model_v1.2.xml"))
    free = slice(int(plain.jnt_dofadr[plain.joint("world_j").id]), int(plain.jnt_dofadr[plain.joint("world_j").id]) + 6)
    for field in ("dof_armature", "dof_damping", "dof_frictionloss"):
        np.testing.assert_array_equal(getattr(plant.model, field)[free], getattr(plain, field)[free])
    dof = plant.plant_model.bindings[_core_index(A12, "right_arm_0")].dof_address
    assert plant.model.dof_armature[dof] == control.joint("right_arm_0").armature
    np.testing.assert_array_equal(plant.model.body_mass, plain.body_mass)  # the link inertia stays the MJCF's


@pytest.mark.parametrize("model", [M12, M13], ids=str)
def test_model_m_binds_in_core_order_whatever_the_mjcf_order(mujoco, sdk_root, model) -> None:
    """Release ``test_official_model_m_scene_and_gripper_are_independent_of_sdk_mapping`` (binding part)."""
    plant = make_plant(model, sdk_root)
    assert plant.joint_names == registry.model_config(model).cpp_joint_names
    assert plant.joint_names[:4] == ("wheel_fr", "wheel_fl", "wheel_rr", "wheel_rl")
    bindings = plant.plant_model.bindings
    right, left = bindings[_core_index(model, "right_arm_1")], bindings[_core_index(model, "left_arm_1")]
    assert plant.model.actuator(right.actuator).name == "right_arm_2_act"
    assert plant.model.actuator(left.actuator).name == "left_arm_2_act"
    assert left.actuator < right.actuator  # the MJCF lists the left arm first; Core's order is right first
    for binding in bindings:
        assert plant.model.joint(binding.joint).name == binding.name
    assert {binding.name for binding in bindings if binding.velocity_command} == set(plant.joint_names[:4])


# --- the pass-through itself (P4.03) -------------------------------------------------------------------------------


@pytest.mark.parametrize("model", MODELS, ids=str)
def test_qfrc_applied_steps_the_same_trajectory_as_cores_ctrl_path_bit_for_bit(mujoco, sdk_root, model) -> None:
    """Core's MuJoCo writes the driver torque into ctrl between mj_step1 and mj_step2; the plant writes the same
    torque into qfrc_applied. With the P4.02 mapping (gear-1 motors, no limits) both give identical states."""
    plant = make_plant(model, sdk_root)
    reference = load_plant_model(model, load_control(model), root=sdk_root)
    m, d = reference.model, reference.data
    mujoco.mj_forward(m, d)
    actuators = [binding.actuator for binding in reference.bindings]
    torques = np.random.default_rng(7).normal(0.0, 5.0, (400, plant.dof))
    for torque in torques:
        plant.step(torque)
        mujoco.mj_step1(m, d)
        d.ctrl[actuators] = torque
        mujoco.mj_step2(m, d)
    np.testing.assert_array_equal(plant.data.qpos, d.qpos)
    np.testing.assert_array_equal(plant.data.qvel, d.qvel)
    assert plant.time == d.time


def test_wheel_position_is_multi_turn_without_an_unwrap(mujoco, sdk_root) -> None:
    """MuJoCo hinges are not wrapped, so a wheel past +pi keeps counting (spec 7.1 'wheels unwrapped')."""
    plant = make_plant(A12, sdk_root)
    q = np.zeros(plant.dof)
    q[_core_index(A12, "right_wheel")] = 3.0
    plant.reset(joint_positions=q)
    plant.data.qvel[plant.plant_model.bindings[0].dof_address] = 50.0
    previous = plant.position[0]
    for _ in range(20):
        plant.data.qvel[plant.plant_model.bindings[0].dof_address] = 50.0
        plant.step(np.zeros(plant.dof))
        assert plant.position[0] > previous
        previous = plant.position[0]
    assert plant.position[0] > np.pi + 1.0


def test_velocity_is_the_raw_one_step_difference(mujoco, sdk_root) -> None:
    plant = make_plant(M13, sdk_root)
    torque = np.zeros(plant.dof)
    torque[_core_index(M13, "right_arm_3")] = 20.0
    for _ in range(5):
        before = plant.position.copy()
        plant.step(torque)
        np.testing.assert_array_equal(plant.velocity, (plant.position - before) / plant.dt)


def _per_call_peaks(call, calls: int) -> list[int]:
    """Bytes each call of ``call()`` held at its peak above what was held before it (tracemalloc)."""
    peaks = []
    tracemalloc.start()
    try:
        for _ in range(calls):
            tracemalloc.reset_peak()
            before = tracemalloc.get_traced_memory()[0]
            call()
            peaks.append(tracemalloc.get_traced_memory()[1] - before)
    finally:
        tracemalloc.stop()
    return peaks


# Per-call bytes a step may hold above an empty call: Python's own objects (3.10 allocates the step counter's int),
# below the smallest numpy temporary (a 0-d array; a joint-sized one holds 192 B of data alone).
STEP_ALLOCATION_ALLOWANCE = 32


def _step_excess(plant, torque, calls: int = 300) -> tuple[float, float]:
    """Median per-call peak of an empty call and of ``plant.step``; the median ignores a one-off (a GC pass)."""

    def empty(_torque) -> None:
        pass

    _per_call_peaks(lambda: empty(torque), 20)  # tracemalloc's own first allocations
    baseline = float(np.median(_per_call_peaks(lambda: empty(torque), calls)))
    return baseline, float(np.median(_per_call_peaks(lambda: plant.step(torque), calls)))


@pytest.mark.parametrize("model", MODELS, ids=str)
def test_a_step_makes_no_temporary_array(mujoco, sdk_root, model) -> None:
    """A step holds no more than an empty call, so even a 0-d temporary fails (np.put, np.take, a float divisor).

    tracemalloc's current/peak over a whole run would only catch a leak; the per-call peak catches a temporary.
    """
    plant = make_plant(model, sdk_root)
    torque = np.full(plant.dof, 0.5)
    for _ in range(50):
        plant.step(torque)
    baseline, step = _step_excess(plant, torque)
    assert step - baseline < STEP_ALLOCATION_ALLOWANCE, (baseline, step)
    # And nothing stays behind over many steps: a leak of one Python int per step would be 28 kB. The allowance
    # covers Python 3.10 allocating the step's frame (about 850 B) once in a while after tracemalloc starts.
    tracemalloc.start()
    try:
        for _ in range(10):
            plant.step(torque)
        settled = tracemalloc.get_traced_memory()[0]
        for _ in range(1000):
            plant.step(torque)
        growth = tracemalloc.get_traced_memory()[0] - settled
    finally:
        tracemalloc.stop()
    assert growth < 2048, growth


def test_the_allocation_check_catches_a_scalar_temporary(mujoco, sdk_root, monkeypatch) -> None:
    """The allowance is tight enough: dividing by the Python float ``dt`` (one 0-d temporary per step) is over it."""
    plant = make_plant(A12, sdk_root)
    monkeypatch.setattr(plant, "_dt_divisor", plant.dt)
    torque = np.zeros(plant.dof)
    baseline, step = _step_excess(plant, torque)
    assert step - baseline >= STEP_ALLOCATION_ALLOWANCE, (baseline, step)


def test_reset_refuses_positions_of_another_joint_count(mujoco, sdk_root) -> None:
    plant = make_plant(A12, sdk_root)
    with pytest.raises(ValueError, match="24 finite positions"):
        plant.reset(joint_positions=np.zeros(26))


# --- safety bound inputs and HELLO identity -------------------------------------------------------------------------


def test_a_joint_without_urdf_limit_is_bounded_at_torque_limit_plus_friction() -> None:
    """The Model M wheels have no URDF velocity limit and MuJoCo no asset limit: v_max 0 when Core cannot add
    viscous friction to their torque (friction model engine, or torque_mode_friction off)."""
    control = load_control(M13)
    limits = safety_bound_velocity_limits(control, urdf_limits(M13))
    assert limits["wheel_fr"] == 0.0 and limits["right_arm_6"] == 3.0
    bound = mujoco_safety_bound(control, urdf_limits(M13))
    wheel = control.joint("wheel_fr")
    assert bound.bounds[0] == wheel.torque_limit + wheel.dynamic_friction


def test_torque_mode_viscous_friction_without_urdf_limit_is_refused() -> None:
    control = load_control(M13, {"friction": {"model": "torque"},
                                 "joints": {"wheel_fr": {"physics": {"torque_mode_friction": True}}}})
    with pytest.raises(ConfigError, match="no URDF velocity limit for wheel_fr") as raised:
        safety_bound_velocity_limits(control, urdf_limits(M13))
    assert raised.value.exit_code == 3


def test_hello_identity_claims_engine_friction_only_with_the_engine_model() -> None:
    engine = load_control(M13)
    identity = torque_plant.plant_identity(M13, engine, "mujoco")
    assert (identity.robot, identity.model_version, identity.dof, identity.dt_ns) == ("M", (1, 3), 26, 2_000_000)
    assert identity.engine_friction and identity.plant_kind == "mujoco"
    assert identity.control_json_sha256 == bytes.fromhex(engine.sha256)
    assert not torque_plant.plant_identity(M13, load_control(M13, {"friction": {"model": "torque"}}),
                                           "mujoco").engine_friction


def test_an_ack_with_another_friction_model_is_a_mismatch() -> None:
    from rby1_sim.vendor.plant_protocol import plant_protocol as pp

    check = torque_plant.friction_model_check(load_control(A12))
    check(pp.FrictionModel.ENGINE)
    with pytest.raises(MismatchError, match="runs friction model 'torque'"):
        check(pp.FrictionModel.TORQUE)
