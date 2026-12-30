# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Control JSON -> mjModel (P4.02): the plant writes Core's MuJoCo values, bit for bit.

The reference is what rby1 Core itself applied: ``app_main sim --dump-physics`` of every variant Core builds, with
its control JSON, with friction model ``torque``, and with no control JSON (tests/mujoco_plant/fixtures/core). The plant
loads the same control JSON and the same MJCF (rby1-sdk at the release pin), applies the mapping and reads the
model back into the same contract; every number must have the same binary64 bits.
"""
from __future__ import annotations

import json
import struct
from pathlib import Path
from typing import Any

import pytest
from mujoco_fixtures import (CORE_FIXTURES, DUMP_CASES, PROVENANCE, STICTION_CASE, STICTION_MODELS, STICTION_OVERRIDE,
                             core_control_json, core_dump, fixture_name, sha256_of)

from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError
from rby1_sim.models import registry
from rby1_sim.models.control import ControlModel, ControlOverride, EffectiveControl, load_control
from rby1_sim.models.registry import ModelId
from rby1_sim.mujoco import mjcf, physics


def control_for(model: ModelId, override: dict | None) -> EffectiveControl | None:
    """The control JSON Core ran, with the same override, checked and hashed as Core's loader does."""
    if override is None:
        return None
    overrides = (ControlOverride("override", patch=override),) if override else ()
    return load_control(ControlModel.of_variant(model, mjcf.mjcf_model(model).joint_names),
                        control_json=core_control_json(model), overrides=overrides)


def bits(value: Any) -> Any:
    """``value`` with every float replaced by its binary64 bit pattern, so == compares bits (0.0 != -0.0)."""
    if isinstance(value, float):
        return ("f64", struct.pack("<d", value).hex())
    if isinstance(value, dict):
        return {key: bits(item) for key, item in value.items()}
    if isinstance(value, list):
        return [bits(item) for item in value]
    return value


# --- the reference fixtures ---------------------------------------------------------------------------------------

def test_core_fixtures_are_the_pinned_files() -> None:
    files = {path.name for path in CORE_FIXTURES.iterdir() if path.name != "provenance.json"}
    assert files == set(PROVENANCE["files"])
    for name, digest in PROVENANCE["files"].items():
        assert sha256_of(CORE_FIXTURES / name) == digest, name


@pytest.mark.parametrize("model", mjcf.core_variants(), ids=str)
def test_core_ran_the_control_json_the_plant_reads(model: ModelId) -> None:
    for case, override in DUMP_CASES.items():
        dump = core_dump(model, case)
        assert (dump["robot"], dump["model_version"]) == (model.robot, model.version)
        control = control_for(model, override)
        if control is None:
            assert dump["parameters"]["source"] == "built_in_legacy"
            continue
        # Core and the plant hash the same effective document (with the override: Core merged the same patch).
        assert dump["parameters"]["effective_sha256"] == control.sha256
        assert dump["parameters"]["file"] == f"{fixture_name(model)}.json"


def test_torque_case_differs_from_engine_case_where_it_should() -> None:
    engine, torque = core_dump(registry.M_1_3, ""), core_dump(registry.M_1_3, ".torque")
    assert any(joint["frictionloss"] > 0 for joint in engine["joints"])
    assert all(joint["frictionloss"] == 0 and joint["damping"] == 0 for joint in torque["joints"])
    assert [joint["armature"] for joint in engine["joints"]] == [joint["armature"] for joint in torque["joints"]]


# --- parity with Core ----------------------------------------------------------------------------------------------

@pytest.mark.parametrize("case", list(DUMP_CASES), ids=["control_json", "torque_friction", "built_in_legacy"])
@pytest.mark.parametrize("model", mjcf.core_variants(), ids=str)
def test_plant_physics_is_cores_bit_for_bit(mujoco, sdk_root: Path, model: ModelId, case: str) -> None:
    plant = physics.load_plant_model(model, control_for(model, DUMP_CASES[case]), root=sdk_root)
    dump = plant.physics_dump()
    expected = core_dump(model, case)
    # Everything, the parameters block included: with the torque case Core merged its --control-override and the
    # plant its override layer, and both hash the same effective document.
    assert bits(dump) == bits(expected)
    # And through the file format: the plant's JSON text reads back to the same bits.
    assert bits(json.loads(json.dumps(dump))) == bits(expected)


@pytest.mark.parametrize("model", STICTION_MODELS, ids=str)
def test_frictionloss_is_the_dynamic_not_the_static_friction(mujoco, sdk_root: Path, model: ModelId) -> None:
    plant = physics.load_plant_model(model, control_for(model, STICTION_OVERRIDE), root=sdk_root)
    expected = core_dump(model, STICTION_CASE)
    assert bits(plant.physics_dump()) == bits(expected)
    (joint,) = [joint for joint in expected["joints"] if joint["name"] == "right_arm_3"]
    assert (joint["armature"], joint["frictionloss"], joint["damping"]) == (0.125, 0.75, 0.25)


@pytest.mark.parametrize("model", [model for model in registry.registered_models()
                                   if registry.model_config(model).modular_gripper_supported], ids=str)
def test_mapping_also_holds_without_the_sdk_hands(mujoco, sdk_root: Path, model: ModelId) -> None:
    control = control_for(model, {})
    plant = physics.load_plant_model(model, control, root=sdk_root, keep_sdk_hands=False)
    assert bits(plant.physics_dump()["joints"]) == bits(core_dump(model, "")["joints"])


def test_set_const_follows_the_armature(mujoco, sdk_root: Path) -> None:
    """mj_setConst ran after the armature was written: the dof inverse weights are those of the new inertia."""
    plain = mjcf.load_model(registry.M_1_3, sdk_root)
    plant = physics.load_plant_model(registry.M_1_3, control_for(registry.M_1_3, {}), root=sdk_root)
    changed = [b.dof_address for b in plant.bindings
               if plant.model.dof_armature[b.dof_address] != plain.dof_armature[b.dof_address]]
    assert changed
    assert all(plant.model.dof_invweight0[dof] != plain.dof_invweight0[dof] for dof in changed)
    # mj_resetData: the first step starts from qpos0 with nothing left of mj_setConst's evaluation.
    assert (plant.data.qpos == plant.model.qpos0).all() and plant.data.time == 0.0


# --- the mapping on a small model (no rby1-sdk checkout needed) ---------------------------------------------------

TWO_JOINTS = """
<mujoco>
  <option timestep="0.002" integrator="{integrator}"/>
  <worldbody>
    <body name="b0"><joint name="j0" type="hinge" damping="7" frictionloss="5" armature="0.25"/>
      <geom size="0.1" mass="1"/>
      <body name="b1" pos="0 0 0.2"><joint name="j1" type="slide" actuatorfrcrange="-9 9" actuatorfrclimited="true"/>
        <geom size="0.1" mass="1"/></body>
    </body>
  </worldbody>
  <actuator>
    <motor name="a0" joint="j0" ctrlrange="-3 3" ctrllimited="true" forcerange="-2 2" forcelimited="true"/>
    <motor name="a1" joint="j1" ctrlrange="-3000000 3000000"/>
  </actuator>
</mujoco>
"""
SMALL = mjcf.MjcfModel(ModelId("x", "1.0"), ("j0", "j1"), ("a0", "a1"))


def small_model(mujoco, integrator: str = "Euler"):
    m = mujoco.MjModel.from_xml_string(TWO_JOINTS.format(integrator=integrator))
    return m, mujoco.MjData(m), mjcf.bind_joints(m, SMALL)


def test_apply_writes_each_dof_and_clears_every_limit(mujoco) -> None:
    m, d, bindings = small_model(mujoco)
    values = (physics.MujocoJointPhysics(0.5, 1.5, 2.5), physics.MujocoJointPhysics(0.125, 0.0, 0.0))
    physics.apply_joint_physics(m, d, bindings, values)
    for binding, expected in zip(bindings, values):
        dof = binding.dof_address
        assert (m.dof_armature[dof], m.dof_frictionloss[dof], m.dof_damping[dof]) == (
            expected.armature, expected.frictionloss, expected.damping)
        assert not m.actuator_ctrllimited[binding.actuator] and not m.actuator_forcelimited[binding.actuator]
        assert not m.jnt_actfrclimited[binding.joint]
    # ctrlrange keeps its MJCF value (MuJoCo ignores it with ctrllimited off), as in Core's dump.
    assert tuple(m.actuator_ctrlrange[0]) == (-3.0, 3.0)


def test_unclipped_torque_reaches_the_joint(mujoco) -> None:
    m, d, bindings = small_model(mujoco)
    physics.apply_joint_physics(m, d, bindings, [physics.MujocoJointPhysics(0.0, 0.0, 0.0)] * 2)
    mujoco.mj_forward(m, d)
    d.ctrl[:] = (40.0, 50.0)  # beyond ctrlrange, forcerange and actuatorfrcrange of the MJCF
    mujoco.mj_step1(m, d)
    mujoco.mj_step2(m, d)
    assert tuple(d.actuator_force) == (40.0, 50.0) and tuple(d.qfrc_actuator) == (40.0, 50.0)


def test_apply_refuses_another_number_of_joints(mujoco) -> None:
    m, d, bindings = small_model(mujoco)
    with pytest.raises(ValueError, match="1 joint physics for 2 joints"):
        physics.apply_joint_physics(m, d, bindings, [physics.MujocoJointPhysics(0.0, 0.0, 0.0)])


@pytest.mark.parametrize("integrator", ["Euler", "implicit", "implicitfast"])
def test_step_options_accept_integrators_with_split_steps(mujoco, integrator: str) -> None:
    m, _, _ = small_model(mujoco, integrator)
    physics.check_step_options(m, 0.002, "small")


def test_rk4_is_refused(mujoco) -> None:
    m, _, _ = small_model(mujoco, "RK4")
    with pytest.raises(ConfigError, match="integrator RK4 is not supported") as raised:
        physics.check_step_options(m, 0.002, "small")
    assert raised.value.exit_code == ExitCode.CONFIG


def test_timestep_other_than_the_control_period_is_refused(mujoco) -> None:
    m, _, _ = small_model(mujoco)
    with pytest.raises(ConfigError, match="timestep 0.002 s differs from the control period 0.001 s"):
        physics.check_step_options(m, 0.001, "small")


def test_legacy_dump_keeps_the_mjcf_physics(mujoco) -> None:
    m, _, bindings = small_model(mujoco)
    dump = physics.physics_dump(m, bindings, model=SMALL.model, control=None)
    j0 = dump["joints"][0]
    assert (j0["armature"], j0["frictionloss"], j0["damping"], j0["ctrllimited"], j0["forcelimited"]) == (
        0.25, 5.0, 7.0, True, True)
    assert dump["joints"][1]["actfrclimited"] is True
    assert dump["joint_physics"] == "mjcf" and dump["parameters"]["file"] is None
    assert dump["contract"] == physics.PHYSICS_CONTRACT and dump["version"] == "1.0"
    assert dump["mujoco_version"] == mujoco.mj_versionString() and dump["integrator"] == "Euler"


# --- which control JSON value goes where (no MuJoCo needed) -------------------------------------------------------

@pytest.mark.parametrize(("friction_model", "engine_friction"), [("engine", True), ("torque", False), ("none", False)])
def test_friction_reaches_the_engine_only_in_engine_mode(friction_model: str, engine_friction: bool) -> None:
    model = registry.M_1_3
    control = control_for(model, {"friction": {"model": friction_model}})
    names = mjcf.mjcf_model(model).joint_names
    values = physics.mujoco_joint_physics(control, names)
    for name, value in zip(names, values):
        joint = control.joint(name)
        assert value.armature == joint.armature
        # static_friction has no MuJoCo term; frictionloss is the dynamic friction.
        assert value.frictionloss == (joint.dynamic_friction if engine_friction else 0.0)
        assert value.damping == (joint.viscous_friction if engine_friction else 0.0)
    assert any(value.frictionloss > 0 for value in values) == engine_friction


def test_unknown_joint_is_refused() -> None:
    control = control_for(registry.M_1_3, {})
    with pytest.raises(ConfigError, match="has no joint right_arm_7"):
        physics.mujoco_joint_physics(control, ("right_arm_6", "right_arm_7"))


def test_control_json_of_another_model_is_refused(mujoco, tmp_path: Path) -> None:
    with pytest.raises(ConfigError, match="is for robot m v1.3, not Model M v1.2"):
        physics.load_plant_model(registry.M_1_2, control_for(registry.M_1_3, {}), root=tmp_path)


@pytest.mark.parametrize(("integrator", "error", "exit_code"), [
    ("RK4", ConfigError, ExitCode.CONFIG),  # the step options come first, as in Core's MakeStepper
    ("Euler", MismatchError, ExitCode.MISMATCH),
], ids=["rk4-wins", "name-alone"])
def test_load_refuses_in_cores_order(mujoco, monkeypatch, integrator: str, error: type, exit_code: ExitCode) -> None:
    # Review F5: Core checks the joint names in the stepper constructor, after the step options, so a model with
    # both defects exits 3 there; the plant must exit with the same code.
    xml = TWO_JOINTS.format(integrator=integrator).replace('name="j1"', 'name="renamed"').replace(
        'joint="j1"', 'joint="renamed"')
    monkeypatch.setattr(physics, "mjcf_model", lambda model: SMALL)
    monkeypatch.setattr(physics, "load_model", lambda *args, **kwargs: mujoco.MjModel.from_xml_string(xml))
    with pytest.raises(error) as raised:
        physics.load_plant_model(SMALL.model, None)
    assert raised.value.exit_code == exit_code
