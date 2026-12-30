# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""MJCF loading and joint binding (P4.01) on the rby1-sdk MJCF at the release pin.

Every Core variant loads and binds by name; a missing or mismatched name is fatal (exit 4), never skipped.
"""
from __future__ import annotations

import xml.etree.ElementTree as ElementTree
from pathlib import Path

import pytest

from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError
from rby1_sim.models import registry
from rby1_sim.models.registry import ModelId
from rby1_sim.mujoco import mjcf


@pytest.mark.parametrize("model", mjcf.core_variants(), ids=str)
def test_every_core_variant_loads_and_binds_by_name(mujoco, sdk_root: Path, model: ModelId) -> None:
    entry = mjcf.mjcf_model(model)
    m = mjcf.load_model(model, sdk_root)
    bindings = mjcf.bind_joints(m, entry)
    assert [binding.name for binding in bindings] == list(entry.joint_names)
    for binding, actuator in zip(bindings, entry.actuator_names):
        assert m.actuator(binding.actuator).name == actuator
        assert m.joint(binding.joint).name == binding.name
        assert binding.qpos_address == m.jnt_qposadr[binding.joint]
        assert binding.dof_address == m.jnt_dofadr[binding.joint]
        assert binding.velocity_command == ("wheel" in binding.name)
    assert len({binding.dof_address for binding in bindings}) == len(bindings)


def test_a_relative_checkout_path_loads_like_an_absolute_one(mujoco, sdk_root: Path, monkeypatch) -> None:
    # CI passes RBY1_SIM_SDK_DIR=_deps/rby1-sdk; MuJoCo 3.2.0 resolves nested includes wrongly from a relative path.
    monkeypatch.chdir(sdk_root.parent)
    relative = Path(sdk_root.name)
    assert mjcf.load_model(registry.M_1_3, relative).nu == mjcf.load_model(registry.M_1_3, sdk_root).nu
    assert mjcf.resolve_mjcf(registry.M_1_3, relative).is_absolute()


@pytest.mark.parametrize("model", registry.registered_models(), ids=str)
def test_plant_models_load_with_the_control_period_timestep(mujoco, sdk_root: Path, model: ModelId) -> None:
    m = mjcf.load_model(model, sdk_root)
    assert m.opt.timestep == 0.002
    assert m.nu == len(mjcf.mjcf_model(model).joint_names)


def _tree(sdk_root: Path, model: ModelId) -> ElementTree.Element:
    return mjcf.expanded_mjcf(mjcf.resolve_mjcf(model, sdk_root))


def _rename(tree: ElementTree.Element, tag: str, old: str, new: str) -> None:
    (element,) = [element for element in tree.iter(tag) if element.get("name") == old]
    element.set("name", new)


def test_expanded_tree_compiles_to_the_same_model(mujoco, sdk_root: Path) -> None:
    from_file = mjcf.load_model(registry.M_1_3, sdk_root)
    from_tree = mjcf.compile_mjcf_tree(_tree(sdk_root, registry.M_1_3))
    assert (from_tree.nq, from_tree.nv, from_tree.nu, from_tree.nbody, from_tree.ngeom) == (
        from_file.nq, from_file.nv, from_file.nu, from_file.nbody, from_file.ngeom)
    assert (from_tree.body_mass == from_file.body_mass).all()


def test_missing_actuators_are_fatal_and_all_named(mujoco, sdk_root: Path) -> None:
    tree = _tree(sdk_root, registry.A_1_2)
    _rename(tree, "motor", "right_arm_7_act", "renamed_a")
    _rename(tree, "motor", "head_1_act", "renamed_b")
    m = mjcf.compile_mjcf_tree(tree)
    with pytest.raises(MismatchError, match="no match for right_arm_7_act, head_1_act") as raised:
        mjcf.bind_joints(m, mjcf.mjcf_model(registry.A_1_2))
    assert raised.value.exit_code == ExitCode.MISMATCH


def test_actuator_on_a_joint_of_another_name_is_fatal(mujoco, sdk_root: Path) -> None:
    tree = _tree(sdk_root, registry.M_1_3)
    # An MJCF whose joint has another name than Core's (its actuator follows it, so the file still compiles).
    _rename(tree, "joint", "right_arm_6", "right_wrist_roll")
    (motor,) = [element for element in tree.iter("motor") if element.get("joint") == "right_arm_6"]
    motor.set("joint", "right_wrist_roll")
    m = mjcf.compile_mjcf_tree(tree)
    with pytest.raises(MismatchError, match="drives joint 'right_wrist_roll', expected 'right_arm_6'"):
        mjcf.bind_joints(m, mjcf.mjcf_model(registry.M_1_3))


@pytest.mark.parametrize(("attribute", "value", "defect"), [
    ("gear", "2", "gear is not"),
    ("dyntype", "filter", "activation dynamics"),
], ids=["gear", "dynamics"])
def test_actuator_that_is_not_a_direct_torque_is_fatal(mujoco, sdk_root: Path, attribute: str, value: str,
                                                       defect: str) -> None:
    tree = _tree(sdk_root, registry.M_1_2)
    (motor,) = [element for element in tree.iter("motor") if element.get("name") == "link2_act"]
    if attribute == "dyntype":
        # A <general> actuator with first-order activation dynamics instead of the <motor>.
        motor.tag = "general"
        motor.set("dyntype", value)
        motor.set("dynprm", "0.01")
    else:
        motor.set(attribute, value)
    m = mjcf.compile_mjcf_tree(tree)
    with pytest.raises(MismatchError, match=f"actuator 'link2_act' must apply ctrl as the joint torque, but .*{defect}"):
        mjcf.bind_joints(m, mjcf.mjcf_model(registry.M_1_2))


@pytest.mark.parametrize("model", [registry.A_1_2, registry.M_1_2], ids=str)
def test_sdk_hands_of_a_modular_wrist_can_be_removed(mujoco, sdk_root: Path, model: ModelId) -> None:
    with_hands = mjcf.load_model(model, sdk_root)
    without = mjcf.load_model(model, sdk_root, keep_sdk_hands=False)
    bodies = {without.body(i).name for i in range(without.nbody)}
    assert not {name for name in bodies if name.startswith(("EE_BODY_", "ee_finger_"))}
    assert without.neq == 0 and with_hands.neq == 2
    # The driver joints are untouched: the same joints bind, at the same dofs minus nothing before them.
    bindings = mjcf.bind_joints(without, mjcf.mjcf_model(model))
    assert [binding.name for binding in bindings] == list(mjcf.mjcf_model(model).joint_names)
    assert without.nv == with_hands.nv - 4


def test_built_in_end_effector_is_not_removed(mujoco, sdk_root: Path) -> None:
    with pytest.raises(ConfigError, match="no detachable SDK hands"):
        mjcf.load_model(registry.M_1_3, sdk_root, keep_sdk_hands=False)


def test_unreadable_mjcf_is_a_configuration_error(mujoco, tmp_path: Path) -> None:
    path = mjcf.mjcf_model(registry.M_1_3).path(tmp_path)
    path.parent.mkdir(parents=True)
    path.write_text("<mujoco><worldbody><body><joint type='bogus'/></body></worldbody></mujoco>")
    with pytest.raises(ConfigError, match="MuJoCo cannot load") as raised:
        mjcf.load_model(registry.M_1_3, tmp_path)
    assert raised.value.exit_code == ExitCode.CONFIG


def test_circular_include_is_refused(tmp_path: Path) -> None:
    (tmp_path / "a.xml").write_text("<mujoco><include file='b.xml'/></mujoco>")
    (tmp_path / "b.xml").write_text("<mujoco><include file='a.xml'/></mujoco>")
    with pytest.raises(ConfigError, match="circular MJCF include"):
        mjcf.expanded_mjcf(tmp_path / "a.xml")


def test_missing_asset_is_refused(tmp_path: Path) -> None:
    (tmp_path / "a.xml").write_text("<mujoco><asset><mesh name='m' file='missing.stl'/></asset></mujoco>")
    with pytest.raises(ConfigError, match="missing.stl does not exist"):
        mjcf.expanded_mjcf(tmp_path / "a.xml")
