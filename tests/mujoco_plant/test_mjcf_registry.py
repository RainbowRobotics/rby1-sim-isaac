# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""MJCF registry (P4.01) without MuJoCo: which file each Core variant loads and how its joints are named."""
from __future__ import annotations

import json
from pathlib import Path, PurePosixPath

import pytest
from mujoco_fixtures import core_control_json

from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError
from rby1_sim.models import registry
from rby1_sim.models.registry import ModelId, UnsupportedModelError
from rby1_sim.mujoco import mjcf

ALL_VARIANTS = [ModelId(robot, version) for robot, versions in
                (("a", ("1.0", "1.1", "1.2")), ("m", ("1.0", "1.1", "1.2", "1.3")), ("ub", ("1.0",)))
                for version in versions]


def test_registry_covers_every_core_variant_and_every_plant_model() -> None:
    assert mjcf.core_variants() == tuple(sorted(ALL_VARIANTS))
    # The models the plant runs (A v1.2, M v1.2 and M v1.3, which the 0.12.0 release lacked) all have an MJCF.
    assert set(registry.registered_models()) <= set(mjcf.core_variants())
    assert registry.M_1_3 in mjcf.CORE_VARIANTS


@pytest.mark.parametrize(("model", "relative"), [
    (ModelId("a", "1.2"), "models/rby1a/mujoco/model_v1.2.xml"),
    (ModelId("m", "1.2"), "models/rby1m/mujoco/model_v1.2.xml"),
    (ModelId("m", "1.3"), "models/rby1m/mujoco/model_v1.3.xml"),
    (ModelId("a", "1.0"), "models/rby1a/mujoco/model_v1.0.xml"),
    (ModelId("ub", "1.0"), "models/rby1ub/mujoco/model.xml"),
], ids=str)
def test_relative_path_is_cores_model_path(model: ModelId, relative: str) -> None:
    assert mjcf.mjcf_model(model).relative_path == PurePosixPath(relative)


def test_image_path_is_below_the_core_exe_dir(tmp_path: Path) -> None:
    entry = mjcf.mjcf_model(registry.M_1_3)
    assert str(entry.path(Path("/opt/rby1/core/app"))) == "/opt/rby1/core/app/models/rby1m/mujoco/model_v1.3.xml"


@pytest.mark.parametrize("model", ALL_VARIANTS, ids=str)
def test_joint_order_is_the_control_json_joint_order(model: ModelId) -> None:
    document = json.loads(core_control_json(model).read_text(encoding="utf-8"))
    entry = mjcf.mjcf_model(model)
    assert entry.joint_names == tuple(document["joint_order"])
    assert len(entry.actuator_names) == len(entry.joint_names) == len(set(entry.actuator_names))


@pytest.mark.parametrize("model", registry.registered_models(), ids=str)
def test_plant_models_use_the_registry_joint_names(model: ModelId) -> None:
    assert mjcf.mjcf_model(model).joint_names == registry.model_config(model).cpp_joint_names


def test_actuator_tables_are_cores() -> None:
    a, m, ub = (mjcf.mjcf_model(ModelId(*key)) for key in (("a", "1.2"), ("m", "1.3"), ("ub", "1.0")))
    # The torso and arm actuators keep the SDK's 1-based link names (link1_act drives torso_0).
    assert dict(zip(a.joint_names, a.actuator_names))["torso_0"] == "link1_act"
    assert dict(zip(a.joint_names, a.actuator_names))["right_arm_6"] == "right_arm_7_act"
    assert a.actuator_names[:2] == ("right_wheel_act", "left_wheel_act")
    assert m.actuator_names[:4] == ("fr_wheel_act", "fl_wheel_act", "rr_wheel_act", "rl_wheel_act")
    assert dict(zip(ub.joint_names, ub.actuator_names))["torso_hp"] == "torso_pitch_act"
    assert dict(zip(ub.joint_names, ub.actuator_names))["left_arm_0"] == "left_arm_1_act"
    assert ub.actuator_names[-2:] == ("head_0_act", "head_1_act")


def test_velocity_joints_are_the_wheels() -> None:
    assert mjcf.mjcf_model(registry.A_1_2).velocity_joints == {"right_wheel", "left_wheel"}
    assert mjcf.mjcf_model(registry.M_1_3).velocity_joints == {"wheel_fr", "wheel_fl", "wheel_rr", "wheel_rl"}
    assert mjcf.mjcf_model(ModelId("ub", "1.0")).velocity_joints == frozenset()


def test_unknown_variant_is_a_mismatch() -> None:
    with pytest.raises(UnsupportedModelError, match="no MJCF is registered for m_1.4") as raised:
        mjcf.mjcf_model(ModelId("m", "1.4"))
    assert raised.value.exit_code == ExitCode.MISMATCH


def test_inconsistent_entry_is_refused() -> None:
    with pytest.raises(ValueError, match="2 joints but 1 actuators"):
        mjcf.MjcfModel(ModelId("x", "1.0"), ("j0", "j1"), ("a0",))
    with pytest.raises(ValueError, match="velocity joints"):
        mjcf.MjcfModel(ModelId("x", "1.0"), ("j0",), ("a0",), frozenset({"wheel"}))


def test_resolve_finds_the_file_below_a_root(tmp_path: Path) -> None:
    path = tmp_path / "models" / "rby1m" / "mujoco" / "model_v1.3.xml"
    path.parent.mkdir(parents=True)
    path.write_text("<mujoco/>")
    assert mjcf.resolve_mjcf(registry.M_1_3, tmp_path) == path


def test_missing_file_below_a_named_root_is_a_configuration_error(tmp_path: Path) -> None:
    with pytest.raises(ConfigError, match="not an rby1-sdk checkout") as raised:
        mjcf.resolve_mjcf(registry.M_1_3, tmp_path)
    assert raised.value.exit_code == ExitCode.CONFIG
    assert "python -m rby1_sim.mujoco.sdk_models" in str(raised.value)


def test_missing_file_in_the_image_is_a_mismatch(monkeypatch, tmp_path: Path) -> None:
    # An image's Core installs its own robot's models only: an M image has no models/rby1a.
    monkeypatch.setattr(mjcf, "IMAGE_EXE_DIR", tmp_path)
    with pytest.raises(MismatchError, match="built for another robot") as raised:
        mjcf.resolve_mjcf(registry.A_1_2)
    assert raised.value.exit_code == ExitCode.MISMATCH
