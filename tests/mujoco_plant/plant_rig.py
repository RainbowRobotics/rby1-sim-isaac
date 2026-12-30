# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Builders shared by the torque plant and runner tests (P4.03, P4.10): plants, bounds and a Core install tree.

A plant loads its MJCF from the rby1-sdk checkout (``sdk_root``) and Core's control JSON from fixtures/core, as
the image's plant loads both from Core's install. :func:`core_install` lays out such an install in a temporary
directory for the command line: the MJCF directory linked from the checkout, the control JSON, a build info, a
``libmujoco.so.<version>`` stand-in and a URDF with only the joints' velocity limits (the SDK checkout holds no
URDF). The URDF limits are made-up test values, not the robot's.
"""
from __future__ import annotations

import json
import os
import shutil
from pathlib import Path

from mujoco_fixtures import core_control_json

from rby1_sim.models import control as control_json
from rby1_sim.models import registry
from rby1_sim.models.registry import ModelId

# Made-up velocity limit [rad/s] of every joint of the test URDF; the Model M wheels get none, like the real URDF.
TEST_VELOCITY_LIMIT = 3.0
MODELS = (registry.A_1_2, registry.M_1_2, registry.M_1_3)


def load_control(model: ModelId, override: dict | None = None) -> control_json.EffectiveControl:
    overrides = () if override is None else (control_json.ControlOverride(source="test", patch=override),)
    return control_json.load_control(model, control_json=core_control_json(model), overrides=overrides)


def urdf_limits(model: ModelId) -> dict[str, float | None]:
    """Velocity limits as :func:`core_urdf_velocity_limits` reads them from the test URDF."""
    return {name: (None if _continuous(model, name) else TEST_VELOCITY_LIMIT)
            for name in registry.model_config(model).cpp_joint_names}


def _continuous(model: ModelId, name: str) -> bool:
    return model.robot == "m" and name.startswith("wheel_")


def make_plant(model: ModelId, sdk_root: Path, control: control_json.EffectiveControl | None = None, **load):
    from rby1_sim.mujoco.physics import load_plant_model
    from rby1_sim.mujoco.plant import MujocoTorquePlant

    control = load_control(model) if control is None else control
    return MujocoTorquePlant(load_plant_model(model, control, root=sdk_root, **load))


def make_bound(model: ModelId, control: control_json.EffectiveControl):
    from rby1_sim.mujoco.plant import mujoco_safety_bound

    return mujoco_safety_bound(control, urdf_limits(model))


def core_install(tmp_path: Path, sdk_root: Path, model: ModelId, *, mujoco_library: str = "libmujoco.so.3.2.0",
                 build_info: bool = True) -> Path:
    """A Core install directory (``<exe_dir>``) for ``model`` that the command line accepts as ``--core-dir``."""
    root = tmp_path / "core" / "app"
    robot_dir = root / "models" / f"rby1{model.robot}"
    robot_dir.mkdir(parents=True)
    os.symlink(sdk_root / "models" / f"rby1{model.robot}" / "mujoco", robot_dir / "mujoco")
    urdf_dir = robot_dir / "urdf"
    urdf_dir.mkdir()
    joints = []
    for name, limit in urdf_limits(model).items():
        if limit is None:
            joints.append(f'  <joint name="{name}" type="continuous"><parent link="base"/><child link="{name}"/>'
                          "</joint>")
        else:
            joints.append(f'  <joint name="{name}" type="revolute"><parent link="base"/><child link="{name}"/>'
                          f'<limit effort="1" velocity="{limit}" lower="-1" upper="1"/></joint>')
    (urdf_dir / f"model_v{model.version}.urdf").write_text(
        '<?xml version="1.0"?>\n<robot name="test">\n' + "\n".join(joints) + "\n</robot>\n", encoding="utf-8")
    control_dir = control_json.image_control_dir(root)
    control_dir.mkdir(parents=True)
    shutil.copyfile(core_control_json(model), control_dir / f"{model.robot}_{model.version}.json")
    if build_info:
        (root / "build_info.json").write_text(json.dumps({
            "schema": "rby1.core.build_info", "schema_version": "1.0", "robot": model.robot,
            "model_version": model.version}), encoding="utf-8")
    if mujoco_library:
        (root / mujoco_library).write_bytes(b"")
    return root
