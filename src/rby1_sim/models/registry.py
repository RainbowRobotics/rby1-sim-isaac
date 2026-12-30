# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Robot models the simulator supports, keyed by (robot, version).

The registry is the one place that says which robot models exist. Everything else asks it: the
Isaac task for the per-model configuration, the application for the model to load and for the
check that the model matches the image (DEC-08: a mismatch exits 4).

Names: a model is ``ModelId("m", "1.3")``, written ``m_1.3``. The names used before the registry
(``a``, ``m``, ``m_v1.3``) stay valid on the command line and as keys of
``rby1_sim.isaac.task.RBY1_MODEL_CONFIGS``; they are the *legacy keys*.
"""
from __future__ import annotations

import re
from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType

from rby1_sim.common.errors import MismatchError


@dataclass(frozen=True)
class RBY1ModelConfig:
    model: str
    # The flat USD of the releases before P5.04 (``assets/model_v_1_2_a.usd``). The file stays as a forwarding layer
    # to ``usd_relative_path`` for the DEC-16 window, and RBY1_USD_PATH directories in the old layout use this name.
    base_usd_file_name: str
    modular_gripper_supported: bool
    cpp_joint_names: tuple[str, ...]
    mobility_dof: int
    reference_wheel_target: tuple[float, ...]
    # Wheel/collision family RBY1Robot configures ("a" differential, "m" mecanum); also the rby1_sdk model name.
    base_model: str = ""
    # The base USD already carries the gripper bodies and finger joints (v1.3: the
    # end effector is not detachable), so --gripper drives them without mounting
    # a gripper asset.
    integrated_gripper: bool = False
    # Sign of the finger-1 travel that opens the gripper: the v1.2 gripper opens
    # at -0.05 m, the v1.3 URDF finger joints open at +0.05 m.
    finger_open_sign: float = -1.0
    # Side-stripped joint name -> motor profile group of the Python servo (removed in P3.03) for joints whose
    # drive differs from the identified Model A v1.2 one. Nothing in the plant reads it any more (the control JSON
    # carries gains, delays and joint physics); kept because RBY1ModelConfig is a public name of rby1_task.
    motor_group_overrides: dict[str, str] = field(default_factory=dict)
    # The robot's USD below assets/: the interface layer of its layered directory (P5.04, tools/usd_layers.py).
    usd_relative_path: str = ""

    def __post_init__(self):
        if not self.base_model:
            object.__setattr__(self, "base_model", self.model)


@dataclass(frozen=True, order=True)
class ModelId:
    """A robot model: ``robot`` is the rby1_sdk model name (``a``, ``m``), ``version`` the hardware version."""

    robot: str
    version: str

    def __str__(self) -> str:
        return f"{self.robot}_{self.version}"

    @property
    def display_name(self) -> str:
        return f"Model {self.robot.upper()} v{self.version}"


class UnsupportedModelError(MismatchError, ValueError):
    """No registered model has this name (a ValueError too, which ``normalize_robot_model`` raised before)."""


A_1_2 = ModelId("a", "1.2")
M_1_2 = ModelId("m", "1.2")
M_1_3 = ModelId("m", "1.3")

# Model loaded when neither --model nor the image names one (the default before the registry).
DEFAULT_MODEL = M_1_2

# Version an unversioned robot name means: the image env of older images, and the legacy keys "a" and "m".
_UNVERSIONED_ROBOT_VERSION: Mapping[str, str] = MappingProxyType({"a": "1.2", "m": "1.2"})

_BODY_JOINT_NAMES = (
    "torso_0", "torso_1", "torso_2", "torso_3", "torso_4", "torso_5",
    "right_arm_0", "right_arm_1", "right_arm_2", "right_arm_3", "right_arm_4", "right_arm_5", "right_arm_6",
    "left_arm_0", "left_arm_1", "left_arm_2", "left_arm_3", "left_arm_4", "left_arm_5", "left_arm_6",
    "head_0", "head_1",
)

_MODELS: Mapping[ModelId, RBY1ModelConfig] = MappingProxyType({
    A_1_2: RBY1ModelConfig(
        model="a",
        base_usd_file_name="model_v_1_2_a.usd",
        usd_relative_path="robots/a/1.2/isaac/interface.usda",
        modular_gripper_supported=True,
        cpp_joint_names=("right_wheel", "left_wheel", *_BODY_JOINT_NAMES),
        mobility_dof=2,
        reference_wheel_target=(-1.0, -0.5),
    ),
    M_1_2: RBY1ModelConfig(
        model="m",
        base_usd_file_name="model_v_1_2_m.usd",
        usd_relative_path="robots/m/1.2/isaac/interface.usda",
        modular_gripper_supported=True,
        cpp_joint_names=("wheel_fr", "wheel_fl", "wheel_rr", "wheel_rl", *_BODY_JOINT_NAMES),
        mobility_dof=4,
        reference_wheel_target=(0.5, -0.5, -0.5, 0.5),
    ),
    # Model M v1.3: WY/WP/WR wrist modules and a built-in end effector (EE_GR_TF).
    M_1_3: RBY1ModelConfig(
        model="m_v1.3",
        base_usd_file_name="model_v_1_3_m.usd",
        usd_relative_path="robots/m/1.3/isaac/interface.usda",
        modular_gripper_supported=False,
        cpp_joint_names=("wheel_fr", "wheel_fl", "wheel_rr", "wheel_rl", *_BODY_JOINT_NAMES),
        mobility_dof=4,
        reference_wheel_target=(0.5, -0.5, -0.5, 0.5),
        base_model="m",
        integrated_gripper=True,
        finger_open_sign=1.0,
        # The v1.3 wrist modules (WY/WP/WR) have not been identified on a robot. The WR roll is a 100:1 drive
        # (v1.2: 200:1, whose identified ``arm_wrist2`` values therefore do not apply), so until a v1.3 robot is
        # measured all three wrist joints use the v1.2 wrist (arm_4) motor model, servo gains and delays.
        motor_group_overrides={"arm_6": "arm_wrist"},
    ),
})

# The config's ``model`` field is the legacy key, so the two tables cannot disagree.
LEGACY_KEYS: Mapping[str, ModelId] = MappingProxyType({config.model: model for model, config in _MODELS.items()})

# ``rby1_sim.isaac.task.RBY1_MODEL_CONFIGS`` is this dict: external tools index it with legacy keys.
MODEL_CONFIGS_BY_LEGACY_KEY: dict[str, RBY1ModelConfig] = {config.model: config for config in _MODELS.values()}

# a, m, a_1.2, m_1.3, m_v1.3, M_V1.3 ...: robot letter, then an optional version with an optional "v".
_MODEL_NAME = re.compile(r"(?P<robot>[a-z]+)(?:_v?(?P<version>\d+(?:\.\d+)*))?")


def registered_models() -> tuple[ModelId, ...]:
    return tuple(sorted(_MODELS))


def model_names() -> str:
    """Accepted names for messages and --help: the legacy keys, then the canonical names."""
    return ", ".join([*LEGACY_KEYS, *(str(model) for model in registered_models())])


def model_config(model: ModelId) -> RBY1ModelConfig:
    try:
        return _MODELS[model]
    except KeyError:
        raise UnsupportedModelError(_unsupported_message(str(model))) from None


def legacy_key(model: ModelId) -> str:
    return model_config(model).model


def parse_model(name: str) -> ModelId:
    """Model for a legacy key (``a``, ``m``, ``m_v1.3``) or a canonical name (``m_1.3``), any letter case."""
    match = _MODEL_NAME.fullmatch(str(name).strip().lower())
    if match is not None:
        robot, version = match["robot"], match["version"] or _UNVERSIONED_ROBOT_VERSION.get(match["robot"], "")
        if ModelId(robot, version) in _MODELS:
            return ModelId(robot, version)
    raise UnsupportedModelError(_unsupported_message(name))


def model_from_image_env(environ: Mapping[str, str]) -> ModelId | None:
    """Model an image is built for (``ROBOT_MODEL_NAME``, ``ROBOT_MODEL_VERSION``), or None outside an image.

    The image's rby1 core is compiled for this model, so a model the registry does not know cannot be
    simulated by this checkout; that is a mismatch (exit 4), not something to fall back from.
    """
    robot = environ.get("ROBOT_MODEL_NAME", "").strip().lower()
    if not robot:
        return None
    version = environ.get("ROBOT_MODEL_VERSION", "").strip() or _UNVERSIONED_ROBOT_VERSION.get(robot, "")
    model = ModelId(robot, version)
    if model not in _MODELS:
        raise UnsupportedModelError(
            f"this image is built for ROBOT_MODEL_NAME={environ.get('ROBOT_MODEL_NAME')!r}, "
            f"ROBOT_MODEL_VERSION={environ.get('ROBOT_MODEL_VERSION', '')!r}, which this checkout does not support "
            f"(supported: {', '.join(m.display_name for m in registered_models())}). "
            "Use a checkout that supports it or an image listed in release.toml."
        )
    return model


def select_model(
    requested: str | None,
    environ: Mapping[str, str],
    *,
    requested_by: str = "--model",
    remedy: str = "drop --model",
) -> ModelId:
    """Model to simulate: the requested one if given, else the image's model, else ``DEFAULT_MODEL``.

    Raises MismatchError when the request names another model than the image is built for: the rby1
    core inside the image is compiled for the image's model, and M v1.2 and M v1.3 have the same DoF,
    so nothing later would notice. ``requested_by`` and ``remedy`` name the request's origin in the
    message (``--model`` or a profile's ``[robot]``).
    """
    image_model = model_from_image_env(environ)
    if requested is None:
        return image_model or DEFAULT_MODEL
    model = parse_model(requested)
    if image_model is not None and model != image_model:
        raise MismatchError(
            f"{requested_by} {requested} ({model.display_name}) does not match this image, which is built for "
            f"{image_model.display_name} (ROBOT_MODEL_NAME/ROBOT_MODEL_VERSION). Start the image built for "
            f"{model.display_name}, or {remedy}."
        )
    return model


def _unsupported_message(name: str) -> str:
    return f"Unsupported RBY1 model '{name}'. Valid models: {model_names()}"
