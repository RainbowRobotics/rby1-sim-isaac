# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""MJCF registry of the MuJoCo plant (plan task P4.01).

The plant loads the robot MJCF that rby1 Core installs next to ``app_main`` (DEC-10), so the plant and Core's own
MuJoCo simulate the same file:

.. code-block:: text

    <root>/models/rby1<robot>/mujoco/model_v<version>.xml      (UB, built without a version: model.xml)

``<root>`` is ``/opt/rby1/core/app`` in an engine image. On a host it is an rby1-sdk checkout at the release pin,
which has the same layout (:mod:`rby1_sim.mujoco.sdk_models` sparse-fetches it); the rby1-sdk wheel ships no MJCF.

Joints bind as Core binds them (``RobotMujocoSimulationBase::MakeStepper``): each Core joint, in Core's joint
order, is driven by the actuator Core names for it (``kActuatorNames``), that actuator must apply ctrl 1:1 as the
joint torque, and the joint it drives must carry the Core joint name. A missing or mismatched name is fatal
(exit 4, DEC-08), never skipped.

The registry covers every variant Core builds, so the plant's JSON -> mjModel mapping (P4.02) can be compared
with Core's on all of them; the models the plant runs are the subset in :mod:`rby1_sim.models.registry`.

Only :func:`load_model`, the binding functions and :func:`compile_mjcf_tree` need the ``mujoco`` package; they
import it when called, so the registry itself loads without a simulator.
"""
from __future__ import annotations

import xml.etree.ElementTree as ElementTree
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path, PurePosixPath
from types import MappingProxyType
from typing import TYPE_CHECKING

from rby1_sim.common.errors import ConfigError, MismatchError
from rby1_sim.models import registry
from rby1_sim.models.control import IMAGE_EXE_DIR
from rby1_sim.models.registry import ModelId, UnsupportedModelError

if TYPE_CHECKING:
    import mujoco

__all__ = [
    "CORE_VARIANTS",
    "JointBinding",
    "MjcfModel",
    "bind_actuators",
    "bind_joints",
    "check_joint_names",
    "compile_mjcf_tree",
    "core_variants",
    "expanded_mjcf",
    "load_model",
    "mjcf_model",
    "remove_sdk_hands",
    "resolve_mjcf",
]


@dataclass(frozen=True)
class MjcfModel:
    """One Core variant's MJCF and how Core drives it."""

    model: ModelId
    # Core's RobotModel joint names in Core's joint order (the control JSON's joint_order).
    joint_names: tuple[str, ...]
    # Core's kActuatorNames: joint_names[i] is driven by actuator_names[i].
    actuator_names: tuple[str, ...]
    # Joints Core commands by velocity (RobotModel::kMobilityIdx, the wheels); the others by position.
    velocity_joints: frozenset[str] = frozenset()

    def __post_init__(self) -> None:
        if len(self.joint_names) != len(self.actuator_names):
            raise ValueError(f"{self.model}: {len(self.joint_names)} joints but {len(self.actuator_names)} actuators")
        if not self.velocity_joints <= set(self.joint_names):
            raise ValueError(f"{self.model}: velocity joints {sorted(self.velocity_joints)} are not all joints")

    @property
    def robot_name(self) -> str:
        """Core's ``ROBOT`` (``rby1a``, ``rby1m``, ``rby1ub``), the model directory name."""
        return f"rby1{self.model.robot}"

    @property
    def relative_path(self) -> PurePosixPath:
        """The MJCF below ``<root>``; Core's ``kModelPath`` without the leading slash."""
        file_name = "model.xml" if self.model.robot == "ub" else f"model_v{self.model.version}.xml"
        return PurePosixPath("models", self.robot_name, "mujoco", file_name)

    def path(self, root: Path) -> Path:
        return Path(root, *self.relative_path.parts)


# Core's actuator tables (core/robots/rby1{a,m,ub}/robot_mujoco_simulation.h kActuatorNames). The torso and arm
# actuators keep the SDK's 1-based link names while the joints are 0-based (link1_act drives torso_0).
_TORSO_ACTUATORS = tuple(f"link{i}_act" for i in range(1, 7))
_ARM_ACTUATORS = tuple(f"{side}_arm_{i}_act" for side in ("right", "left") for i in range(1, 8))
_HEAD_ACTUATORS = ("head_0_act", "head_1_act")

_A_JOINTS = registry.model_config(registry.A_1_2).cpp_joint_names
_M_JOINTS = registry.model_config(registry.M_1_2).cpp_joint_names
_UB_JOINTS = (
    "torso_hp", "torso_5",
    *(f"{side}_arm_{i}" for side in ("right", "left") for i in range(7)),
    "head_0", "head_1",
)

_A_ACTUATORS = ("right_wheel_act", "left_wheel_act", *_TORSO_ACTUATORS, *_ARM_ACTUATORS, *_HEAD_ACTUATORS)
_M_ACTUATORS = ("fr_wheel_act", "fl_wheel_act", "rr_wheel_act", "rl_wheel_act", *_TORSO_ACTUATORS, *_ARM_ACTUATORS,
                *_HEAD_ACTUATORS)
_UB_ACTUATORS = ("torso_pitch_act", "torso_yaw_act", *_ARM_ACTUATORS, *_HEAD_ACTUATORS)


def _family(robot: str, versions: Sequence[str], joints: tuple[str, ...], actuators: tuple[str, ...],
            ) -> dict[ModelId, MjcfModel]:
    wheels = frozenset(name for name in joints if "wheel" in name)
    return {ModelId(robot, version): MjcfModel(ModelId(robot, version), joints, actuators, wheels)
            for version in versions}


# Every (robot, version) Core builds and installs a control JSON for (DEC-58); UB is built without a version.
CORE_VARIANTS: Mapping[ModelId, MjcfModel] = MappingProxyType({
    **_family("a", ("1.0", "1.1", "1.2"), _A_JOINTS, _A_ACTUATORS),
    **_family("m", ("1.0", "1.1", "1.2", "1.3"), _M_JOINTS, _M_ACTUATORS),
    **_family("ub", ("1.0",), _UB_JOINTS, _UB_ACTUATORS),
})


def core_variants() -> tuple[ModelId, ...]:
    return tuple(sorted(CORE_VARIANTS))


def mjcf_model(model: ModelId) -> MjcfModel:
    try:
        return CORE_VARIANTS[model]
    except KeyError:
        names = ", ".join(str(variant) for variant in core_variants())
        raise UnsupportedModelError(f"no MJCF is registered for {model} (Core variants: {names})") from None


def resolve_mjcf(model: ModelId, root: Path | None = None) -> Path:
    """The MJCF file of ``model`` below ``root`` (default: the engine image's ``<exe_dir>``).

    A file missing from the image means the image's Core is built for another robot (each Core installs its own
    robot's models only): exit 4. A file missing from a ``root`` the caller named is a configuration error
    (exit 3): the directory is not an rby1-sdk checkout at the release pin.
    """
    entry = mjcf_model(model)
    # Absolute, as Core's <exe_dir> is: MuJoCo 3.2.0 prefixes a relative path's directory once more for each nested
    # <include>, so an SDK file loaded by a relative path names its meshes below a doubled directory.
    base = IMAGE_EXE_DIR if root is None else Path(root).absolute()
    path = entry.path(base)
    if path.is_file():
        return path
    if root is None:
        raise MismatchError(f"no MJCF for {model.display_name} at {path}: the Core in this image is built for "
                            "another robot; start the image built for this model")
    raise ConfigError(f"no MJCF for {model.display_name} at {path}: {base} is not an rby1-sdk checkout with "
                      f"{entry.relative_path} (fetch one with 'python -m rby1_sim.mujoco.sdk_models')")


# --------------------------------------------------------------------------------------------------------------------
# Loading
# --------------------------------------------------------------------------------------------------------------------


def expanded_mjcf(path: Path, _ancestors: tuple[Path, ...] = ()) -> ElementTree.Element:
    """The MJCF with every ``<include>`` expanded in place and every asset ``file`` made absolute.

    The tree can then be edited (:func:`remove_sdk_hands`) and compiled from a string. Asset files resolve
    relative to the file that names them, as MuJoCo resolves them. MuJoCo 3.2.0 loads the SDK files with their
    repeated includes as they are, so :func:`load_model` uses this only when the tree is edited.
    """
    path = path.resolve()
    if path in _ancestors:
        raise ConfigError(f"circular MJCF include: {path}")
    try:
        root = ElementTree.parse(path).getroot()
    except (OSError, ElementTree.ParseError) as error:
        raise ConfigError(f"cannot read the MJCF {path}: {error}") from None
    for element in root.iter():
        if element.tag != "include" and "file" in element.attrib:
            asset = (path.parent / element.get("file")).resolve()
            if not asset.is_file():
                raise ConfigError(f"{path}: asset file {asset} does not exist")
            element.set("file", str(asset))

    def expand(parent: ElementTree.Element) -> None:
        for child in list(parent):
            if child.tag != "include":
                expand(child)
                continue
            nested = expanded_mjcf(path.parent / child.get("file", ""), (*_ancestors, path))
            index = list(parent).index(child)
            parent.remove(child)
            for offset, element in enumerate(list(nested)):
                parent.insert(index + offset, element)

    expand(root)
    return root


def remove_sdk_hands(root: ElementTree.Element) -> None:
    """Drop the hands built into the SDK MJCF of a modular wrist (A and M v1.2) and their finger coupling.

    The plant mounts the RB gripper from its own MJCF there (P4.04), and the SDK left hand swaps its two finger
    positions. The palms (``EE_BODY_*``) and fingers (``ee_finger_*``) are sibling bodies, so both go. Only for
    a modular wrist: M v1.3's built-in end effector uses the same finger names and is part of the robot
    (:func:`load_model` refuses it).
    """
    for parent in root.iter():
        for child in list(parent):
            name = child.get("name", "")
            if child.tag == "body" and name.startswith(("EE_BODY_", "ee_finger_")):
                parent.remove(child)
            elif child.tag == "joint" and any("gripper" in child.get(key, "") for key in ("joint1", "joint2")):
                parent.remove(child)


def compile_mjcf_tree(root: ElementTree.Element) -> mujoco.MjModel:
    """Compile an :func:`expanded_mjcf` tree (its asset paths are absolute, so no base directory is needed)."""
    import mujoco

    try:
        return mujoco.MjModel.from_xml_string(ElementTree.tostring(root, encoding="unicode"))
    except ValueError as error:
        raise ConfigError(f"MuJoCo cannot compile the edited MJCF: {error}") from None


def load_model(model: ModelId, root: Path | None = None, *, keep_sdk_hands: bool = True,
               gripper: bool = False) -> mujoco.MjModel:
    """The MJCF of ``model`` as an ``mjModel``.

    With ``keep_sdk_hands`` (the default) the file is loaded unchanged, exactly as Core's ``mj_loadXML`` loads it.
    Without, the SDK hands are removed first (:func:`remove_sdk_hands`); only models with a modular wrist have
    them (``RBY1ModelConfig.modular_gripper_supported``), so this is refused for the others.

    ``gripper`` makes the hands an RB gripper the plant drives (:mod:`rby1_sim.mujoco.gripper`): a modular wrist's
    left hand takes the right hand's finger frames, and each hand's driven finger gets a position actuator. Only
    for the registered models with a modular or a built-in gripper; not together with removing the hands.
    """
    import mujoco

    path = resolve_mjcf(model, root)
    if gripper:
        return _load_gripper_model(model, path, keep_sdk_hands)
    if keep_sdk_hands:
        try:
            return mujoco.MjModel.from_xml_path(str(path))
        except ValueError as error:
            raise ConfigError(f"MuJoCo cannot load {path}: {error}") from None
    if model not in registry.registered_models() or not registry.model_config(model).modular_gripper_supported:
        raise ConfigError(f"{model.display_name} has no detachable SDK hands to remove")
    tree = expanded_mjcf(path)
    remove_sdk_hands(tree)
    return compile_mjcf_tree(tree)


def _load_gripper_model(model: ModelId, path: Path, keep_sdk_hands: bool) -> mujoco.MjModel:
    from rby1_sim.mujoco import gripper as rb_gripper

    if not keep_sdk_hands:
        raise ConfigError("the RB gripper is made from the SDK hands: do not remove them (keep_sdk_hands=True)")
    config = registry.model_config(model) if model in registry.registered_models() else None
    if config is None or not (config.modular_gripper_supported or config.integrated_gripper):
        raise ConfigError(f"{model.display_name} has no RB gripper the MuJoCo plant can drive")
    tree = expanded_mjcf(path)
    if config.modular_gripper_supported:
        rb_gripper.use_right_finger_frames(tree)
    rb_gripper.add_finger_drives(tree)
    return compile_mjcf_tree(tree)


# --------------------------------------------------------------------------------------------------------------------
# Binding
# --------------------------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class JointBinding:
    """Where one Core joint lives in an ``mjModel`` (Core's ``MujocoJointBinding``)."""

    name: str  # the Core joint name, which is also the MJCF joint name
    actuator: int  # index into mjData.ctrl
    joint: int  # index into the model's joints
    qpos_address: int  # mjModel.jnt_qposadr of the joint
    dof_address: int  # mjModel.jnt_dofadr of the joint
    velocity_command: bool  # Core commands this joint by velocity (the wheels)


def _direct_torque_defect(m: mujoco.MjModel, actuator: int) -> str:
    """Empty when ``actuator`` turns ctrl into the same joint torque, else what is wrong (Core's
    ``DirectTorqueActuatorDefect``, check for check)."""
    import mujoco

    if m.actuator_trntype[actuator] != mujoco.mjtTrn.mjTRN_JOINT:
        return "its transmission is not a joint"
    joint = int(m.actuator_trnid[actuator, 0])
    if not 0 <= joint < m.njnt:
        return "it has no joint"
    if m.jnt_type[joint] not in (mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE):
        return f"joint '{m.joint(joint).name}' is not a hinge or slide joint"
    if tuple(m.actuator_gear[actuator]) != (1.0, 0.0, 0.0, 0.0, 0.0, 0.0):
        return "its gear is not (1 0 0 0 0 0)"
    if m.actuator_dyntype[actuator] != mujoco.mjtDyn.mjDYN_NONE:
        return "it has activation dynamics"
    if m.actuator_gaintype[actuator] != mujoco.mjtGain.mjGAIN_FIXED or m.actuator_gainprm[actuator, 0] != 1.0:
        return "its gain is not the fixed gain 1 of a <motor>"
    if m.actuator_biastype[actuator] != mujoco.mjtBias.mjBIAS_NONE:
        return "it has a bias force"
    return ""


def bind_actuators(m: mujoco.MjModel, entry: MjcfModel, model_name: str = "") -> tuple[JointBinding, ...]:
    """Bind every Core joint of ``entry`` to its actuator in ``m`` and the joint it drives, in Core's joint order.

    Core's ``MapActuators`` and ``BindMujocoJoints``: raises MismatchError (exit 4) naming every actuator the model
    lacks, or the first actuator that is not a direct joint torque. The joint names are not checked here; see
    :func:`check_joint_names`.
    """
    import mujoco

    label = model_name or str(entry.relative_path)
    actuators = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, name) for name in entry.actuator_names]
    missing = [name for name, index in zip(entry.actuator_names, actuators) if index < 0]
    if missing:
        raise MismatchError(f"[MuJoCo plant] actuators of {label}: no match for {', '.join(missing)}")
    bindings = []
    for name, actuator in zip(entry.joint_names, actuators):
        defect = _direct_torque_defect(m, actuator)
        if defect:
            raise MismatchError(f"[MuJoCo plant] {label}: actuator '{m.actuator(actuator).name}' must apply ctrl as "
                                f"the joint torque, but {defect}")
        joint = int(m.actuator_trnid[actuator, 0])
        bindings.append(JointBinding(name, actuator, joint, int(m.jnt_qposadr[joint]), int(m.jnt_dofadr[joint]),
                                     name in entry.velocity_joints))
    return tuple(bindings)


def check_joint_names(m: mujoco.MjModel, bindings: Sequence[JointBinding], model_name: str) -> None:
    """Raise MismatchError (exit 4) for the first actuator that drives a joint without the Core joint name.

    Core checks this last, in the ``MujocoServoStepper`` constructor, after the step options and the joint physics.
    """
    for binding in bindings:
        if m.joint(binding.joint).name != binding.name:
            raise MismatchError(f"[MuJoCo plant] {model_name}: actuator '{m.actuator(binding.actuator).name}' drives "
                                f"joint '{m.joint(binding.joint).name}', expected '{binding.name}'")


def bind_joints(m: mujoco.MjModel, entry: MjcfModel, model_name: str = "") -> tuple[JointBinding, ...]:
    """:func:`bind_actuators` and then :func:`check_joint_names`: every check that the MJCF fits Core's joints.

    Raises MismatchError (exit 4) naming every actuator the model lacks, or the first actuator that is not a direct
    joint torque or drives a joint without the Core joint name.
    """
    bindings = bind_actuators(m, entry, model_name)
    check_joint_names(m, bindings, model_name or str(entry.relative_path))
    return bindings
