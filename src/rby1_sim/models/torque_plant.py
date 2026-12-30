# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""What a torque-only plant takes from the control JSON (plan task P3.02, DEC-03, plant protocol spec 11).

In torque mode Core runs the servo and sends the joint torque ``ff`` (``tau_drive`` plus, with friction model
``torque``, Core's friction). The plant applies it unchanged as the joint effort. It only refuses a command that
no healthy Core can send:

.. code-block:: text

    bound_i = torque_limit_i + fc_i + fv_i * v_max_i,   v_max_i = 1.5 * URDF velocity limit_i
    fault if  !isfinite(ff_i)  or  |ff_i| > bound_i

and it sets the engine's own effort limit to at least ``bound_i``, so the engine never clips a command that
passed the check. The engine applies the joint physics of the same document: armature always, friction only
with friction model ``engine`` (DEC-03).

``v_max`` comes from the URDF Core loads as its default dynamics model (:func:`core_default_urdf`), not from the
engine asset: an asset's joint speed limit may differ from the URDF (Model A v1.2 ``right_arm_6`` and the wheels),
and a looser ``v_max`` would loosen the bound. A joint whose URDF has no velocity limit (the Model M wheels are
``continuous`` joints without ``<limit>``) takes the asset's; :func:`safety_velocity_limits` makes that choice and
names the joints where the two differ.

Engine-neutral: the Isaac plant (P3.02) and the MuJoCo plant (P4) use the same checks, and the same HELLO identity
(:func:`plant_identity`) and ACK friction check (:func:`friction_model_check`).
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ElementTree
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path, PurePosixPath

import numpy as np

from rby1_sim.common.core_link import PlantIdentity
from rby1_sim.common.errors import MismatchError
from rby1_sim.models import registry
from rby1_sim.models.control import CONTROL_PERIOD_S, IMAGE_EXE_DIR, EffectiveControl
from rby1_sim.models.registry import ModelId

__all__ = [
    "EngineJointPhysics",
    "SafetyBound",
    "SafetyVelocityLimits",
    "VelocityLimitMismatch",
    "core_default_urdf",
    "core_urdf_relative_path",
    "core_urdf_velocity_limits",
    "engine_joint_physics",
    "float32_at_least",
    "friction_model_check",
    "plant_identity",
    "safety_velocity_limits",
    "urdf_velocity_limits",
]

# Relative difference below which an asset's joint speed limit counts as the URDF's: the assets store deg/s as
# float32 and some round the URDF value (Model M v1.3 head_1: 179.9087 deg/s in the URDF, 180 in the asset).
VELOCITY_LIMIT_RELATIVE_TOLERANCE = 1e-3


@dataclass(frozen=True)
class EngineJointPhysics:
    """The joint physics an engine applies to one joint (control JSON units).

    The friction terms are zero unless the control JSON's friction model is ``engine``: with ``torque`` Core adds
    friction to the commanded torque, with ``none`` there is none (DEC-03).
    """

    name: str
    armature: float  # [kg*m^2]
    static_friction: float  # [N*m]
    dynamic_friction: float  # [N*m]
    viscous_friction: float  # [N*m*s/rad]


def engine_joint_physics(control: EffectiveControl) -> dict[str, EngineJointPhysics]:
    """Every joint of the control JSON, by name, as the engine must apply it."""
    physics = {}
    for joint in control.joints():
        friction = control.engine_friction(joint.name)
        physics[joint.name] = EngineJointPhysics(joint.name, joint.armature, friction.static, friction.dynamic,
                                                 friction.viscous)
    return physics


def core_default_urdf(control: EffectiveControl, exe_dir: Path = IMAGE_EXE_DIR) -> Path:
    """The URDF Core loads as its default dynamics model, installed with ``app_main``:
    ``<exe_dir>/models/rby1<robot>/urdf/model_v<version>.urdf`` (UB, built without a version: ``model.urdf``)."""
    return exe_dir / core_urdf_relative_path(control.document["robot"], control.document["model_version"])


def core_urdf_relative_path(robot: str, version: str) -> PurePosixPath:
    """:func:`core_default_urdf` relative to Core's install directory (a host copy of it needs only this file)."""
    file_name = "model.urdf" if robot == "ub" else f"model_v{version}.urdf"
    return PurePosixPath("models") / f"rby1{robot}" / "urdf" / file_name


def urdf_velocity_limits(path: Path) -> dict[str, float | None]:
    """``<limit velocity>`` [rad/s for revolute joints] of every joint of a URDF, by joint name; ``None`` for a
    joint without one (a ``continuous`` joint may leave out ``<limit>``, as the Model M wheels do).

    Raises ``FileNotFoundError`` for a missing file and ``ValueError`` for one that is not a URDF.
    """
    try:
        root = ElementTree.parse(path).getroot()
    except ElementTree.ParseError as error:
        raise ValueError(f"{path} is not valid XML: {error}") from None
    if root.tag != "robot":
        raise ValueError(f"{path} is not a URDF (root element <{root.tag}>)")
    limits: dict[str, float | None] = {}
    for joint in root.iter("joint"):
        limit = joint.find("limit")
        text = None if limit is None else limit.get("velocity")
        if text is None:
            limits[joint.get("name")] = None
            continue
        value = float(text)
        if not (math.isfinite(value) and value > 0.0):
            raise ValueError(f"{path}: joint {joint.get('name')} has velocity limit {value!r}")
        limits[joint.get("name")] = value
    return limits


def core_urdf_velocity_limits(control: EffectiveControl, exe_dir: Path = IMAGE_EXE_DIR) -> dict[str, float | None]:
    """The URDF velocity limits [rad/s] of :func:`core_default_urdf` for the joints of ``control``, in its order
    (``None``: the URDF joint has no velocity limit).

    A Core install without the URDF or a URDF without a joint of ``control`` cannot give the safety bound (exit 4,
    like a Core image without control files).
    """
    path = core_default_urdf(control, exe_dir)
    try:
        limits = urdf_velocity_limits(path)
    except FileNotFoundError:
        raise MismatchError(f"no URDF at {path}: the torque plant takes each joint's velocity limit for its safety "
                            "bound from the URDF installed with rby1 core; use a complete Core install") from None
    missing = [name for name in control.joint_names if name not in limits]
    if missing:
        raise MismatchError(f"{path} has no joint {', '.join(missing)}: the URDF does not match the control JSON "
                            f"{control.source.name}")
    return {name: limits[name] for name in control.joint_names}


@dataclass(frozen=True)
class VelocityLimitMismatch:
    """A joint whose engine asset speed limit differs from its URDF velocity limit [rad/s]."""

    name: str
    urdf: float
    asset: float

    def __str__(self) -> str:
        return f"{self.name} URDF {math.degrees(self.urdf):.6g} deg/s, asset {math.degrees(self.asset):.6g} deg/s"


@dataclass(frozen=True)
class SafetyVelocityLimits:
    """The velocity limit [rad/s] the safety bound takes per joint, and where it differs from the asset.

    ``limits`` is the URDF limit, or the asset's joint speed limit for a joint whose URDF has none
    (``from_asset``). ``mismatches`` lists joints whose asset limit differs from the URDF limit; the bound keeps
    the URDF limit for them.
    """

    limits: Mapping[str, float]
    from_asset: tuple[str, ...]
    mismatches: tuple[VelocityLimitMismatch, ...]


def safety_velocity_limits(joint_names: Sequence[str], urdf: Mapping[str, float | None],
                           asset: Mapping[str, float],
                           relative_tolerance: float = VELOCITY_LIMIT_RELATIVE_TOLERANCE) -> SafetyVelocityLimits:
    """Pick each joint's velocity limit for the safety bound: the URDF's (absent or ``None``: the asset's)."""
    limits, from_asset, mismatches, unknown = {}, [], [], []
    for name in joint_names:
        urdf_limit, asset_limit = urdf.get(name), asset.get(name)
        if urdf_limit is not None:
            limits[name] = float(urdf_limit)
            if asset_limit is not None and not math.isclose(asset_limit, urdf_limit, rel_tol=relative_tolerance):
                mismatches.append(VelocityLimitMismatch(name, float(urdf_limit), float(asset_limit)))
        elif asset_limit is not None:
            limits[name] = float(asset_limit)
            from_asset.append(name)
        else:
            unknown.append(name)
    if unknown:
        raise ValueError(f"no velocity limit for {', '.join(unknown)} in the URDF or the asset: the safety bound "
                         "needs one for every joint")
    return SafetyVelocityLimits(limits, tuple(from_asset), tuple(mismatches))


def float32_at_least(values: np.ndarray) -> np.ndarray:
    """The smallest float32 values that are not below ``values``.

    Engines store effort limits as float32. Rounding a binary64 bound to the nearest float32 can land below it,
    and the engine would then clip a command the check let through.
    """
    values = np.asarray(values, dtype=np.float64)
    rounded = values.astype(np.float32)
    below = rounded.astype(np.float64) < values
    rounded[below] = np.nextafter(rounded[below], np.float32(np.inf))
    return rounded


class SafetyBound:
    """The spec 11 check of Core's commanded joint torques, in Core joint order.

    :meth:`check` runs once per physics step: it allocates nothing and takes no lock. The masks and the message
    of a failed check are cold-path work.
    """

    def __init__(self, joint_names: Sequence[str], bounds: np.ndarray):
        self.joint_names = tuple(joint_names)
        self.bounds = np.array(bounds, dtype=np.float64)
        if self.bounds.shape != (len(self.joint_names),):
            raise ValueError(f"{len(self.joint_names)} joints but {self.bounds.shape} bounds")
        if not (np.all(np.isfinite(self.bounds)) and np.all(self.bounds > 0.0)):
            raise ValueError("every safety bound must be a positive finite torque")
        self.bounds.flags.writeable = False
        count = len(self.joint_names)
        self._magnitude = np.empty(count)
        self._finite = np.empty(count, dtype=bool)
        self._over = np.empty(count, dtype=bool)

    @classmethod
    def from_control(cls, control: EffectiveControl, velocity_limits: Mapping[str, float]) -> SafetyBound:
        """Bounds of every joint in Core's order; ``velocity_limits`` holds each joint's URDF limit [rad/s]."""
        missing = [name for name in control.joint_names if name not in velocity_limits]
        if missing:
            raise ValueError(f"no velocity limit for {', '.join(missing)}: the safety bound needs the URDF velocity "
                             "limit of every joint")
        bounds = [control.safety_torque_bound(name, float(velocity_limits[name])) for name in control.joint_names]
        return cls(control.joint_names, np.array(bounds))

    def check(self, torque: np.ndarray) -> bool:
        """True when every torque is finite and within its bound. Allocation-free."""
        np.isfinite(torque, out=self._finite)
        np.abs(torque, out=self._magnitude)
        # NaN compares false here; the finite mask catches it.
        np.greater(self._magnitude, self.bounds, out=self._over)
        return bool(self._finite.all()) and not self._over.any()

    @property
    def over_bound(self) -> np.ndarray:
        """Joints whose last checked torque broke the bound (finite but too large)."""
        return self._over & self._finite

    @property
    def non_finite(self) -> np.ndarray:
        """Joints whose last checked torque was NaN or +/-inf."""
        return ~self._finite

    def describe(self, torque: np.ndarray) -> str:
        """The offending joints of the last check with value and bound (spec 11, item 3)."""
        parts = []
        for index in np.flatnonzero(self.over_bound | self.non_finite):
            parts.append(f"{self.joint_names[index]} {float(torque[index])!r} N*m (bound "
                         f"{float(self.bounds[index]):.6g} N*m)")
        return "; ".join(parts)

    def engine_effort_limits(self) -> np.ndarray:
        """Engine effort limits (float32) that let every torque within the bound through unclipped."""
        return float32_at_least(self.bounds)


def plant_identity(model: ModelId, control: EffectiveControl | None, plant_kind: str) -> PlantIdentity:
    """What a torque plant that simulates ``model`` claims in HELLO (spec 5.2).

    With ``control`` HELLO carries its effective sha256 and the plant claims engine friction exactly when the
    document's friction model is ``engine`` (the engine applies the joint friction then, DEC-03). Without it (tools,
    tests) the plant claims engine friction, the default friction model, with no digest. ``plant_kind`` is the log
    label (``isaac``, ``mujoco``).
    """
    config = registry.model_config(model)
    major, minor = (int(part) for part in model.version.split("."))
    engine_friction = True if control is None else control.friction_model == "engine"
    digest = bytes(32) if control is None else bytes.fromhex(control.sha256)
    return PlantIdentity(robot=model.robot.upper(), model_version=(major, minor),
                         joint_names=tuple(config.cpp_joint_names), dt_ns=round(CONTROL_PERIOD_S * 1e9),
                         engine_friction=engine_friction, control_json_sha256=digest, plant_kind=plant_kind)


def friction_model_check(control: EffectiveControl) -> Callable[[object], None]:
    """The link's ``configure_friction``: the ACK's friction model must be the one the plant applied (spec 5.3).

    A torque plant writes the engine friction of its control JSON into the engine before the first step and cannot
    switch it while it runs, so an ACK with another friction model ends the run with exit 4: Core and the plant
    were given different control JSON documents. The argument is the ACK's ``FrictionModel`` (an enum whose name
    is the model, upper case).
    """
    def check(friction) -> None:
        core_model = friction.name.lower()
        if core_model != control.friction_model:
            raise MismatchError(
                f"rby1 core runs friction model '{core_model}', but this plant applied '{control.friction_model}' "
                f"from {control.source} (effective sha256 {control.sha256}) and cannot change it while it runs: "
                "give Core and the plant the same control JSON and overrides")

    return check
