# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Control JSON joint physics -> ``mjModel`` (plan task P4.02), the mapping of Core's MuJoCo (P2.21).

rby1 Core writes the control JSON's joint physics into its own MuJoCo model before the first step
(``ToMujocoJointPhysics`` and ``ApplyMujocoJointPhysics`` in Core's ``hardware/sim``). The Python MuJoCo plant
writes the same values into the same places, so both MuJoCo plants step one model:

.. code-block:: text

    per Core joint j, bound by name (rby1_sim.mujoco.mjcf.bind_joints), dof = jnt_dofadr[actuator_trnid[a_j, 0]]
      dof_armature[dof]     = physics.armature                            every friction model
      dof_frictionloss[dof] = physics.dynamic_friction   (engine)  else 0  static_friction has no MuJoCo term
      dof_damping[dof]      = physics.viscous_friction   (engine)  else 0
      actuator_ctrllimited[a_j] = actuator_forcelimited[a_j] = jnt_actfrclimited[joint_j] = 0
    then mj_setConst (dof_invweight0 and the other qpos0 constants depend on the armature) and mj_resetData

``ctrlrange`` keeps its MJCF value; with ``ctrllimited`` off MuJoCo ignores it, so a torque reaches the joint
unclipped (Core's driver, not the engine, clips). The timestep must be the control JSON's ``dt`` and the
integrator must not be RK4 (Core's ``CheckMujocoStepOptions``): one physics step is one Core tick, and the
plant steps with mj_step1/mj_step2.

:func:`physics_dump` reads the result back as a ``rby1.sim.physics`` 1.0 document, the contract of Core's
``app_main sim --dump-physics``; the two documents of one control JSON and MJCF are equal number for number
(tests/mujoco_plant). With no control JSON (Core's built-in legacy parameters) the MJCF values are kept, as in Core.
"""
from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any

from rby1_sim.common.errors import ConfigError
from rby1_sim.models.control import CONTROL_PERIOD_S, EffectiveControl
from rby1_sim.models.registry import ModelId
from rby1_sim.models.torque_plant import engine_joint_physics
from rby1_sim.mujoco.mjcf import (
    JointBinding,
    MjcfModel,
    bind_actuators,
    check_joint_names,
    load_model,
    mjcf_model,
)

if TYPE_CHECKING:
    import mujoco

__all__ = [
    "PHYSICS_CONTRACT",
    "PHYSICS_VERSION",
    "MujocoJointPhysics",
    "PlantModel",
    "apply_joint_physics",
    "check_step_options",
    "load_plant_model",
    "mujoco_joint_physics",
    "physics_dump",
]

# Core's --dump-physics contract (core/sim/config/README.md "Physics dump"); this module writes the version it
# implements and is compared with Core's documents of the same version.
PHYSICS_CONTRACT = "rby1.sim.physics"
PHYSICS_VERSION = "1.0"

_INTEGRATOR_NAMES = {0: "Euler", 1: "RK4", 2: "implicit", 3: "implicitfast"}  # mjtIntegrator, as Core names them


@dataclass(frozen=True)
class MujocoJointPhysics:
    """One joint's physics as MuJoCo applies it (Core's ``MujocoJointPhysics``)."""

    armature: float  # dof_armature [kg*m^2]
    frictionloss: float  # dof_frictionloss [N*m], dry friction as a constraint
    damping: float  # dof_damping [N*m*s/rad], integrated implicitly by Euler


def mujoco_joint_physics(control: EffectiveControl, joint_names: Sequence[str]) -> tuple[MujocoJointPhysics, ...]:
    """The MuJoCo physics of each named joint (DEC-03): armature always, friction only with friction model
    ``engine`` (``dynamic_friction`` as frictionloss, ``viscous_friction`` as damping)."""
    physics = engine_joint_physics(control)
    unknown = [name for name in joint_names if name not in physics]
    if unknown:
        raise ConfigError(f"control JSON {control.source.name} has no joint {', '.join(unknown)}")
    return tuple(MujocoJointPhysics(physics[name].armature, physics[name].dynamic_friction,
                                    physics[name].viscous_friction) for name in joint_names)


def check_step_options(m: mujoco.MjModel, dt: float, model_name: str) -> None:
    """Refuse (exit 3) a model the plant cannot step one Core tick at a time with mj_step1/mj_step2."""
    if _INTEGRATOR_NAMES.get(int(m.opt.integrator)) == "RK4":
        raise ConfigError(f"[MuJoCo plant] {model_name}: integrator RK4 is not supported (the plant applies the "
                          "torque between mj_step1 and mj_step2, which RK4 does not support); use Euler, implicit or "
                          "implicitfast")
    if float(m.opt.timestep) != dt:
        raise ConfigError(f"[MuJoCo plant] {model_name}: timestep {m.opt.timestep!r} s differs from the control "
                          f"period {dt!r} s; one physics step must be one Core tick")


def apply_joint_physics(m: mujoco.MjModel, d: mujoco.MjData, bindings: Sequence[JointBinding],
                        physics: Sequence[MujocoJointPhysics]) -> None:
    """Write ``physics`` (in binding order) into ``m`` before the first step and let ctrl through unclipped.

    Then mj_setConst and mj_resetData, as Core does; the caller runs exactly one mj_forward before the first step
    (a second one already changes the trajectory).
    """
    import mujoco

    if len(physics) != len(bindings):
        raise ValueError(f"{len(physics)} joint physics for {len(bindings)} joints")
    for binding, joint_physics in zip(bindings, physics):
        m.dof_armature[binding.dof_address] = joint_physics.armature
        m.dof_frictionloss[binding.dof_address] = joint_physics.frictionloss
        m.dof_damping[binding.dof_address] = joint_physics.damping
        m.actuator_ctrllimited[binding.actuator] = 0
        m.actuator_forcelimited[binding.actuator] = 0
        m.jnt_actfrclimited[binding.joint] = 0
    mujoco.mj_setConst(m, d)
    # mj_setConst leaves its qpos0 evaluation in d; reset so the first step starts from a fresh mjData.
    mujoco.mj_resetData(m, d)


def _parameters(control: EffectiveControl | None) -> dict[str, Any]:
    if control is None:
        return {"source": "built_in_legacy", "file": None, "effective_sha256": None, "overrides": 0}
    return {"source": "control_json", "file": control.source.name, "effective_sha256": control.sha256,
            "overrides": len(control.overrides)}


def physics_dump(m: mujoco.MjModel, bindings: Sequence[JointBinding], *, model: ModelId,
                 control: EffectiveControl | None) -> dict[str, Any]:
    """The physics ``m`` steps with as a ``rby1.sim.physics`` 1.0 document, key for key as Core writes it.

    Numbers are Python floats (binary64), read back from ``m``; ``json.dumps`` writes each as its shortest
    round-trip decimal, as Core does, so a reader gets every bit.
    """
    import mujoco

    joints = []
    for binding in bindings:
        dof, actuator = binding.dof_address, binding.actuator
        joints.append({
            "name": binding.name,
            "mjcf_joint": m.joint(binding.joint).name,
            "actuator": m.actuator(actuator).name,
            "command": "velocity" if binding.velocity_command else "position",
            "armature": float(m.dof_armature[dof]),
            "frictionloss": float(m.dof_frictionloss[dof]),
            "damping": float(m.dof_damping[dof]),
            "ctrllimited": bool(m.actuator_ctrllimited[actuator]),
            "ctrlrange": [float(value) for value in m.actuator_ctrlrange[actuator]],
            "forcelimited": bool(m.actuator_forcelimited[actuator]),
            "actfrclimited": bool(m.jnt_actfrclimited[binding.joint]),
        })
    return {
        "contract": PHYSICS_CONTRACT,
        "version": PHYSICS_VERSION,
        "robot": model.robot,
        "model_version": model.version,
        "parameters": _parameters(control),
        "joint_physics": "mjcf" if control is None else "control_json",
        "mujoco_version": mujoco.mj_versionString(),
        "timestep": float(m.opt.timestep),
        "integrator": _INTEGRATOR_NAMES.get(int(m.opt.integrator), "unknown"),
        "gravity": [float(value) for value in m.opt.gravity],
        "joints": joints,
    }


@dataclass
class PlantModel:
    """A robot model ready for its first step: the joint physics applied, ctrl unclipped, one mj_forward to go.

    Not frozen: ``model`` and ``data`` are MuJoCo's mutable structures, which the plant steps.
    """

    entry: MjcfModel
    model: mujoco.MjModel
    data: mujoco.MjData
    bindings: tuple[JointBinding, ...]
    control: EffectiveControl | None

    def physics_dump(self) -> dict[str, Any]:
        return physics_dump(self.model, self.bindings, model=self.entry.model, control=self.control)


def load_plant_model(model: ModelId, control: EffectiveControl | None, *, root: Path | None = None,
                     keep_sdk_hands: bool = True, gripper: bool = False) -> PlantModel:
    """Load ``model``'s MJCF below ``root`` (default: the image's), bind it and apply ``control``'s joint physics.

    The checks run in Core's order (``MakeStepper``, then the ``MujocoServoStepper`` constructor), so a model with
    several defects exits with Core's code: bind the actuators (exit 4 on a missing or non-torque actuator), check
    the step options (exit 3), apply the physics, check the joint names (exit 4). ``control`` None keeps the MJCF
    physics (Core's built-in legacy parameters) and checks the timestep against the control period. The control
    JSON must be ``model``'s own (``load_control`` checks that). ``gripper`` adds the driven RB gripper
    (:func:`rby1_sim.mujoco.mjcf.load_model`); the Core joints bind and step as without it.
    """
    import mujoco

    entry = mjcf_model(model)
    if control is not None and (control.document["robot"], control.document["model_version"]) != (
            model.robot, model.version):
        raise ConfigError(f"control JSON {control.source.name} is for robot {control.document['robot']} "
                          f"v{control.document['model_version']}, not {model.display_name}")
    m = load_model(model, root, keep_sdk_hands=keep_sdk_hands, gripper=gripper)
    d = mujoco.MjData(m)
    label = str(entry.relative_path)
    bindings = bind_actuators(m, entry, label)
    check_step_options(m, float(control.document["dt"]) if control is not None else CONTROL_PERIOD_S, label)
    if control is not None:
        apply_joint_physics(m, d, bindings, mujoco_joint_physics(control, entry.joint_names))
    check_joint_names(m, bindings, label)
    return PlantModel(entry, m, d, bindings, control)
