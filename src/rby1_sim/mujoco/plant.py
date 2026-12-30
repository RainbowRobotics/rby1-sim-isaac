# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The MuJoCo torque plant (plan task P4.03): apply rby1 Core's joint torques unchanged, one Core tick per step.

In torque mode Core runs the joint servo and sends one torque per joint and tick (plant protocol v1). The plant
checks it against the safety bound of spec 11 (:class:`~rby1_sim.models.torque_plant.SafetyBound`) and applies it:

.. code-block:: text

    state k    q = qpos of each Core joint, v = (q - q_prev) / dt, T = the torque applied in the step before
    command k  tau (Core joint order)
    step       mj_step1; qfrc_applied[dof_j] = tau_j (no clip); mj_step2  ->  state k + 1

That is the step of Core's own MuJoCo (``MujocoServoStepper``: mj_step1, driver, ``ctrl = tau``, mj_step2) with the
driver on the other side of the link. The plant writes ``qfrc_applied`` and leaves ``ctrl`` at 0: MuJoCo adds both
to the same generalized force, and the Core actuators are gear-1 motors without limits (P4.02), so the two paths
give the same trajectory bit for bit (tests/mujoco_plant/test_mujoco_torque_plant.py) while ``qfrc_applied``
keeps the plant independent of the MJCF's actuator limits.

A hinge's ``qpos`` is not wrapped in MuJoCo, so the wheels report a multi-turn position without the unwrap the Isaac
plant needs. ``V`` is the raw one-step difference of spec 7.1 (informative; Core estimates velocity from ``P``).
After construction a step makes no numpy array: indices, state buffers, ``dt`` and MuJoCo's array views are
made once, and the step uses only the ``out=`` and in-place forms that numpy runs without a temporary. Python's
own objects (the step counter) and the MuJoCo binding calls keep a small overhead that is not an array.
"""
from __future__ import annotations

from collections.abc import Mapping, Sequence
from typing import TYPE_CHECKING

import numpy as np

from rby1_sim.common.errors import ConfigError
from rby1_sim.models.control import EffectiveControl
from rby1_sim.models.torque_plant import SafetyBound

if TYPE_CHECKING:
    from rby1_sim.mujoco.physics import PlantModel

__all__ = [
    "MujocoTorquePlant",
    "mujoco_safety_bound",
    "safety_bound_velocity_limits",
]


def safety_bound_velocity_limits(control: EffectiveControl,
                                 urdf_limits: Mapping[str, float | None]) -> dict[str, float]:
    """The velocity limit [rad/s] each joint's safety bound takes: the URDF limit of Core's install.

    MuJoCo has no joint speed limit to fall back on, unlike the Isaac asset. A joint whose URDF has none (the Model
    M wheels are ``continuous`` joints without ``<limit>``) takes 0 when Core cannot add viscous friction to its
    torque (friction model other than ``torque``, or ``torque_mode_friction`` off): Core's command for it is then at
    most ``torque_limit``, and the bound ``torque_limit + fc`` still lets every healthy command through. Such a
    joint with torque-mode viscous friction has no finite bound: exit 3.
    """
    limits: dict[str, float] = {}
    unbounded = []
    for joint in control.joints():
        limit = urdf_limits.get(joint.name)
        if limit is not None:
            limits[joint.name] = float(limit)
        elif control.friction_model == "torque" and joint.torque_mode_friction and joint.viscous_friction != 0.0:
            unbounded.append(joint.name)
        else:
            limits[joint.name] = 0.0
    if unbounded:
        raise ConfigError(f"no URDF velocity limit for {', '.join(unbounded)}, whose torque carries Core's viscous "
                          f"friction (friction model 'torque'): the safety bound of {control.source.name} has no "
                          "finite value; use friction model 'engine' or 'none' for them, or a URDF with a limit")
    return limits


def mujoco_safety_bound(control: EffectiveControl, urdf_limits: Mapping[str, float | None]) -> SafetyBound:
    """The spec 11 bound of every joint of ``control`` (Core order) with :func:`safety_bound_velocity_limits`."""
    return SafetyBound.from_control(control, safety_bound_velocity_limits(control, urdf_limits))


def _in_range(indices: np.ndarray, size: int) -> bool:
    return bool(((indices >= 0) & (indices < size)).all())


class MujocoTorquePlant:
    """A loaded robot model (:func:`~rby1_sim.mujoco.physics.load_plant_model`) stepped with Core's torques.

    ``position``, ``velocity`` and ``applied_torque`` are the state the plant reports (Core joint order); they are
    owned buffers, updated in place by :meth:`step` and :meth:`reset`. ``model`` and ``data`` stay MuJoCo's, for a
    viewer or a scene inspection; the plant writes only ``qfrc_applied`` of the Core joints' dofs (the free base and
    a gripper's dofs keep 0).

    Not thread-safe: the physics loop owns it.
    """

    def __init__(self, plant_model: PlantModel):
        import mujoco

        self._mujoco = mujoco
        self.plant_model = plant_model
        self.model, self.data = plant_model.model, plant_model.data
        bindings = plant_model.bindings
        self.joint_names: tuple[str, ...] = tuple(binding.name for binding in bindings)
        count = len(bindings)
        self._qpos_index = np.array([binding.qpos_address for binding in bindings], dtype=np.intp)
        self._dof_index = np.array([binding.dof_address for binding in bindings], dtype=np.intp)
        # The step gathers with mode="clip", which would hide an index outside the arrays: refuse it here.
        if not (_in_range(self._qpos_index, self.model.nq) and _in_range(self._dof_index, self.model.nv)):
            raise ValueError("a joint binding addresses a qpos or dof outside the MuJoCo model")
        self.dt = float(self.model.opt.timestep)
        # A 0-d array: np.divide with a Python float converts it to an array on every call.
        self._dt_divisor = np.array(self.dt, dtype=np.float64)
        # The bindings' properties build a new numpy view object on every access; these stay valid as long as
        # ``data`` lives (mj_resetData keeps the buffers).
        self._qpos = self.data.qpos
        self._qfrc_applied = self.data.qfrc_applied
        self.position = np.zeros(count)
        self.velocity = np.zeros(count)
        self.applied_torque = np.zeros(count)
        self._previous_position = np.zeros(count)
        self.steps = 0
        # Exactly one mj_forward before the first step, as Core: a second one already changes the trajectory
        # (the constraint solver's warm start).
        mujoco.mj_forward(self.model, self.data)
        self._observe_first()

    @property
    def dof(self) -> int:
        return len(self.joint_names)

    @property
    def time(self) -> float:
        """Simulation time of the present state [s]."""
        return float(self.data.time)

    def step(self, torque: np.ndarray) -> None:
        """Apply ``torque`` [N*m, Core order] for one physics step, unclipped, and observe the new state.

        The caller has checked it (``SafetyBound.check``); the plant does not clip or filter it.
        """
        mujoco = self._mujoco
        np.copyto(self.applied_torque, torque)
        mujoco.mj_step1(self.model, self.data)
        self._qfrc_applied[self._dof_index] = self.applied_torque  # np.put would allocate a temporary here
        mujoco.mj_step2(self.model, self.data)
        self.steps += 1
        self._gather_position()
        np.subtract(self.position, self._previous_position, out=self.velocity)
        np.divide(self.velocity, self._dt_divisor, out=self.velocity)
        np.copyto(self._previous_position, self.position)

    def clear_applied_torque(self) -> None:
        """No torque applied yet (state 0 of a link reports zeros, spec 7.1)."""
        self.applied_torque.fill(0.0)

    def reset(self, joint_positions: Sequence[float] | np.ndarray | None = None) -> None:
        """Back to the model's start (``mj_resetData``), optionally with the Core joints at ``joint_positions``.

        Then one mj_forward, as at construction; time 0, no applied torque, velocity 0.
        """
        mujoco = self._mujoco
        mujoco.mj_resetData(self.model, self.data)
        if joint_positions is not None:
            q = np.asarray(joint_positions, dtype=np.float64)
            if q.shape != (self.dof,) or not np.isfinite(q).all():
                raise ValueError(f"joint_positions must hold {self.dof} finite positions in Core joint order")
            self._qpos[self._qpos_index] = q
        mujoco.mj_forward(self.model, self.data)
        self.steps = 0
        self._observe_first()

    def _gather_position(self) -> None:
        # The ndarray method with mode="clip" writes straight into ``out``; np.take, and mode="raise", first copy
        # ``out`` to a temporary on every call. The indices are MuJoCo's own addresses, so clipping never applies.
        self._qpos.take(self._qpos_index, out=self.position, mode="clip")

    def _observe_first(self) -> None:
        self._gather_position()
        np.copyto(self._previous_position, self.position)
        self.velocity.fill(0.0)
        self.applied_torque.fill(0.0)
