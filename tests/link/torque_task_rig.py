# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The real ``rby1_sim.isaac.task.RBY1Task`` without Isaac Sim, for the torque plant tests (P3.03).

Isaac Sim is stubbed (``tests/isaac_stubs.py``) and the robot is a scripted fake: joint positions in, applied
efforts out, engine effort limits kept. Import this module only in a subprocess: the stubs must not leak into
other tests.
"""
from __future__ import annotations

import sys
from collections.abc import Mapping
from pathlib import Path

import numpy as np

_REPO = Path(__file__).resolve().parents[2]
for _path in (_REPO / "src", _REPO / "tests"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import isaac_stubs  # noqa: E402

isaac_stubs.install()

from rby1_sim.isaac import task as task_module  # noqa: E402

# Real Isaac DOF order differs from the SDK order; a reversed order makes the joint_indices mapping do real work.
_ISAAC_ORDER_REVERSED = True


class FakeArticulationView:
    def __init__(self, dof_names: list[str], max_efforts: np.ndarray):
        self._dof_names = dof_names
        self._max_efforts = max_efforts
        self.max_effort_calls: list[np.ndarray] = []
        self.control_modes: list[tuple[str, list[int]]] = []

    def get_dof_index(self, name: str) -> int:
        return self._dof_names.index(name) if name in self._dof_names else -1

    def get_max_efforts(self) -> np.ndarray:
        return self._max_efforts.copy()

    def set_max_efforts(self, values, joint_indices=None) -> None:
        values = np.asarray(values)
        self.max_effort_calls.append(values.copy())
        self._max_efforts[0, joint_indices] = values[0]

    def switch_control_mode(self, mode: str, joint_indices=None) -> None:
        self.control_modes.append((mode, list(joint_indices)))


class FakeRobot:
    """Scripted joint positions in, applied efforts out; maxForce as float32 like Isaac's."""

    def __init__(self, sdk_joint_names: tuple[str, ...], velocity_limits: Mapping[str, float],
                 initial_max_effort: float = 80.0, extra_joint_names: tuple[str, ...] = ()):
        isaac_names = list(reversed(sdk_joint_names)) if _ISAAC_ORDER_REVERSED else list(sdk_joint_names)
        # Joints Core does not know (the gripper's fingers) sit between its own in Isaac's order.
        isaac_names[3:3] = extra_joint_names
        self.dof_names = isaac_names
        self.num_dof = len(isaac_names)
        self._articulation_view = FakeArticulationView(
            isaac_names, np.full((1, self.num_dof), initial_max_effort, dtype=np.float32))
        self.joint_velocity_limits = dict(velocity_limits)
        self._positions = np.zeros(self.num_dof, dtype=np.float64)
        self.efforts: list[np.ndarray] = []
        self.position_reads = self.velocity_reads = 0
        self.velocities = np.zeros(self.num_dof, dtype=np.float32)
        self.measured = np.zeros(self.num_dof, dtype=np.float32)
        self.target_updates: list[tuple[list[float], list[int]]] = []  # the positions and joints of each call

    def set_positions_sdk_order(self, joint_indices, q: np.ndarray) -> None:
        self._positions[joint_indices] = q

    def get_joint_positions(self, joint_indices=None) -> np.ndarray:
        self.position_reads += 1
        return self._positions.copy() if joint_indices is None else self._positions[joint_indices]

    def get_joint_velocities(self, joint_indices=None) -> np.ndarray:
        self.velocity_reads += 1
        return self.velocities.copy() if joint_indices is None else self.velocities[joint_indices]

    def get_measured_joint_efforts(self, joint_indices=None) -> np.ndarray:
        return self.measured.copy() if joint_indices is None else self.measured[joint_indices]

    def update_joint_position_targets(self, positions: np.ndarray, joint_indices: np.ndarray) -> bool:
        # Whether a target is written or skipped is RBY1Robot's own rule (tests/test_robot_joint_access.py).
        self.target_updates.append((np.asarray(positions).tolist(), np.asarray(joint_indices).tolist()))
        return True

    def set_joint_efforts(self, efforts: np.ndarray) -> None:
        self.efforts.append(np.array(efforts, dtype=np.float64))

    def set_world_pose(self, **_kwargs) -> None:
        pass

    def set_joint_positions(self, _positions) -> None:
        pass

    def set_joint_velocities(self, _velocities) -> None:
        pass


def build_task(core_link, control, *, robot_model: str = "m_v1.3", velocity_limits: Mapping[str, float],
               urdf_velocity_limits: Mapping[str, float | None] | None = None, gripper_server=None):
    """An RBY1Task on a FakeRobot, reset once (HELLO goes out at the first prepare_torque_step).

    With ``gripper_server`` the robot also has the joints the server drives (a model with a built-in gripper).
    """
    task = task_module.RBY1Task(core_link=core_link, control=control, robot_model=robot_model,
                                urdf_velocity_limits=urdf_velocity_limits, gripper_enabled=gripper_server is not None,
                                gripper_server=gripper_server)
    fingers = () if gripper_server is None else tuple(gripper_server.controlled_joint_names())
    robot = FakeRobot(tuple(task.model_config.cpp_joint_names), velocity_limits, extra_joint_names=fingers)
    task.robot = robot
    task.post_reset()
    return task, robot
