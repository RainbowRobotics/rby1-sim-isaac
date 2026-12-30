# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Run the real 4bb8828 servo code (RBY1Task + PDController) without Isaac Sim.

The Isaac, pxr, robot and UDP modules are replaced by stubs; `RBY1Task.post_reset`,
`pre_step`, `post_physics_step` and `PDController` run unmodified. Group mapping,
delays and the PD math therefore come from the code that shipped, never from a copy.
Two source layouts load: the flat 4bb8828 `src/` (config.py, rby1_task.py, ...) and
the `src/rby1_sim` package of the P1 releases that holds the same code. Since P3.03 the
package has no servo (the rby1 core runs it), so `src/` of this checkout does not load:
take the servo sources from git (`git archive 4bb8828 src`).

`config.py` reads the servo environment variables at import time, so a process may
load the servo modules only once: spawn one process per variant (env set first).
"""
from __future__ import annotations

import sys
import types
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from golden_provenance import has_servo_sources, is_package_layout

# Real Isaac DOF order differs from the SDK order; a reversed order makes the
# joint_indices mapping in post_reset do real work.
_ISAAC_ORDER_REVERSED = True

ROBOTS = {
    # label: (RBY1Task model key, SDK model, model version, USD asset at 4bb8828: golden_provenance.frozen_asset)
    "a_1.2": ("a", "a", "1.2", "assets/model_v_1_2_a.usd"),
    "m_1.2": ("m", "m", "1.2", "assets/model_v_1_2_m.usd"),
    "m_1.3": ("m_v1.3", "m", "1.3", "assets/model_v_1_3_m.usd"),
}

RESET_RULES = ("v1", "python")


def _module(name: str, **attrs) -> types.ModuleType:
    module = types.ModuleType(name)
    module.__dict__.update(attrs)
    return module


class _StubBaseTask:
    def __init__(self, name: str, offset=None):
        self.name = name
        self._offset = offset


class _StubClass:
    def __init__(self, *args, **kwargs):
        pass


# Collaborators of the task that import Isaac or the private UDP codec, per source layout.
_FLAT_COLLABORATOR_STUBS = {
    "gripper_servers": {"BaseGripperServer": _StubClass},
    "rby1_robot": {"RBY1Robot": _StubClass},
    "rby1_udp_bridge": {"RBY1UdpBridge": _StubClass},
}
_PACKAGE_COLLABORATOR_STUBS = {
    "rby1_sim.devices.gripper_servers": {"BaseGripperServer": _StubClass},
    "rby1_sim.isaac.robot": {"RBY1Robot": _StubClass},
    "rby1_sim.common.udp_link": {"RBY1UdpBridge": _StubClass},
}


def install_isaac_stubs(package_layout: bool = False) -> None:
    """Put stub modules for everything rby1_task imports besides the servo code into sys.modules."""
    stubs = {
        "isaacsim": _module("isaacsim"),
        "isaacsim.core": _module("isaacsim.core"),
        "isaacsim.core.api": _module("isaacsim.core.api"),
        "isaacsim.core.api.scenes": _module("isaacsim.core.api.scenes"),
        "isaacsim.core.api.scenes.scene": _module("isaacsim.core.api.scenes.scene", Scene=_StubClass),
        "isaacsim.core.api.tasks": _module("isaacsim.core.api.tasks", BaseTask=_StubBaseTask),
        "isaacsim.core.utils": _module("isaacsim.core.utils"),
        "isaacsim.core.utils.rotations": _module("isaacsim.core.utils.rotations", quat_to_rot_matrix=None),
        "isaacsim.core.utils.stage": _module("isaacsim.core.utils.stage", add_reference_to_stage=None),
        "omni": _module("omni"),
        "carb": _module("carb"),
        "pxr": _module("pxr", Gf=None, Sdf=None, UsdPhysics=None, PhysxSchema=None),
    }
    collaborators = _PACKAGE_COLLABORATOR_STUBS if package_layout else _FLAT_COLLABORATOR_STUBS
    stubs.update({name: _module(name, **attrs) for name, attrs in collaborators.items()})
    for name, module in stubs.items():
        sys.modules[name] = module


@dataclass(frozen=True)
class ServoModules:
    config: types.ModuleType
    motor_profiles: types.ModuleType
    controller: types.ModuleType
    task: types.ModuleType


def load_servo_modules(src_dir: Path) -> ServoModules:
    """Import the real servo modules from `src_dir` behind the stubs (once per process)."""
    if any(name in sys.modules for name in ("config", "rby1_task", "rby1_sim")):
        raise RuntimeError("servo modules already loaded: use one process per variant")
    if not has_servo_sources(src_dir):
        raise RuntimeError(f"{src_dir} holds no Python servo (removed from rby1_sim in P3.03): give a 4bb8828 src/ "
                           "(git archive 4bb8828 src) or one of a P1 release")
    package_layout = is_package_layout(src_dir)
    install_isaac_stubs(package_layout)
    sys.path.insert(0, str(src_dir))
    # imported here, after the variant's env and the stubs are in place
    if package_layout:
        from rby1_sim.isaac import task as rby1_task
        from rby1_sim.servo_legacy import constants as config
        from rby1_sim.servo_legacy import controller as rby1_controller
        from rby1_sim.servo_legacy import motor_profiles
    else:
        import config
        import motor_profiles
        import rby1_controller
        import rby1_task

    modules = ServoModules(config, motor_profiles, rby1_controller, rby1_task)
    root = src_dir.resolve()
    for module in (config, motor_profiles, rby1_controller, rby1_task):
        loaded = Path(module.__file__).resolve()
        if root not in loaded.parents or (not package_layout and loaded.parent != root):
            raise RuntimeError(f"{module.__name__} was imported from {loaded}, expected it under {src_dir}")
    return modules


@dataclass(frozen=True)
class Command:
    """One RobotCommand packet as the codec decodes it (bool / <f8 / <u4 / <f8 arrays)."""

    mode: np.ndarray
    target: np.ndarray
    fbg: np.ndarray
    ff: np.ndarray

    def as_packet_tuple(self) -> tuple:
        # Fresh read-only arrays, like the codec's np.frombuffer views: the task must not write into them.
        arrays = [np.array(self.mode, dtype=bool), np.array(self.target, dtype="<f8"),
                  np.array(self.fbg, dtype="<u4"), np.array(self.ff, dtype="<f8")]
        for array in arrays:
            array.setflags(write=False)
        return (*arrays, False, None, None)


class FakeBridge:
    """Non-blocking stand-in for RBY1UdpBridge with scripted commands."""

    def __init__(self) -> None:
        self._command = None
        self._seq = 0

    def push(self, command: Command) -> None:
        self._command = command.as_packet_tuple()
        self._seq += 1

    def get_latest_command_with_status(self, last_seq: int = 0):
        return self._command, self._command is not None and self._seq != last_seq, self._seq

    def wait_for_command_after(self, last_seq: int, timeout=None):
        return self.get_latest_command_with_status(last_seq)

    # The real link (P1.07) blocks until a new command; the rig scripts ticks without one (S12C) to drive the
    # delay lines on the held reference, so this never waits.
    def wait_for_lockstep_command(self, last_seq: int, *, stream_started: bool):
        return self.get_latest_command_with_status(last_seq)

    def send_state(self, **_state) -> None:
        pass


class FakeArticulationView:
    def __init__(self, dof_names: list[str], max_efforts: np.ndarray):
        self._dof_names = dof_names
        self._max_efforts = max_efforts

    def get_dof_index(self, name: str) -> int:
        return self._dof_names.index(name) if name in self._dof_names else -1

    def get_max_efforts(self) -> np.ndarray:
        return self._max_efforts.copy()

    def switch_control_mode(self, mode: str, joint_indices=None) -> None:
        pass


class FakeRobot:
    """Scripted joint positions in, applied efforts out."""

    def __init__(self, sdk_joint_names: tuple[str, ...], torque_limits: dict[str, float]):
        isaac_names = list(reversed(sdk_joint_names)) if _ISAAC_ORDER_REVERSED else list(sdk_joint_names)
        self.dof_names = isaac_names
        self.num_dof = len(isaac_names)
        # Isaac returns maxForce as float32 (assumed; the Isaac 6.2 dtype is not verified).
        limits = np.array([[torque_limits[name] for name in isaac_names]], dtype=np.float32)
        self._articulation_view = FakeArticulationView(isaac_names, limits)
        self._positions = np.zeros(self.num_dof, dtype=np.float64)
        self.last_efforts = np.zeros(self.num_dof, dtype=np.float64)

    def set_positions_sdk_order(self, joint_indices: list[int], q: np.ndarray) -> None:
        self._positions[joint_indices] = q

    def get_joint_positions(self, joint_indices=None) -> np.ndarray:
        return self._positions.copy() if joint_indices is None else self._positions[joint_indices]

    def set_joint_efforts(self, efforts: np.ndarray) -> None:
        self.last_efforts = np.array(efforts, dtype=np.float64)

    def set_world_pose(self, **_kwargs) -> None:
        pass

    def set_joint_positions(self, _positions) -> None:
        pass

    def set_joint_velocities(self, _velocities) -> None:
        pass


EXPECT_COLUMNS = ("dq_pd", "target_pos", "target_vel", "delayed_target", "fbg_eff", "ff_eff",
                  "tau_drive", "tau_out")


class ServoRig:
    """One Core tick = Observe(q) -> ApplyCommand (if any) -> Step, on the real task code.

    This regroups the Python lockstep (post_physics_step of tick k, then pre_step of
    tick k+1) into the order the Core virtual driver runs.
    """

    def __init__(self, modules: ServoModules, robot_label: str, torque_limits: dict[str, float],
                 reset_rule: str = "v1"):
        if reset_rule not in RESET_RULES:
            raise ValueError(f"reset_rule must be one of {RESET_RULES}")
        task_key = ROBOTS[robot_label][0]
        self.modules = modules
        self.dt = float(modules.config.PD_CONTROL_DT)
        self.reset_rule = reset_rule
        self.bridge = FakeBridge()
        self.task = modules.task.RBY1Task(udp_bridge=self.bridge, robot_model=task_key)
        self.joint_names: tuple[str, ...] = tuple(self.task.model_config.cpp_joint_names)
        self.mobility_dof = int(self.task.model_config.mobility_dof)
        self.robot = FakeRobot(self.joint_names, torque_limits)
        self.task.robot = self.robot
        self._tick_index = 0
        self._fill_ring_on_observe = False
        self.reset()

    @property
    def controller(self):
        return self.task.pd_controller

    def reset(self) -> None:
        """Servo Reset = the real post_reset (new PDController, cleared velocity and wheel state)."""
        self.task.post_reset()
        # DEC-06 (servo v1): the ring is filled with the first observed q instead of 0.
        self._fill_ring_on_observe = self.reset_rule == "v1"

    def tick(self, reset: bool, raw_q: np.ndarray, command: Command | None) -> dict[str, np.ndarray]:
        if reset and self._tick_index > 0:
            self.reset()
        self.robot.set_positions_sdk_order(self.task.joint_indices, np.asarray(raw_q, dtype=np.float64))
        self.task.post_physics_step(self.dt)
        observed_q = self.task._state_q.copy()
        if self._fill_ring_on_observe:
            self.controller.target_pos[:] = observed_q
            self.controller.reset_delay()
            self._fill_ring_on_observe = False
        if command is not None:
            self.bridge.push(command)
        dq_pd = self.task._pd_dq.copy()
        self.task.pre_step(self._tick_index, self._tick_index * self.dt)
        self._tick_index += 1
        return {"q": observed_q, "dq_pd": dq_pd, **self._capture_step()}

    def _capture_step(self) -> dict[str, np.ndarray]:
        pd = self.controller
        if len(pd._history) == 1:
            # compute_torque reads the current values directly when the line has depth 1
            fbg_eff, ff_eff = pd.feedback_gain, pd.feedforward_term
        else:
            fbg_eff = pd._delayed(pd._fbg_history, pd.ff_delay_ticks)
            ff_eff = pd._delayed(pd._ff_history, pd.ff_delay_ticks)
        return {
            "target_pos": pd.target_pos.copy(),
            "target_vel": pd.target_vel.copy(),
            "delayed_target": np.array(pd.delayed_target(), dtype=np.float64),
            "fbg_eff": np.array(fbg_eff, dtype=np.float64),
            "ff_eff": np.array(ff_eff, dtype=np.float64),
            "tau_drive": np.array(self.task._drive_torque, dtype=np.float64),
            "tau_out": self.robot.last_efforts[self.task.joint_indices],
        }
