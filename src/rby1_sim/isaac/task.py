# SPDX-FileCopyrightText: Copyright (c) 2020-2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Isaac Sim ``BaseTask`` of the RBY1 torque plant (model M/A): the rby1 core runs the joint servo (P3.03)."""
from __future__ import annotations

import os
import time
from collections.abc import Mapping
from dataclasses import dataclass
from typing import TYPE_CHECKING, Optional

import numpy as np
from isaacsim.core.api.scenes.scene import Scene
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.utils.stage import add_reference_to_stage
from pxr import Gf, Sdf, UsdPhysics

from rby1_sim.common.constants import PHYSICS_DT
from rby1_sim.common.errors import MismatchError
from rby1_sim.common.paths import repo_assets_dir, resolve_model_usd_path, resolve_usd_path
from rby1_sim.devices import gripper_catalog
from rby1_sim.devices.gripper_servers import BaseGripperServer
from rby1_sim.devices.gripper_servers.base import GripperJointState
from rby1_sim.isaac.robot import RBY1Robot
from rby1_sim.models import registry as model_registry
from rby1_sim.models import torque_plant
from rby1_sim.models.registry import RBY1ModelConfig  # also a re-exported name of the flat rby1_task

if TYPE_CHECKING:  # annotations only: the app builds the link and reads the control JSON
    from rby1_sim.common.core_link import CoreLink
    from rby1_sim.models.control import EffectiveControl


# Legacy-key view of the registry ("a", "m", "m_v1.3"); external tools index it by those keys.
RBY1_MODEL_CONFIGS = model_registry.MODEL_CONFIGS_BY_LEGACY_KEY

DEFAULT_GRIPPER_NAME = "rb_gripper"


@dataclass(frozen=True)
class GripperSideConfig:
    body: str
    mount_pos: tuple[float, float, float]
    mount_rot: tuple[float, float, float, float]
    parent_link: Optional[str] = None  # robot link the gripper mounts on; None: GRIPPER_MOUNT_BODIES[side]


@dataclass(frozen=True)
class GripperAssetConfig:
    name: str
    left_usd_path: str
    right_usd_path: str
    sides: dict[str, GripperSideConfig]


GRIPPER_SIDES = ("left", "right")
GRIPPER_MOUNT_BODIES = {
    "left": "link_left_arm_6",
    "right": "link_right_arm_6",
}
GRIPPER_TOOL_JOINTS = {
    "left": "tool_left",
    "right": "tool_right",
}
GRIPPER_ROOT_NAMES = {
    "left": "left_gripper",
    "right": "right_gripper",
}


def normalize_robot_model(robot_model: str) -> str:
    """Legacy key of a model name (``a``, ``m``, ``m_v1.3`` or ``m_1.3``); UnsupportedModelError (a ValueError)."""
    return model_registry.legacy_key(model_registry.parse_model(robot_model))


# Module-level names of the flat ``rby1_task`` module; the task looks them up at call time.
_resolve_usd_path = resolve_usd_path
_resolve_model_usd_path = resolve_model_usd_path
_repo_assets_dir = repo_assets_dir


def _robot_usd_path(config: RBY1ModelConfig) -> str:
    """The robot USD of ``config``, looked up through the module-level names so a patch of either still counts."""
    # A tool that replaced the flat module's _resolve_usd_path (before P5.04 the only lookup) gets its asset.
    if _resolve_usd_path is not resolve_usd_path:
        return _resolve_usd_path(config.base_usd_file_name)
    return _resolve_model_usd_path(config.usd_relative_path, config.base_usd_file_name)


def _validate_gripper_name(gripper_name: str) -> str:
    name = str(gripper_name).strip()
    if not name or name in {".", ".."} or os.path.basename(name) != name:
        raise ValueError(f"Invalid gripper name '{gripper_name}'. Use a folder name under assets/grippers/.")
    return name


def _manifest_sides(manifest) -> dict[str, GripperSideConfig]:
    return {
        side: GripperSideConfig(mount.body, mount.mount_pos, mount.mount_rot, mount.parent_link)
        for side, mount in manifest.mounts.items()
    }


def _resolve_gripper_asset(
    gripper_name: str, located: Optional[gripper_catalog.GripperAsset] = None
) -> GripperAssetConfig:
    """The gripper's folder as the app located it (P3.12b), else ``assets/grippers`` (P5.06) or ``assets/gripper``."""
    name = _validate_gripper_name(gripper_name)
    if located is None:
        located = gripper_catalog.locate_gripper(name, assets_dir=_repo_assets_dir())
    missing_paths = [str(path) for path in located.missing_files()]
    if missing_paths:
        missing = ", ".join(missing_paths)
        raise FileNotFoundError(f"Missing gripper asset file(s) for '{name}' ({located.origin.value}): {missing}")

    manifest = located.manifest()
    return GripperAssetConfig(
        name=name,
        left_usd_path=str(manifest.isaac_usd["left"]),
        right_usd_path=str(manifest.isaac_usd["right"]),
        sides=_manifest_sides(manifest),
    )


# ============================================================
# Task definition
# ============================================================

class RBY1Task(BaseTask):
    """Drives the RBY1 articulation with the joint torque the rby1 core sends: the torque-only plant.

    ``core_link`` is plant protocol v1 in torque mode (P3.01): Core runs the joint servo and sends the torque. The
    task applies it unchanged after the safety check of spec 11 (P3.02): no PD, no clipping. Joint physics, safety
    bound and engine effort limits come from ``control`` (the effective control JSON, P3.05), each joint's velocity
    limit for the bound from the URDF installed with Core (``urdf_velocity_limits``). The caller runs
    :meth:`prepare_torque_step` before every ``World.step`` and does not step while it returns False;
    :meth:`pre_step` raises in FAULT rather than let physics step.

    The plant had a Python servo, a legacy link and a built-in trajectory until P3.03/P3.04 (DEC-22): the servo
    runs in Core, the trajectory is ``examples/demo_trajectory.py``.
    """

    def __init__(
        self,
        core_link: CoreLink,
        control: EffectiveControl,
        robot_model: str = "m",
        gripper_enabled: bool = False,
        gripper_name: str = DEFAULT_GRIPPER_NAME,
        gripper_server: Optional[BaseGripperServer] = None,
        urdf_velocity_limits: Optional[Mapping[str, Optional[float]]] = None,
        gripper_asset: Optional[gripper_catalog.GripperAsset] = None,
    ):
        super().__init__(name="rby1_task", offset=None)
        self.robot_model = normalize_robot_model(robot_model)
        self.model_config = RBY1_MODEL_CONFIGS[self.robot_model]
        self.robot = None
        self.robot_prim_path = "/World/RBY1"
        self.gripper_enabled = gripper_enabled
        self.gripper_name = _validate_gripper_name(gripper_name) if gripper_enabled else DEFAULT_GRIPPER_NAME
        self.gripper_asset_config: Optional[GripperAssetConfig] = None

        if self.gripper_enabled and not self.model_config.integrated_gripper:
            if not self.model_config.modular_gripper_supported:
                raise RuntimeError(
                    f"[RBY1Task] model '{self.robot_model}' does not support modular gripper attachment."
                )
            self.gripper_asset_config = _resolve_gripper_asset(self.gripper_name, gripper_asset)

        self.usd_path = _robot_usd_path(self.model_config)
        self.step_counter = 0
        self.core_link = core_link            # plant protocol v1, torque mode (P3.01)
        self.control = control                # the effective control JSON (P3.05)
        # URDF velocity limit [rad/s or None] per joint for the safety bound; None reads Core's URDF.
        self.urdf_velocity_limits = urdf_velocity_limits
        self.gripper_server = gripper_server if gripper_enabled else None
        self.force_ui = None                  # optional ExternalForceUI

        self._new_command_count_since_log = 0
        self._last_pre_step_sim_time: Optional[float] = None
        self._prev_diff_position: Optional[np.ndarray] = None
        self._wheel_raw_position_prev: Optional[np.ndarray] = None
        self._wheel_multiturn_position: Optional[np.ndarray] = None
        self._wheel_delta: Optional[np.ndarray] = None    # out= buffers of the wheel unwrap
        self._unwrapped_q: Optional[np.ndarray] = None
        self._joint_indices_np: Optional[np.ndarray] = None
        self._read_indices_np: Optional[np.ndarray] = None  # Core's joints, then the driven finger joints
        self._finger_positions: Optional[np.ndarray] = None  # the finger joints of the last state read
        self._state_q: Optional[np.ndarray] = None
        self._state_dq: Optional[np.ndarray] = None
        self._efforts_full: Optional[np.ndarray] = None
        self._applied_torque: Optional[np.ndarray] = None  # Core's feedforward applied this step
        self._command_torque: Optional[np.ndarray] = None  # Core's feedforward before the check
        self._torque_command_ready = False  # the checked command waits for pre_step
        self._safety_bound: Optional[torque_plant.SafetyBound] = None
        self._external_force_error_logged = False
        self._last_log_wall_time = time.monotonic()
        self._last_log_sim_time: Optional[float] = None
        self._timing = {"udp_wait": 0.0, "state": 0.0, "effort": 0.0}

    # ------------------------------------------------------------------
    # Scene setup
    # ------------------------------------------------------------------

    def set_up_scene(self, scene: Scene) -> None:
        """Spawn the ground plane and the RBY1 robot in the world."""
        super().set_up_scene(scene)

        ground_plane = scene.add_default_ground_plane(
            name="default_ground_plane",
            prim_path="/World/defaultGroundPlane",
            static_friction=0.0,
            dynamic_friction=0.0,
            restitution=0.0,
        )
        ground_plane._collision_prim.set_contact_offset(0.002)
        ground_plane._collision_prim.set_rest_offset(0.0)

        if self.gripper_asset_config is None:
            gripper_label = "off" if not self.gripper_enabled else "base-usd"
        else:
            gripper_label = self.gripper_asset_config.name
        print(
            f"[RBY1Task] model={self.robot_model}, gripper={gripper_label}, "
            f"usd_path={self.usd_path}"
        )
        add_reference_to_stage(usd_path=self.usd_path, prim_path=self.robot_prim_path)
        if self.gripper_asset_config is not None:
            self._add_gripper_to_robot(scene.stage)

        self.rby_robot = RBY1Robot(
            prim_path=self.robot_prim_path,
            name="RBY1",
            position=np.array([0.0, 0.0, 0.0]),
            orientation=np.array([1.0, 0.0, 0.0, 0.0]),
            robot_model=self.model_config.base_model,
            engine_physics=torque_plant.engine_joint_physics(self.control),
        )
        self.robot = scene.add(self.rby_robot)
        self.rby_robot.set_joint_properties(scene.stage)
        self.rby_robot.set_properties(scene.stage)
        # Self-collision stays off: colliders of links without a joint between them overlap, for example link_torso_2
        # and link_torso_4, and PhysX would push them apart until such pairs are filtered (DEC-95 lists them).
        self.robot.set_enabled_self_collisions(False)
        self.robot.set_solver_position_iteration_count(4)
        self.robot.set_solver_velocity_iteration_count(1)

    def _add_gripper_to_robot(self, stage) -> None:
        """Compose the selected gripper into the robot articulation and mount it."""
        if self.gripper_asset_config is None:
            return

        print(
            f"[RBY1Task] loading gripper '{self.gripper_asset_config.name}': "
            f"{self.gripper_asset_config.left_usd_path}, "
            f"{self.gripper_asset_config.right_usd_path}"
        )
        side_usd_paths = {
            "left": self.gripper_asset_config.left_usd_path,
            "right": self.gripper_asset_config.right_usd_path,
        }
        for side in GRIPPER_SIDES:
            gripper_root_path = self._gripper_side_root_path(side)
            add_reference_to_stage(
                usd_path=side_usd_paths[side],
                prim_path=gripper_root_path,
            )
            print(f"[RBY1Task] gripper {side} root: {gripper_root_path}")

        for side in GRIPPER_SIDES:
            self._create_gripper_mount_joint(
                stage=stage,
                side=side,
                side_config=self.gripper_asset_config.sides[side],
                gripper_root_path=self._gripper_side_root_path(side),
            )

    def _create_gripper_mount_joint(
        self,
        stage,
        side: str,
        side_config: GripperSideConfig,
        gripper_root_path: str,
    ) -> UsdPhysics.FixedJoint:
        """Create the fixed tool joint between a wrist link and gripper base."""
        joint_path = self._child_prim_path(self.robot_prim_path, f"joints/{GRIPPER_TOOL_JOINTS[side]}")
        mount_link = side_config.parent_link or GRIPPER_MOUNT_BODIES[side]
        body0_path = self._child_prim_path(self.robot_prim_path, mount_link)
        body1_path = self._child_prim_path(gripper_root_path, side_config.body)

        fixed_joint = UsdPhysics.FixedJoint.Define(stage, joint_path)
        fixed_joint.GetBody0Rel().SetTargets([Sdf.Path(body0_path)])
        fixed_joint.GetBody1Rel().SetTargets([Sdf.Path(body1_path)])

        fixed_joint.CreateLocalPos0Attr().Set(Gf.Vec3f(*side_config.mount_pos))
        fixed_joint.CreateLocalRot0Attr().Set(
            Gf.Quatf(side_config.mount_rot[0], Gf.Vec3f(*side_config.mount_rot[1:]))
        )
        fixed_joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
        fixed_joint.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, Gf.Vec3f(0.0, 0.0, 0.0)))
        fixed_joint.CreateBreakForceAttr().Set(float("inf"))
        fixed_joint.CreateBreakTorqueAttr().Set(float("inf"))

        return fixed_joint

    def _gripper_side_root_path(self, side: str) -> str:
        return self._child_prim_path(self.robot_prim_path, GRIPPER_ROOT_NAMES[side])

    @staticmethod
    def _child_prim_path(root_path: str, child_path: str) -> str:
        if child_path.startswith("/"):
            return child_path
        return f"{root_path.rstrip('/')}/{child_path.lstrip('/')}"

    # ------------------------------------------------------------------
    # Physics step
    # ------------------------------------------------------------------

    def pre_step(self, time_step_index: int, simulation_time: float) -> None:
        """Callback invoked before each PhysX step: apply the checked torque command of Core."""
        self.step_counter += 1
        self._last_pre_step_sim_time = simulation_time
        if self._last_log_sim_time is None:
            self._last_log_sim_time = simulation_time

        if not self._torque_command_ready and not self.prepare_torque_step(simulation_time):
            # World.step calls pre_step before it steps physics, so raising is the only way left to keep a
            # FAULT plant from stepping (spec 11): the world would move while Core keeps seeing state k.
            raise RuntimeError("[RBY1Task] World.step in FAULT: call prepare_torque_step() before each "
                               "World.step and core_link.hold_fault() instead of stepping while it is False")
        self._torque_command_ready = False
        t_command = time.perf_counter()
        self.robot.set_joint_efforts(self._torque_mode_efforts())
        self._timing["effort"] += time.perf_counter() - t_command
        self._after_effort_update(simulation_time)

    def _after_effort_update(self, simulation_time: float) -> None:
        """The parts of a step that do not depend on the link: gripper, external force, the step-rate line."""
        # Optional sim gripper bridge.
        if self.gripper_enabled and self.gripper_server is not None:
            self._apply_gripper_commands(simulation_time)

        self._apply_external_force_ui()

        if self.step_counter % 500 == 0:
            now_wall = time.monotonic()
            wall_dt = now_wall - self._last_log_wall_time
            sim_dt = simulation_time - self._last_log_sim_time
            realtime_factor = sim_dt / wall_dt if wall_dt > 0.0 else 0.0
            print("wall_dt={:.3f}s, sim_dt={:.3f}s, rtf={:.3f}".format(wall_dt, sim_dt, realtime_factor))
            self._last_log_wall_time = now_wall
            self._last_log_sim_time = simulation_time

    def prepare_torque_step(self, simulation_time: float) -> bool:
        """Before ``World.step``: link if needed, wait for Core's command and check it (spec 11).

        True: the command passed the safety bound and the next :meth:`pre_step` applies it unchanged. False: the
        plant is in FAULT, because this command (or an earlier one) was not finite or broke its bound. The command
        is not applied and the caller must not step physics; it calls ``core_link.hold_fault()`` until a world
        reset. The check sits here, not in pre_step, because World.step cannot skip its physics step any more once
        pre_step runs.
        """
        link = self.core_link
        if link.in_fault:
            return False
        if self._torque_command_ready:
            return True
        t_start = time.perf_counter()
        self._step_core_link(simulation_time)
        self._timing["udp_wait"] += time.perf_counter() - t_start
        if not self._safety_bound.check(self._command_torque):
            self._enter_fault()
            return False
        np.copyto(self._applied_torque, self._command_torque)
        self._torque_command_ready = True
        return True

    def _enter_fault(self) -> None:
        """Spec 11: name the joints, then FAULT (state k again with the fault bits, no step until a reset)."""
        bound = self._safety_bound
        print(f"[RBY1Task] FAULT: rby1 core commanded a joint torque beyond the plant's safety bound "
              f"(torque_limit + friction at 1.5x the URDF velocity limit) or not finite: "
              f"{bound.describe(self._command_torque)}. The command is not applied and physics holds until a reset.",
              flush=True)
        self.core_link.fault_joints(bound.over_bound, bound.non_finite)

    def _step_core_link(self, simulation_time: float) -> None:
        """Wait for Core's command for the last state; link first when needed (P3.01, spec 9.1).

        After a reset or at start the link is in LINK: HELLO until ACK, then state 0 is the current physics
        state, read before any step. The link relinks by itself when Core is lost and never returns without a
        command of the current link, so physics never steps on a stale command (DEC-07).
        """
        link = self.core_link
        if link.needs_link:
            link.connect()
            self._applied_torque.fill(0.0)  # nothing applied yet: state 0 reports zero torque
            self._read_joint_state()
            link.send_state(simulation_time, self._state_q, self._state_dq, self._applied_torque)
        np.copyto(self._command_torque, link.wait_command())
        self._new_command_count_since_log += 1

    def _torque_mode_efforts(self) -> np.ndarray:
        """Core's feedforward as the joint effort, unchanged: no PD, no clipping (spec 7.3, DEC-03).

        The engine's effort limit is at least the safety bound (post_reset), so PhysX does not clip it either.
        """
        self._efforts_full.fill(0.0)
        self._efforts_full[self._joint_indices_np] = self._applied_torque
        return self._efforts_full

    def consume_timing(self, steps: int = 500) -> dict[str, float]:
        """Mean time per step [ms] of the task's parts since the last call (for Simulation's timing log)."""
        out = {k: 1e3 * v / steps for k, v in self._timing.items()}
        for k in self._timing:
            self._timing[k] = 0.0
        return out

    def _apply_external_force_ui(self) -> None:
        """Apply force/torque from the ExternalForceUI to the selected body only."""
        force_ui = getattr(self, "force_ui", None)
        if force_ui is None:
            return

        if hasattr(force_ui, "consume_apply_once"):
            apply_once = force_ui.consume_apply_once()
        else:
            apply_once = bool(getattr(force_ui, "apply_trigger", False))
            force_ui.apply_trigger = False

        continuous_enabled = bool(getattr(force_ui, "continuous_enabled", False))
        if not apply_once and not continuous_enabled:
            return

        body_name = getattr(force_ui, "selected_body", "link_torso_5")
        body_prims = {
            "link_torso_5": self.robot.torso_5,
            "link_left_arm_6": self.robot.link_left_arm_6,
            "link_right_arm_6": self.robot.link_right_arm_6,
        }
        rigid_prim = body_prims.get(body_name)
        if rigid_prim is None:
            self._disable_external_force_ui(force_ui, f"selected body '{body_name}' is not initialized")
            return

        try:
            force = np.asarray(force_ui.forces[body_name], dtype=np.float32).reshape(1, 3)
            torque = np.asarray(force_ui.torques[body_name], dtype=np.float32).reshape(1, 3)
            if not np.any(force) and not np.any(torque):
                return

            rigid_prim_view = rigid_prim._rigid_prim_view
            if hasattr(rigid_prim_view, "is_physics_handle_valid") and not rigid_prim_view.is_physics_handle_valid():
                self._disable_external_force_ui(force_ui, f"selected body '{body_name}' physics handle is not valid")
                return

            rigid_prim_view.apply_forces_and_torques_at_pos(
                forces=force,
                torques=torque,
                is_global=True,
            )
        except Exception as exc:
            self._disable_external_force_ui(force_ui, f"failed for {body_name}: {exc}")

    def _disable_external_force_ui(self, force_ui, reason: str) -> None:
        """Disable continuous force application and avoid repeating the same error."""
        force_ui.continuous_enabled = False
        force_ui.apply_trigger = False
        if hasattr(force_ui, "apply_once_requested"):
            force_ui.apply_once_requested = False
        if hasattr(force_ui, "_update_continuous_status"):
            force_ui._update_continuous_status()
        if not self._external_force_error_logged:
            print(f"[RBY1Task] External force disabled: {reason}")
            self._external_force_error_logged = True

    def post_physics_step(self, physics_dt: float) -> None:
        """After a physics step, send state k+1: the sample this step produced and the torque applied in it."""
        if self.robot is None or not hasattr(self, "joint_indices"):
            return

        state_time = 0.0
        if self._last_pre_step_sim_time is not None:
            state_time = self._last_pre_step_sim_time + physics_dt

        t_state = time.perf_counter()
        self._read_joint_state()
        self._timing["state"] += time.perf_counter() - t_state
        # The reported torque is the effort applied (spec 7.1): like the robot's current-based torque it excludes
        # the engine's joint friction.
        self.core_link.send_state(state_time, self._state_q, self._state_dq, self._applied_torque)

    def _apply_gripper_commands(self, simulation_time: float) -> None:
        """Apply gripper-server joint targets and publish current joint state."""
        if not self.gripper_enabled or self.gripper_server is None:
            return
        if not self.gripper_command_indices:
            return

        # Nothing moves between the state read after a step and the next step, so these are the present positions.
        current_positions = self._finger_positions
        targets = self.gripper_server.get_target_positions(current_positions, simulation_time)
        if targets is not None:
            self.robot.update_joint_position_targets(np.asarray(targets, dtype=np.float64),
                                                     self._gripper_command_indices_np)

        self.gripper_server.publish_joint_state(GripperJointState(
            positions=current_positions,
            simulation_time=simulation_time,
            velocities=np.asarray(self.robot.get_joint_velocities(joint_indices=self._gripper_command_indices_np),
                                  dtype=np.float64),
            efforts=self._gripper_joint_efforts(),
        ))

    def _gripper_joint_efforts(self) -> Optional[np.ndarray]:
        """The solver's force along each finger axis (drive plus contact), the simulated motor load (DEC-37)."""
        try:
            efforts = self.robot.get_measured_joint_efforts(joint_indices=self._gripper_command_indices_np)
        except Exception:  # noqa: BLE001 - an engine that cannot measure it still reports position and speed
            return None
        return None if efforts is None else np.asarray(efforts, dtype=np.float64)

    # ------------------------------------------------------------------
    # State collection
    # ------------------------------------------------------------------

    def _read_joint_state(self) -> None:
        """Joint position (wheels unwrapped) and its raw one-step difference into the state buffers.

        One engine read serves the state and the finger joints. The fingers' part is a new array on every read, so
        a gripper server may keep it.
        """
        positions = np.asarray(self.robot.get_joint_positions(joint_indices=self._read_indices_np), dtype=float)
        core_dof = len(self._state_q)
        np.copyto(self._state_q, self._update_wheel_multiturn_position(positions[:core_dof]))
        self._finger_positions = positions[core_dof:]
        self._update_joint_velocity()

    def _update_wheel_multiturn_position(self, raw_q: np.ndarray) -> np.ndarray:
        """Return joint positions with wheel joints unwrapped into a multi-turn frame.

        The result is a buffer reused by the next call (copy it to keep it). The arithmetic runs in buffers made
        on the first call after a reset (``out=``), in the same order as before, so the values are unchanged.
        """
        raw = np.asarray(raw_q, dtype=float)
        q = self._unwrapped_q
        if q is None or q.shape != raw.shape:
            q = self._unwrapped_q = np.empty(raw.shape)
        np.copyto(q, raw)
        mobility_dof = self.model_config.mobility_dof
        if mobility_dof <= 0:
            return q

        raw_wheel = q[:mobility_dof]
        if (
            self._wheel_raw_position_prev is None
            or self._wheel_multiturn_position is None
            or self._wheel_raw_position_prev.shape != raw_wheel.shape
            or self._wheel_multiturn_position.shape != raw_wheel.shape
        ):
            self._wheel_raw_position_prev = raw_wheel.copy()
            self._wheel_multiturn_position = raw_wheel.copy()
            self._wheel_delta = np.empty(raw_wheel.shape)
            return q

        wheel_delta = self._wheel_delta
        np.subtract(raw_wheel, self._wheel_raw_position_prev, out=wheel_delta)  # (delta + pi) % 2pi - pi
        wheel_delta += np.pi
        np.remainder(wheel_delta, 2.0 * np.pi, out=wheel_delta)
        wheel_delta -= np.pi
        self._wheel_multiturn_position += wheel_delta
        np.copyto(self._wheel_raw_position_prev, raw_wheel)
        q[:mobility_dof] = self._wheel_multiturn_position
        return q

    def _update_joint_velocity(self) -> None:
        """The raw one-step difference of the joint position (spec 7.1); Core estimates velocity from P itself."""
        if self._prev_diff_position is None:
            self._prev_diff_position = self._state_q.copy()
            self._state_dq.fill(0.0)
            return
        np.subtract(self._state_q, self._prev_diff_position, out=self._state_dq)
        self._state_dq /= PHYSICS_DT
        np.copyto(self._prev_diff_position, self._state_q)

    # ------------------------------------------------------------------
    # BaseTask lifecycle
    # ------------------------------------------------------------------

    def calculate_metrics(self) -> dict:
        raise NotImplementedError

    def is_done(self) -> bool:
        return False

    def cleanup(self) -> None:
        for buffer in (self._state_q, self._state_dq, self._applied_torque):
            if buffer is not None:
                buffer.fill(0.0)
        self._prev_diff_position = None
        self._wheel_raw_position_prev = None
        self._wheel_multiturn_position = None

    def post_reset(self) -> None:
        """Initialise the joint index mapping and the torque plant after a reset, and start a new link."""
        self.step_counter = 0
        self._last_pre_step_sim_time = None
        self._prev_diff_position = None
        self._wheel_raw_position_prev = None
        self._wheel_multiturn_position = None
        self._new_command_count_since_log = 0
        self._external_force_error_logged = False
        self._last_log_wall_time = time.monotonic()
        self._last_log_sim_time = None
        # A world reset starts a new link (P3.10): PAUSE on the old one, since a GUI may wait long for Play,
        # then HELLO with epoch + 1 and state 0 of the reset pose.
        self.core_link.reset()

        self.num_joints = self.robot.num_dof
        self.dof_names = self.robot.dof_names
        print(f"[RBY1Task] num_joints={self.num_joints} dof_names={list(self.dof_names)}")

        # Map C++ joint names → Isaac Sim DOF indices.
        self.joint_indices = []
        for name in self.model_config.cpp_joint_names:
            idx = self.robot._articulation_view.get_dof_index(name)
            if idx < 0:
                raise RuntimeError(
                    f"[RBY1Task] C++ joint '{name}' not found in Isaac Sim DOF. "
                    f"dof_names: {list(self.dof_names)}"
                )
            self.joint_indices.append(idx)
        print(f"[RBY1Task] joint_indices: {self.joint_indices}")
        self._joint_indices_np = np.asarray(self.joint_indices, dtype=np.int64)

        n_ctrl = len(self.joint_indices)
        if self.core_link.identity.dof != n_ctrl:
            raise MismatchError(f"the core link was built for {self.core_link.identity.dof} joints, model "
                                f"'{self.robot_model}' has {n_ctrl}")
        self._state_q = np.zeros(n_ctrl, dtype=float)
        self._state_dq = np.zeros(n_ctrl, dtype=float)
        self._efforts_full = np.zeros(self.num_joints, dtype=float)
        self._applied_torque = np.zeros(n_ctrl, dtype=float)
        self._command_torque = np.zeros(n_ctrl, dtype=float)
        self._torque_command_ready = False

        self.gripper_command_indices = []
        if self.gripper_enabled:
            if self.gripper_server is None:
                raise RuntimeError("[RBY1Task] gripper is enabled, but no gripper server was configured.")
            self.gripper_command_indices = self.gripper_server.resolve_joint_indices(
                self.robot._articulation_view
            )
            print(f"[RBY1Task] gripper_command_indices: {self.gripper_command_indices}")
        else:
            print("[RBY1Task] gripper disabled; skipping gripper joint lookup.")
        self._gripper_command_indices_np = np.asarray(self.gripper_command_indices, dtype=np.int64)
        self._read_indices_np = np.concatenate((self._joint_indices_np, self._gripper_command_indices_np))
        self._finger_positions = np.zeros(len(self.gripper_command_indices))  # the reset pose, until state 0 is read

        # Effort mode for the controlled joints; position mode for the gripper.
        self.robot._articulation_view.switch_control_mode("effort", joint_indices=self.joint_indices)
        if self.gripper_enabled and self.gripper_command_indices:
            self.robot._articulation_view.switch_control_mode("position", joint_indices=self.gripper_command_indices)

        self._configure_torque_plant()
        self._set_default_robot_state()

    def _configure_torque_plant(self) -> None:
        """After a reset: safety bound and engine effort limits from the control JSON (P3.02).

        The engine effort limit (PhysX drive maxForce) is raised to at least each joint's safety bound and read
        back, so a command that passes the check reaches the joint unclipped (spec 11). The engine friction and
        armature were applied from the same document at scene setup (RBY1Robot).
        """
        control = self.control
        joint_names = tuple(self.model_config.cpp_joint_names)
        if control.joint_names != joint_names:
            raise MismatchError(f"the control JSON {control.source} lists other joints than model "
                                f"'{self.robot_model}': use the control JSON of this robot model")
        if self.urdf_velocity_limits is None:
            self.urdf_velocity_limits = torque_plant.core_urdf_velocity_limits(control)
        velocity = torque_plant.safety_velocity_limits(joint_names, self.urdf_velocity_limits,
                                                       self.robot.joint_velocity_limits)
        if velocity.from_asset:
            print(f"[RBY1Task] torque plant: no URDF velocity limit for {', '.join(velocity.from_asset)}; their "
                  "safety bound uses the asset's joint speed limit")
        if velocity.mismatches:
            # The bound uses the URDF; PhysX still caps joint speed at the asset's limit, so only report it.
            print(f"[RBY1Task] WARNING: the asset joint speed limit differs from the URDF velocity limit "
                  f"({'; '.join(map(str, velocity.mismatches))}); the safety bound uses the URDF limit")
        bound = torque_plant.SafetyBound.from_control(control, velocity.limits)
        view = self.robot._articulation_view
        view.set_max_efforts(bound.engine_effort_limits().reshape(1, -1), joint_indices=self._joint_indices_np)
        engine_limits = np.asarray(view.get_max_efforts(), dtype=np.float64)[0, self.joint_indices]
        short = engine_limits < bound.bounds
        if short.any():
            names = ", ".join(f"{joint_names[i]} {engine_limits[i]:.6g} < {bound.bounds[i]:.6g}"
                              for i in np.flatnonzero(short))
            raise RuntimeError(f"[RBY1Task] the engine effort limit stayed below the safety bound ({names} N*m)")
        self.max_efforts = engine_limits
        self._safety_bound = bound
        print(f"[RBY1Task] torque plant: control JSON {control.source.name} (effective sha256 {control.sha256}), "
              f"friction model '{control.friction_model}', safety bound "
              f"{dict(zip(joint_names, np.round(bound.bounds, 3).tolist()))} N*m, engine effort limit >= bound")

    def _set_default_robot_state(self) -> None:
        """Reset the robot pose/joint state explicitly right after a reset."""
        self.robot.set_world_pose(position=np.array([0.0, 0.0, 1.31]))
        self.robot.set_joint_positions(np.zeros(self.num_joints, dtype=float))
        self.robot.set_joint_velocities(np.zeros(self.num_joints, dtype=float))
        self.robot.set_joint_efforts(np.zeros(self.num_joints, dtype=float))
