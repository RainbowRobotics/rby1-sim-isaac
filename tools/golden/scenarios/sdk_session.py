# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""rby1-sdk implementation of the scenario :class:`catalog.Session` (P0.06).

Adapter pattern: the scenarios in catalog.py speak a small semantic interface;
this class maps it onto rby1-sdk calls, so the scenario definitions stay
testable without a robot and without the SDK installed.

Every call that changes the robot state is checked; a refused call raises
:class:`ScenarioError`, and the harness then discards the recording.
"""
from __future__ import annotations

import gc
import time
from collections.abc import Callable, Mapping, Sequence
from typing import Any

import numpy as np
from schedule import RtSchedule

GRAVITY = np.array([0.0, 0.0, 0.0, 0.0, 0.0, -9.81])
GROUP_PREFIXES = {"torso": "torso_", "right_arm": "right_arm_", "left_arm": "left_arm_"}
RESET_POSE_TOLERANCE = 0.01  # [rad] body joints this close to 0: the plant's world was reset (G8)


class ScenarioError(RuntimeError):
    """The robot refused or failed a scenario step."""


def sdk_model_name(model: str) -> str:
    """Harness model key -> rby1-sdk model name (v1.3 is a Model M to the SDK)."""
    return {"a": "a", "m": "m", "m_v1.3": "m"}[model]


class SdkSession:
    def __init__(self, address: str, model: str, sdk: Any | None = None, clock=time.monotonic_ns,
                 plant_reset_trigger: Callable[[], None] | None = None):
        """``plant_reset_trigger`` resets the simulator from outside Core (G8: the marker file in the plant's
        container, created by ``run_scenario.py --container``)."""
        if sdk is None:
            import rby1_sdk as sdk  # imported here so catalog tests need no SDK
        self._sdk = sdk
        self._clock = clock
        self._plant_reset_trigger = plant_reset_trigger
        self._pending_move = None
        self.model = model
        self.events: list[dict] = []
        self.robot = sdk.create_robot(address, sdk_model_name(model))
        if not self.robot.connect():
            raise ScenarioError(f"cannot connect to Core at {address}")
        self.joint_names = tuple(self.robot.model().robot_joint_names)
        self._input_type = sdk.Robot_A_ControlInput if sdk_model_name(model) == "a" else sdk.Robot_M_ControlInput
        self.event("connected", joints=len(self.joint_names))

    # -- bookkeeping ------------------------------------------------------------------------------------------

    def event(self, name: str, **detail) -> None:
        """Timestamped on CLOCK_MONOTONIC, the clock the recorder uses inside the container (same kernel)."""
        self.events.append({"t_ns": self._clock(), "event": name, **detail})

    def _check(self, ok: bool, what: str) -> None:
        self.event(what, ok=bool(ok))
        if not ok:
            raise ScenarioError(f"{what} was refused")

    def _manager_state(self):
        return self.robot.get_control_manager_state().state

    # -- power and control manager ----------------------------------------------------------------------------

    def bring_up(self) -> None:
        self._check(self.robot.power_on(".*"), "power_on")
        self._check(self.robot.servo_on(".*"), "servo_on")
        states = self._sdk.ControlManagerState.State
        if self._manager_state() in (states.MajorFault, states.MinorFault):
            self._check(self.robot.reset_fault_control_manager(), "reset_fault_control_manager")
        self._check(self.robot.enable_control_manager(), "enable_control_manager")

    def power_cycle(self, off_seconds: float) -> None:
        self._check(self.robot.disable_control_manager(), "disable_control_manager")
        self._check(self.robot.power_off(".*"), "power_off")
        self.sleep(off_seconds)
        self.bring_up()

    def sleep(self, seconds: float) -> None:
        self.event("sleep", seconds=seconds)
        time.sleep(seconds)

    def move_joints(self, posture: Mapping[str, float], minimum_time: float) -> None:
        """Core joint position command for torso and arms; joints not named keep their position."""
        feedback = self._send_move(posture, minimum_time, "move_joints").get()
        self._check(feedback.finish_code == self._sdk.RobotCommandFeedback.FinishCode.Ok, "move_joints_done")

    def start_move_joints(self, posture: Mapping[str, float], minimum_time: float) -> None:
        """The same command without waiting for it: G8 resets the plant while it runs."""
        self._pending_move = self._send_move(posture, minimum_time, "start_move_joints")

    def _send_move(self, posture: Mapping[str, float], minimum_time: float, what: str):
        sdk = self._sdk
        target = self.position()
        for joint, value in posture.items():
            target[self.joint_names.index(joint)] = value
        body = sdk.BodyComponentBasedCommandBuilder()
        for name in GROUP_PREFIXES:
            getattr(body, f"set_{name}_command")(self._position_builder(target, self._indices(name), minimum_time))
        command = sdk.RobotCommandBuilder().set_command(sdk.ComponentBasedCommandBuilder().set_body_command(body))
        self.event(what, posture={k: float(v) for k, v in posture.items()}, minimum_time=minimum_time)
        return self.robot.send_command(command, 10)

    # -- simulator reset (G8) ---------------------------------------------------------------------------------

    def _body_position(self) -> np.ndarray:
        position = self.position()
        return position[["wheel" not in name for name in self.joint_names]]

    def reset_plant(self, timeout: float) -> None:
        """Trigger the simulator reset and wait until Core sees the robot back at the zero pose.

        Before the trigger the arms are off zero (ready posture), so reaching it means the world was reset."""
        if self._plant_reset_trigger is None:
            raise ScenarioError("this scenario resets the simulator: run it with run_scenario.py --container")
        if np.max(np.abs(self._body_position())) < RESET_POSE_TOLERANCE:
            raise ScenarioError("the robot is already at the zero pose, so a reset could not be told apart")
        self._plant_reset_trigger()
        self.event("plant_reset_triggered")
        deadline = time.monotonic() + timeout
        while np.max(np.abs(self._body_position())) >= RESET_POSE_TOLERANCE:
            if time.monotonic() > deadline:
                raise ScenarioError(f"the simulator did not come back at the zero pose within {timeout:g} s "
                                    "(does the plant have the P1.08 reset trigger?)")
            time.sleep(0.02)
        self.event("plant_reset_seen")
        self._finish_pending_move()

    def _finish_pending_move(self, timeout: float = 5.0) -> None:
        """The move started before the reset ends when the plant cancels it (P1.08); its finish code is kept for
        the record, not checked."""
        handler, self._pending_move = self._pending_move, None
        if handler is None:
            return
        deadline = time.monotonic() + timeout
        while not handler.is_done():
            if time.monotonic() > deadline:
                handler.cancel()
                self.event("pending_move_cancelled")
                return
            time.sleep(0.02)
        self.event("pending_move_done", finish_code=str(handler.get().finish_code))

    def expect_core_reset(self) -> None:
        """The reset left Core with its control manager Idle (disabled, not faulted) and every device powered off.

        A fault would mean the plant powered off a robot whose control manager was still enabled (P1.08)."""
        states = self._sdk.ControlManagerState.State
        manager = self._manager_state()
        powered = self.robot.is_power_on(".*")
        self.event("core_after_reset", control_manager=str(manager), power_on=bool(powered))
        if manager != states.Idle or powered:
            raise ScenarioError(f"Core was not reset cleanly (control manager {manager}, power on {powered})")

    def hold_still(self, seconds: float, tolerance: float) -> None:
        """Sample the body joints for ``seconds``; none may move more than ``tolerance`` [rad] from its start."""
        start = self._body_position()
        worst = 0.0
        deadline = time.monotonic() + seconds
        self.event("hold_still", seconds=seconds, tolerance=tolerance)
        while time.monotonic() < deadline:
            worst = max(worst, float(np.max(np.abs(self._body_position() - start))))
            time.sleep(0.02)
        self.event("hold_still_done", max_deviation=worst)
        if worst > tolerance:
            raise ScenarioError(f"a body joint moved {worst:.4f} rad during the hold (limit {tolerance:g})")

    # -- state and model --------------------------------------------------------------------------------------

    def position(self) -> np.ndarray:
        return np.array(self.robot.get_state().position, dtype=np.float64)

    def gravity_torque(self, position: np.ndarray) -> np.ndarray:
        """Joint torque that holds ``position`` against gravity, from the SDK's own dynamics model."""
        dynamics = self.robot.get_dynamics()
        state = dynamics.make_state(["base"], list(self.joint_names))
        n = len(self.joint_names)
        state.set_gravity(GRAVITY)
        state.set_q(np.asarray(position, dtype=np.float64))
        state.set_qdot(np.zeros(n))
        state.set_qddot(np.zeros(n))
        dynamics.compute_forward_kinematics(state)
        dynamics.compute_diff_forward_kinematics(state)
        dynamics.compute_2nd_diff_forward_kinematics(state)
        dynamics.compute_inverse_dynamics(state)
        tau = np.array(state.get_tau(), dtype=np.float64)
        tau[["wheel" in name for name in self.joint_names]] = 0.0
        return tau

    def _indices(self, group: str) -> np.ndarray:
        prefix = GROUP_PREFIXES[group]
        return np.array([i for i, name in enumerate(self.joint_names) if name.startswith(prefix)], dtype=np.int64)

    # -- real-time loop ---------------------------------------------------------------------------------------

    def real_time(self, schedule: RtSchedule) -> None:
        if schedule.joint_names != self.joint_names:
            raise ScenarioError("the schedule was built for another joint list")
        targets = schedule.targets(self.position())
        gains, feedforward, mode = schedule.feedback_gain, schedule.feedforward, schedule.velocity_mode
        last = schedule.ticks - 1
        control_input = self._input_type()
        control_input.mode = mode
        counter = [0]

        def callback(_state):
            # Only row copies here: Core ends the loop after 10 late answers.
            k = min(counter[0], last)
            control_input.target = targets[k]
            control_input.feedback_gain = gains[k]
            control_input.feedforward_torque = feedforward[k]
            control_input.finish = k >= last
            counter[0] += 1
            return control_input

        self.event("real_time_start", ticks=schedule.ticks)
        gc.disable()  # a collection inside the loop would miss Core's deadline
        try:
            finished = self.robot.control(callback)
        finally:
            gc.enable()
        self.event("real_time_end", finished=bool(finished), callbacks=counter[0])
        if not finished or counter[0] < schedule.ticks:
            raise ScenarioError(f"real-time loop ended after {counter[0]} of {schedule.ticks} ticks")
        self._wait_idle()

    def _wait_idle(self, timeout: float = 2.0) -> None:
        idle = self._sdk.ControlManagerState.ControlState.Idle
        deadline = time.monotonic() + timeout
        while self.robot.get_control_manager_state().control_state != idle:
            if time.monotonic() > deadline:
                raise ScenarioError("the control manager did not return to idle")
            time.sleep(0.01)

    # -- command builders -------------------------------------------------------------------------------------

    def _position_builder(self, position: np.ndarray, ids: np.ndarray, minimum_time: float):
        sdk = self._sdk
        return (
            sdk.JointPositionCommandBuilder()
            .set_command_header(sdk.CommandHeaderBuilder().set_control_hold_time(1.0))
            .set_minimum_time(minimum_time)
            .set_position(np.ascontiguousarray(position[ids]))
            .set_velocity_limit(np.full(len(ids), 3.0))
            .set_acceleration_limit(np.full(len(ids), 20.0))
        )

    def _impedance_builder(self, position: np.ndarray, ids: np.ndarray, stiffness: np.ndarray, limit: np.ndarray):
        sdk = self._sdk
        return (
            sdk.JointImpedanceControlCommandBuilder()
            .set_command_header(sdk.CommandHeaderBuilder().set_control_hold_time(1.0))
            .set_minimum_time(0.01)
            .set_position(np.ascontiguousarray(position[ids]))
            .set_velocity_limit(np.full(len(ids), 3.0))
            .set_acceleration_limit(np.full(len(ids), 20.0))
            .set_stiffness(np.ascontiguousarray(stiffness))
            .set_torque_limit(np.ascontiguousarray(limit))
            .set_damping_ratio(1.0)
        )

    def impedance_steps(
        self,
        group: str,
        steps: Sequence[tuple[float, Mapping[str, float]]],
        stiffness: Mapping[str, float],
        torque_limit: Mapping[str, float],
        rate_hz: float,
    ) -> None:
        """Stream a body command at ``rate_hz``: ``group`` in joint impedance, the other body groups holding."""
        sdk = self._sdk
        start = self.position()
        ids = self._indices(group)
        names = [self.joint_names[i] for i in ids]
        k_vector = np.array([stiffness[name] for name in names], dtype=np.float64)
        limit_vector = np.array([torque_limit[name] for name in names], dtype=np.float64)
        stream = self.robot.create_command_stream(1)
        period = 1.0 / rate_hz
        self.event("impedance_start", group=group, steps=len(steps))
        try:
            for seconds, offsets in steps:
                target = start.copy()
                for joint, value in offsets.items():
                    target[self.joint_names.index(joint)] += value
                self.event("impedance_target", offsets={k: float(v) for k, v in offsets.items()})
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    # builders are consumed by build(), so every command is made anew
                    body = sdk.BodyComponentBasedCommandBuilder()
                    for name in GROUP_PREFIXES:
                        group_ids = self._indices(name)
                        builder = (self._impedance_builder(target, ids, k_vector, limit_vector) if name == group
                                   else self._position_builder(start, group_ids, 0.01))
                        getattr(body, f"set_{name}_command")(builder)
                    stream.send_command(
                        sdk.RobotCommandBuilder().set_command(sdk.ComponentBasedCommandBuilder().set_body_command(body)))
                    time.sleep(period)
        finally:
            stream.cancel()
        self.event("impedance_end")
        self._wait_idle()

    def se2_velocity(self, linear: tuple[float, float], angular: float, seconds: float) -> None:
        sdk = self._sdk
        command = sdk.RobotCommandBuilder().set_command(
            sdk.ComponentBasedCommandBuilder().set_mobility_command(
                sdk.SE2VelocityCommandBuilder()
                .set_command_header(sdk.CommandHeaderBuilder().set_control_hold_time(0.5))
                .set_minimum_time(seconds)
                .set_velocity(list(linear), angular)
            )
        )
        self.event("se2_velocity", linear=list(linear), angular=angular, seconds=seconds)
        feedback = self.robot.send_command(command, 10).get()
        ok = feedback.finish_code == sdk.RobotCommandFeedback.FinishCode.Ok
        self._check(ok, "se2_velocity_done")
