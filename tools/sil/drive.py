# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Drive one plant through the SIL scenarios with rby1-sdk and record what Core reports (P4.07).

Every plant is driven the same way, from the host, through its published gRPC endpoint: the plants differ only
behind Core. The state stream (``Robot.start_state_update``) is recorded for the whole run; each scenario records
when its command left the client, on the clock Core stamps its state with (``CLOCK_MONOTONIC``, shared by the host
and its containers), so ``compare.py`` cuts the same window out of every plant's record.

The URDF gravity term comes from Core's own dynamics model (``Robot.get_dynamics()``), evaluated at the position
each plant held: the reference is the model Core controls with, not a copy of it. With it go the term's derivatives
by a roll and a pitch of the base, so ``compare.py`` can take out the tilt a mobile base takes on its wheel
contacts before it compares the rest with the URDF.
"""
from __future__ import annotations

import json
import threading
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from sil.scenarios import GRAVITY_RUN, Catalog, Chirp, Hold, ImpedanceHold, Step

STANDARD_GRAVITY = 9.81
GRAVITY = np.array([0.0, 0.0, 0.0, 0.0, 0.0, -STANDARD_GRAVITY])  # spatial (angular, linear) vector [m/s^2]
# The gravity term is linear in the gravity vector, so its derivative by a small base rotation is the term of the
# derivative of the gravity vector in the base frame: d/d(roll) (0, -g sin, -g cos) = (0, -g, 0) and
# d/d(pitch) (g sin, 0, -g cos) = (g, 0, 0) at a level base [N*m/rad per unit of these vectors].
TILT_GRAVITY_DERIVATIVES = {
    "roll": np.array([0.0, 0.0, 0.0, 0.0, -STANDARD_GRAVITY, 0.0]),
    "pitch": np.array([0.0, 0.0, 0.0, STANDARD_GRAVITY, 0.0, 0.0]),
}
_INITIAL_SAMPLES = 1 << 16
_FIELDS = ("_t", "_q", "_dq", "_tau", "_q_target", "_tau_ff")


class SilDriveError(RuntimeError):
    """The plant did not do what a scenario asked (refused command, fault): the run has no comparable record."""


class StateRecorder:
    """The state stream of one run: Core's timestamp, position, velocity, drive torque and the servo inputs Core
    reports (target position, feedforward torque) per sample.

    Arrays grow by doubling, so the gRPC callback thread does a few copies per run instead of one list append per
    joint value; the lock only guards against reading while a sample is written.
    """

    def __init__(self, dof: int) -> None:
        self._lock = threading.Lock()
        self._count = 0
        self._t = np.empty(_INITIAL_SAMPLES)
        self._q = np.empty((_INITIAL_SAMPLES, dof))
        self._dq = np.empty((_INITIAL_SAMPLES, dof))
        self._tau = np.empty((_INITIAL_SAMPLES, dof))
        self._q_target = np.empty((_INITIAL_SAMPLES, dof))
        self._tau_ff = np.empty((_INITIAL_SAMPLES, dof))

    def __call__(self, state: Any) -> None:
        stamp = state.timestamp.timestamp()  # pybind's naive local datetime of Core's steady clock
        with self._lock:
            if self._count == len(self._t):
                self._grow()
            index = self._count
            self._t[index] = stamp
            self._q[index] = state.position
            self._dq[index] = state.velocity
            self._tau[index] = state.torque
            self._q_target[index] = state.target_position
            self._tau_ff[index] = state.target_feedforward_torque
            self._count += 1

    def _grow(self) -> None:
        size = 2 * len(self._t)
        for name in _FIELDS:
            old = getattr(self, name)
            new = np.empty((size, *old.shape[1:]))
            new[: len(old)] = old
            setattr(self, name, new)

    def arrays(self) -> dict[str, np.ndarray]:
        with self._lock:
            count = self._count
            return {name[1:]: getattr(self, name)[:count].copy() for name in _FIELDS}

    def latest_stamp(self) -> float | None:
        with self._lock:
            return float(self._t[self._count - 1]) if self._count else None


@dataclass
class Segment:
    """One scenario of a run: when its command left the client and what it asked for."""

    name: str
    kind: str
    t_start: float  # CLOCK_MONOTONIC [s]
    duration_s: float
    joint: str | None = None
    target: list[float] = field(default_factory=list)
    extra: dict[str, Any] = field(default_factory=dict)


@dataclass
class RunRecord:
    plant: str
    run: str
    joint_names: list[str]
    segments: list[Segment]
    arrays: dict[str, np.ndarray]
    clock_offset_s: float | None  # host CLOCK_MONOTONIC minus Core's newest stamp at the end (informative)
    info: dict[str, Any] = field(default_factory=dict)

    def save(self, directory: Path) -> Path:
        directory.mkdir(parents=True, exist_ok=True)
        stem = directory / f"{self.plant}-{self.run}"
        np.savez_compressed(stem.with_suffix(".npz"), **self.arrays)
        meta = {"plant": self.plant, "run": self.run, "joint_names": self.joint_names,
                "segments": [asdict(segment) for segment in self.segments], "clock_offset_s": self.clock_offset_s,
                "info": self.info}
        stem.with_suffix(".json").write_text(json.dumps(meta, indent=1) + "\n", encoding="utf-8")
        return stem

    @classmethod
    def load(cls, stem: Path) -> RunRecord:
        meta = json.loads(stem.with_suffix(".json").read_text(encoding="utf-8"))
        with np.load(stem.with_suffix(".npz")) as data:
            arrays = {key: data[key] for key in data.files}
        return cls(plant=meta["plant"], run=meta["run"], joint_names=meta["joint_names"],
                   segments=[Segment(**segment) for segment in meta["segments"]], arrays=arrays,
                   clock_offset_s=meta["clock_offset_s"], info=meta.get("info", {}))


class SilDriver:
    """One connected plant: brings Core up, runs the catalog's scenarios of one run and returns the record."""

    def __init__(self, sdk: Any, address: str, robot_model: str, *, connect_timeout_s: float = 120.0,
                 log=print) -> None:
        self._sdk = sdk
        self._log = log
        self._robot = sdk.create_robot(address, robot_model)
        deadline = time.monotonic() + connect_timeout_s
        while not self._robot.connect():
            if time.monotonic() > deadline:
                raise SilDriveError(f"no gRPC connection to Core at {address} within {connect_timeout_s:.0f} s")
            time.sleep(0.5)
        model = self._robot.model()
        self.joint_names = list(model.robot_joint_names)
        self._body = list(model.body_idx)
        self._head = list(model.head_idx)
        self._right_arm = list(model.right_arm_idx)
        self._dynamics = self._robot.get_dynamics()
        self._dyn_state = self._dynamics.make_state(["base"], self.joint_names)
        self._dyn_state.set_gravity(GRAVITY)

    # --- bring-up ----------------------------------------------------------------------------------------------------

    def bring_up(self) -> None:
        for name, call in (("power_on", self._robot.power_on), ("servo_on", self._robot.servo_on)):
            if not call(".*"):
                raise SilDriveError(f"{name} was refused")
        states = self._sdk.ControlManagerState.State
        if self._robot.get_control_manager_state().state in (states.MajorFault, states.MinorFault):
            self._robot.reset_fault_control_manager()
        if not self._robot.enable_control_manager():
            raise SilDriveError("enable_control_manager was refused")

    def close(self) -> None:
        try:
            self._robot.disconnect()
        except RuntimeError:  # a lost Core is reported by the run itself
            pass

    # --- the run -----------------------------------------------------------------------------------------------------

    def run(self, plant: str, run: str, catalog: Catalog, *, info: dict[str, Any] | None = None) -> RunRecord:
        recorder = StateRecorder(len(self.joint_names))
        self._robot.start_state_update(recorder, catalog.stream_rate_hz)
        segments: list[Segment] = []
        try:
            if run == GRAVITY_RUN:
                for hold in catalog.holds:
                    segments.append(self._hold(hold))
            else:
                base = catalog.base_pose.vector(self.joint_names)
                for step in catalog.steps:
                    self._move(base, 2.0, "base pose")
                    segments.append(self._step(step, base))
                for chirp in catalog.chirps:
                    self._move(base, 2.0, "base pose")
                    segments.append(self._chirp(chirp, base))
                for case in catalog.impedance:
                    self._move(base, 2.0, "base pose")
                    segments.append(self._impedance(case, base))
            time.sleep(0.2)  # the last window's samples are in flight
        finally:
            self._robot.stop_state_update()
        arrays = recorder.arrays()
        latest = recorder.latest_stamp()
        record = RunRecord(plant=plant, run=run, joint_names=self.joint_names, segments=segments, arrays=arrays,
                           clock_offset_s=None if latest is None else time.monotonic() - latest, info=info or {})
        record.info["gravity_term"], record.info["gravity_tilt_sensitivity"] = self._gravity_terms(record)
        return record

    # --- scenarios ---------------------------------------------------------------------------------------------------

    def _hold(self, hold: Hold) -> Segment:
        target = hold.pose.vector(self.joint_names)
        self._move(target, hold.move_s, hold.name)
        start = time.monotonic()
        time.sleep(hold.settle_s + hold.window_s)
        return Segment(hold.name, "hold", start, hold.settle_s + hold.window_s, target=target,
                       extra={"window_s": hold.window_s})

    def _step(self, step: Step, base: list[float]) -> Segment:
        target = list(base)
        target[self.joint_names.index(step.joint)] += step.delta_rad
        start = time.monotonic()
        handler = self._robot.send_command(self._position_command(target, step.minimum_time_s), 1)
        time.sleep(step.record_s)
        self._finish(handler, step.name)
        return Segment(step.name, "step", start, step.record_s, joint=step.joint, target=target,
                       extra={"delta_rad": step.delta_rad, "final_window_s": step.final_window_s})

    def _chirp(self, chirp: Chirp, base: list[float]) -> Segment:
        index = self.joint_names.index(chirp.joint)
        stream = self._robot.create_command_stream(1)
        period = 1.0 / chirp.stream_hz
        start = time.monotonic()
        try:
            next_send = start
            while (elapsed := time.monotonic() - start) <= chirp.duration_s + 0.5:
                target = list(base)
                target[index] += chirp.target(elapsed)  # from the clock, so a late send is late, not stretched
                stream.send_command(self._position_command(target, 0.01, hold_s=1.0, velocity_limit=2.0,
                                                           acceleration_limit=20.0))
                next_send += period
                time.sleep(max(0.0, next_send - time.monotonic()))
        finally:
            stream.cancel()
        time.sleep(0.5)
        return Segment(chirp.name, "chirp", start, chirp.duration_s + 0.5, joint=chirp.joint, target=list(base),
                       extra=asdict(chirp))

    def _impedance(self, case: ImpedanceHold, base: list[float]) -> Segment:
        target = list(base)
        for name, offset in case.offsets.items():
            target[self.joint_names.index(name)] += offset
        arm = self._right_arm
        sdk = self._sdk
        stiffness = [case.stiffness.get(self.joint_names[index], 0.0) for index in arm]
        impedance = (sdk.JointImpedanceControlCommandBuilder()
                     .set_command_header(sdk.CommandHeaderBuilder().set_control_hold_time(case.record_s + 2.0))
                     .set_minimum_time(case.minimum_time_s)
                     .set_position(np.asarray([target[index] for index in arm]))
                     .set_stiffness(np.asarray(stiffness))
                     .set_damping_ratio(case.damping_ratio)
                     .set_torque_limit(np.full(len(arm), case.torque_limit_nm)))
        command = sdk.RobotCommandBuilder().set_command(sdk.ComponentBasedCommandBuilder().set_body_command(
            sdk.BodyComponentBasedCommandBuilder().set_right_arm_command(impedance)))
        start = time.monotonic()
        handler = self._robot.send_command(command, 1)
        time.sleep(case.record_s)
        handler.cancel()
        joint = next(iter(case.offsets))
        return Segment(case.name, "impedance", start, case.record_s, joint=joint, target=target,
                       extra={"final_window_s": case.final_window_s, "stiffness": dict(case.stiffness)})

    # --- commands ----------------------------------------------------------------------------------------------------

    def _position_command(self, target: list[float], minimum_time: float, *, hold_s: float | None = None,
                          velocity_limit: float | None = None, acceleration_limit: float | None = None):
        """Body and head joint position commands to ``target`` (all robot joints, robot order)."""
        sdk = self._sdk
        # builders are consumed when the command is built, so each command gets new ones
        def joint_position(indices: list[int]):
            builder = sdk.JointPositionCommandBuilder().set_minimum_time(minimum_time).set_position(
                np.asarray([target[index] for index in indices]))
            if hold_s is not None:
                builder.set_command_header(sdk.CommandHeaderBuilder().set_control_hold_time(hold_s))
            if velocity_limit is not None:
                builder.set_velocity_limit(np.full(len(indices), velocity_limit))
            if acceleration_limit is not None:
                builder.set_acceleration_limit(np.full(len(indices), acceleration_limit))
            return builder

        component = sdk.ComponentBasedCommandBuilder().set_body_command(
            sdk.BodyCommandBuilder().set_command(joint_position(self._body)))
        if self._head:
            component.set_head_command(sdk.HeadCommandBuilder().set_command(joint_position(self._head)))
        return sdk.RobotCommandBuilder().set_command(component)

    def _move(self, target: list[float], minimum_time: float, what: str) -> None:
        handler = self._robot.send_command(self._position_command(target, minimum_time), 1)
        if not handler.wait_for(int((minimum_time + 15.0) * 1000)):
            handler.cancel()
            raise SilDriveError(f"the motion to {what} did not finish within {minimum_time + 15.0:.0f} s")
        self._finish(handler, what)

    def _finish(self, handler, what: str) -> None:
        handler.wait_for(10_000)
        code = handler.get().finish_code
        if code != self._sdk.RobotCommandFeedback.FinishCode.Ok:
            raise SilDriveError(f"{what}: Core finished the command with {code.name}")

    # --- reference -----------------------------------------------------------------------------------------------------

    def gravity_term(self, q: np.ndarray, gravity: np.ndarray = GRAVITY) -> np.ndarray:
        state = self._dyn_state
        zeros = np.zeros(len(self.joint_names))
        state.set_gravity(gravity)
        state.set_q(np.asarray(q, dtype=float))
        state.set_qdot(zeros)
        state.set_qddot(zeros)
        self._dynamics.compute_forward_kinematics(state)
        self._dynamics.compute_diff_forward_kinematics(state)
        self._dynamics.compute_2nd_diff_forward_kinematics(state)
        return np.asarray(self._dynamics.compute_gravity_term(state), dtype=float)

    def _gravity_terms(self, record: RunRecord) -> tuple[dict[str, list[float]], dict[str, dict[str, list[float]]]]:
        """Per hold window (none for the trajectory run): the URDF gravity term at the mean position with a level
        base, and its derivatives by base roll and pitch [N*m/rad]."""
        terms, sensitivities = {}, {}
        t, q = record.arrays["t"], record.arrays["q"]
        for segment in record.segments:
            if segment.kind != "hold":
                continue
            end = segment.t_start + segment.duration_s
            mask = (t >= end - segment.extra["window_s"]) & (t <= end)
            if mask.any():
                mean_q = q[mask].mean(axis=0)
                terms[segment.name] = self.gravity_term(mean_q).tolist()
                sensitivities[segment.name] = {axis: self.gravity_term(mean_q, derivative).tolist()
                                               for axis, derivative in TILT_GRAVITY_DERIVATIVES.items()}
        return terms, sensitivities
