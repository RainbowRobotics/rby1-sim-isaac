#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Drive the simulator's former built-in demo trajectory through rby1 core (DEC-22).

Until P3.03 the simulator had a standalone mode: without rby1 core, its own Python servo held the body at the
zero pose and ramped the wheels up to a fixed speed over 20 s. The joint servo now runs in rby1 core, so the
same motion is an ordinary rby1-sdk client: power on, servo on, enable, hold the body and head at the zero pose
and ramp the wheels to the model's reference speed, then stop them. It works on the simulator and, since it only
uses rby1-sdk, on a robot (see ``--allow-remote``).

The wheels follow the old ramp for ``--duration`` seconds (ramp included) and then stop within
WHEEL_STOP_SECONDS. A duration shorter than the 20 s ramp ends the ramp early, at the speed the old ramp had at
that time. The whole profile is one rby1 core command: rby1 core's joint velocity control accelerates over its
minimum time, holds for the header's hold time and decelerates at the acceleration limit, so the stop does not
depend on a second command being accepted.

Usage (in a session started with ``rby1-sim run``; ``docker/run.sh`` starts both):

    python3 examples/demo_trajectory.py --model m_1.3
    python3 examples/demo_trajectory.py --model a --check     # exit 1 if tracking is off (see --check)

The gripper part of the old trajectory (closed, then open from 4 s to 8 s) is in examples/gripper_example.py.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
from dataclasses import dataclass, field

import numpy as np

# The model registry (reference wheel speeds) is in ../src/rby1_sim.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from rby1_sim.common.grpc_address import GrpcAddress  # noqa: E402
from rby1_sim.models import registry  # noqa: E402

# The old standalone ramp: wheel speed = reference x clip(0.05 t, 0, 1), i.e. full speed after 20 s.
WHEEL_RAMP_SECONDS = 20.0
WHEEL_STOP_SECONDS = 2.0
TRACKING_TOLERANCE_RAD = 0.05
# The steady-speed window starts this long after the ramp ends, so the servo has settled on the new speed.
WHEEL_SETTLE_SECONDS = 1.0
WHEEL_SPEED_TOLERANCE = 0.05  # fraction of the target speed
STATE_RATE_HZ = 100
WHEEL_STOPPED_RAD_S = 0.05
# The state stream keeps being recorded this long after the command ends; its second half must show stopped wheels.
STOPPED_SAMPLE_SECONDS = 0.5
# Slack for gRPC and control start-up on top of the command's own length before the demo gives up on it.
COMMAND_TIMEOUT_MARGIN_SECONDS = 10.0
EXIT_TRACKING_FAILED = 1
EXIT_USAGE = 2
EXIT_PEER_LOST = 5


@dataclass(frozen=True)
class WheelProfile:
    """The old ramp cut at ``duration``, then a stop: what rby1 core is asked to do and when it must be done."""

    peak: np.ndarray
    ramp_seconds: float
    hold_seconds: float
    stop_seconds: float

    @classmethod
    def for_duration(cls, wheel_target: np.ndarray, duration: float) -> WheelProfile:
        ramp_seconds = min(duration, WHEEL_RAMP_SECONDS)
        return cls(peak=wheel_target * (ramp_seconds / WHEEL_RAMP_SECONDS), ramp_seconds=ramp_seconds,
                   hold_seconds=duration - ramp_seconds,
                   # A short ramp reaches a low speed; it stops no slower than it ramped.
                   stop_seconds=min(WHEEL_STOP_SECONDS, ramp_seconds))

    @property
    def motion_seconds(self) -> float:
        return self.ramp_seconds + self.hold_seconds

    @property
    def total_seconds(self) -> float:
        return self.motion_seconds + self.stop_seconds

    @property
    def stop_acceleration(self) -> np.ndarray:
        # rby1 core decelerates for max|peak| / acceleration seconds, so one limit for all wheels stops them all
        # within stop_seconds (and avoids a zero limit for a wheel whose target is zero).
        return np.full(len(self.peak), float(np.max(np.abs(self.peak))) / self.stop_seconds)

    def steady_window(self) -> tuple[float, float] | None:
        """Seconds after the command start in which the wheels must run at ``peak``, if the hold is long enough."""
        start = self.ramp_seconds + WHEEL_SETTLE_SECONDS
        return (start, self.motion_seconds) if self.motion_seconds - start >= WHEEL_SETTLE_SECONDS else None


@dataclass
class TrackingLog:
    """Samples of the state stream (written by the SDK thread, read after the run)."""

    held_indices: np.ndarray
    wheel_indices: np.ndarray
    held_target: np.ndarray
    max_pose_error: np.ndarray = field(init=False)
    max_tracking_error: np.ndarray = field(init=False)
    times: list[float] = field(default_factory=list)
    wheel_velocities: list[np.ndarray] = field(default_factory=list)
    wheel_target_velocities: list[np.ndarray] = field(default_factory=list)
    samples: int = 0
    started_at: float | None = None
    lock: threading.Lock = field(default_factory=threading.Lock)

    def __post_init__(self) -> None:
        self.max_pose_error = np.zeros(len(self.held_indices))
        self.max_tracking_error = np.zeros(len(self.held_indices))

    def start(self) -> None:
        with self.lock:
            self.started_at = time.monotonic()

    def stop(self) -> None:
        with self.lock:
            self.started_at = None

    def on_state(self, state, *_args) -> None:
        position = np.asarray(state.position)
        with self.lock:
            if self.started_at is None:
                return
            np.maximum(self.max_pose_error, np.abs(position[self.held_indices] - self.held_target),
                       out=self.max_pose_error)
            # rby1 core's own reference of the position-controlled joints at that tick (for velocity-controlled
            # joints such as the wheels, Core reports no position reference).
            tracking = np.abs(position[self.held_indices] - np.asarray(state.target_position)[self.held_indices])
            np.maximum(self.max_tracking_error, tracking, out=self.max_tracking_error)
            self.times.append(time.monotonic() - self.started_at)
            self.wheel_velocities.append(np.asarray(state.velocity)[self.wheel_indices].copy())
            self.wheel_target_velocities.append(np.asarray(state.target_velocity)[self.wheel_indices].copy())
            self.samples += 1

    def wheel_velocity_errors(self) -> np.ndarray:
        return (np.asarray(self.wheel_velocities) - np.asarray(self.wheel_target_velocities)).reshape(
            -1, len(self.wheel_indices))

    def max_wheel_tracking_error(self) -> np.ndarray:
        """Per wheel, the largest position error against rby1 core's reference [rad].

        Core drives the wheels in velocity mode and reports their target velocity, not a target position, so the
        error is the integral of measured minus target velocity. Both terms share the sample times, so a
        simulation that runs slower than real time does not bias it (an integral of the target alone would).
        """
        errors = self.wheel_velocity_errors()
        if len(errors) < 2:
            return np.zeros(len(self.wheel_indices))
        steps = 0.5 * (errors[1:] + errors[:-1]) * np.diff(np.asarray(self.times))[:, None]
        return np.abs(np.cumsum(steps, axis=0)).max(axis=0)

    def wheel_velocity_between(self, start: float, end: float) -> np.ndarray:
        times = np.asarray(self.times)
        return np.asarray(self.wheel_velocities)[(times >= start) & (times <= end)].reshape(-1, len(self.wheel_indices))


def parse_args(argv: list[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--address", default="127.0.0.1:50051", help="rby1 core gRPC address (default: %(default)s)")
    parser.add_argument("--model", default="m", help=f"robot model: {registry.model_names()} (default: %(default)s)")
    parser.add_argument("--duration", type=float, default=30.0,
                        help=f"seconds of wheel motion, ramp included; the wheels then stop within "
                             f"{WHEEL_STOP_SECONDS:g} s (default: %(default)s)")
    parser.add_argument("--speed-scale", type=float, default=1.0,
                        help="fraction of the model's reference wheel speed (default: %(default)s)")
    parser.add_argument("--check", action="store_true",
                        help=f"exit {EXIT_TRACKING_FAILED} if a body or head joint leaves its pose, or any joint "
                             f"leaves rby1 core's reference, by more than {TRACKING_TOLERANCE_RAD} rad, if the wheels "
                             f"miss their speed after the ramp by more than {WHEEL_SPEED_TOLERANCE:.0%}%, or if they "
                             f"have not stopped at the end")
    parser.add_argument("--allow-remote", action="store_true",
                        help="allow a non-loopback address; the wheels drive, so make sure the robot has room")
    parser.add_argument("--connect-timeout", type=float, default=120.0, help="seconds to wait for rby1 core")
    args = parser.parse_args(argv)
    try:
        loopback = GrpcAddress.parse(args.address).is_loopback
    except ValueError as error:
        parser.error(f"--address {error}")
    if not loopback and not args.allow_remote:
        parser.error(f"{args.address} is not a loopback address: this demo drives the wheels. Pass --allow-remote "
                     "to run it on a robot.")
    if args.duration <= 0.0 or not 0.0 < args.speed_scale <= 1.0:
        parser.error("--duration must be positive and --speed-scale in (0, 1]")
    return args


def connect(rby, address: str, sdk_model: str, timeout: float):
    robot = rby.create_robot(address, sdk_model)
    deadline = time.monotonic() + timeout
    while not robot.connect():
        if time.monotonic() > deadline:
            raise SystemExit(f"no rby1 core at {address} after {timeout:.0f} s")
        time.sleep(1.0)
    return robot


def zero_pose_command(rby, robot_model, hold_seconds: float, minimum_time: float):
    """Body and head to the zero pose (the old standalone target), held for ``hold_seconds``."""
    def joint_position(dof: int):
        header = rby.CommandHeaderBuilder().set_control_hold_time(hold_seconds)
        return (rby.JointPositionCommandBuilder().set_command_header(header)
                .set_minimum_time(minimum_time).set_position(np.zeros(dof)))

    return (rby.ComponentBasedCommandBuilder()
            .set_body_command(rby.BodyCommandBuilder().set_command(joint_position(len(robot_model.body_idx))))
            .set_head_command(rby.HeadCommandBuilder().set_command(joint_position(len(robot_model.head_idx)))))


def wheel_command(rby, profile: WheelProfile):
    """The wheel profile as one joint velocity command: ramp (minimum time), hold (hold time), stop (limit)."""
    header = rby.CommandHeaderBuilder().set_control_hold_time(profile.hold_seconds)
    velocity = (rby.JointVelocityCommandBuilder().set_command_header(header).set_velocity(profile.peak)
                .set_acceleration_limit(profile.stop_acceleration).set_minimum_time(profile.ramp_seconds))
    return rby.MobilityCommandBuilder().set_command(velocity)


def finish(rby, handler, what: str, length: float) -> str | None:
    """Wait for a command and return why it failed, or None. Cancels it if rby1 core does not finish it in time."""
    deadline = time.monotonic() + length + COMMAND_TIMEOUT_MARGIN_SECONDS
    while not handler.wait_for(100):  # short waits so that Ctrl+C reaches the caller's cleanup
        if time.monotonic() > deadline:
            handler.cancel()
            return f"{what}: rby1 core did not finish it within {length + COMMAND_TIMEOUT_MARGIN_SECONDS:.0f} s"
    finish_code = handler.get().finish_code
    if finish_code != rby.RobotCommandFeedback.FinishCode.Ok:
        return f"{what}: rby1 core finished it with {finish_code} (see the rby1 core log)"
    return None


def evaluate(log: TrackingLog, profile: WheelProfile, joint_names: list[str]) -> tuple[dict, list[str]]:
    """The report and the --check failures."""
    worst_held = int(np.argmax(log.max_pose_error))
    worst_tracking = int(np.argmax(log.max_tracking_error))
    wheel_tracking = log.max_wheel_tracking_error()
    worst_wheel = int(np.argmax(wheel_tracking))
    velocity_errors = log.wheel_velocity_errors()
    window = profile.steady_window()
    steady = log.wheel_velocity_between(*window) if window else np.empty((0, len(profile.peak)))
    last = log.times[-1] if log.times else 0.0
    end = (log.wheel_velocity_between(max(profile.total_seconds, last - STOPPED_SAMPLE_SECONDS / 2), np.inf)
           if last >= profile.total_seconds else np.empty((0, len(profile.peak))))
    report = {
        "samples": log.samples,
        "max_pose_error_rad": float(log.max_pose_error[worst_held]),
        "worst_held_joint": joint_names[log.held_indices[worst_held]],
        "max_tracking_error_rad": float(log.max_tracking_error[worst_tracking]),
        "worst_tracking_joint": joint_names[log.held_indices[worst_tracking]],
        "max_wheel_tracking_error_rad": float(wheel_tracking[worst_wheel]),
        "worst_tracking_wheel": joint_names[log.wheel_indices[worst_wheel]],
        # Not gated: how far the wheel speed swings around Core's target while the position keeps up.
        "wheel_velocity_error_rms_rad_s": (float(np.sqrt(np.mean(velocity_errors ** 2)))
                                           if len(velocity_errors) else None),
        "wheel_target_rad_s": profile.peak.tolist(),
        "wheel_steady_window_s": list(window) if window else None,
        "wheel_velocity_steady_mean_rad_s": steady.mean(axis=0).round(4).tolist() if len(steady) else None,
        "wheel_velocity_end_max_rad_s": float(np.abs(end).max()) if len(end) else None,
    }
    failures = []
    if log.samples == 0:
        failures.append("no state samples were recorded")
    if report["max_pose_error_rad"] > TRACKING_TOLERANCE_RAD:
        failures.append(f"{report['worst_held_joint']} left its pose by {report['max_pose_error_rad']:.4f} rad")
    if report["max_tracking_error_rad"] > TRACKING_TOLERANCE_RAD:
        failures.append(f"{report['worst_tracking_joint']} left rby1 core's reference by "
                        f"{report['max_tracking_error_rad']:.4f} rad")
    if report["max_wheel_tracking_error_rad"] > TRACKING_TOLERANCE_RAD:
        failures.append(f"{report['worst_tracking_wheel']} left rby1 core's reference by "
                        f"{report['max_wheel_tracking_error_rad']:.4f} rad")
    if window:
        speed_error = np.abs(steady.mean(axis=0) - profile.peak) if len(steady) else np.full(len(profile.peak), np.inf)
        if np.any(speed_error > WHEEL_SPEED_TOLERANCE * np.abs(profile.peak)):
            failures.append(f"the wheels ran at {report['wheel_velocity_steady_mean_rad_s']} rad/s in "
                            f"{window[0]:.1f}-{window[1]:.1f} s, target {profile.peak.tolist()} rad/s")
    if report["wheel_velocity_end_max_rad_s"] is None or report["wheel_velocity_end_max_rad_s"] > WHEEL_STOPPED_RAD_S:
        failures.append(f"the wheels had not stopped {profile.total_seconds:.1f} s after the start "
                        f"(max |velocity| {report['wheel_velocity_end_max_rad_s']} rad/s)")
    return report, failures


def run(args: argparse.Namespace) -> int:
    import rby1_sdk as rby  # imported here so that --help works without rby1-sdk

    model = registry.parse_model(args.model)
    config = registry.model_config(model)
    wheel_target = np.asarray(config.reference_wheel_target, dtype=float) * args.speed_scale
    profile = WheelProfile.for_duration(wheel_target, args.duration)

    robot = connect(rby, args.address, model.robot, args.connect_timeout)
    robot_model = robot.model()
    wheel_idx = np.asarray(robot_model.mobility_idx)
    held_idx = np.concatenate([np.asarray(robot_model.body_idx), np.asarray(robot_model.head_idx)])
    if len(wheel_idx) != len(wheel_target):
        print(f"rby1 core runs a robot with {len(wheel_idx)} wheels, model {model.display_name} has "
              f"{len(wheel_target)}: pass the --model of the simulator", file=sys.stderr)
        return EXIT_USAGE
    joint_names = [joint.name for joint in robot.get_robot_info().joint_infos]

    if not (robot.power_on(".*") and robot.servo_on(".*")):
        print("power on / servo on failed", file=sys.stderr)
        return EXIT_PEER_LOST
    if robot.get_control_manager_state().state == rby.ControlManagerState.State.MajorFault:
        robot.reset_fault_control_manager()
    if not robot.enable_control_manager():
        print("enable_control_manager failed", file=sys.stderr)
        return EXIT_PEER_LOST

    log = TrackingLog(held_indices=held_idx, wheel_indices=wheel_idx, held_target=np.zeros(len(held_idx)))
    robot.start_state_update(log.on_state, rate=STATE_RATE_HZ)
    handler = None
    try:
        print(f"[demo] {model.display_name}: body and head to the zero pose", flush=True)
        handler = robot.send_command(
            rby.RobotCommandBuilder().set_command(zero_pose_command(rby, robot_model, 1.0, 5.0)), 1)
        if error := finish(rby, handler, "zero pose", 6.0):
            print(f"[demo] {error}", file=sys.stderr)
            return EXIT_PEER_LOST
        print(f"[demo] wheels to {profile.peak.tolist()} rad/s over {profile.ramp_seconds:g} s, "
              f"{profile.motion_seconds:g} s in all, then a stop over {profile.stop_seconds:g} s; "
              f"body and head held", flush=True)
        command = (zero_pose_command(rby, robot_model, profile.total_seconds, 1.0)
                   .set_mobility_command(wheel_command(rby, profile)))
        log.start()
        handler = robot.send_command(rby.RobotCommandBuilder().set_command(command), 1)
        error = finish(rby, handler, "wheel motion", profile.total_seconds)
        if not error:
            time.sleep(STOPPED_SAMPLE_SECONDS)
        log.stop()
        if error:
            print(f"[demo] {error}", file=sys.stderr)
            return EXIT_PEER_LOST
    finally:
        # Ctrl+C or an exception mid-motion: rby1 core brakes a cancelled command before the manager is disabled.
        if handler is not None and not handler.is_done():
            handler.cancel()
            handler.wait_for(int(1000 * (WHEEL_STOP_SECONDS + COMMAND_TIMEOUT_MARGIN_SECONDS)))
        robot.stop_state_update()
        robot.disable_control_manager()

    with log.lock:
        report, failures = evaluate(log, profile, joint_names)
    print(json.dumps({"model": model.display_name, **report}, indent=1), flush=True)
    if args.check and failures:
        for failure in failures:
            print(f"[demo] FAILED: {failure} (tolerance {TRACKING_TOLERANCE_RAD} rad, wheel speed "
                  f"{WHEEL_SPEED_TOLERANCE:.0%}, stopped below {WHEEL_STOPPED_RAD_S} rad/s)", file=sys.stderr)
        return EXIT_TRACKING_FAILED
    return 0


def main(argv: list[str] | None = None) -> int:
    return run(parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
