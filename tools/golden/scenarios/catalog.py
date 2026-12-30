# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The closed-loop golden scenarios G1-G7 (P0.06) and G8, the simulator reset (P1.08).

Each scenario drives Core through the public SDK the way a user would: power,
servo and control manager calls, the real-time control loop, the joint
impedance command stream, mobility commands and power cycling. The harness
records the plant <-> Core traffic meanwhile (``harness.sh record --scenario``).

A scenario only talks to a :class:`Session`. The SDK one lives in
``sdk_session.py``; tests use a fake. Joints are named as in the SDK model;
joints a model does not have are skipped (for example torso_4 exists on every
model, wheels differ).

Commanded amplitudes stay small on purpose: the recordings stand for ordinary
use, and later stages replay them through protection checks that must not trip.
The plant's answer is not always small: on Model M, G5's turn and sideways
segments drive torso_0 to about 550 N*m peaks (see harness.md, Known limits).
"""
from __future__ import annotations

import hashlib
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field
from math import radians
from pathlib import Path
from typing import Protocol

import numpy as np
from schedule import FEEDBACK_GAIN_MAX, RtSchedule, Timeline

MODELS = ("a", "m", "m_v1.3")  # harness model keys


class Session(Protocol):
    """What a scenario may ask of the robot (implemented with rby1-sdk in sdk_session.py)."""

    model: str
    joint_names: tuple[str, ...]

    def event(self, name: str, **detail) -> None: ...
    def bring_up(self) -> None: ...
    def sleep(self, seconds: float) -> None: ...
    def move_joints(self, posture: Mapping[str, float], minimum_time: float) -> None: ...
    def position(self) -> np.ndarray: ...
    def gravity_torque(self, position: np.ndarray) -> np.ndarray: ...
    def real_time(self, schedule: RtSchedule) -> None: ...
    def impedance_steps(
        self,
        group: str,
        steps: Sequence[tuple[float, Mapping[str, float]]],
        stiffness: Mapping[str, float],
        torque_limit: Mapping[str, float],
        rate_hz: float,
    ) -> None: ...
    def se2_velocity(self, linear: tuple[float, float], angular: float, seconds: float) -> None: ...
    def power_cycle(self, off_seconds: float) -> None: ...
    def start_move_joints(self, posture: Mapping[str, float], minimum_time: float) -> None: ...
    def reset_plant(self, timeout: float) -> None: ...
    def expect_core_reset(self) -> None: ...
    def hold_still(self, seconds: float, tolerance: float) -> None: ...


@dataclass(frozen=True)
class Scenario:
    name: str
    title: str
    run: Callable[[Session], None]
    models: tuple[str, ...] = MODELS
    gripper: bool = False
    helper: str | None = None  # script in this directory that runs inside the plant container
    # Needs a plant with the headless reset trigger (P1.08 sources, harness P0_SRC_DIR); the 4bb8828 plant has none.
    needs_reset_trigger: bool = False
    cap_seconds: float = 60.0  # recording window cap; the scenario normally ends it much earlier
    files: tuple[str, ...] = field(default=("catalog.py", "schedule.py", "sdk_session.py", "run_scenario.py"))

    def sha256(self, directory: Path | None = None) -> str:
        """Digest of the scenario name and every file that defines it (recorded in the log header)."""
        directory = directory or Path(__file__).resolve().parent
        digest = hashlib.sha256(self.name.encode())
        for name in (*self.files, *((self.helper,) if self.helper else ())):
            digest.update(name.encode() + b"\0" + (directory / name).read_bytes())
        return digest.hexdigest()


ARM_MOTION_JOINTS = ("right_arm_1", "right_arm_3", "right_arm_5", "right_arm_6")

# Arms off their joint limits (right_arm_1 and right_arm_3 have their upper limit just above 0, so the zero pose
# leaves no room for a positive step); the torso and head stay at 0. Reached with a Core joint position command.
READY_POSTURE = {"right_arm_1": radians(-10.0), "right_arm_3": radians(-60.0),
                 "left_arm_1": radians(10.0), "left_arm_3": radians(-60.0)}
READY_SECONDS = 2.0


def mirrored(offsets: Mapping[str, float]) -> dict[str, float]:
    """Add the left-arm mirror of every right-arm entry; arm_1 (shoulder roll) changes sign, as in the SDK ready pose."""
    out = dict(offsets)
    for joint, value in offsets.items():
        if joint.startswith("right_arm_"):
            left = joint.replace("right_", "left_")
            out[left] = -value if joint.endswith("_1") else value
    return out


def _present(session: Session, offsets: Mapping[str, float]) -> dict[str, float]:
    return {joint: value for joint, value in offsets.items() if joint in session.joint_names}


def g1_hold(session: Session) -> None:
    """Power on, servo on, enable the control manager, hold 5 s."""
    session.bring_up()
    session.sleep(5.0)


def bring_up_ready(session: Session) -> None:
    session.bring_up()
    session.move_joints(READY_POSTURE, READY_SECONDS)


def g2_position_steps_and_sines(session: Session) -> None:
    """From the ready posture: rate-limited position steps, then 1 Hz and 3 Hz sines, on torso_1, torso_4,
    right_arm_1/3/5/6, head_0 and the left-arm mirrors, through the real-time loop at full feedback gain."""
    bring_up_ready(session)
    step = _present(session, mirrored({"torso_1": radians(0.5), "torso_4": radians(0.5), "head_0": radians(1.0),
                                       **{joint: radians(1.0) for joint in ARM_MOTION_JOINTS}}))
    slow = step
    fast = {joint: 0.25 * value for joint, value in step.items()}
    timeline = Timeline(session.joint_names)
    (timeline.hold(0.5)
     .set(offsets=step).hold(1.5)
     .set(offsets={joint: 0.0 for joint in step}).hold(1.5)
     .sine(2.0, 1.0, slow)
     .sine(1.0, 3.0, fast)
     .hold(0.5))
    session.real_time(timeline.build())


G3_STIFFNESS = {
    "right_arm_0": 900.0, "right_arm_1": 900.0, "right_arm_2": 900.0, "right_arm_3": 500.0,
    "right_arm_4": 500.0, "right_arm_5": 500.0, "right_arm_6": 1000.0,
}
G3_TORQUE_LIMIT = {
    "right_arm_0": 60.0, "right_arm_1": 60.0, "right_arm_2": 60.0, "right_arm_3": 40.0,
    "right_arm_4": 10.0, "right_arm_5": 10.0, "right_arm_6": 8.0,
}


def g3_joint_impedance_step(session: Session) -> None:
    """Joint impedance steps on right_arm_3 (K 500) and right_arm_6 (K 1000) through the command stream; Core
    computes the impedance torque and sends it as feed-forward with zero feedback gain."""
    bring_up_ready(session)
    step = {"right_arm_3": radians(2.0), "right_arm_6": radians(0.25)}
    rest = {joint: 0.0 for joint in step}
    session.impedance_steps("right_arm", [(1.0, rest), (2.0, step), (2.0, rest)], G3_STIFFNESS, G3_TORQUE_LIMIT,
                            rate_hz=50.0)
    session.sleep(0.5)


def g4_gravity_impedance_blend(session: Session) -> None:
    """Fractional feedback gains on both arms with gravity feed-forward ``(1 - fbg/10) g(q)``: the PD part and the
    feed-forward share the holding torque. A 1 deg right_arm_3 step runs at fbg 5."""
    bring_up_ready(session)
    position = session.position()
    gravity = session.gravity_torque(position)
    arms = [joint for joint in session.joint_names if "_arm_" in joint]
    arm_index = [session.joint_names.index(joint) for joint in arms]

    timeline = Timeline(session.joint_names)

    def blend(level: int) -> None:
        feedforward = np.zeros(len(session.joint_names))
        feedforward[arm_index] = (1.0 - level / FEEDBACK_GAIN_MAX) * gravity[arm_index]
        timeline.set(feedback_gain={joint: level for joint in arms}, feedforward=feedforward)

    timeline.hold(0.5)
    for level, seconds in ((7, 1.5), (5, 0.5)):
        blend(level)
        timeline.hold(seconds)
    timeline.set(offsets={"right_arm_3": radians(1.0)}).hold(1.0)
    timeline.set(offsets={"right_arm_3": 0.0}).hold(1.0)
    for level, seconds in ((3, 1.5), (5, 1.0), (FEEDBACK_GAIN_MAX, 1.0)):
        blend(level)
        timeline.hold(seconds)
    session.real_time(timeline.build())


def g5_wheel_velocity(session: Session) -> None:
    """Mobility commands: forward, turn, and on the mecanum base (Model M) sideways, then stand.

    On Model M the turn and sideways segments shake the body, and torso_0, holding its position, peaks near
    550 N*m around an unchanged mean (forward driving stays below 65 N*m). Lower the angular and sideways
    rates here before a protection replay (P2/P3) if that peak trips it; doing so changes the scenario digest.
    """
    session.bring_up()
    session.se2_velocity((0.2, 0.0), 0.0, 2.0)
    session.se2_velocity((0.0, 0.0), 0.5, 2.0)
    if session.model != "a":
        session.se2_velocity((0.0, 0.2), 0.0, 2.0)
    session.sleep(1.0)


def g6_power_cycle(session: Session) -> None:
    """Hold, power everything off for 2 s (inactive hold), power on again and hold."""
    session.bring_up()
    session.sleep(1.0)
    session.power_cycle(off_seconds=2.0)
    session.sleep(2.0)


def g7_gripper(session: Session) -> None:
    """Model A with the rb_gripper: hold while gripper_cycle.py opens and closes it inside the plant container."""
    session.bring_up()
    session.sleep(8.0)


# G8 moves the arms from the ready posture towards this one (Core joint position command) and resets midway.
G8_MOVE_POSTURE = {"right_arm_1": radians(-20.0), "right_arm_3": radians(-80.0),
                   "left_arm_1": radians(20.0), "left_arm_3": radians(-80.0)}
G8_MOVE_SECONDS = 2.0
G8_RESET_TIMEOUT = 30.0  # marker poll, Core reset, settle (0.5 s) and the Isaac world reset (about 1 s)
G8_HOLD_SECONDS = 5.0
# A body joint that moves more than this during the hold after the reset fails G8. In simulation (0.12.0 Model A
# image, CPU physics) the hold stays under 0.0003 rad, so this bound only catches a plant that does not hold.
G8_HOLD_TOLERANCE = 0.01


def g8_reset(session: Session) -> None:
    """Reset the simulator midway through a joint move, then check what a user sees: the move is cancelled, Core's
    control manager is Idle (not faulted) and the power off, the robot is back at the zero pose; after bring-up it
    holds still for 5 s."""
    bring_up_ready(session)
    session.start_move_joints(G8_MOVE_POSTURE, G8_MOVE_SECONDS)
    session.sleep(0.5)
    session.reset_plant(G8_RESET_TIMEOUT)
    session.expect_core_reset()
    session.sleep(1.0)
    session.bring_up()
    session.hold_still(G8_HOLD_SECONDS, G8_HOLD_TOLERANCE)


SCENARIOS: dict[str, Scenario] = {
    s.name: s
    for s in (
        Scenario("G1", "hold", g1_hold),
        Scenario("G2", "position steps and sines", g2_position_steps_and_sines),
        Scenario("G3", "joint impedance step", g3_joint_impedance_step),
        Scenario("G4", "gravity compensation and impedance blend", g4_gravity_impedance_blend),
        Scenario("G5", "wheel velocity", g5_wheel_velocity),
        Scenario("G6", "power off and on", g6_power_cycle),
        Scenario("G7", "gripper open and close", g7_gripper, models=("a",), gripper=True, helper="gripper_cycle.py"),
        Scenario("G8", "simulator reset mid-motion", g8_reset, needs_reset_trigger=True),
    )
}


def get(name: str) -> Scenario:
    try:
        return SCENARIOS[name.upper()]
    except KeyError:
        raise KeyError(f"unknown scenario {name!r} (known: {', '.join(SCENARIOS)})") from None
