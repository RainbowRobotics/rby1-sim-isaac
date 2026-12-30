# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The three-plant SIL scenarios (P4.07): what every plant is asked to do, as data.

Poses and steps name joints by their Core names (``torso_1``, ``right_arm_3``); a joint a pose leaves out is held at
0. Nothing here talks to a robot: ``drive.py`` sends these with rby1-sdk and ``compare.py`` judges the records, so
the catalog can be read, tested and extended without a Core.

Two runs per plant, because one control JSON cannot serve both questions (both report the ideal drive torque,
see :func:`control_override`):

- ``gravity``: the static holds, with the body and head friction set to 0 by a control override. At rest a
  frictionless joint's drive torque is exactly its gravity term, so the 0.05 N*m gate measures mass and centre of
  mass, not where friction happened to stop the joint.
- ``trajectory``: steps, a small chirp and an impedance hold with the image's control JSON as shipped, so the
  friction model of each engine takes part (the tolerance table accounts for it).
"""
from __future__ import annotations

import json
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field

GRAVITY_RUN = "gravity"
TRAJECTORY_RUN = "trajectory"
RUNS = (GRAVITY_RUN, TRAJECTORY_RUN)

# Joint groups whose friction the gravity run removes; wheels keep theirs, so the base does not roll away.
_FRICTIONLESS_PREFIXES = ("torso_", "right_arm_", "left_arm_", "head_")
_FRICTION_KEYS = ("static_friction", "dynamic_friction", "viscous_friction")


@dataclass(frozen=True)
class Pose:
    """Joint positions in degrees by Core joint name."""

    name: str
    degrees: Mapping[str, float]

    def vector(self, joint_names: Sequence[str]) -> list[float]:
        unknown = sorted(set(self.degrees) - set(joint_names))
        if unknown:
            raise KeyError(f"pose {self.name!r} names joints the robot does not have: {', '.join(unknown)}")
        return [math.radians(self.degrees.get(name, 0.0)) for name in joint_names]


@dataclass(frozen=True)
class Hold:
    """Move to ``pose``, let it settle, average the drive torque over the last ``window_s``."""

    pose: Pose
    move_s: float = 3.0
    settle_s: float = 2.0
    window_s: float = 1.0

    @property
    def name(self) -> str:
        return f"hold/{self.pose.name}"


@dataclass(frozen=True)
class Step:
    """From the base pose, one joint by ``delta_rad`` as fast as Core's trajectory allows; record ``record_s``."""

    joint: str
    delta_rad: float
    minimum_time_s: float = 0.05
    record_s: float = 2.0
    final_window_s: float = 0.3

    @property
    def name(self) -> str:
        return f"step/{self.joint}"


@dataclass(frozen=True)
class Chirp:
    """A streamed linear chirp on one joint around the base pose (rad, Hz). It stays below 3 Hz, because
    chirp rows above 3 Hz are reported and never gated (plan §7 L3, DEC-78)."""

    joint: str
    amplitude_rad: float = 0.05
    start_hz: float = 0.2
    end_hz: float = 2.0
    duration_s: float = 8.0
    stream_hz: float = 100.0

    @property
    def name(self) -> str:
        return f"chirp/{self.joint}"

    def target(self, t: float) -> float:
        """Offset from the base pose at ``t`` s; a fade of one start period at each end keeps the start smooth."""
        if not 0.0 <= t <= self.duration_s:
            return 0.0
        rate = (self.end_hz - self.start_hz) / self.duration_s
        phase = 2.0 * math.pi * (self.start_hz * t + 0.5 * rate * t * t)
        fade_s = 1.0 / self.start_hz
        envelope = min(1.0, t / fade_s, (self.duration_s - t) / fade_s)
        return self.amplitude_rad * envelope * math.sin(phase)


@dataclass(frozen=True)
class ImpedanceHold:
    """A joint impedance command on the right arm to the base pose plus ``offsets`` (rad), recorded ``record_s``."""

    offsets: Mapping[str, float]
    stiffness: Mapping[str, float]
    damping_ratio: float = 1.0
    torque_limit_nm: float = 30.0
    minimum_time_s: float = 1.0
    record_s: float = 3.0
    final_window_s: float = 0.5
    name: str = "impedance/right_arm"


@dataclass(frozen=True)
class Catalog:
    base_pose: Pose
    holds: tuple[Hold, ...]
    steps: tuple[Step, ...]
    chirps: tuple[Chirp, ...]
    impedance: tuple[ImpedanceHold, ...]
    stream_rate_hz: float = 500.0
    notes: tuple[str, ...] = field(default=())

    def scenario_names(self, run: str) -> list[str]:
        if run == GRAVITY_RUN:
            return [hold.name for hold in self.holds]
        return [case.name for case in (*self.steps, *self.chirps, *self.impedance)]


# The base pose is rby1-sdk's ready pose of the examples (torso squat with a level chest, arms bent): every
# stepped joint is away from its limits there.
READY = Pose("ready", {
    "torso_1": 30.0, "torso_2": -60.0, "torso_3": 30.0,
    "right_arm_0": -45.0, "right_arm_1": -30.0, "right_arm_3": -90.0, "right_arm_5": 45.0,
    "left_arm_0": -45.0, "left_arm_1": 30.0, "left_arm_3": -90.0, "left_arm_5": 45.0,
})

# Five holds that load different joints: upright (torso only), ready, arms forward (shoulder and elbow
# loaded), a torso lean with roll (torso_3/torso_4 loaded) and an asymmetric pose with the head turned.
HOLD_POSES = (
    Pose("zero", {}),
    READY,
    Pose("arms_forward", {
        "right_arm_0": -80.0, "right_arm_1": -10.0, "right_arm_3": -40.0,
        "left_arm_0": -80.0, "left_arm_1": 10.0, "left_arm_3": -40.0,
    }),
    Pose("torso_lean", {
        "torso_1": 20.0, "torso_2": -20.0, "torso_3": 15.0, "torso_4": 15.0,
        "right_arm_1": -20.0, "right_arm_3": -60.0, "left_arm_1": 20.0, "left_arm_3": -60.0,
    }),
    Pose("asymmetric", {
        "torso_1": 10.0, "torso_2": -20.0, "torso_3": 10.0, "torso_5": 20.0,
        "right_arm_1": -70.0, "right_arm_3": -30.0, "right_arm_4": 30.0, "right_arm_5": 30.0,
        "left_arm_0": -30.0, "left_arm_1": 20.0, "left_arm_2": 30.0, "left_arm_3": -100.0, "left_arm_5": -30.0,
        "head_0": 20.0, "head_1": 15.0,
    }),
)

# Per-group steps of the plan row (P3-P6 draft, P4.07): one joint of each servo group.
STEPS = (
    Step("torso_1", 0.1),
    Step("torso_4", 0.1),
    Step("right_arm_1", -0.2),
    Step("right_arm_3", -0.2),
    Step("right_arm_5", -0.2),  # ready is at 45 deg, 5 deg below the limit
    Step("right_arm_6", 0.2),
    Step("head_0", 0.2),
)

CHIRPS = (Chirp("right_arm_3"),)

IMPEDANCE = (ImpedanceHold(
    offsets={"right_arm_3": 0.1},
    stiffness={"right_arm_0": 200.0, "right_arm_1": 200.0, "right_arm_2": 200.0, "right_arm_3": 100.0,
               "right_arm_4": 50.0, "right_arm_5": 50.0, "right_arm_6": 50.0},
),)

DEFAULT_CATALOG = Catalog(base_pose=READY, holds=tuple(Hold(pose) for pose in HOLD_POSES), steps=STEPS,
                          chirps=CHIRPS, impedance=IMPEDANCE)


def control_override(run: str, joint_names: Sequence[str], *, plant_side: bool = True) -> str:
    """The one control override (RFC 7386 merge patch; app_main takes a single ``--control-override``) of a run.

    Both runs report the ideal drive torque (``observation.current = ideal``): sim mode does not apply the
    firmware observation path yet (Core logs it at start-up), the isaac HAL does, and its current quantization
    shifts the reported torque of a resting joint by up to 0.1 N*m, twice the gravity gate. The comparison is of
    plants, so the observation model is held equal, as in the P3.16 comparison runs. The gravity run also sets the
    body and head friction to 0, a plant-side key: ``plant_side=False`` leaves it out for a plant that cannot take
    an override (the Isaac Sim plant of this release), whose gravity checks then allow for its friction.
    """
    patch: dict = {"observation": {"current": "ideal"}}
    if run == GRAVITY_RUN and plant_side:
        patch["joints"] = {name: {"physics": dict.fromkeys(_FRICTION_KEYS, 0.0)}
                           for name in joint_names if name.startswith(_FRICTIONLESS_PREFIXES)}
    return json.dumps(patch, sort_keys=True, separators=(",", ":"))
