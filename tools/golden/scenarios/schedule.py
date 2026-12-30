# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Tick-by-tick real-time control schedules of the closed-loop scenarios (P0.06).

A schedule is built completely before the real-time loop starts, so the SDK
callback only copies one precomputed row per tick: no allocation, no math, no
I/O while Core waits for the answer (Core drops the loop after 10 missed ticks).

Position joints are scheduled as offsets from the posture the robot holds when
the loop starts; wheels run in velocity mode at 0 rad/s. Every position target
is rate-limited, as on a robot, whose joint drivers refuse reference jumps.
"""
from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass

import numpy as np

TICK_SECONDS = 0.002  # Core control period
FEEDBACK_GAIN_MAX = 10  # RobotCommand feedback_gain 10 = full position feedback
DEFAULT_MAX_TARGET_STEP = 0.004  # rad per tick = 2 rad/s
# The torso position gains are about ten times the arm gains: a slower ramp keeps its drives out of the clip.
TORSO_MAX_TARGET_STEP = 0.0002  # rad per tick = 0.1 rad/s


def ticks_for(seconds: float) -> int:
    return max(1, round(seconds / TICK_SECONDS))


@dataclass(frozen=True)
class RtSchedule:
    """Per-tick real-time control input, relative to the posture at the start."""

    joint_names: tuple[str, ...]
    velocity_mode: np.ndarray  # (n,) bool: True for wheels (target = velocity)
    offset: np.ndarray  # (ticks, n) rad from the start posture; wheels: velocity target [rad/s]
    feedback_gain: np.ndarray  # (ticks, n) uint32, 0..10
    feedforward: np.ndarray  # (ticks, n) N*m

    @property
    def ticks(self) -> int:
        return int(self.offset.shape[0])

    def targets(self, start_position: np.ndarray) -> np.ndarray:
        """Absolute targets for every tick, for a robot that starts at ``start_position``."""
        start = np.asarray(start_position, dtype=np.float64)
        if start.shape != self.velocity_mode.shape:
            raise ValueError(f"start posture has {start.shape} joints, schedule has {self.velocity_mode.shape}")
        targets = self.offset.copy()
        targets[:, ~self.velocity_mode] += start[~self.velocity_mode]
        return targets


class Timeline:
    """Builds an :class:`RtSchedule` segment by segment (Builder pattern: the scenarios read as a script).

    ``set`` changes what the following ticks hold; ``hold`` and ``sine`` append ticks.
    """

    def __init__(self, joint_names: Sequence[str]):
        self.joint_names = tuple(joint_names)
        self._index = {name: i for i, name in enumerate(self.joint_names)}
        n = len(self.joint_names)
        self.velocity_mode = np.array(["wheel" in name for name in self.joint_names], dtype=bool)
        self._offset = np.zeros(n)
        self._gain = np.full(n, FEEDBACK_GAIN_MAX, dtype=np.uint32)
        self._feedforward = np.zeros(n)
        self._rows: list[tuple[np.ndarray, np.ndarray, np.ndarray]] = []

    def index(self, joint: str) -> int:
        try:
            return self._index[joint]
        except KeyError:
            raise KeyError(f"joint {joint!r} is not in this model ({len(self.joint_names)} joints)") from None

    def has(self, joint: str) -> bool:
        return joint in self._index

    def _vector(self, values: Mapping[str, float], base: np.ndarray) -> np.ndarray:
        out = base.copy()
        for joint, value in values.items():
            out[self.index(joint)] = value
        return out

    def _body_offsets(self, values: Mapping[str, float], base: np.ndarray) -> np.ndarray:
        wheels = [joint for joint in values if self.velocity_mode[self.index(joint)]]
        if wheels:
            raise ValueError(f"{wheels} are wheels; position offsets apply to body joints only")
        return self._vector(values, base)

    def set(
        self,
        offsets: Mapping[str, float] | None = None,
        feedback_gain: Mapping[str, int] | None = None,
        feedforward: Mapping[str, float] | np.ndarray | None = None,
    ) -> Timeline:
        if offsets is not None:
            self._offset = self._body_offsets(offsets, self._offset)
        if feedback_gain is not None:
            if any(not 0 <= int(g) <= FEEDBACK_GAIN_MAX for g in feedback_gain.values()):
                raise ValueError("feedback_gain is 0..10")
            self._gain = self._vector(feedback_gain, self._gain)
        if feedforward is not None:
            if isinstance(feedforward, np.ndarray):
                if feedforward.shape != self._feedforward.shape:
                    raise ValueError("feedforward vector has the wrong length")
                self._feedforward = feedforward.astype(np.float64, copy=True)
            else:
                self._feedforward = self._vector(feedforward, self._feedforward)
        return self

    def hold(self, seconds: float) -> Timeline:
        row = (self._offset.copy(), self._gain.copy(), self._feedforward.copy())
        self._rows.extend([row] * ticks_for(seconds))
        return self

    def sine(self, seconds: float, hz: float, amplitudes: Mapping[str, float]) -> Timeline:
        """Add ``A sin(2 pi f t)`` to the current offsets; t starts at one tick, so the first target moves."""
        amplitude = self._body_offsets(amplitudes, np.zeros_like(self._offset))
        for k in range(1, ticks_for(seconds) + 1):
            phase = np.sin(2.0 * np.pi * hz * k * TICK_SECONDS)
            self._rows.append((self._offset + amplitude * phase, self._gain.copy(), self._feedforward.copy()))
        return self

    def max_target_steps(self) -> np.ndarray:
        """Largest target change per tick of every body joint [rad]."""
        torso = np.array([name.startswith("torso_") for name in self.joint_names])
        return np.where(torso, TORSO_MAX_TARGET_STEP, DEFAULT_MAX_TARGET_STEP)

    def build(self) -> RtSchedule:
        if not self._rows:
            raise ValueError("empty schedule")
        offset = np.stack([r[0] for r in self._rows])
        limited = offset.copy()
        body = ~self.velocity_mode
        max_step = self.max_target_steps()[body]
        previous = np.zeros(int(body.sum()))  # the loop starts at the held posture (offset 0)
        for k in range(len(limited)):
            previous = previous + np.clip(offset[k, body] - previous, -max_step, max_step)
            limited[k, body] = previous
        return RtSchedule(
            joint_names=self.joint_names,
            velocity_mode=self.velocity_mode.copy(),
            offset=limited,
            feedback_gain=np.stack([r[1] for r in self._rows]).astype(np.uint32),
            feedforward=np.stack([r[2] for r in self._rows]),
        )
