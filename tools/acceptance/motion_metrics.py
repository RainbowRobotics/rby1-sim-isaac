# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Numbers that say how smoothly and how accurately the mobile base drives: pure NumPy functions of time series.

``base_motion.py`` reads the recordings and calls these; nothing here knows a file, a robot or a session. Series are
sampled once per physics step, ``dt`` seconds of simulated time apart. Positions are in metres and angles in radians.
"""
from __future__ import annotations

from typing import NamedTuple

import numpy as np

HIGH_PASS_HZ = 1.0
# A commanded velocity counts as reached where it stays within this fraction of its largest value ...
PLATEAU_TOLERANCE = 1e-3
PLATEAU_TICKS = 10  # ... for at least this many steps
_SPECTRUM_PADDING = 8  # interpolates the spectrum: a 2 s segment alone resolves 0.5 Hz


class Twist(NamedTuple):
    """A planar velocity in the robot's frame: m/s forward and to the left, rad/s counter-clockwise."""

    forward: float
    lateral: float
    yaw: float


class Travel(NamedTuple):
    """A planar displacement in the robot's frame at the start of the movement."""

    forward: float
    lateral: float
    yaw: float


def roll_pitch_yaw(quaternions: np.ndarray) -> np.ndarray:
    """``(N, 3)`` roll, pitch and continuous yaw of ``(N, 4)`` orientations ``x y z w`` (any scale).

    Yaw turns about the world's vertical, so roll and pitch are the tilt of the body whatever its heading.
    """
    x, y, z, w = (quaternions / np.linalg.norm(quaternions, axis=1, keepdims=True)).T
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.column_stack([roll, pitch, np.unwrap(yaw)])


def fill_gaps(sequence: np.ndarray, values: np.ndarray) -> np.ndarray:
    """``values`` on every step from the first to the last of ``sequence``, interpolated where a step is missing.

    The spectra below need evenly spaced samples, and a UDP stream may lose a frame.
    """
    steps = np.arange(sequence[0], sequence[-1] + 1)
    if len(steps) == len(sequence):
        return values
    columns = values.reshape(len(values), -1)
    filled = np.column_stack([np.interp(steps, sequence, column) for column in columns.T])
    return filled.reshape(len(steps), *values.shape[1:])


def high_pass(signal: np.ndarray, dt: float, cutoff_hz: float = HIGH_PASS_HZ) -> np.ndarray:
    """``signal`` without its line fit and without everything below ``cutoff_hz``.

    The series is mirrored before the transform: a transform of the series alone sees a jump from its last sample to
    its first, and that jump would leak into every frequency. A kink remains at both ends, where the result is up to
    a tenth off; a caller that has samples to spare cuts a few tenths of a second there.
    """
    steps = np.arange(len(signal))
    flat = signal - np.polyval(np.polyfit(steps, signal, 1), steps)
    spectrum = np.fft.rfft(np.concatenate([flat, flat[::-1]]))
    spectrum[np.fft.rfftfreq(2 * len(flat), dt) < cutoff_hz] = 0.0
    return np.fft.irfft(spectrum, 2 * len(flat))[:len(flat)]


def dominant_frequency(signal: np.ndarray, dt: float, above_hz: float = HIGH_PASS_HZ) -> float | None:
    """The frequency above ``above_hz`` where ``signal`` has its largest component; None for a constant signal."""
    fast = high_pass(signal, dt, above_hz)
    if np.ptp(fast) <= 1e-12 * max(1.0, float(np.max(np.abs(signal)))):  # rounding of the filter, not a tone
        return None
    size = _SPECTRUM_PADDING * len(fast)
    spectrum = np.abs(np.fft.rfft(fast * np.hanning(len(fast)), size))
    frequencies = np.fft.rfftfreq(size, dt)
    spectrum[frequencies < above_hz] = 0.0
    return float(frequencies[np.argmax(spectrum)])


def planar_travel(positions: np.ndarray, yaw: np.ndarray) -> Travel:
    """Displacement from the first to the last row, in the robot's frame at the first."""
    dx, dy = positions[-1, :2] - positions[0, :2]
    cos, sin = np.cos(yaw[0]), np.sin(yaw[0])
    return Travel(float(cos * dx + sin * dy), float(-sin * dx + cos * dy), float(yaw[-1] - yaw[0]))


def command_profile(wheel_velocities: np.ndarray) -> np.ndarray:
    """How much of its target velocity the base is commanded at each step, 0 to 1, from the wheels' commands.

    Core ramps the whole body twist from zero to its target and back along one line, and the wheel speeds are linear
    in the twist, so their common scale is the ramp. Reading it this way needs no wheel radius and no wheelbase, so
    the command does not depend on the geometry that is being measured. ValueError when the commands never settle at
    a largest value: then that value is not the target.
    """
    speed = np.linalg.norm(wheel_velocities, axis=1)
    largest = float(speed.max(initial=0.0))
    if largest == 0.0:
        raise ValueError("the wheels got no velocity command")
    if np.count_nonzero(speed >= (1.0 - PLATEAU_TOLERANCE) * largest) < PLATEAU_TICKS:
        raise ValueError("the wheels' command never settled at the target velocity")
    return speed / largest


def commanded_travel(profile: np.ndarray, target: Twist, dt: float) -> Travel:
    """Where a base that followed ``profile * target`` exactly would end, one step of ``dt`` per row."""
    moved = np.concatenate([[0.0], np.cumsum(profile) * dt])  # seconds at full velocity before each step
    middle = target.yaw * (moved[:-1] + moved[1:]) / 2  # heading halfway through each step
    step = profile * dt
    forward = np.sum((target.forward * np.cos(middle) - target.lateral * np.sin(middle)) * step)
    lateral = np.sum((target.forward * np.sin(middle) + target.lateral * np.cos(middle)) * step)
    return Travel(float(forward), float(lateral), float(target.yaw * moved[-1]))


def step_rate(steps: np.ndarray, monotonic_ns: np.ndarray) -> float:
    """Physics steps per second of wall time between the first and the last sample."""
    return float(steps[-1] - steps[0]) / (float(monotonic_ns[-1] - monotonic_ns[0]) * 1e-9)
