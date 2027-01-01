# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""tools/acceptance/motion_metrics.py on signals whose ripple, drift and tone are known."""
from __future__ import annotations

import numpy as np
import pytest

import motion_metrics as metrics

DT = 0.002
SECONDS = np.arange(1200) * DT  # 2.4 s, an inner segment of scenario G5
MECANUM = np.array([[1, 1, 1, 1], [1, -1, -1, 1], [1, -1, 1, -1]], dtype=float)  # forward, sideways, turn


def ramp(seconds_up: float, seconds_at: float, seconds_down: float) -> np.ndarray:
    steps = [round(seconds / DT) for seconds in (seconds_up, seconds_at, seconds_down)]
    return np.concatenate([np.arange(1, steps[0] + 1) / steps[0], np.ones(steps[1]),
                           np.arange(steps[2] - 1, -1, -1) / steps[2]])


def quaternion(roll: float, pitch: float, yaw: np.ndarray) -> np.ndarray:
    cr, sr, cp, sp = np.cos(roll / 2), np.sin(roll / 2), np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return np.column_stack([sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy])


def without_ends(signal: np.ndarray) -> np.ndarray:
    return signal[150:-150]  # 0.3 s, as base_motion.py cuts a segment


@pytest.mark.parametrize("hz", [2.5, 6.3, 27.0])
def test_high_pass_keeps_the_ripple_and_drops_the_drift(hz) -> None:
    ripple = 0.15 * np.sin(2 * np.pi * hz * SECONDS + 0.4)
    settling = 50.0 + 1.5 * SECONDS + 0.6 * np.exp(-SECONDS / 1.5)
    assert np.ptp(settling) > 3.0
    assert np.ptp(without_ends(metrics.high_pass(settling + ripple, DT))) == pytest.approx(0.30, rel=0.1)
    assert np.ptp(without_ends(metrics.high_pass(settling, DT))) < 0.015


def test_high_pass_drops_a_slow_wave() -> None:
    assert np.ptp(without_ends(metrics.high_pass(np.sin(2 * np.pi * 0.3 * SECONDS), DT))) < 0.2  # of 2.0


@pytest.mark.parametrize("hz", [1.5, 7.25, 41.0])
def test_dominant_frequency_of_a_torque_tone(hz) -> None:
    torque = 42.0 + 30.0 * SECONDS + 120.0 * np.sin(2 * np.pi * hz * SECONDS + 1.0)
    torque += 20.0 * np.sin(2 * np.pi * 3.1 * hz * SECONDS)
    assert metrics.dominant_frequency(torque, DT) == pytest.approx(hz, abs=0.15)


@pytest.mark.parametrize("torque", [np.zeros(500), np.full(500, -37.5), 12.0 + 3.0 * SECONDS])
def test_a_torque_without_a_tone_has_no_dominant_frequency(torque) -> None:
    assert metrics.dominant_frequency(torque, DT) is None


def test_roll_and_pitch_do_not_depend_on_the_heading() -> None:
    yaw = np.linspace(0.0, 9.0, 400)  # more than one turn: the yaw must not jump at pi
    angles = metrics.roll_pitch_yaw(3.0 * quaternion(0.02, -0.03, yaw))  # a scale is not a rotation
    assert angles[:, 0] == pytest.approx(0.02) and angles[:, 1] == pytest.approx(-0.03)
    assert angles[:, 2] == pytest.approx(yaw)


def test_lost_steps_are_interpolated() -> None:
    sequence = np.array([5, 6, 9, 10])
    values = np.column_stack([sequence, -2.0 * sequence])
    assert metrics.fill_gaps(sequence, values)[:, 1].tolist() == [-10.0, -12.0, -14.0, -16.0, -18.0, -20.0]
    assert metrics.fill_gaps(sequence, values[:, 0]).tolist() == [5.0, 6.0, 7.0, 8.0, 9.0, 10.0]
    assert metrics.fill_gaps(sequence[:2], values[:2]) is not None


def test_travel_is_seen_from_the_heading_at_the_start() -> None:
    positions = np.array([[1.0, 1.0, 0.0], [9.0, 9.0, 0.0], [0.9, 1.5, 0.0]])
    travel = metrics.planar_travel(positions, np.array([np.pi / 2, 3.0, np.pi / 2 + 0.01]))
    assert travel == pytest.approx((0.5, 0.1, 0.01))


@pytest.mark.parametrize("wheels", [*(2.63 * MECANUM), np.array([-2.0, -2.0])])
def test_the_command_is_read_from_the_wheels_whatever_they_drive(wheels) -> None:
    profile = ramp(1.0, 2.0, 0.25)
    assert metrics.command_profile(np.outer(profile, wheels)) == pytest.approx(profile)


@pytest.mark.parametrize("profile, reason", [(np.zeros(100), "no velocity command"),
                                             (np.arange(1000) / 1000.0, "never settled")])
def test_a_command_without_a_target_is_refused(profile, reason) -> None:
    with pytest.raises(ValueError, match=reason):
        metrics.command_profile(np.outer(profile, MECANUM[0]))


def test_commanded_travel_includes_the_ramps() -> None:
    profile = ramp(1.0, 2.0, 0.5)
    forward = metrics.commanded_travel(profile, metrics.Twist(0.2, 0.0, 0.0), DT)
    assert forward == pytest.approx((0.2 * (0.5 + 2.0 + 0.25), 0.0, 0.0), abs=3e-4)
    sideways = metrics.commanded_travel(profile, metrics.Twist(0.0, -0.1, 0.0), DT)
    assert sideways == pytest.approx((0.0, -0.1 * 2.75, 0.0), abs=3e-4)
    turn = metrics.commanded_travel(profile, metrics.Twist(0.0, 0.0, 0.5), DT)
    assert turn == pytest.approx((0.0, 0.0, 0.5 * 2.75), abs=1e-3)


def test_commanded_travel_of_a_curve_is_an_arc() -> None:
    arc = metrics.commanded_travel(np.ones(1000), metrics.Twist(0.3, 0.0, 0.6), DT)  # radius 0.5 m, 1.2 rad
    assert arc == pytest.approx((0.5 * np.sin(1.2), 0.5 * (1 - np.cos(1.2)), 1.2), abs=1e-6)


def test_step_rate() -> None:
    assert metrics.step_rate(np.array([10, 510]), np.array([10**18, 10**18 + 1_010_000_000])) == pytest.approx(495.05,
                                                                                                          abs=0.01)
