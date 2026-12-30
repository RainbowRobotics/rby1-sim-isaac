# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Input streams of the servo golden scenarios S01-S16 (matrix in tests/golden/servo/README.md).

A scenario yields one `TickInput` per Core tick: an optional Reset, the raw joint
positions the plant observes, and the command packet that arrives (or None).
Inputs never use transcendental functions or numpy random streams, so they are
identical on every host and numpy version. Body errors stay near 1e-3 rad and q
steps near 1e-4 rad per tick so most torques stay inside the clip (lower_torso kp
198373 saturates its 841 N*m limit at 4.2e-3 rad); only S07 aims at the clip. Body joints sit at q = 0 on the first
Observe after every Reset (except S12b and S12c): there the 4bb8828 Reset (ring
filled with 0) and the servo v1 Reset (ring and target filled with the first q,
DEC-06) agree.
"""
from __future__ import annotations

from collections.abc import Callable, Iterator
from dataclasses import dataclass, field

import numpy as np
from servo_harness import Command

UINT32_MAX = 0xFFFF_FFFF


@dataclass(frozen=True)
class TickInput:
    reset: bool
    raw_q: np.ndarray
    command: Command | None


@dataclass(frozen=True)
class Variant:
    """Servo switches of one golden variant (environment of the 4bb8828 code)."""

    ff_delay: str = "fitted"               # fitted | measured | equal | no_delay
    pd_window: int = 1
    friction_eps: str | None = None        # None: no driver friction; else RBY1_FRICTION_VELOCITY_EPS text

    @property
    def label(self) -> str:
        parts = [self.ff_delay]
        if self.pd_window != 1:
            parts.append(f"w{self.pd_window}")
        if self.friction_eps is not None:
            # no dots in file names: "0.03" -> "0p03"
            parts.append(f"torque_eps{self.friction_eps.replace('.', 'p')}")
        return "-".join(parts)

    @property
    def params_variant(self) -> str:
        return self.ff_delay

    @property
    def friction_model(self) -> str:
        return "none" if self.friction_eps is None else "torque"

    def env(self) -> dict[str, str]:
        env = {"RBY1_SERVO_PROFILE": "no_delay" if self.ff_delay == "no_delay" else "delayed"}
        if self.ff_delay != "no_delay":
            env["RBY1_FF_DELAY"] = self.ff_delay
        if self.pd_window != 1:
            env["RBY1_PD_VELOCITY_WINDOW"] = str(self.pd_window)
        if self.friction_eps is not None:
            env["RBY1_FRICTION_MODEL"] = "torque"
            env["RBY1_FRICTION_VELOCITY_EPS"] = self.friction_eps
        return env


@dataclass(frozen=True)
class Layout:
    """Joint layout of a robot in SDK order."""

    names: tuple[str, ...]
    mobility_dof: int

    @property
    def n(self) -> int:
        return len(self.names)

    def index(self, name: str) -> int:
        return self.names.index(name)

    def body(self) -> slice:
        return slice(self.mobility_dof, self.n)

    def default_command(self, target: np.ndarray | None = None, fbg: int = 10) -> Command:
        """Core's usual packet: wheels in velocity mode, everything else in position mode."""
        mode = np.zeros(self.n, dtype=bool)
        mode[: self.mobility_dof] = True
        return Command(mode=mode, target=np.zeros(self.n) if target is None else np.asarray(target, float),
                       fbg=np.full(self.n, fbg, dtype=np.uint32), ff=np.zeros(self.n))


class SplitMix64:
    """Tiny deterministic PRNG (stable across numpy versions, unlike numpy's Generator streams)."""

    def __init__(self, seed: int):
        self._state = seed & 0xFFFF_FFFF_FFFF_FFFF

    def _next(self) -> int:
        self._state = (self._state + 0x9E37_79B9_7F4A_7C15) & 0xFFFF_FFFF_FFFF_FFFF
        z = self._state
        z = ((z ^ (z >> 30)) * 0xBF58_476D_1CE4_E5B9) & 0xFFFF_FFFF_FFFF_FFFF
        z = ((z ^ (z >> 27)) * 0x94D0_49BB_1331_11EB) & 0xFFFF_FFFF_FFFF_FFFF
        return z ^ (z >> 31)

    def uniform(self, low: float, high: float, size: int) -> np.ndarray:
        return np.array([low + (high - low) * ((self._next() >> 11) * 2.0**-53) for _ in range(size)])

    def integers(self, low: int, high: int, size: int) -> np.ndarray:
        """Integers in [low, high]."""
        return np.array([low + self._next() % (high - low + 1) for _ in range(size)], dtype=np.int64)


# ---------------------------------------------------------------------------
# Scenarios. Each builder takes the robot layout and yields TickInputs.
# ---------------------------------------------------------------------------

def s01_hold(lay: Layout) -> Iterator[TickInput]:
    for k in range(40):
        yield TickInput(k == 0, np.zeros(lay.n), lay.default_command())


# 0.1 rad would clip every group; 2e-3 rad keeps each inside its torque limit (wrist2: 13.7 of 21.8 N*m).
S02_STEP_RAD = 0.002
S02_STEPS = (("torso_1", 1.0), ("torso_4", 1.0), ("right_arm_1", 1.0), ("right_arm_3", 1.0),
             ("right_arm_5", 1.0), ("right_arm_6", 1.0), ("head_0", 1.0),
             ("left_arm_1", -1.0), ("left_arm_3", -1.0), ("left_arm_5", -1.0), ("left_arm_6", -1.0))


def s02_staggered_steps(lay: Layout) -> Iterator[TickInput]:
    target = np.zeros(lay.n)
    for k in range(60):
        for i, (name, sign) in enumerate(S02_STEPS):
            if k == 5 + 3 * i:
                target[lay.index(name)] = sign * S02_STEP_RAD
        yield TickInput(k == 0, np.zeros(lay.n), lay.default_command(target.copy()))


def s03_random(lay: Layout) -> Iterator[TickInput]:
    rng = SplitMix64(0x5303)
    q = np.zeros(lay.n)
    m = lay.mobility_dof
    for k in range(150):
        if k > 0:
            q = q + rng.uniform(-1e-4, 1e-4, lay.n)
            q[:m] = q[:m] + rng.uniform(-0.01, 0.01, m)
        target = q + rng.uniform(-0.002, 0.002, lay.n)
        target[:m] = rng.uniform(-1.0, 1.0, m)
        command = Command(mode=lay.default_command().mode, target=target,
                          fbg=rng.integers(0, 10, lay.n).astype(np.uint32), ff=rng.uniform(-5.0, 5.0, lay.n))
        yield TickInput(k == 0, q.copy(), command)


def _ramp_target(lay: Layout, k: int) -> np.ndarray:
    target = np.array([0.0001 * k * (1 + j % 3) for j in range(lay.n)])
    target[: lay.mobility_dof] = 0.2
    return target


def s04_impedance_switch(lay: Layout) -> Iterator[TickInput]:
    m = lay.mobility_dof
    for k in range(80):
        impedance = 10 <= k < 45
        command = lay.default_command(_ramp_target(lay, k), fbg=0 if impedance else 10)
        if impedance:
            sign = np.array([1.0 if j % 2 == 0 else -1.0 for j in range(lay.n)])
            ff = 0.5 * (k - 9) * sign
            ff[:m] = 0.0
            command = Command(command.mode, command.target, command.fbg, ff)
        lagged = _ramp_target(lay, max(k - 3, 0)) * 0.9 if k > 0 else np.zeros(lay.n)
        lagged[:m] = 0.0004 * k
        yield TickInput(k == 0, lagged, command)


S05_FBG_CYCLE = (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 100, UINT32_MAX)


def s05_fractional_fbg(lay: Layout) -> Iterator[TickInput]:
    rng = SplitMix64(0x5305)
    q = np.zeros(lay.n)
    target = np.array([0.0005 * ((j % 5) - 2) for j in range(lay.n)])
    for k in range(40):
        if k > 0:
            q = q + rng.uniform(-1e-4, 1e-4, lay.n)
        fbg = np.array([S05_FBG_CYCLE[(j + k) % len(S05_FBG_CYCLE)] for j in range(lay.n)], dtype=np.uint32)
        command = lay.default_command(target)
        yield TickInput(k == 0, q.copy(), Command(command.mode, command.target, fbg, np.ones(lay.n)))


def s06_ff_only(lay: Layout) -> Iterator[TickInput]:
    rng = SplitMix64(0x5306)
    q = np.zeros(lay.n)
    for k in range(60):
        if k > 0:
            q = q + rng.uniform(-1e-4, 1e-4, lay.n)
        command = lay.default_command(rng.uniform(-1.0, 1.0, lay.n), fbg=0)
        yield TickInput(k == 0, q.copy(), Command(command.mode, command.target, command.fbg,
                                                  rng.uniform(-10.0, 10.0, lay.n)))


def s07_clipping(lay: Layout, limits: np.ndarray) -> Iterator[TickInput]:
    """Large errors, ff beyond the limit and ff exactly at +-limit and one ulp past it."""
    body = lay.body()
    for k in range(70):
        phase = k // 10
        target = np.zeros(lay.n)
        fbg, ff = 10, np.zeros(lay.n)
        if phase == 1:
            target[body] = 10.0
        elif phase == 2:
            target[body] = -10.0
        elif phase == 3:
            fbg, ff = 0, limits.copy()
        elif phase == 4:
            fbg, ff = 0, -limits
        elif phase == 5:
            fbg, ff = 0, np.nextafter(limits, np.inf) * np.where(np.arange(lay.n) % 2 == 0, 1.0, -1.0)
        elif phase == 6:
            fbg, ff = 0, np.full(lay.n, 50.0)
        command = lay.default_command(target, fbg=fbg)
        yield TickInput(k == 0, np.zeros(lay.n), Command(command.mode, command.target, command.fbg, ff))


def s08_wheel_velocity(lay: Layout) -> Iterator[TickInput]:
    m = lay.mobility_dof
    speeds = np.array([1.0, -0.5, 0.0, 0.25])
    commanded_position = [np.zeros(m)]
    for k in range(80):
        v = np.array([speeds[min(k // 20, 3)] * (1.0 if j % 2 == 0 else -1.0) for j in range(m)])
        target = np.zeros(lay.n)
        target[:m] = v
        q = np.zeros(lay.n)
        # the wheel follows the commanded position 5 ticks late and short by 20 %
        q[:m] = 0.8 * commanded_position[max(len(commanded_position) - 6, 0)]
        commanded_position.append(commanded_position[-1] + v * 0.002)
        yield TickInput(k == 0, q, lay.default_command(target))


def s09_wheel_initial_position(lay: Layout) -> Iterator[TickInput]:
    m = lay.mobility_dof
    first = np.array([3.0, -2.0, 1.5, -0.5])[:m]
    after_reset = np.array([2.5, -1.0, -3.0, 0.75])[:m]
    for k in range(50):
        q = np.zeros(lay.n)
        q[:m] = (first + 0.001 * k) if k < 30 else (after_reset - 0.001 * (k - 30))
        target = np.zeros(lay.n)
        target[:m] = 0.5
        yield TickInput(k in (0, 30), q, lay.default_command(target))


def s10_first_ticks(lay: Layout) -> Iterator[TickInput]:
    rng = SplitMix64(0x5310)
    for k in range(12):
        q = np.zeros(lay.n) if k == 0 else rng.uniform(-1e-4, 1e-4, lay.n)
        yield TickInput(k == 0, q, lay.default_command())


def s11_velocity_window(lay: Layout) -> Iterator[TickInput]:
    rng = SplitMix64(0x5311)
    q = np.zeros(lay.n)
    for k in range(40):
        if k > 0:
            q = q + rng.uniform(-1e-4, 1e-4, lay.n)
        yield TickInput(k == 0, q.copy(), lay.default_command(np.full(lay.n, 0.001)))


def _reset_run(lay: Layout, seed: int, q_at_reset: Callable[[int], float]) -> Iterator[TickInput]:
    """Steps, impedance and wheel motion; Reset at tick 0 and tick 50 at the given body q."""
    rng = SplitMix64(seed)
    m = lay.mobility_dof
    q = np.zeros(lay.n)
    for k in range(100):
        segment_start = 0 if k < 50 else 50
        if k == segment_start:
            q = np.array([q_at_reset(j) for j in range(lay.n)])
            q[:m] = (1.0 if k == 0 else -1.5) + 0.25 * np.arange(m)
        else:
            q = q + rng.uniform(-1e-4, 1e-4, lay.n)
        local = k - segment_start
        # Core's first command after a Reset holds the observed position
        target = q.copy() if local == 0 else q + 0.0005 * (1 + (local // 10) % 3)
        target[:m] = 0.3
        impedance = 20 <= local < 35
        fbg = 0 if impedance else 10
        ff = np.where(np.arange(lay.n) < m, 0.0, 2.0) if impedance else np.zeros(lay.n)
        command = lay.default_command(target, fbg=fbg)
        yield TickInput(local == 0, q.copy(), Command(command.mode, command.target, command.fbg, ff))


def s12_reset_mid_run(lay: Layout) -> Iterator[TickInput]:
    return _reset_run(lay, 0x5312, lambda j: 0.0)


def s12b_reset_nonzero_q(lay: Layout) -> Iterator[TickInput]:
    return _reset_run(lay, 0x5312, lambda j: 0.05 * ((j % 7) - 3))


# Longer than the deepest delay (8 ticks), so a held target that is not q would reach the P term.
S12C_TICKS_WITHOUT_COMMAND = 12


def s12c_reset_without_command(lay: Layout) -> Iterator[TickInput]:
    """Reset at tick 0 and 30 at non-zero body q, then no command for S12C_TICKS_WITHOUT_COMMAND ticks.

    Only here does the v1 Reset rule setting target_pos (not only the ring) to the
    first observed q show: a driver that fills only the ring would pull the body to
    target 0 once the ring has advanced past each joint's delay.
    """
    rng = SplitMix64(0x531C)
    m = lay.mobility_dof
    q = np.zeros(lay.n)
    for k in range(60):
        segment_start = 0 if k < 30 else 30
        local = k - segment_start
        if local == 0:
            sign = 1.0 if k == 0 else -1.0
            q = np.array([sign * 0.04 * ((j % 5) - 2) for j in range(lay.n)])
            q[:m] = (0.7 if k == 0 else -1.2) + 0.5 * np.arange(m)
        else:
            q = q + rng.uniform(-1e-4, 1e-4, lay.n)
        command = None
        if local >= S12C_TICKS_WITHOUT_COMMAND:
            target = q + 0.0005
            target[:m] = 0.2
            command = lay.default_command(target)
        yield TickInput(local == 0, q.copy(), command)


def s13_missing_commands(lay: Layout) -> Iterator[TickInput]:
    m = lay.mobility_dof
    for k in range(60):
        has_command = k == 0 or k % 4 == 0 or 30 <= k < 34
        target = np.full(lay.n, 0.0005 * (k // 8))
        target[:m] = 0.4 if k < 30 else -0.4
        q = np.zeros(lay.n)
        q[:m] = 0.0005 * k
        yield TickInput(k == 0, q, lay.default_command(target) if has_command else None)


S14_VELOCITIES = (0.001, -0.004, 0.02, -0.02, 0.5, -0.5, 2.0, -2.0, 0.0, 0.006)


def s14_friction(lay: Layout) -> Iterator[TickInput]:
    """Joint velocity near 0 (tanh linear region), large velocities and sign changes."""
    m = lay.mobility_dof
    q = np.zeros(lay.n)
    for k in range(100):
        v = S14_VELOCITIES[k // 10] * np.array([1.0 + 0.1 * (j % 4) for j in range(lay.n)])
        if k > 0:
            q = q + v * 0.002
        q[:m] = 0.0
        impedance = (k // 10) % 3 == 2
        command = lay.default_command(q - 0.001, fbg=0 if impedance else 10)
        ff = np.full(lay.n, 3.0) if impedance else np.zeros(lay.n)
        ff[:m] = 0.0
        yield TickInput(k == 0, q.copy(), Command(command.mode, command.target, command.fbg, ff))


# S15: 100k ticks of wheel velocity commands on Model M (accumulation drift), defined by a
# formula so Core can rebuild the inputs; only every 1000th row is stored.
S15_TICKS = 100_000
S15_SAMPLE_EVERY = 1000
S15_WHEEL_SPEEDS = (0.0123, -0.0456, 0.0789, -0.0321, 0.0, 0.0654, -0.0789)


def s15_wheel_q(k: int, wheel: int) -> float:
    """Triangle wave on a 2**-16 rad grid: exact in binary64, so the plant unwrap is exact too."""
    x = (k + 1000 * wheel) % 4000
    return float(abs(x - 2000) - 1000) * 2.0**-16


def s15_wheel_speed(k: int, wheel: int) -> float:
    return S15_WHEEL_SPEEDS[(k // 1000 + wheel) % len(S15_WHEEL_SPEEDS)]


def s15_long_run(lay: Layout) -> Iterator[TickInput]:
    m = lay.mobility_dof
    mode = lay.default_command().mode
    fbg = np.full(lay.n, 10, dtype=np.uint32)
    zeros = np.zeros(lay.n)
    for k in range(S15_TICKS):
        q = zeros.copy()
        target = zeros.copy()
        for wheel in range(m):
            q[wheel] = s15_wheel_q(k, wheel)
            target[wheel] = s15_wheel_speed(k, wheel)
        yield TickInput(k == 0, q, Command(mode, target, fbg, zeros))


def s16_mode_switch(lay: Layout) -> Iterator[TickInput]:
    j = lay.index("right_arm_2")
    for k in range(50):
        command = lay.default_command(np.full(lay.n, 0.001))
        mode = command.mode.copy()
        target = command.target.copy()
        if 15 <= k < 35:
            mode[j] = True
            target[j] = 0.2
        q = np.zeros(lay.n)
        q[j] = 0.0004 * k
        yield TickInput(k == 0, q, Command(mode, target, command.fbg, command.ff))


# ---------------------------------------------------------------------------
# Matrix (README "Scenario matrix"): R = every robot, V = every delay variant.
# ---------------------------------------------------------------------------

ROBOT_LABELS = ("a_1.2", "m_1.2", "m_1.3")
DELAY_VARIANTS = tuple(Variant(ff_delay=name) for name in ("fitted", "measured", "equal", "no_delay"))
FITTED = Variant()


@dataclass(frozen=True)
class VectorSpec:
    scenario: str
    robot: str
    variant: Variant
    description: str
    builder: Callable[..., Iterator[TickInput]]
    needs_limits: bool = False
    sample_every: int = 1
    total_ticks: int | None = None
    tags: tuple[str, ...] = field(default_factory=tuple)

    @property
    def stem(self) -> str:
        return f"{self.robot}/{self.scenario}__{self.variant.label}"


def _for_robots(robots, variants, **kwargs) -> list[VectorSpec]:
    return [VectorSpec(robot=robot, variant=variant, **kwargs) for robot in robots for variant in variants]


def all_vector_specs() -> list[VectorSpec]:
    R, A, M = ROBOT_LABELS, ("a_1.2",), ("m_1.2",)
    specs: list[VectorSpec] = []
    specs += _for_robots(A, [FITTED], scenario="S01", builder=s01_hold,
                         description="hold: q 0, target 0, fbg 10, ff 0")
    specs += _for_robots(R, DELAY_VARIANTS, scenario="S02", builder=s02_staggered_steps,
                         description="staggered +-2e-3 rad target step, one joint per group, q held at 0")
    specs += _for_robots(R, [FITTED], scenario="S03", builder=s03_random,
                         description="random target, ff and fbg 0..10 every tick, q random walk")
    specs += _for_robots(R, DELAY_VARIANTS, scenario="S04", builder=s04_impedance_switch,
                         description="fbg 10 -> 0 with an ff ramp -> 10 while the target moves")
    specs += _for_robots(A, [FITTED], scenario="S05", builder=s05_fractional_fbg,
                         description="fbg 0..10, 11, 100, UINT32_MAX: /10 and clip to [0, 1]")
    specs += _for_robots(A, [FITTED], scenario="S06", builder=s06_ff_only,
                         description="fbg 0: tau = delayed ff, PD gated")
    specs += _for_robots(R, [FITTED], scenario="S07", builder=s07_clipping, needs_limits=True,
                         description="clip: large errors, ff at +-limit and one ulp past it, ff 50 on every "
                                     "joint (arm_6 21.763 on v1.2, 70 on v1.3)")
    specs += _for_robots(("a_1.2", "m_1.2"), [FITTED], scenario="S08", builder=s08_wheel_velocity,
                         description="wheel velocity mode: constant, changed, zero speed; wheel q lagging")
    specs += _for_robots(("a_1.2", "m_1.2"), [FITTED], scenario="S09", builder=s09_wheel_initial_position,
                         description="non-zero wheel q on the first Observe; Reset at tick 30 re-syncs")
    specs += _for_robots(A, [FITTED], scenario="S10", builder=s10_first_ticks,
                         description="first Observe gives dq 0, then the raw difference")
    specs += _for_robots(A, [Variant(pd_window=w) for w in (1, 3, 10)], scenario="S11",
                         builder=s11_velocity_window, description="PD velocity window W 1, 3, 10")
    specs += _for_robots(R, [FITTED], scenario="S12", builder=s12_reset_mid_run,
                         description="Reset at tick 50 after steps and impedance, body q 0 at the Reset")
    specs += _for_robots(R, [FITTED], scenario="S12b", builder=s12b_reset_nonzero_q, tags=("v1_reset",),
                         description="Reset at tick 0 and 50 at non-zero body q: servo v1 fills the ring "
                                     "with the first observed q (DEC-06)")
    specs += _for_robots(R, [FITTED], scenario="S12c", builder=s12c_reset_without_command, tags=("v1_reset",),
                         description="Reset at tick 0 and 30 at non-zero body q with no command for 12 ticks: "
                                     "servo v1 also sets target_pos to the first observed q (DEC-06)")
    specs += _for_robots(A, [FITTED], scenario="S13", builder=s13_missing_commands,
                         description="ticks without a new command (Python semantics, reference only)")
    specs += _for_robots(R, [Variant(friction_eps=eps) for eps in ("0.03", "0.01")], scenario="S14",
                         builder=s14_friction,
                         description="torque-mode friction after the clip: near-zero, large and reversing "
                                     "velocity; tau_drive excludes friction")
    specs += _for_robots(M, [FITTED], scenario="S15", builder=s15_long_run, sample_every=S15_SAMPLE_EVERY,
                         total_ticks=S15_TICKS,
                         description="100k ticks of wheel velocity commands (formula inputs), every 1000th "
                                     "row stored")
    specs += _for_robots(A, [FITTED], scenario="S16", builder=s16_mode_switch,
                         description="right_arm_2 switches position -> velocity -> position "
                                     "(reference only; Core never sends it)")
    return specs
