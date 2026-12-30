# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Packet inputs shared by the codec cross-checks and the golden vector writer.

Floats are drawn as raw bit patterns so NaN payloads, signed zeros, infinities
and denormals all reach the codecs; comparisons go through a uint64 view.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

F64 = np.dtype("<f8")
U64 = np.dtype("<u8")

# Bit patterns that float arithmetic or a careless conversion would change.
SPECIAL_F64_BITS = np.array(
    [
        0x0000000000000000,  # +0.0
        0x8000000000000000,  # -0.0
        0x7FF0000000000000,  # +inf
        0xFFF0000000000000,  # -inf
        0x7FF8000000000000,  # quiet NaN
        0xFFF8000000000123,  # negative quiet NaN with payload
        0x7FF0000000000001,  # signalling NaN
        0x0000000000000001,  # smallest denormal
        0x800FFFFFFFFFFFFF,  # largest negative denormal
        0x7FEFFFFFFFFFFFFF,  # largest finite
        0x3FF0000000000000,  # 1.0
    ],
    dtype=U64,
)

# 24 and 26 are the joint counts the simulator sends; 0, 1 and 255 are the bounds of N.
TYPICAL_DOFS = (0, 1, 24, 26, 255)


@dataclass(frozen=True)
class StateCase:
    t: float
    is_ready: np.ndarray  # uint8[N]; any non-zero value means ready
    position: np.ndarray
    velocity: np.ndarray
    current: np.ndarray
    torque: np.ndarray

    @property
    def dof(self) -> int:
        return len(self.position)

    def encoder_args(self) -> tuple:
        return (self.t, self.is_ready, self.position, self.velocity, self.current, self.torque)


@dataclass(frozen=True)
class CommandCase:
    mode: np.ndarray  # uint8[N]; any non-zero value means velocity
    target: np.ndarray
    feedback_gain: np.ndarray  # uint32[N]
    feedforward_torque: np.ndarray
    finished: int  # uint8; any non-zero value means finished

    @property
    def dof(self) -> int:
        return len(self.target)

    def encoder_args(self) -> tuple:
        return (self.mode, self.target, self.feedback_gain, self.feedforward_torque, self.finished)


def same_bits(a, b) -> bool:
    """Bitwise float64 equality, so NaN payloads and -0.0 count."""
    a64 = np.ascontiguousarray(a, dtype=F64).view(U64)
    b64 = np.ascontiguousarray(b, dtype=F64).view(U64)
    return a64.shape == b64.shape and bool(np.array_equal(a64, b64))


def random_dof(rng: np.random.Generator) -> int:
    if rng.random() < 0.5:
        return int(rng.choice(TYPICAL_DOFS))
    return int(rng.integers(0, 256))


def random_f64(rng: np.random.Generator, count: int) -> np.ndarray:
    """Mix of raw random bit patterns, special values and ordinary joint-sized values."""
    bits = rng.integers(0, 2**64, size=count, dtype=np.uint64)
    kind = rng.integers(0, 4, size=count)
    special = SPECIAL_F64_BITS[rng.integers(0, len(SPECIAL_F64_BITS), size=count)]
    ordinary = (rng.standard_normal(count) * 3.0).view(U64)
    bits = np.where(kind == 1, special, np.where(kind >= 2, ordinary, bits))
    return bits.astype(U64).view(F64)


def random_flags(rng: np.random.Generator, count: int, values: tuple[int, ...] = (0, 1)) -> np.ndarray:
    return rng.choice(np.asarray(values, dtype=np.uint8), size=count)


def random_state_case(
    rng: np.random.Generator, dof: int | None = None, flag_values: tuple[int, ...] = (0, 1)
) -> StateCase:
    dof = random_dof(rng) if dof is None else dof
    return StateCase(
        t=float(random_f64(rng, 1)[0]),
        is_ready=random_flags(rng, dof, flag_values),
        position=random_f64(rng, dof),
        velocity=random_f64(rng, dof),
        current=random_f64(rng, dof),
        torque=random_f64(rng, dof),
    )


def random_command_case(
    rng: np.random.Generator, dof: int | None = None, flag_values: tuple[int, ...] = (0, 1)
) -> CommandCase:
    dof = random_dof(rng) if dof is None else dof
    return CommandCase(
        mode=random_flags(rng, dof, flag_values),
        target=random_f64(rng, dof),
        feedback_gain=rng.integers(0, 2**32, size=dof, dtype=np.uint32),
        feedforward_torque=random_f64(rng, dof),
        finished=int(random_flags(rng, 1, flag_values)[0]),
    )
