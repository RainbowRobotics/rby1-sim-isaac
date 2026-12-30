# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Write the golden hex vectors in ``tests/codec/vectors.json`` from the rby1-sdk C++ codec.

The SDK is the source of truth, so the packets come from the C++ driver built by
``cpp_crosscheck/run.sh``, not from ``rt_protocol.py``::

    BUILD_DIR=/tmp/rt-sdk tools/codec/cpp_crosscheck/run.sh <rby1-sdk checkout>
    python tools/codec/write_vectors.py --harness /tmp/rt-sdk/rt_protocol_sdk_harness \
        --sdk-version "rby1-sdk v0.10.2"

Floats are stored as 16-digit hex of their IEEE-754 bits to keep NaN payloads and -0.0.
"""
from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

import numpy as np

from codec_cases import (
    SPECIAL_F64_BITS,
    U64,
    CommandCase,
    StateCase,
    random_command_case,
    random_state_case,
)
from sdk_harness import SdkHarness

_REPO = Path(__file__).resolve().parents[2]
_DEFAULT_OUT = _REPO / "tests" / "codec" / "vectors.json"
FORMAT_VERSION = 1


def _hex_bits(values) -> list[str]:
    return [f"{int(v):016x}" for v in np.asarray(values, dtype="<f8").view(U64)]


def _special_values(dof: int, rotate: int) -> np.ndarray:
    return np.resize(np.roll(SPECIAL_F64_BITS, -rotate), dof).view("<f8")


def _state_cases() -> list[tuple[str, StateCase]]:
    rng = np.random.default_rng(20261217)
    cases = [
        (
            "state_dof0",
            StateCase(
                t=0.0,
                is_ready=np.zeros(0, dtype=np.uint8),
                position=np.zeros(0),
                velocity=np.zeros(0),
                current=np.zeros(0),
                torque=np.zeros(0),
            ),
        ),
        (
            "state_dof1_specials",
            StateCase(
                float(np.uint64(0xFFF8000000000123).view("<f8")),
                np.array([1], dtype=np.uint8),
                _special_values(1, 1),
                _special_values(1, 2),
                _special_values(1, 6),
                _special_values(1, 7),
            ),
        ),
        (
            "state_dof11_specials",
            StateCase(
                -0.0,
                np.array([1, 0] * 5 + [1], dtype=np.uint8),
                *(_special_values(11, shift) for shift in (0, 3, 5, 8)),
            ),
        ),
    ]
    # 255 is the largest N one byte holds; drawn last so the earlier vectors stay unchanged.
    cases += [(f"state_dof{dof}_random", random_state_case(rng, dof)) for dof in (24, 26, 255)]
    return cases


def _command_cases() -> list[tuple[str, CommandCase]]:
    rng = np.random.default_rng(20261218)
    cases = [
        (
            "command_dof0_finished",
            CommandCase(
                mode=np.zeros(0, dtype=np.uint8),
                target=np.zeros(0),
                feedback_gain=np.zeros(0, dtype=np.uint32),
                feedforward_torque=np.zeros(0),
                finished=1,
            ),
        ),
        (
            "command_dof1_specials",
            CommandCase(
                np.array([1], dtype=np.uint8),
                _special_values(1, 3),
                np.array([0xFFFFFFFF], dtype=np.uint32),
                _special_values(1, 5),
                1,
            ),
        ),
        (
            "command_dof11_specials",
            CommandCase(
                np.array([0, 1] * 5 + [0], dtype=np.uint8),
                _special_values(11, 0),
                np.array([0, 1, 10, 100, 0xFFFFFFFF, 0x80000000, 7, 0, 0, 1, 2], dtype=np.uint32),
                _special_values(11, 4),
                0,
            ),
        ),
    ]
    cases += [(f"command_dof{dof}_random", random_command_case(rng, dof)) for dof in (24, 26, 255)]
    return cases


def build_vectors(harness_path: Path, sdk_version: str) -> dict:
    harness = SdkHarness(harness_path)
    states = _state_cases()
    commands = _command_cases()
    for _, case in states:
        harness.build_state(*case.encoder_args())
    for _, case in commands:
        harness.build_command(*case.encoder_args())
    packets = harness.run()

    state_vectors = [
        {
            "name": name,
            "dof": case.dof,
            "t": _hex_bits([case.t])[0],
            "is_ready": [int(v) for v in case.is_ready],
            "position": _hex_bits(case.position),
            "velocity": _hex_bits(case.velocity),
            "current": _hex_bits(case.current),
            "torque": _hex_bits(case.torque),
            "packet": packet.hex(),
        }
        for (name, case), packet in zip(states, packets[: len(states)])
    ]
    command_vectors = [
        {
            "name": name,
            "dof": case.dof,
            "mode": [int(v) for v in case.mode],
            "target": _hex_bits(case.target),
            "feedback_gain": [int(v) for v in case.feedback_gain],
            "feedforward_torque": _hex_bits(case.feedforward_torque),
            "finished": int(case.finished),
            "packet": packet.hex(),
        }
        for (name, case), packet in zip(commands, packets[len(states) :])
    ]
    return {
        "format": FORMAT_VERSION,
        "source": f"{sdk_version} BuildRobotStateRTPacket / BuildRobotCommandRTPacket",
        "float_encoding": "IEEE-754 binary64 bits as 16 hex digits",
        "crc8": {"name": "CRC-8/NRSC-5", "poly": "0x31", "init": "0xff", "check_123456789": "0xf7"},
        "state": state_vectors,
        "command": command_vectors,
    }


def _to_json(vectors: dict) -> str:
    text = json.dumps(vectors, indent=1)
    # One line per scalar list keeps a vector readable; its items hold no commas or brackets.
    text = re.sub(
        r"\[\s+([^\[\]{}]*?)\s+\]",
        lambda match: "[" + ", ".join(item.strip() for item in match.group(1).split(",")) + "]",
        text,
    )
    return text + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--harness", type=Path, required=True, help="driver built by cpp_crosscheck/run.sh")
    parser.add_argument("--sdk-version", required=True, help='for the provenance field, e.g. "rby1-sdk v0.10.2"')
    parser.add_argument("--out", type=Path, default=_DEFAULT_OUT)
    args = parser.parse_args()
    vectors = build_vectors(args.harness, args.sdk_version)
    args.out.write_text(_to_json(vectors))
    print(f"wrote {len(vectors['state'])} state and {len(vectors['command'])} command vectors to {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
