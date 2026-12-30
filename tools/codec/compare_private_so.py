# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Check that rt_protocol.py matches the codec shipped in the 0.12.0 and older images.

Those images carry the previous codec as a compiled ``udp_protocol`` extension.
For well-formed packets both codecs must agree byte for byte and bit for bit.
Malformed packets are not compared: rt_protocol returns None where the old codec
could raise, which is intended (P1.02).

Run it with the image's Python, without network or simulator, for example::

    docker run --rm --network none -v "$PWD:/work:ro" --entrypoint /isaac-sim/python.sh <image> \\
        /work/tools/codec/compare_private_so.py --private-module <path of udp_protocol*.so in the image>

Exit code 0 means every case matched, 1 means a mismatch.
"""
from __future__ import annotations

import argparse
import importlib.util
import sys
from pathlib import Path
from types import ModuleType

import numpy as np

_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / "src"))

from codec_cases import random_command_case, random_state_case, same_bits  # noqa: E402
from rby1_sim.common import rt_protocol as rt  # noqa: E402


def load_private_codec(path: Path) -> ModuleType:
    # An extension module must be imported under the name its init function carries.
    name = path.name.split(".")[0]
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise SystemExit(f"cannot load {path}")
    module = importlib.util.module_from_spec(spec)
    # The module belongs to another checkout or a read-only image: leave no __pycache__ next to it.
    write_bytecode, sys.dont_write_bytecode = sys.dont_write_bytecode, True
    try:
        spec.loader.exec_module(module)
    finally:
        sys.dont_write_bytecode = write_bytecode
    return module


def compare(private: ModuleType, cases: int, seed: int) -> list[str]:
    rng = np.random.default_rng(seed)
    state_encoders: dict[int, rt.StatePacketEncoder] = {}
    command_encoders: dict[int, rt.CommandPacketEncoder] = {}
    mismatches: list[str] = []

    for index in range(cases):
        state = random_state_case(rng)
        encoder = state_encoders.setdefault(state.dof, rt.StatePacketEncoder(state.dof))
        ours = bytes(encoder.encode(*state.encoder_args()))
        theirs = bytes(private.build_robot_state_packet(*state.encoder_args()))
        if ours != theirs:
            mismatches.append(f"state case {index} (N={state.dof}): built bytes differ")

        command = random_command_case(rng)
        encoder = command_encoders.setdefault(command.dof, rt.CommandPacketEncoder(command.dof))
        packet = bytes(encoder.encode(*command.encoder_args()))
        parsed = rt.parse_robot_command_packet(packet, command.dof)
        legacy = private.parse_robot_command_packet(packet)
        if parsed is None or legacy is None:
            mismatches.append(f"command case {index} (N={command.dof}): a parser rejected a valid packet")
            continue
        mode, target, gain, feedforward, finished = legacy[:5]
        same = (
            np.array_equal(np.asarray(mode, dtype=bool), parsed.mode)
            and same_bits(target, parsed.target)
            and np.array_equal(np.asarray(gain, dtype=np.uint32), parsed.feedback_gain)
            and same_bits(feedforward, parsed.feedforward_torque)
            and bool(finished) == parsed.finished
        )
        if not same:
            mismatches.append(f"command case {index} (N={command.dof}): parsed fields differ")
    return mismatches


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--private-module", type=Path, required=True,
                        help="udp_protocol*.so from an image, or its .py source")
    parser.add_argument("--cases", type=int, default=10_000)
    parser.add_argument("--seed", type=int, default=12)
    args = parser.parse_args()

    private = load_private_codec(args.private_module)
    mismatches = compare(private, args.cases, args.seed)
    for line in mismatches[:20]:
        print(line)
    print(f"{args.cases} state builds and {args.cases} command parses compared with "
          f"{args.private_module.name}: {len(mismatches)} mismatches")
    return 1 if mismatches else 0


if __name__ == "__main__":
    raise SystemExit(main())
