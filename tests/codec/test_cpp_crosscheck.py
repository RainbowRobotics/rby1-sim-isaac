# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Bit-exact cross-check of rt_protocol.py against the rby1-sdk C++ codec, in both directions.

Needs the driver built by ``tools/codec/cpp_crosscheck/run.sh``, which also runs this file.
"""
from __future__ import annotations

import os

import numpy as np
import pytest

from codec_cases import random_command_case, random_state_case, same_bits
from rby1_sim.common import rt_protocol as rt

_HARNESS = os.environ.get("RBY1_RT_HARNESS")
pytestmark = pytest.mark.skipif(
    not _HARNESS, reason="RBY1_RT_HARNESS is not set; run tools/codec/cpp_crosscheck/run.sh <rby1-sdk>"
)
CASES = 10_000


@pytest.fixture
def sdk():
    from sdk_harness import SdkHarness

    return SdkHarness(_HARNESS)


class _Encoders:
    """One encoder per DoF and kind: each builds a CRC table once."""

    def __init__(self) -> None:
        self._cache: dict[tuple[type, int], object] = {}

    def encode(self, kind: type, dof: int, *args) -> bytes:
        key = (kind, dof)
        if key not in self._cache:
            self._cache[key] = kind(dof)
        return bytes(self._cache[key].encode(*args))


def _assert_state_fields(fields: dict, case) -> None:
    assert fields["dof"] == case.dof
    assert same_bits(fields["t"], case.t)
    assert np.array_equal(fields["is_ready"], case.is_ready != 0)
    for name in ("position", "velocity", "current", "torque"):
        assert same_bits(fields[name], getattr(case, name)), name


def _assert_command_fields(fields: dict, case) -> None:
    assert fields["dof"] == case.dof
    assert np.array_equal(fields["mode"], case.mode != 0)
    assert same_bits(fields["target"], case.target)
    assert np.array_equal(fields["feedback_gain"], case.feedback_gain)
    assert same_bits(fields["feedforward_torque"], case.feedforward_torque)
    assert fields["finished"] == (case.finished != 0)


def test_state_packets_are_byte_identical_and_parse_both_ways(sdk):
    rng = np.random.default_rng(1)
    encoders = _Encoders()
    # Flag inputs beyond 0/1 check that both encoders store any non-zero value as 1.
    cases = [random_state_case(rng, flag_values=(0, 1, 2, 0xFF)) for _ in range(CASES)]
    python_packets = [encoders.encode(rt.StatePacketEncoder, c.dof, *c.encoder_args()) for c in cases]
    for case, packet in zip(cases, python_packets):
        sdk.build_state(*case.encoder_args())
        sdk.parse_state(packet)
    results = sdk.run()

    for index, (case, python_packet) in enumerate(zip(cases, python_packets)):
        sdk_packet, sdk_parse = results[2 * index], results[2 * index + 1]
        assert python_packet == sdk_packet, f"case {index}: build differs"
        # Python -> C++
        assert sdk_parse.valid and sdk_parse.consumed == len(python_packet), f"case {index}"
        _assert_state_fields(sdk_parse.fields, case)
        # C++ -> Python
        state = rt.parse_robot_state_packet(sdk_packet, case.dof)
        assert state is not None, f"case {index}"
        _assert_state_fields({"dof": len(state.position), **state._asdict()}, case)


def test_command_packets_are_byte_identical_and_parse_both_ways(sdk):
    rng = np.random.default_rng(2)
    encoders = _Encoders()
    cases = [random_command_case(rng, flag_values=(0, 1, 2, 0xFF)) for _ in range(CASES)]
    python_packets = [encoders.encode(rt.CommandPacketEncoder, c.dof, *c.encoder_args()) for c in cases]
    for case, packet in zip(cases, python_packets):
        sdk.build_command(*case.encoder_args())
        sdk.parse_command(packet)
    results = sdk.run()

    for index, (case, python_packet) in enumerate(zip(cases, python_packets)):
        sdk_packet, sdk_parse = results[2 * index], results[2 * index + 1]
        assert python_packet == sdk_packet, f"case {index}: build differs"
        assert sdk_parse.valid and sdk_parse.consumed == len(python_packet), f"case {index}"
        _assert_command_fields(sdk_parse.fields, case)
        command = rt.parse_robot_command_packet(sdk_packet, case.dof)
        assert command is not None, f"case {index}"
        _assert_command_fields({"dof": len(command.target), **command._asdict()}, case)


def _rewrite_flags(packet: bytes, offsets: list[int], rng: np.random.Generator) -> bytes:
    raw = bytearray(packet)
    for offset in offsets:
        raw[offset] = int(rng.choice([0, 1, 2, 0x80, 0xFF]))
    raw[-3] = rt.crc8(raw[:-3])
    return bytes(raw)


def test_flag_bytes_other_than_0_and_1_parse_the_same(sdk):
    rng = np.random.default_rng(3)
    encoders = _Encoders()
    packets = []
    for _ in range(2000):
        case = random_state_case(rng)
        packet = encoders.encode(rt.StatePacketEncoder, case.dof, *case.encoder_args())
        packets.append(("state", _rewrite_flags(packet, list(range(13, 13 + case.dof)), rng)))
        command = random_command_case(rng)
        packet = encoders.encode(rt.CommandPacketEncoder, command.dof, *command.encoder_args())
        flags = list(range(5, 5 + command.dof)) + [len(packet) - 4]
        packets.append(("command", _rewrite_flags(packet, flags, rng)))
    for kind, packet in packets:
        (sdk.parse_state if kind == "state" else sdk.parse_command)(packet)

    for (kind, packet), sdk_parse in zip(packets, sdk.run()):
        assert sdk_parse.valid
        if kind == "state":
            state = rt.parse_robot_state_packet(packet)
            assert np.array_equal(state.is_ready, sdk_parse.fields["is_ready"])
        else:
            command = rt.parse_robot_command_packet(packet)
            assert np.array_equal(command.mode, sdk_parse.fields["mode"])
            assert command.finished == sdk_parse.fields["finished"]


_command_parsers: dict[int, rt.CommandPacketParser] = {}


def _command_parser(datagram: bytes) -> rt.CommandPacketParser:
    # A receive loop knows its DoF; here N names it, so the parser checks everything but N.
    dof = datagram[4] if len(datagram) > 4 else 0
    if dof not in _command_parsers:
        _command_parsers[dof] = rt.CommandPacketParser(dof)
    return _command_parsers[dof]


def _corrupt(packet: bytes, rng: np.random.Generator) -> bytes:
    raw = bytearray(packet)
    action = rng.integers(0, 7)
    if action == 0 and len(raw) > 0:
        return bytes(raw[: rng.integers(0, len(raw))])
    if action == 1:
        return bytes(raw) + rng.bytes(int(rng.integers(1, 4)))
    if action == 2:
        bit = int(rng.integers(0, 8 * len(raw)))
        raw[bit // 8] ^= 1 << (bit % 8)
        return bytes(raw)
    if action == 3:  # N disagrees with len, CRC repaired
        raw[4] = (raw[4] + int(rng.integers(1, 256))) & 0xFF
        raw[-3] = rt.crc8(raw[:-3])
        return bytes(raw)
    if action == 4:  # every CRC value but the right one
        raw[-3] = (raw[-3] + int(rng.integers(1, 256))) & 0xFF
        return bytes(raw)
    if action == 5 and len(raw) >= 4:  # len disagrees with the datagram, N and CRC still consistent
        length = (raw[2] | raw[3] << 8) + int(rng.integers(1, 0x10000))
        raw[2:4] = (length & 0xFFFF).to_bytes(2, "little")
        raw[-3] = rt.crc8(raw[:-3])
        return bytes(raw)
    return bytes(raw)  # untouched


@pytest.mark.parametrize("kind", ["state", "command"])
def test_python_accepts_exactly_what_the_sdk_accepts_as_one_whole_packet(sdk, kind):
    """The SDK also accepts trailing bytes and trusts N; P1.02 rejects both on purpose.

    So the Python parser must accept a datagram exactly when the SDK validates it,
    the SDK consumes the whole datagram, and N agrees with len.
    """
    rng = np.random.default_rng(4 if kind == "state" else 5)
    encoders = _Encoders()
    datagrams = []
    for _ in range(CASES):
        if kind == "state":
            case = random_state_case(rng)
            packet = encoders.encode(rt.StatePacketEncoder, case.dof, *case.encoder_args())
        else:
            case = random_command_case(rng)
            packet = encoders.encode(rt.CommandPacketEncoder, case.dof, *case.encoder_args())
        datagrams.append(_corrupt(packet, rng))
    parse_sdk = sdk.parse_state if kind == "state" else sdk.parse_command
    parse_python = rt.parse_robot_state_packet if kind == "state" else rt.parse_robot_command_packet
    packet_kind = rt.PacketKind.STATE if kind == "state" else rt.PacketKind.COMMAND
    size_for = rt.state_packet_size if kind == "state" else rt.command_packet_size
    for datagram in datagrams:
        parse_sdk(datagram)

    accepted = 0
    for datagram, sdk_parse in zip(datagrams, sdk.run()):
        sdk_whole = (
            sdk_parse.valid
            and sdk_parse.consumed == len(datagram)
            and size_for(datagram[4]) == len(datagram)
        )
        assert (parse_python(datagram) is not None) == sdk_whole, datagram.hex()
        assert (rt.validate(datagram, packet_kind) is rt.PacketCheck.OK) == sdk_whole, datagram.hex()
        if kind == "command":
            assert (_command_parser(datagram).parse(datagram) is not None) == sdk_whole, datagram.hex()
        accepted += sdk_whole
    # Guards against a corruption mix that makes the comparison vacuous.
    assert CASES // 10 < accepted < CASES
