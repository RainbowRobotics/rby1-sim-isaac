# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Unit tests of the real-time protocol codec: round trips, golden vectors, malformed input, timing."""
from __future__ import annotations

import json
import threading
import timeit
from pathlib import Path

import numpy as np
import pytest
from hypothesis import HealthCheck, given, settings
from hypothesis import strategies as st
from hypothesis.extra import numpy as hnp

from codec_cases import TYPICAL_DOFS, same_bits
from rby1_sim.common import rt_protocol as rt

_VECTORS = json.loads((Path(__file__).with_name("vectors.json")).read_text())
_ROUND_TRIPS = settings(
    max_examples=10_000, deadline=None, suppress_health_check=[HealthCheck.too_slow]
)

_encoders: dict[tuple[type, int], object] = {}


def _encoder(kind: type, dof: int):
    # Encoders and parsers build their per-DoF tables once; reusing them keeps 10k examples fast.
    key = (kind, dof)
    if key not in _encoders:
        _encoders[key] = kind(dof)
    return _encoders[key]


def _f64_from_hex(values: list[str]) -> np.ndarray:
    return np.array([int(v, 16) for v in values], dtype=np.uint64).view("<f8")


def _valid_state(dof: int = 3) -> bytes:
    rng = np.random.default_rng(dof)
    arrays = [rng.standard_normal(dof) for _ in range(4)]
    return bytes(rt.StatePacketEncoder(dof).encode(0.25, np.ones(dof, bool), *arrays))


def _valid_command(dof: int = 3) -> bytes:
    rng = np.random.default_rng(dof)
    return bytes(
        rt.CommandPacketEncoder(dof).encode(
            np.zeros(dof, bool), rng.standard_normal(dof), np.arange(dof, dtype=np.uint32),
            rng.standard_normal(dof), True,
        )
    )


def _with_crc(packet: bytearray) -> bytes:
    packet[-3] = rt.crc8(packet[:-3])
    return bytes(packet)


def _parse_with_parser(data, expected_dof=None):
    # Adapts CommandPacketParser to the parse(data, expected_dof) shape of the parametrized tests.
    dof = data[4] if expected_dof is None and len(data) > 4 else (expected_dof or 0)
    return _encoder(rt.CommandPacketParser, dof).parse(data)


# -- strategies ---------------------------------------------------------------

_dofs = st.one_of(st.sampled_from(TYPICAL_DOFS), st.integers(0, 40))
# Raw uint64 bit patterns reach every NaN payload, signed zero and denormal.
_f64_bits = st.integers(0, 2**64 - 1)


def _f64_arrays(dof: int):
    return hnp.arrays(np.uint64, dof, elements=_f64_bits).map(lambda a: a.view("<f8"))


@st.composite
def _state_inputs(draw):
    dof = draw(_dofs)
    t = float(np.uint64(draw(_f64_bits)).view("<f8"))
    ready = draw(hnp.arrays(np.bool_, dof))
    arrays = [draw(_f64_arrays(dof)) for _ in range(4)]
    return dof, t, ready, arrays


@st.composite
def _command_inputs(draw):
    dof = draw(_dofs)
    mode = draw(hnp.arrays(np.bool_, dof))
    target = draw(_f64_arrays(dof))
    gain = draw(hnp.arrays(np.uint32, dof))
    feedforward = draw(_f64_arrays(dof))
    finished = draw(st.booleans())
    return dof, mode, target, gain, feedforward, finished


# -- CRC ------------------------------------------------------------------------


def test_crc8_is_nrsc5():
    assert rt.crc8(b"123456789") == 0xF7
    assert rt.crc8(b"") == 0xFF


@settings(max_examples=500, deadline=None)
@given(st.binary(max_size=1200))
def test_positional_crc_matches_table_loop(data):
    table = rt._positional_crc8(len(data))
    covered = np.frombuffer(data, dtype=np.uint8)
    assert table.compute(covered, *table.new_scratch()) == rt.crc8(data)


# -- sizes and construction -------------------------------------------------------


@pytest.mark.parametrize("dof", TYPICAL_DOFS)
def test_packet_sizes_follow_the_header_layout(dof):
    assert rt.state_packet_size(dof) == 33 * dof + 16
    assert rt.command_packet_size(dof) == 21 * dof + 9
    assert rt.StatePacketEncoder(dof).size == rt.state_packet_size(dof)
    assert rt.CommandPacketEncoder(dof).size == rt.command_packet_size(dof)


@pytest.mark.parametrize("dof", [-1, 256])
def test_encoders_reject_dofs_that_do_not_fit_one_byte(dof):
    with pytest.raises(ValueError):
        rt.StatePacketEncoder(dof)
    with pytest.raises(ValueError):
        rt.CommandPacketEncoder(dof)


# -- round trips ----------------------------------------------------------------------


@_ROUND_TRIPS
@given(_state_inputs())
def test_state_round_trip_is_bit_exact(inputs):
    dof, t, ready, arrays = inputs
    packet = _encoder(rt.StatePacketEncoder, dof).encode(t, ready, *arrays)

    assert bytes(packet[:5]) == bytes([0x24, 0x24, (33 * dof + 12) & 0xFF, (33 * dof + 12) >> 8, dof])
    assert bytes(packet[-2:]) == b"\x25\x25"
    for expected_dof in (dof, None):
        state = rt.parse_robot_state_packet(packet, expected_dof)
        assert state is not None
        assert same_bits(state.t, t)
        assert np.array_equal(state.is_ready, ready)
        for parsed, sent in zip(state[2:], arrays):
            assert same_bits(parsed, sent)


@_ROUND_TRIPS
@given(_command_inputs())
def test_command_round_trip_is_bit_exact(inputs):
    dof, mode, target, gain, feedforward, finished = inputs
    packet = _encoder(rt.CommandPacketEncoder, dof).encode(mode, target, gain, feedforward, finished)

    assert bytes(packet[:5]) == bytes([0x24, 0x24, (21 * dof + 5) & 0xFF, (21 * dof + 5) >> 8, dof])
    for expected_dof in (dof, None):
        command = rt.parse_robot_command_packet(packet, expected_dof)
        assert command is not None
        assert np.array_equal(command.mode, mode)
        assert same_bits(command.target, target)
        assert command.feedback_gain.dtype == np.uint32
        assert np.array_equal(command.feedback_gain, gain)
        assert same_bits(command.feedforward_torque, feedforward)
        assert command.finished is finished

    reused = _encoder(rt.CommandPacketParser, dof).parse(packet)
    assert reused is not None and reused.finished is finished
    for parsed, sent in zip(reused[:4], (mode, target, gain, feedforward)):
        assert same_bits(parsed, sent) if parsed.dtype == np.float64 else np.array_equal(parsed, sent)


# -- golden vectors (written from the C++ SDK) ---------------------------------------------


@pytest.mark.parametrize("vector", _VECTORS["state"], ids=lambda v: v["name"])
def test_state_matches_sdk_golden_vector(vector):
    dof = vector["dof"]
    t = float(_f64_from_hex([vector["t"]])[0])
    ready = np.array(vector["is_ready"], dtype=np.uint8)
    arrays = [_f64_from_hex(vector[name]) for name in ("position", "velocity", "current", "torque")]
    expected = bytes.fromhex(vector["packet"])

    assert bytes(rt.StatePacketEncoder(dof).encode(t, ready, *arrays)) == expected
    state = rt.parse_robot_state_packet(expected, dof)
    assert state is not None and same_bits(state.t, t)
    assert np.array_equal(state.is_ready, ready == 1)
    for parsed, sent in zip(state[2:], arrays):
        assert same_bits(parsed, sent)


@pytest.mark.parametrize("vector", _VECTORS["command"], ids=lambda v: v["name"])
def test_command_matches_sdk_golden_vector(vector):
    dof = vector["dof"]
    mode = np.array(vector["mode"], dtype=np.uint8)
    target = _f64_from_hex(vector["target"])
    gain = np.array(vector["feedback_gain"], dtype=np.uint32)
    feedforward = _f64_from_hex(vector["feedforward_torque"])
    expected = bytes.fromhex(vector["packet"])

    packet = rt.CommandPacketEncoder(dof).encode(mode, target, gain, feedforward, vector["finished"])
    assert bytes(packet) == expected
    command = rt.parse_robot_command_packet(expected, dof)
    assert command is not None
    assert np.array_equal(command.mode, mode == 1)
    assert same_bits(command.target, target)
    assert np.array_equal(command.feedback_gain, gain)
    assert same_bits(command.feedforward_torque, feedforward)
    assert command.finished == (vector["finished"] == 1)


@pytest.mark.parametrize("kind", ["state", "command"])
def test_golden_vectors_cover_the_bounds_of_n(kind):
    assert {0, 1, 24, 26, rt.MAX_DOF} <= {v["dof"] for v in _VECTORS[kind]}


# -- flag semantics ---------------------------------------------------------------------------


def test_encoders_store_any_nonzero_flag_as_one():
    flags = np.array([0.0, 2.0, -1.0, 0.5, np.nan])
    packet = rt.StatePacketEncoder(5).encode(0.0, flags, *(np.zeros(5),) * 4)
    assert list(packet[13:18]) == [0, 1, 1, 1, 1]

    packet = rt.CommandPacketEncoder(5).encode(flags, np.zeros(5), np.zeros(5, np.uint32), np.zeros(5), 7)
    assert list(packet[5:10]) == [0, 1, 1, 1, 1]
    assert packet[5 + 5 + 8 * 5 + 4 * 5 + 8 * 5] == 1


def test_parsers_read_a_flag_as_true_only_when_it_equals_one():
    state = bytearray(_valid_state(3))
    state[13:16] = bytes([1, 2, 0xFF])
    parsed_state = rt.parse_robot_state_packet(_with_crc(state), 3)
    assert parsed_state is not None
    assert parsed_state.is_ready.tolist() == [True, False, False]

    command = bytearray(_valid_command(3))
    command[5:8] = bytes([2, 1, 0x80])
    command[-4] = 2  # finished
    parsed_command = rt.parse_robot_command_packet(_with_crc(command), 3)
    assert parsed_command is not None
    assert parsed_command.mode.tolist() == [False, True, False]
    assert parsed_command.finished is False


# -- malformed datagrams -------------------------------------------------------------------------

_PARSERS = [
    pytest.param(rt.parse_robot_state_packet, _valid_state, id="state"),
    pytest.param(rt.parse_robot_command_packet, _valid_command, id="command"),
    pytest.param(_parse_with_parser, _valid_command, id="command-parser"),
]


@pytest.mark.parametrize(("parse", "valid"), _PARSERS)
def test_every_truncation_is_rejected(parse, valid):
    packet = valid(3)
    for size in range(len(packet)):
        assert parse(packet[:size]) is None
        assert parse(packet[:size], 3) is None


@pytest.mark.parametrize(("parse", "valid"), _PARSERS)
def test_every_single_bit_flip_is_rejected(parse, valid):
    packet = valid(3)
    for bit in range(8 * len(packet)):
        corrupted = bytearray(packet)
        corrupted[bit // 8] ^= 1 << (bit % 8)
        assert parse(bytes(corrupted)) is None, f"bit {bit}"
        assert parse(bytes(corrupted), 3) is None, f"bit {bit}"


@pytest.mark.parametrize(("parse", "valid"), _PARSERS)
def test_extra_bytes_around_a_packet_are_rejected(parse, valid):
    packet = valid(3)
    assert parse(packet) is not None
    assert parse(packet + b"\x00") is None
    assert parse(packet + packet) is None
    assert parse(b"\x24" + packet) is None


@pytest.mark.parametrize(("parse", "valid"), _PARSERS)
def test_a_packet_of_another_dof_is_rejected(parse, valid):
    assert parse(valid(3), 3) is not None
    assert parse(valid(3), 4) is None
    assert parse(valid(0), 26) is None


@pytest.mark.parametrize(("parse", "valid"), _PARSERS)
def test_n_that_disagrees_with_len_is_rejected_even_with_a_good_crc(parse, valid):
    packet = bytearray(valid(3))
    packet[4] = 2
    assert parse(_with_crc(packet)) is None

    # len and the datagram agree, N claims one more joint than they hold.
    packet = bytearray(valid(3))
    packet[4] = 4
    assert parse(_with_crc(packet)) is None


@pytest.mark.parametrize(("parse", "valid"), _PARSERS)
@pytest.mark.parametrize("length_delta", [-1, 1, 0x100, -0x100])
def test_len_that_disagrees_with_the_datagram_is_rejected_even_with_a_good_crc(parse, valid, length_delta):
    # N and the datagram size still agree, so only the len check can catch this.
    packet = bytearray(valid(3))
    length = (packet[2] | packet[3] << 8) + length_delta
    packet[2:4] = (length & 0xFFFF).to_bytes(2, "little")
    corrupted = _with_crc(packet)
    assert parse(corrupted) is None
    assert parse(corrupted, 3) is None


@pytest.mark.parametrize("dof", [0, 1, 3, 26])
def test_a_packet_of_the_other_kind_is_rejected(dof):
    # 33N + 16 never equals 21N + 9, so the size check alone separates the kinds.
    assert rt.parse_robot_command_packet(_valid_state(dof)) is None
    assert rt.parse_robot_state_packet(_valid_command(dof)) is None


@settings(max_examples=10_000, deadline=None)
@given(
    st.one_of(
        st.binary(max_size=1000),
        # Valid header and plausible len, random rest: reaches the deeper checks.
        st.tuples(st.integers(0, 0xFFFF), st.integers(0, 255), st.binary(max_size=1000)).map(
            lambda p: bytes([0x24, 0x24, p[0] & 0xFF, p[0] >> 8, p[1]]) + p[2]
        ),
    ),
    st.sampled_from([None, 0, 3, 26]),
)
def test_parsers_never_raise_on_arbitrary_bytes(data, expected_dof):
    for kind, parse in (
        (rt.PacketKind.STATE, rt.parse_robot_state_packet),
        (rt.PacketKind.COMMAND, rt.parse_robot_command_packet),
    ):
        result = parse(data, expected_dof)
        assert result is None or len(result[1]) == data[4]
        assert (result is not None) == (rt.validate(data, kind, expected_dof) is rt.PacketCheck.OK)
    parser = _encoder(rt.CommandPacketParser, 26 if expected_dof is None else expected_dof)
    reused = parser.parse(data)
    assert (reused is not None) == (parser.last_check is rt.PacketCheck.OK)


# -- validate() reason codes -----------------------------------------------------------------


def _set_len(packet: bytearray, delta: int) -> bytearray:
    length = (packet[2] | packet[3] << 8) + delta
    packet[2:4] = length.to_bytes(2, "little")
    return packet


def _reason_cases(valid):
    """(datagram, expected_dof, expected check) for each reason, built from one valid 3-joint packet."""
    good = valid(3)

    def edit(offset: int, value: int, repair_crc: bool = True) -> bytes:
        packet = bytearray(good)
        packet[offset] = value
        return _with_crc(packet) if repair_crc else bytes(packet)

    return [
        (good, None, rt.PacketCheck.OK),
        (good, 3, rt.PacketCheck.OK),
        (good[:7], None, rt.PacketCheck.SHORT),
        (edit(1, 0x23), None, rt.PacketCheck.START),
        (_with_crc(_set_len(bytearray(good), 1)), None, rt.PacketCheck.LEN),
        (good + b"\x00", None, rt.PacketCheck.LEN),
        (good, 4, rt.PacketCheck.DOF),
        (edit(4, 4), None, rt.PacketCheck.SIZE),
        (edit(len(good) - 1, 0x26, repair_crc=False), None, rt.PacketCheck.END),
        (edit(len(good) - 3, good[-3] ^ 0x01, repair_crc=False), None, rt.PacketCheck.CRC),
    ]


@pytest.mark.parametrize(
    ("kind", "valid"),
    [(rt.PacketKind.STATE, _valid_state), (rt.PacketKind.COMMAND, _valid_command)],
    ids=["state", "command"],
)
def test_validate_names_the_first_failed_check(kind, valid):
    for datagram, expected_dof, expected in _reason_cases(valid):
        assert rt.validate(datagram, kind, expected_dof) is expected, expected.name


def test_validate_tells_the_packet_kinds_apart_by_size():
    assert rt.validate(_valid_state(3), rt.PacketKind.COMMAND) is rt.PacketCheck.SIZE
    assert rt.validate(_valid_command(3), rt.PacketKind.STATE) is rt.PacketCheck.SIZE


def test_command_parser_reports_why_it_rejected_a_datagram():
    parser = rt.CommandPacketParser(3)
    for datagram, expected_dof, expected in _reason_cases(_valid_command):
        if expected_dof not in (None, 3):
            continue
        # The parser always checks N against its DoF, so an N that misfits the size fails as DOF first.
        if expected is rt.PacketCheck.SIZE:
            expected = rt.PacketCheck.DOF
        result = parser.parse(datagram)
        assert parser.last_check is expected, expected.name
        assert (result is not None) == (expected is rt.PacketCheck.OK)
    assert parser.parse(_valid_command(4)) is None
    assert parser.last_check is rt.PacketCheck.DOF


# -- buffer ownership ---------------------------------------------------------------------------


@pytest.mark.parametrize("wrap", [bytes, bytearray, memoryview], ids=["bytes", "bytearray", "memoryview"])
def test_parsers_accept_any_bytes_like(wrap):
    assert rt.parse_robot_state_packet(wrap(_valid_state())) is not None
    assert rt.parse_robot_command_packet(wrap(_valid_command())) is not None


def test_parsed_arrays_are_owned_copies():
    receive_buffer = bytearray(_valid_command(3))
    command = rt.parse_robot_command_packet(memoryview(receive_buffer))
    assert command is not None
    before = command.target.copy()
    receive_buffer[5 + 3 : 5 + 3 + 24] = bytes(24)  # the receive loop reuses its buffer
    assert np.array_equal(command.target, before)
    for array in (command.mode, command.target, command.feedback_gain, command.feedforward_torque):
        assert array.flags.owndata and array.flags.writeable and array.flags.aligned


def test_command_parser_reuses_read_only_outputs_and_keeps_them_on_a_reject():
    parser = rt.CommandPacketParser(3)
    first = parser.parse(_valid_command(3))
    assert first is not None
    kept = first.target.copy()
    for array in first[:4]:
        assert not array.flags.writeable
        with pytest.raises(ValueError):
            array[0] = 0

    assert parser.parse(b"\x24\x24") is None
    assert np.array_equal(first.target, kept)

    other = bytearray(_valid_command(3))
    other[5 + 3 : 5 + 3 + 8] = np.float64(9.5).tobytes()
    second = parser.parse(_with_crc(other))
    assert second is not None and second.target[0] == 9.5
    assert np.shares_memory(first.target, second.target)


def test_command_parser_reads_the_receive_buffer_in_place():
    receive_buffer = bytearray(4096)
    packet = _valid_command(3)
    receive_buffer[: len(packet)] = packet
    command = rt.CommandPacketParser(3).parse(memoryview(receive_buffer)[: len(packet)])
    expected = rt.parse_robot_command_packet(packet)
    assert command is not None and expected is not None
    for parsed, reference in zip(command[:4], expected[:4]):
        assert np.array_equal(parsed, reference)
    # No export of the receive buffer outlives the call.
    receive_buffer.extend(b"\x00")


@pytest.mark.parametrize("dof", [-1, 256])
def test_command_parser_rejects_dofs_that_do_not_fit_one_byte(dof):
    with pytest.raises(ValueError):
        rt.CommandPacketParser(dof)


# -- encoder input shapes ---------------------------------------------------------------------


def _state_args(dof: int) -> list:
    return [0.0, np.ones(dof, bool), *(np.zeros(dof),) * 4]


def _command_args(dof: int) -> list:
    return [np.zeros(dof, bool), np.zeros(dof), np.zeros(dof, np.uint32), np.zeros(dof), False]


_ENCODER_INPUTS = [
    pytest.param(rt.StatePacketEncoder, _state_args, range(1, 6), id="state"),
    pytest.param(rt.CommandPacketEncoder, _command_args, range(0, 4), id="command"),
]


@pytest.mark.parametrize(("encoder_type", "make_args", "joint_args"), _ENCODER_INPUTS)
@pytest.mark.parametrize(
    "wrong", [0.0, True, np.float64(1.5), np.array(1.5), np.array([1.5]), np.zeros(25), np.zeros(27)],
    ids=["float", "bool", "np-scalar", "0-d", "len-1", "len-25", "len-27"],
)
def test_encoders_reject_arrays_that_do_not_hold_one_value_per_joint(encoder_type, make_args, joint_args, wrong):
    # Broadcasting would otherwise copy one value to every joint and still give a valid packet.
    encoder = encoder_type(26)
    for index in joint_args:
        args = make_args(26)
        args[index] = wrong
        with pytest.raises(ValueError):
            encoder.encode(*args)


@pytest.mark.parametrize(("encoder_type", "make_args", "joint_args"), _ENCODER_INPUTS)
def test_encoders_accept_sequences_of_the_right_length(encoder_type, make_args, joint_args):
    reference = bytes(encoder_type(3).encode(*make_args(3)))
    args = make_args(3)
    for index in joint_args:
        args[index] = args[index].tolist()
    assert bytes(encoder_type(3).encode(*args)) == reference


# -- compatibility helper ----------------------------------------------------------------------


@pytest.mark.parametrize("dof", [0, 1, 24, 26])
def test_build_robot_state_packet_matches_the_encoder(dof):
    rng = np.random.default_rng(dof)
    args = [1.25, rng.integers(0, 2, dof).astype(bool), *(rng.standard_normal(dof) for _ in range(4))]
    packet = rt.build_robot_state_packet(*args)
    assert type(packet) is bytes
    assert packet == bytes(rt.StatePacketEncoder(dof).encode(*args))


def test_build_robot_state_packet_is_safe_from_several_threads():
    def run(value: float, results: list) -> None:
        args = [value, np.ones(26, bool), *(np.full(26, value),) * 4]
        expected = bytes(rt.StatePacketEncoder(26).encode(*args))
        results.append(all(rt.build_robot_state_packet(*args) == expected for _ in range(2000)))

    results: list[bool] = []
    threads = [threading.Thread(target=run, args=(float(i), results)) for i in range(4)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    assert results == [True] * 4


def test_encoder_returns_a_read_only_view_of_one_reused_buffer():
    encoder = rt.StatePacketEncoder(2)
    first = encoder.encode(1.0, [True, True], *(np.ones(2),) * 4)
    kept = bytes(first)
    with pytest.raises(TypeError):
        first[0] = 0
    second = encoder.encode(2.0, [False, False], *(np.zeros(2),) * 4)
    assert second.obj is first.obj
    assert bytes(first) == bytes(second) != kept
    assert rt.parse_robot_state_packet(kept, 2).t == 1.0


# -- timing ------------------------------------------------------------------------------------


@pytest.mark.parametrize("dof", [24, 26])
def test_state_build_takes_at_most_30_us(dof):
    rng = np.random.default_rng(0)
    encoder = rt.StatePacketEncoder(dof)
    ready = np.ones(dof, dtype=bool)
    arrays = [rng.standard_normal(dof).astype(np.float32) for _ in range(4)]
    calls = 2000
    # The best of several batches measures the code, not the other jobs on a shared host.
    per_call = min(
        timeit.repeat(lambda: encoder.encode(1.0, ready, *arrays), number=calls, repeat=7)
    ) / calls
    print(f"state build, {dof} joints: {per_call * 1e6:.2f} us")
    assert per_call <= 30e-6


@pytest.mark.parametrize("dof", [24, 26])
def test_report_command_parse_times(dof):
    """Prints the parse cost per tick; the plan sets no limit for it, so nothing is asserted."""
    packet = _valid_command(dof)
    parser = rt.CommandPacketParser(dof)
    receive_view = memoryview(bytearray(packet))
    calls = 2000
    for name, parse in (
        ("parse_robot_command_packet", lambda: rt.parse_robot_command_packet(receive_view, dof)),
        ("CommandPacketParser.parse", lambda: parser.parse(receive_view)),
    ):
        assert parse() is not None
        per_call = min(timeit.repeat(parse, number=calls, repeat=7)) / calls
        print(f"{name}, {dof} joints: {per_call * 1e6:.2f} us")
