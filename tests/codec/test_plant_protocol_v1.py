# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The plant codec reproduces the plant protocol v1 vectors byte for byte (spec 15, P3.01).

The vectors, the spec and the reference codec are the vendored snapshot of Core's ``sim/protocol/``. HELLO
comes from :class:`~rby1_sim.common.core_link.PlantIdentity`, torque-mode states from
:class:`~rby1_sim.common.rt_protocol.TorqueStatePacketEncoder`, and commands are read with
:class:`~rby1_sim.common.rt_protocol.TorqueCommandParser`.
"""
from __future__ import annotations

import json
import struct
import tracemalloc

import numpy as np
import pytest

from rby1_sim.common.core_link import PlantIdentity, joint_names_sha256
from rby1_sim.common.rt_protocol import PacketCheck, PacketKind, TorqueCommandParser, TorqueStatePacketEncoder, validate
from rby1_sim.models import registry
from rby1_sim.vendor.plant_protocol import SNAPSHOT_FILES
from rby1_sim.vendor.plant_protocol import plant_protocol as pp

VECTORS = json.loads(SNAPSHOT_FILES.joinpath("plant_protocol_v1_vectors.json").read_text(encoding="utf-8"))
BY_ID = {vector["id"]: vector for vector in VECTORS["vectors"]}
JOINTS = {"A": registry.model_config(registry.parse_model("a_1.2")).cpp_joint_names,
          "M": registry.model_config(registry.parse_model("m_1.3")).cpp_joint_names}


def _f64(values) -> np.ndarray:
    return np.array([float(v) for v in values], dtype=np.float64)


def _vector(vector_id: str) -> tuple[dict, bytes]:
    vector = BY_ID[vector_id]
    return vector["fields"], bytes.fromhex(vector["hex"])


@pytest.mark.parametrize("robot", ["A", "M"])
def test_registry_joint_lists_are_the_core_order_of_the_vectors(robot: str) -> None:
    entry = VECTORS["joint_lists"][robot]
    assert list(JOINTS[robot]) == entry["names"]
    assert joint_names_sha256(JOINTS[robot]).hex() == entry["sha256"]


@pytest.mark.parametrize("vector_id", ["hello_m13_e1", "hello_m13_e2", "hello_a12_e1"])
def test_plant_hello_is_byte_identical(vector_id: str) -> None:
    fields, expected = _vector(vector_id)
    robot = fields["robot"]
    identity = PlantIdentity(
        robot=robot, model_version=(fields["model_version_major"], fields["model_version_minor"]),
        joint_names=JOINTS[robot], dt_ns=fields["dt_ns"],
        engine_friction=bool(fields["capabilities"] & pp.CAP_ENGINE_FRICTION),
        control_json_sha256=bytes.fromhex(fields["control_json_sha256"]), plant_kind=fields["plant_kind"])
    assert identity.hello(fields["plant_instance_id"], fields["epoch"]) == expected


@pytest.mark.parametrize("vector_id", ["rt_state_torque_m_k0", "rt_state_torque_m_k1_bound", "rt_state_torque_a_k0",
                                       "rt_state_legacy_m"])
def test_torque_state_encoder_is_byte_identical(vector_id: str) -> None:
    fields, expected = _vector(vector_id)
    encoder = TorqueStatePacketEncoder(fields["N"])
    packet = encoder.encode(float(fields["t"]), np.array(fields["R"], dtype=np.uint8), _f64(fields["P"]),
                            _f64(fields["V"]), _f64(fields["C"]), _f64(fields["T"]))
    assert bytes(packet) == expected


def test_restatus_changes_only_the_status_bytes_and_the_crc() -> None:
    fields, _ = _vector("rt_state_torque_m_k0")
    _, bound = _vector("rt_state_torque_m_k1_bound")
    encoder = TorqueStatePacketEncoder(26)
    before = bytes(encoder.encode(float(fields["t"]), np.array(fields["R"], dtype=np.uint8), _f64(fields["P"]),
                                  _f64(fields["V"]), _f64(fields["C"]), _f64(fields["T"])))
    status = np.full(26, 0x81, dtype=np.uint8)
    status[JOINTS["M"].index("right_arm_5")] = 0x83
    after = bytes(encoder.restatus(status))
    changed = [i for i, (a, b) in enumerate(zip(before, after)) if a != b]
    assert changed == [13 + JOINTS["M"].index("right_arm_5"), len(before) - 3]
    assert after[13:13 + 26] == bound[13:13 + 26]


@pytest.mark.parametrize("vector_id", ["rt_command_torque_m_k0", "rt_command_torque_m_k300", "rt_command_legacy_m"])
def test_torque_command_parser_reads_every_field_raw_and_bit_exact(vector_id: str) -> None:
    fields, datagram = _vector(vector_id)
    buffer = bytearray(65535)
    buffer[:len(datagram)] = datagram
    parser = TorqueCommandParser(fields["N"], buffer)
    assert parser.parse(len(datagram))
    assert parser.mode.tolist() == fields["Mode"]
    assert parser.feedback_gain.tolist() == fields["FBG"]
    assert parser.finished == fields["Finished"]
    for name, values in (("target", fields["Target"]), ("feedforward_torque", fields["FF"])):
        assert getattr(parser, name).tobytes() == _f64(values).tobytes()  # bit for bit, -0.0 included


def test_torque_command_parser_rejects_what_validate_rejects() -> None:
    _, datagram = _vector("rt_command_torque_m_k0")
    bad_crc = bytearray(datagram)
    bad_crc[-3] ^= 1
    bad_end = bytearray(datagram)
    bad_end[-1] = 0
    cases = [datagram[:7], b"\x00" + datagram[1:], datagram[:-1], datagram + b"\x00", bytes(bad_crc), bytes(bad_end),
             _vector("rt_state_torque_m_k0")[1]]
    buffer = bytearray(65535)
    parser = TorqueCommandParser(26, buffer)
    assert parser.parse(0) is False and parser.last_check is PacketCheck.SHORT
    for case in cases:
        buffer[:len(case)] = case
        assert parser.parse(len(case)) is False
        assert parser.last_check is validate(case, PacketKind.COMMAND, 26) is not PacketCheck.OK


def test_a_rejected_datagram_leaves_the_last_command_untouched() -> None:
    _, good = _vector("rt_command_torque_m_k300")
    buffer = bytearray(65535)
    buffer[:len(good)] = good
    parser = TorqueCommandParser(26, buffer)
    assert parser.parse(len(good))
    before = parser.feedforward_torque.copy()
    buffer[:len(good)] = bytes(len(good))
    assert not parser.parse(len(good))
    assert np.array_equal(parser.feedforward_torque, before) and parser.finished == 44


def test_parse_creates_no_arrays_per_packet() -> None:
    """P3.01: parse in place, no allocation per packet. Only the CRC reduction's scalar is created and freed."""
    _, good = _vector("rt_command_torque_m_k0")
    buffer = bytearray(65535)
    buffer[:len(good)] = good
    parser = TorqueCommandParser(26, buffer)
    for _ in range(100):  # warm caches
        parser.parse(len(good))
    tracemalloc.start()
    try:
        # Warm up again while tracing: Python 3.10 allocates two frame objects per function once, some 500-1000
        # calls after tracing starts, and keeps them; they belong to no packet, so they must land before the
        # snapshot (measured: none in the 20000 calls after that). A per-packet allocation still shows 2000-fold.
        for _ in range(2000):
            parser.parse(len(good))
        before = tracemalloc.take_snapshot()
        for _ in range(2000):
            assert parser.parse(len(good))
        _, peak = tracemalloc.get_traced_memory()
        after = tracemalloc.take_snapshot()
    finally:
        tracemalloc.stop()
    retained = sum(stat.size_diff for stat in after.compare_to(before, "filename") if "rt_protocol" in str(stat))
    assert retained <= 0
    assert peak < 16_384  # 2000 parses of 555 bytes would need > 1 MB if each copied its datagram or arrays


def test_hello_digest_rule_matches_the_spec_table() -> None:
    assert joint_names_sha256(["a", "b"]) == __import__("hashlib").sha256(b"a\nb").digest()
    # 5.2: dt_ns is u32 at offset 22 of the datagram, the robot field at 33.
    hello = PlantIdentity("M", (1, 3), JOINTS["M"]).hello(1, 1)
    assert struct.unpack_from("<I", hello, 22)[0] == 2_000_000 and hello[33:37] == b"M\0\0\0"
