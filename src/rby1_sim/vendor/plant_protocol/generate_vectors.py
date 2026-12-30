#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Regenerate plant_protocol_v1_vectors.json (draft hex vectors of PLANT_PROTOCOL.md).

This is a minimal draft encoder, not the reference codec: P2.14 writes the C++ codec and
the Python reference and must reproduce these bytes. Run validate_vectors.py afterwards.
Output is deterministic: no random ids, no timestamps.

It shares no code with validate_vectors.py on purpose: the struct formats below are written
from the spec tables, the CRC is computed bit by bit instead of by table, and each vector's
``fields`` are the values this script put in, not a decode of the bytes. A layout, CRC or
semantic slip in either script therefore shows up as a validator failure.
"""
from __future__ import annotations

import hashlib
import json
import struct
import sys
from pathlib import Path
from typing import Any

# rby1-sdk model.h kRobotJointNames (A: :31-35, M: :94-98, UB: :124-127).
JOINT_NAMES = {
    "A": ["right_wheel", "left_wheel", "torso_0", "torso_1", "torso_2", "torso_3", "torso_4", "torso_5",
          "right_arm_0", "right_arm_1", "right_arm_2", "right_arm_3", "right_arm_4", "right_arm_5", "right_arm_6",
          "left_arm_0", "left_arm_1", "left_arm_2", "left_arm_3", "left_arm_4", "left_arm_5", "left_arm_6",
          "head_0", "head_1"],
    "M": ["wheel_fr", "wheel_fl", "wheel_rr", "wheel_rl", "torso_0", "torso_1", "torso_2", "torso_3", "torso_4",
          "torso_5", "right_arm_0", "right_arm_1", "right_arm_2", "right_arm_3", "right_arm_4", "right_arm_5",
          "right_arm_6", "left_arm_0", "left_arm_1", "left_arm_2", "left_arm_3", "left_arm_4", "left_arm_5",
          "left_arm_6", "head_0", "head_1"],
    "UB": ["torso_hp", "torso_5", "right_arm_0", "right_arm_1", "right_arm_2", "right_arm_3", "right_arm_4",
           "right_arm_5", "right_arm_6", "left_arm_0", "left_arm_1", "left_arm_2", "left_arm_3", "left_arm_4",
           "left_arm_5", "left_arm_6", "head_0", "head_1"],
}

MAGIC = b"RBYS"
PROTO_MAJOR, PROTO_MINOR = 1, 0
MSG_HELLO, MSG_ACK, MSG_REJECT, MSG_PAUSE, MSG_RESUME = 0x01, 0x02, 0x03, 0x04, 0x05
MSG_NAMES = {MSG_HELLO: "HELLO", MSG_ACK: "ACK", MSG_REJECT: "REJECT", MSG_PAUSE: "PAUSE", MSG_RESUME: "RESUME"}
CAP_TORQUE_PLANT = 1 << 0
CAP_ENGINE_FRICTION = 1 << 1
R_READY, R_BOUND, R_NONFINITE, R_TORQUE_MARK = 1 << 0, 1 << 1, 1 << 2, 1 << 7
REASONS = {"MODEL": 1, "VERSION": 2, "DOF": 3, "JOINTS": 4, "DT": 5, "PROTO": 6}
DT_NS = 2_000_000
CORE_VERSION = "0.13.0"
PLANT_ID_M = 0x0123456789ABCDEF
PLANT_ID_A = 0x1122334455667788
CORE_ID = 0xFEDCBA9876543210
# Arbitrary 32-byte value standing in for a control JSON digest; no real file has this content.
EXAMPLE_CONTROL_SHA = hashlib.sha256(b"rby1.sim.control example m_1.3").hexdigest()
ZERO_SHA = "00" * 32


def joint_sha(model: str) -> str:
    return hashlib.sha256("\n".join(JOINT_NAMES[model]).encode("ascii")).hexdigest()


def crc8(data: bytes) -> int:
    """CRC-8/NRSC-5 computed bit by bit (the validator uses a table), check value 0xF7."""
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x31) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def _ascii(text: str, size: int) -> bytes:
    raw = text.encode("ascii")
    assert len(raw) <= size
    return raw.ljust(size, b"\x00")


# Body encoders, one struct format per spec table (sections 5.2-5.5). Each returns the body bytes and the
# fields a decoder must report (reserved fields are not reported).
def hello_body(f: dict[str, Any]) -> bytes:
    return struct.pack("<QIIIBBB4sB32s32s16s", f["plant_instance_id"], f["epoch"], f["dt_ns"], f["capabilities"],
                       f["dof"], f["model_version_major"], f["model_version_minor"], _ascii(f["robot"], 4),
                       f.get("reserved0", 0), bytes.fromhex(f["joint_names_sha256"]),
                       bytes.fromhex(f["control_json_sha256"]), _ascii(f["plant_kind"], 16))


def ack_body(f: dict[str, Any]) -> bytes:
    return struct.pack("<QIQBBBBB3x32s16s", f["plant_instance_id"], f["epoch"], f["core_instance_id"], f["mode"],
                       f["servo_model"], f["friction_model"], f["observation_current"], f["protection_enabled"],
                       bytes.fromhex(f["control_json_sha256"]), _ascii(f["core_version"], 16))


def reject_body(f: dict[str, Any]) -> bytes:
    return struct.pack("<QIBBBBBB4s2xI32s16s64s", f["plant_instance_id"], f["epoch"], f["reason"],
                       f["core_proto_major"], f["core_proto_minor"], f["expected_dof"],
                       f["expected_model_version_major"], f["expected_model_version_minor"],
                       _ascii(f["expected_robot"], 4), f["expected_dt_ns"],
                       bytes.fromhex(f["expected_joint_names_sha256"]), _ascii(f["core_version"], 16),
                       _ascii(f["detail"], 64))


def pause_body(f: dict[str, Any]) -> bytes:
    return struct.pack("<QII", f["plant_instance_id"], f["epoch"], f["seq"])


BODY_ENCODERS = {MSG_HELLO: hello_body, MSG_ACK: ack_body, MSG_REJECT: reject_body, MSG_PAUSE: pause_body,
                 MSG_RESUME: pause_body}


def frame(msg_type: int, body: bytes, *, major: int = PROTO_MAJOR, minor: int = PROTO_MINOR,
          body_len: int | None = None) -> bytes:
    """Header + body + CRC. `body_len` overrides the header field for framing-error vectors."""
    head = MAGIC + struct.pack("<BBBBH", major, minor, msg_type, 0, len(body) if body_len is None else body_len)
    data = head + body
    return data + bytes((crc8(data),))


def control(msg_type: int, fields: dict[str, Any], *, major: int = PROTO_MAJOR,
            minor: int = PROTO_MINOR) -> tuple[bytes, dict[str, Any]]:
    """Encode a control datagram and return it with the fields a decoder must report for it."""
    body = BODY_ENCODERS[msg_type](fields)
    header = {"proto_major": major, "proto_minor": minor, "msg_type": MSG_NAMES[msg_type], "flags": 0,
              "body_len": len(body)}
    if (major, minor) != (PROTO_MAJOR, PROTO_MINOR):
        # Only the frozen prefix is readable in another protocol version (section 5.1).
        expected = {**header, "plant_instance_id": fields["plant_instance_id"], "epoch": fields["epoch"]}
    else:
        expected = {**header, **{k: v for k, v in fields.items() if not k.startswith("reserved")}}
    return frame(msg_type, body, major=major, minor=minor), expected


def rt_state(t: float, ready: list[int], p: list[float], v: list[float], c: list[float],
             tq: list[float]) -> tuple[bytes, dict[str, Any]]:
    n = len(p)
    length = 1 + 8 + n + 32 * n + 1 + 2
    data = struct.pack("<BBHBd", 0x24, 0x24, length, n, t) + bytes(ready)
    data += struct.pack(f"<{n}d", *p) + struct.pack(f"<{n}d", *v)
    data += struct.pack(f"<{n}d", *c) + struct.pack(f"<{n}d", *tq)
    packet = data + bytes((crc8(data), 0x25, 0x25))
    return packet, {"N": n, "t": t, "R": list(ready), "P": list(p), "V": list(v), "C": list(c), "T": list(tq)}


def rt_command(mode: list[int], target: list[float], fbg: list[int], ff: list[float],
               finished: int) -> tuple[bytes, dict[str, Any]]:
    n = len(mode)
    length = 1 + n + 20 * n + 1 + 1 + 2
    data = struct.pack("<BBHB", 0x24, 0x24, length, n) + bytes(mode)
    data += struct.pack(f"<{n}d", *target) + struct.pack(f"<{n}I", *fbg) + struct.pack(f"<{n}d", *ff)
    data += bytes((finished,))
    packet = data + bytes((crc8(data), 0x25, 0x25))
    return packet, {"N": n, "Mode": list(mode), "Target": list(target), "FBG": list(fbg), "FF": list(ff),
                    "Finished": finished}


def hello(plant_id: int, epoch: int, robot: str, version: tuple[int, int], *, dof: int | None = None,
          joints: str | None = None, dt_ns: int = DT_NS, caps: int = CAP_TORQUE_PLANT | CAP_ENGINE_FRICTION,
          control_sha: str = ZERO_SHA, kind: str = "isaac", reserved0: int = 0) -> dict[str, Any]:
    return {
        "plant_instance_id": plant_id, "epoch": epoch, "dt_ns": dt_ns, "capabilities": caps,
        "dof": len(JOINT_NAMES[robot]) if dof is None else dof,
        "model_version_major": version[0], "model_version_minor": version[1], "robot": robot,
        "reserved0": reserved0, "joint_names_sha256": joint_sha(robot) if joints is None else joints,
        "control_json_sha256": control_sha, "plant_kind": kind,
    }


# Core configurations the scenarios run against; the validator re-derives every reply from these.
CORE_M13 = {"robot": "M", "model_version": [1, 3], "dof": 26, "dt_ns": DT_NS, "joint_list": "M",
            "proto": [PROTO_MAJOR, PROTO_MINOR], "core_version": CORE_VERSION, "plant_protocol": "auto",
            "friction_model": "engine", "servo_model": "v1", "observation_current": "firmware",
            "protection_enabled": True, "mode": "undecided", "link": None}
CORE_A12 = {**CORE_M13, "robot": "A", "model_version": [1, 2], "dof": 24, "joint_list": "A",
            "friction_model": "none"}
SERVO_MODELS = ("v1", "firmware")
FRICTION_MODELS = ("engine", "torque", "none")
OBSERVATION_CURRENTS = ("firmware", "ideal")


def ack(core: dict[str, Any], plant_id: int, epoch: int) -> dict[str, Any]:
    return {
        "plant_instance_id": plant_id, "epoch": epoch, "core_instance_id": CORE_ID, "mode": 1,
        "servo_model": SERVO_MODELS.index(core["servo_model"]),
        "friction_model": FRICTION_MODELS.index(core["friction_model"]),
        "observation_current": OBSERVATION_CURRENTS.index(core["observation_current"]),
        "protection_enabled": int(core["protection_enabled"]),
        "control_json_sha256": EXAMPLE_CONTROL_SHA, "core_version": core["core_version"],
    }


# Canonical REJECT detail text per cause (PLANT_PROTOCOL.md section 5.4).
DETAILS = {
    "MODEL": "robot model mismatch",
    "VERSION": "model version mismatch",
    "DOF": "dof mismatch",
    "JOINTS": "joint name list mismatch",
    "DT": "timestep mismatch",
    "PROTO_MAJOR": "protocol major version mismatch",
    "PROTO_MINOR": "protocol minor version newer than core",
    "PROTO_RESERVED": "reserved field not zero",
    "PROTO_CAPS_UNKNOWN": "unknown capability bit",
    "PROTO_NO_TORQUE": "torque plant capability missing",
    "PROTO_NO_FRICTION": "engine friction capability missing",
    "PROTO_LEGACY": "core runs legacy plant protocol",
}


def reject(core: dict[str, Any], plant_id: int, epoch: int, cause: str) -> dict[str, Any]:
    return {
        "plant_instance_id": plant_id, "epoch": epoch, "reason": REASONS[cause.split("_")[0]],
        "core_proto_major": core["proto"][0], "core_proto_minor": core["proto"][1],
        "expected_dof": core["dof"], "expected_model_version_major": core["model_version"][0],
        "expected_model_version_minor": core["model_version"][1], "expected_robot": core["robot"],
        "expected_dt_ns": core["dt_ns"], "expected_joint_names_sha256": joint_sha(core["joint_list"]),
        "core_version": core["core_version"], "detail": DETAILS[cause],
    }


def build() -> dict[str, Any]:
    vectors: list[dict[str, Any]] = []

    def add(vid: str, kind: str, encoded: bytes | tuple[bytes, dict[str, Any]], expect: str, direction: str,
            notes: str) -> None:
        data, fields = encoded if isinstance(encoded, tuple) else (encoded, {})
        if expect != "valid":
            fields = {}
        assert fields or expect != "valid", vid
        vectors.append({"id": vid, "kind": kind, "direction": direction, "expect": expect,
                        "length": len(data), "hex": data.hex(), "fields": fields, "notes": notes})

    p2c, c2p = "plant->core (state socket)", "core->plant (command socket)"

    # --- HELLO, valid ---------------------------------------------------------------------------------------
    m13_fields = hello(PLANT_ID_M, 1, "M", (1, 3), control_sha=EXAMPLE_CONTROL_SHA)
    m13, _ = m13_encoded = control(MSG_HELLO, m13_fields)
    add("hello_m13_e1", "control", m13_encoded, "valid", p2c, "Model M v1.3 Isaac plant, first link (epoch 1).")
    add("hello_m13_e2", "control", control(MSG_HELLO, hello(PLANT_ID_M, 2, "M", (1, 3),
                                                            control_sha=EXAMPLE_CONTROL_SHA)),
        "valid", p2c, "Same plant after a world reset (epoch 2). Core runs the Reset hook once.")
    add("hello_a12_e1", "control", control(MSG_HELLO, hello(PLANT_ID_A, 1, "A", (1, 2), caps=CAP_TORQUE_PLANT,
                                                            kind="mujoco")),
        "valid", p2c, "Model A v1.2 plant without engine friction, control JSON digest not given (all zero).")

    # --- HELLO, valid framing but refused by a Model M v1.3 Core ---------------------------------------------
    add("hello_m12_e1", "control", control(MSG_HELLO, hello(PLANT_ID_M, 1, "M", (1, 2))),
        "valid", p2c, "Model version 1.2 against an M v1.3 Core: REJECT(VERSION).")
    add("hello_m13_dof24", "control", control(MSG_HELLO, hello(PLANT_ID_M, 1, "M", (1, 3), dof=24)),
        "valid", p2c, "Claims M but 24 DoF: REJECT(DOF).")
    add("hello_m13_joints_a", "control", control(MSG_HELLO, hello(PLANT_ID_M, 1, "M", (1, 3), joints=joint_sha("A"))),
        "valid", p2c, "Joint name digest of the Model A list: REJECT(JOINTS).")
    add("hello_m13_dt1ms", "control", control(MSG_HELLO, hello(PLANT_ID_M, 1, "M", (1, 3), dt_ns=1_000_000)),
        "valid", p2c, "1 ms timestep: REJECT(DT).")
    add("hello_m13_no_torque_cap", "control",
        control(MSG_HELLO, hello(PLANT_ID_M, 1, "M", (1, 3), caps=CAP_ENGINE_FRICTION)),
        "valid", p2c, "TORQUE_PLANT capability bit clear: REJECT(PROTO).")
    add("hello_m13_no_friction_cap", "control",
        control(MSG_HELLO, hello(PLANT_ID_M, 1, "M", (1, 3), caps=CAP_TORQUE_PLANT)),
        "valid", p2c, "No ENGINE_FRICTION capability while Core friction.model = engine: REJECT(PROTO).")
    add("hello_m13_unknown_cap", "control",
        control(MSG_HELLO, hello(PLANT_ID_M, 1, "M", (1, 3), caps=CAP_TORQUE_PLANT | CAP_ENGINE_FRICTION | 1 << 5)),
        "valid", p2c, "Capability bit 5 is not defined in 1.0: REJECT(PROTO).")

    # Version and reserved-field cases: only the frozen prefix decodes.
    add("hello_major2", "control", control(MSG_HELLO, hello(PLANT_ID_M, 1, "M", (1, 3)), major=2), "valid", p2c,
        "Protocol 2.0 HELLO. Only the frozen prefix (instance id, epoch) is read: REJECT(PROTO).")
    add("hello_minor1", "control", control(MSG_HELLO, hello(PLANT_ID_M, 1, "M", (1, 3)), minor=1), "valid", p2c,
        "Protocol 1.1 HELLO against a 1.0 Core: REJECT(PROTO) naming 1.0. A 1.1 plant may retry with 1.0.")
    add("hello_reserved_nonzero", "control",
        control(MSG_HELLO, hello(PLANT_ID_M, 1, "M", (1, 3), reserved0=1)),
        "reserved_not_zero", p2c, "reserved0 = 1: REJECT(PROTO).")
    m13_body = m13[10:-1]
    add("hello_body_len_100", "control", frame(MSG_HELLO, m13_body[:100]), "body_len_mismatch", p2c,
        "Consistent framing, valid CRC, body_len 100 instead of 108 (identity prefix readable): "
        "REJECT(PROTO, reserved field not zero).")

    # Framing errors: dropped without any reply.
    bad_crc = bytearray(m13)
    bad_crc[-1] ^= 0xFF
    add("hello_bad_crc", "control", bytes(bad_crc), "bad_crc", p2c, "CRC byte inverted: dropped silently.")
    add("hello_truncated", "control", m13[:-2], "bad_length", p2c,
        "Last two bytes missing (body_len no longer matches): dropped silently.")
    add("hello_body_len_8", "control", frame(MSG_HELLO, m13_body[:8]), "bad_length", p2c,
        "Consistent framing, valid CRC, but body_len 8 < 12: the identity prefix cannot be read, dropped silently.")

    # --- ACK ---------------------------------------------------------------------------------------------
    add("ack_m13_e1", "control", control(MSG_ACK, ack(CORE_M13, PLANT_ID_M, 1)), "valid", c2p,
        "Answer to hello_m13_e1: torque mode, servo v1, friction engine, observation firmware, protection on.")
    add("ack_m13_e2", "control", control(MSG_ACK, ack(CORE_M13, PLANT_ID_M, 2)), "valid", c2p,
        "Answer to hello_m13_e2.")
    ack_a = ack(CORE_A12, PLANT_ID_A, 1)
    ack_a["control_json_sha256"] = hashlib.sha256(b"rby1.sim.control example a_1.2").hexdigest()
    add("ack_a12_e1", "control", control(MSG_ACK, ack_a), "valid", c2p,
        "Answer to hello_a12_e1 from an A v1.2 Core configured with friction.model = none.")

    # --- REJECT ------------------------------------------------------------------------------------------
    for vid, plant_id, cause, note in (
        ("reject_model", PLANT_ID_A, "MODEL", "Answer of an M v1.3 Core to hello_a12_e1."),
        ("reject_version", PLANT_ID_M, "VERSION", "Answer to hello_m12_e1."),
        ("reject_dof", PLANT_ID_M, "DOF", "Answer to hello_m13_dof24."),
        ("reject_joints", PLANT_ID_M, "JOINTS", "Answer to hello_m13_joints_a."),
        ("reject_dt", PLANT_ID_M, "DT", "Answer to hello_m13_dt1ms."),
        ("reject_proto_major", PLANT_ID_M, "PROTO_MAJOR", "Answer to hello_major2."),
        ("reject_proto_minor", PLANT_ID_M, "PROTO_MINOR", "Answer to hello_minor1."),
        ("reject_proto_reserved", PLANT_ID_M, "PROTO_RESERVED",
         "Answer to hello_reserved_nonzero and to hello_body_len_100."),
        ("reject_proto_caps_unknown", PLANT_ID_M, "PROTO_CAPS_UNKNOWN", "Answer to hello_m13_unknown_cap."),
        ("reject_proto_no_torque", PLANT_ID_M, "PROTO_NO_TORQUE", "Answer to hello_m13_no_torque_cap."),
        ("reject_proto_no_friction", PLANT_ID_M, "PROTO_NO_FRICTION", "Answer to hello_m13_no_friction_cap."),
        ("reject_proto_legacy", PLANT_ID_M, "PROTO_LEGACY",
         "Answer to hello_m13_e1 from a Core started with --plant-protocol legacy (or latched legacy by auto)."),
    ):
        add(vid, "control", control(MSG_REJECT, reject(CORE_M13, plant_id, 1, cause)), "valid", c2p, note)

    # --- PAUSE / RESUME ----------------------------------------------------------------------------------
    add("pause_m13_e1", "control", control(MSG_PAUSE, {"plant_instance_id": PLANT_ID_M, "epoch": 1, "seq": 1}),
        "valid", p2c, "GUI pause. Resent with the same seq about every 1 s while paused.")
    add("resume_m13_e1", "control", control(MSG_RESUME, {"plant_instance_id": PLANT_ID_M, "epoch": 1, "seq": 2}),
        "valid", p2c, "GUI resume.")

    # --- RT packets (SDK layout, byte-identical framing) -------------------------------------------------
    n_m, n_a = len(JOINT_NAMES["M"]), len(JOINT_NAMES["A"])
    q_m = [i * 0.125 - 1.0 for i in range(n_m)]
    ff_m = [(i - 13) * 0.25 for i in range(n_m)]
    torque_ready = [R_TORQUE_MARK | R_READY] * n_m
    add("rt_state_torque_m_k0", "rt_state",
        rt_state(0.25, torque_ready, q_m, [0.0] * n_m, [0.0] * n_m, [0.0] * n_m), "valid", p2c,
        "Torque mode state0 after ACK: R = 0x81, current 0, torque echo 0 (nothing applied yet).")
    add("rt_command_torque_m_k0", "rt_command",
        rt_command([0] * n_m, [0.0] * n_m, [0] * n_m, ff_m, 0), "valid", c2p,
        "Torque mode command answering state k = 0: mode 0, target 0, fbg 0, ff = tau_drive + tau_fric, tick_echo 0.")
    faulted = list(torque_ready)
    right_arm_5 = JOINT_NAMES["M"].index("right_arm_5")
    faulted[right_arm_5] |= R_BOUND
    add("rt_state_torque_m_k1_bound", "rt_state",
        rt_state(0.25 + 0.002, faulted, q_m, [0.0] * n_m, [0.0] * n_m, ff_m), "valid", p2c,
        "State k = 1 resent after command k = 1 broke the safety bound of right_arm_5: R = 0x83 there, t unchanged, "
        "torque echo still that of command 0. The plant does not step and resends these bytes until a new epoch.")
    add("rt_command_torque_m_k300", "rt_command",
        rt_command([0] * n_m, [0.0] * n_m, [0] * n_m, ff_m, 300 % 256), "valid", c2p,
        "tick_echo wraps modulo 256: state k = 300 is answered with tick_echo 44.")
    add("rt_state_legacy_m", "rt_state",
        rt_state(0.25, [1] * n_m, q_m, [0.0] * n_m, [0.0] * n_m, ff_m), "valid", p2c,
        "Legacy state as the 4bb8828 plant sends it: R = 1, current 0, torque = applied drive torque.")
    legacy_mode = [1] * 4 + [0] * (n_m - 4)
    legacy_target = [0.0] * 4 + q_m[4:]
    add("rt_command_legacy_m", "rt_command",
        rt_command(legacy_mode, legacy_target, [10] * n_m, [0.0] * n_m, 0), "valid", c2p,
        "Legacy inactive hold as b76a5ce builds it: wheels velocity mode 1, others position, fbg 10, ff 0.")
    q_a = [i * 0.125 - 1.0 for i in range(n_a)]
    add("rt_state_torque_a_k0", "rt_state",
        rt_state(0.0, [R_TORQUE_MARK | R_READY] * n_a, q_a, [0.0] * n_a, [0.0] * n_a, [0.0] * n_a), "valid", p2c,
        "Model A torque mode state 0 at t = 0.0. Valid as the first state of a link: there is no last t yet, "
        "so it is always a new sample (section 10.3).")

    link_m1 = {"plant_instance_id": PLANT_ID_M, "epoch": 1}

    def scenario(sid: str, core: dict[str, Any], label: str, state: str, inp: str, reply: str | None, action: str,
                 **overrides: Any) -> dict[str, Any]:
        return {"id": sid, "core": label, "core_config": {**core, **overrides}, "core_state": state,
                "input": inp, "reply": reply, "action": action}

    m13_auto = "M v1.3, auto, friction engine"
    rejects = (
        ("S05", "hello_a12_e1", "reject_model"), ("S06", "hello_m12_e1", "reject_version"),
        ("S07", "hello_m13_dof24", "reject_dof"), ("S08", "hello_m13_joints_a", "reject_joints"),
        ("S09", "hello_m13_dt1ms", "reject_dt"), ("S10", "hello_major2", "reject_proto_major"),
        ("S11", "hello_minor1", "reject_proto_minor"), ("S12", "hello_reserved_nonzero", "reject_proto_reserved"),
        ("S13", "hello_m13_unknown_cap", "reject_proto_caps_unknown"),
        ("S14", "hello_m13_no_torque_cap", "reject_proto_no_torque"),
        ("S15", "hello_m13_no_friction_cap", "reject_proto_no_friction"),
    )
    scenarios = [
        scenario("S01", CORE_M13, m13_auto, "undecided", "hello_m13_e1", "ack_m13_e1",
                 "latch torque, link (PLANT_ID_M, 1), run the Reset hook once"),
        scenario("S02", CORE_M13, m13_auto, "linked (PLANT_ID_M, 1)", "hello_m13_e1", "ack_m13_e1",
                 "duplicate HELLO: resend ACK, no reset", mode="torque", link=link_m1),
        scenario("S03", CORE_M13, m13_auto, "linked (PLANT_ID_M, 1)", "hello_m13_e2", "ack_m13_e2",
                 "new epoch: Reset hook once, k = 0, no last t", mode="torque", link=link_m1),
        scenario("S04", CORE_A12, "A v1.2, auto, friction none", "undecided", "hello_a12_e1", "ack_a12_e1",
                 "latch torque, link (PLANT_ID_A, 1), run the Reset hook once"),
        *(scenario(sid, CORE_M13, m13_auto, "undecided", inp, rep,
                   "REJECT, then exit 4 after the linger time" + (" unless the plant retries at 1.0 within it"
                                                                  if sid == "S11" else ""))
          for sid, inp, rep in rejects),
        scenario("S16", CORE_M13, "M v1.3, legacy", "legacy", "hello_m13_e1", "reject_proto_legacy",
                 "REJECT; Core keeps serving its legacy plant (no exit)", plant_protocol="legacy", mode="legacy"),
        scenario("S17", CORE_M13, "M v1.3, auto", "undecided", "hello_bad_crc", None, "drop silently"),
        scenario("S18", CORE_M13, "M v1.3, auto", "undecided", "hello_truncated", None, "drop silently"),
        scenario("S19", CORE_M13, "M v1.3, auto", "undecided", "rt_state_legacy_m", None,
                 "latch legacy, warn once, tick as b76a5ce (reply is a legacy RT command)"),
        scenario("S20", CORE_M13, "M v1.3, auto", "undecided", "rt_state_torque_m_k0", None,
                 "torque-marked state without a link: drop, do not decide, wait for HELLO"),
        scenario("S21", CORE_M13, "M v1.3, torque", "unlinked", "rt_state_legacy_m", None,
                 "drop, warn at 1 Hz; exit 4 after 10 s of legacy-marked state and no HELLO",
                 plant_protocol="torque"),
        scenario("S22", CORE_M13, "M v1.3, auto", "linked (PLANT_ID_M, 1), no state answered yet",
                 "rt_state_torque_m_k0", None,
                 "first state of the link (no last t): tick; reply is an RT command with tick_echo 0 "
                 "(layout as rt_command_torque_m_k0); then k = 1", mode="torque", link=link_m1),
        scenario("S23", CORE_M13, "M v1.3, auto", "linked (PLANT_ID_M, 1), state 0 answered",
                 "rt_state_torque_m_k0", "rt_command_torque_m_k0",
                 "same t: duplicate, resend the cached command bytes, no tick", mode="torque", link=link_m1),
        scenario("S24", CORE_M13, "M v1.3, auto", "linked (PLANT_ID_M, 1)", "rt_state_torque_m_k1_bound", None,
                 "plant fault bit on right_arm_5: Core MajorFault, log joint name; tick rules unchanged",
                 mode="torque", link=link_m1),
        scenario("S25", CORE_M13, "M v1.3, auto", "linked (PLANT_ID_M, 1)", "pause_m13_e1", None,
                 "suspend the plant-lost timer", mode="torque", link=link_m1),
        scenario("S26", CORE_M13, "M v1.3, auto", "linked (PLANT_ID_M, 1), paused", "resume_m13_e1", None,
                 "restart the plant-lost timer from zero", mode="torque", link=link_m1),
        scenario("S27", CORE_M13, m13_auto, "undecided", "hello_body_len_100", "reject_proto_reserved",
                 "wrong body_len with consistent framing: REJECT, then exit 4 after the linger time"),
        scenario("S28", CORE_M13, m13_auto, "undecided", "hello_body_len_8", None,
                 "body_len < 12, identity unreadable: drop silently"),
        scenario("S29", CORE_M13, m13_auto, "linked (PLANT_ID_M, 1)", "hello_a12_e1", "reject_model",
                 "REJECT a second plant's bad HELLO; the link stays (no exit)", mode="torque", link=link_m1),
    ]

    return {
        "schema": "rby1.sim.plant_protocol.vectors",
        "schema_version": "1.0",
        "protocol": {"name": "rby1.sim.plant_protocol", "version": f"{PROTO_MAJOR}.{PROTO_MINOR}"},
        "status": "approved v1 (2026-12-19, owner approval in place of sign-offs, DEC-66)",
        "byte_order": "little",
        "crc": {"name": "CRC-8/NRSC-5", "poly": "0x31", "init": "0xFF", "refin": False, "refout": False,
                "xorout": "0x00", "check": f"0x{crc8(b'123456789'):02X}"},
        "joint_lists": {m: {"dof": len(n), "names": n, "sha256": joint_sha(m)} for m, n in JOINT_NAMES.items()},
        "vectors": vectors,
        "scenarios": scenarios,
    }


def main() -> int:
    out = Path(__file__).with_name("plant_protocol_v1_vectors.json")
    out.write_text(json.dumps(build(), indent=1) + "\n", encoding="utf-8")
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
