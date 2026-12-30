#!/usr/bin/env python3
"""Reference codec for RB-Y1 plant protocol v1.0 (PLANT_PROTOCOL.md in this directory).

Standard library only, so a plant, a mock Core or a test can import it without installing anything. It mirrors
the Core C++ codec byte for byte: both reproduce every vector of plant_protocol_v1_vectors.json.

What it covers:

* RBYS control datagrams: HELLO, ACK, REJECT, PAUSE, RESUME (sections 4 and 5), with the strict v1.0 decode
  order and the HELLO check order and canonical REJECT texts of section 5.4.
* RT state and command packets (section 6) with the R, Mode and Finished bytes kept raw (section 6.4: the
  rby1-sdk API maps them to bool and cannot carry torque-mode values).

What it leaves to the caller: sockets, timers, the mode latch and the link and epoch rules (sections 8-10).

Text fields (section 2) are ``str`` when they follow the text rule (printable ASCII, then only NUL). Decode keeps
a field that breaks the rule as its raw ``bytes`` instead, as the C++ codec keeps every text field as raw bytes.
So a decode followed by an encode is byte-identical, and the HELLO robot check compares the same bytes in both
codecs. ``encode`` checks a ``str`` field and writes a ``bytes`` field unchanged.

Usage::

    from plant_protocol import Hello, encode, decode_control, ControlDecodeStatus

    datagram = encode(Hello(plant_instance_id=..., epoch=1, dt_ns=2_000_000, ...))
    result = decode_control(datagram)
    assert result.status is ControlDecodeStatus.OK and result.message.epoch == 1
"""
from __future__ import annotations

import enum
import struct
from dataclasses import dataclass
from typing import Optional, Sequence, Union

__all__ = [
    "PROTO_MAJOR", "PROTO_MINOR", "MAX_DATAGRAM_SIZE",
    "CAP_TORQUE_PLANT", "CAP_ENGINE_FRICTION", "KNOWN_CAPABILITIES",
    "STATUS_READY", "STATUS_BOUND", "STATUS_NONFINITE", "STATUS_RESERVED", "STATUS_TORQUE_MARK",
    "MessageType", "RejectReason", "LinkMode", "ServoModel", "FrictionModel", "ObservationCurrent",
    "DatagramKind", "ControlDecodeStatus", "ProtocolError", "RtDecodeStatus", "StateMarking",
    "HelloCheck", "HelloAction",
    "Hello", "Ack", "Reject", "Pause", "Resume", "ControlHeader", "ControlDecodeResult",
    "CoreIdentity", "HelloVerdict", "RtState", "RtCommand", "Text",
    "crc8", "classify_datagram", "decode_control", "encode", "is_well_formed_text",
    "reason_of", "canonical_detail", "core_identity_defect", "evaluate_hello", "make_reject",
    "rt_state_size", "rt_command_size", "tick_echo", "classify_state_marking",
    "encode_rt_state", "decode_rt_state", "encode_rt_command", "decode_rt_command",
]

# ---------------------------------------------------------------------------------------------------------------
# Constants (sections 2, 3, 5.1)
# ---------------------------------------------------------------------------------------------------------------

PROTO_MAJOR = 1
PROTO_MINOR = 0

CONTROL_MAGIC = b"RBYS"
RT_HEADER = b"\x24\x24"
RT_FOOTER = b"\x25\x25"

MAX_DATAGRAM_SIZE = 4096
CONTROL_HEADER_SIZE = 10
CONTROL_OVERHEAD = CONTROL_HEADER_SIZE + 1
IDENTITY_PREFIX_SIZE = 12

CAP_TORQUE_PLANT = 1 << 0
CAP_ENGINE_FRICTION = 1 << 1
KNOWN_CAPABILITIES = CAP_TORQUE_PLANT | CAP_ENGINE_FRICTION

STATUS_READY = 1 << 0
STATUS_BOUND = 1 << 1
STATUS_NONFINITE = 1 << 2
STATUS_RESERVED = 0b0111_1000
STATUS_TORQUE_MARK = 1 << 7

_ZERO_SHA256 = bytes(32)


# CRC-8/NRSC-5: poly 0x31, init 0xFF, no reflection, xorout 0 (section 2). Same table as the rby1-sdk kCRC8Table.
def _crc8_table() -> bytes:
    table = bytearray(256)
    for byte in range(256):
        crc = byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x31) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
        table[byte] = crc
    return bytes(table)


_CRC8_TABLE = _crc8_table()


def crc8(data: bytes) -> int:
    crc = 0xFF
    for byte in data:
        crc = _CRC8_TABLE[crc ^ byte]
    return crc


# ---------------------------------------------------------------------------------------------------------------
# Enumerations. Decoders keep raw ints for enum-valued fields, so an unknown value survives a round trip and
# the receiver decides what it means (a plant exits 4 on a friction model it cannot apply, section 5.3).
# ---------------------------------------------------------------------------------------------------------------

class MessageType(enum.IntEnum):
    HELLO = 0x01
    ACK = 0x02
    REJECT = 0x03
    PAUSE = 0x04
    RESUME = 0x05


class RejectReason(enum.IntEnum):
    MODEL = 1
    VERSION = 2
    DOF = 3
    JOINTS = 4
    DT = 5
    PROTO = 6


class LinkMode(enum.IntEnum):
    RESERVED = 0  # legacy mode never sends ACK
    TORQUE = 1


class ServoModel(enum.IntEnum):
    V1 = 0
    FIRMWARE = 1


class FrictionModel(enum.IntEnum):
    ENGINE = 0
    TORQUE = 1
    NONE = 2


class ObservationCurrent(enum.IntEnum):
    FIRMWARE = 0
    IDEAL = 1


class DatagramKind(enum.Enum):
    RT_PACKET = "rt_packet"
    CONTROL = "control"
    UNKNOWN = "unknown"


class ControlDecodeStatus(enum.Enum):
    OK = "ok"
    NOT_CONTROL = "not_control"        # no RBYS magic
    BAD_LENGTH = "bad_length"          # dropped silently
    BAD_CRC = "bad_crc"                # dropped silently
    NO_IDENTITY = "no_identity"        # body_len < 12: dropped silently
    PROTOCOL_ERROR = "protocol_error"  # identity readable, content not v1.0


class ProtocolError(enum.Enum):
    """Checked in this order, which is checks 1-3 of section 5.4."""

    NONE = "none"
    MAJOR_MISMATCH = "major_mismatch"
    MINOR_NEWER = "minor_newer"
    UNKNOWN_MESSAGE_TYPE = "unknown_message_type"
    FLAGS_NOT_ZERO = "flags_not_zero"
    BODY_LEN_MISMATCH = "body_len_mismatch"
    RESERVED_NOT_ZERO = "reserved_not_zero"


class RtDecodeStatus(enum.Enum):
    """Checked in this order (section 6.1)."""

    OK = "ok"
    NOT_RT = "not_rt"
    BAD_LENGTH = "bad_length"
    BAD_FOOTER = "bad_footer"
    BAD_CRC = "bad_crc"
    DOF_MISMATCH = "dof_mismatch"


class StateMarking(enum.Enum):
    TORQUE = "torque"
    LEGACY = "legacy"
    MALFORMED = "malformed"


class HelloCheck(enum.IntEnum):
    """The HELLO checks of section 5.4, numbered as there."""

    NONE = 0
    PROTO_MAJOR = 1
    PROTO_MINOR = 2
    RESERVED = 3
    UNKNOWN_CAPABILITY = 4
    NO_TORQUE_CAPABILITY = 5
    CORE_LEGACY = 6
    ROBOT = 7
    MODEL_VERSION = 8
    DOF = 9
    JOINTS = 10
    DT = 11
    NO_ENGINE_FRICTION = 12


class HelloAction(enum.Enum):
    DROP = "drop"
    ACCEPT = "accept"
    REJECT = "reject"


# ---------------------------------------------------------------------------------------------------------------
# Messages. Field names are those of the spec tables (and of the vector file).
# ---------------------------------------------------------------------------------------------------------------

Text = Union[str, bytes]
"""A text field: ``str`` of printable ASCII, or the raw field ``bytes`` of a decoded field that breaks the rule."""


@dataclass
class Hello:
    """Plant -> Core, state socket (section 5.2)."""

    plant_instance_id: int
    epoch: int
    dt_ns: int
    capabilities: int
    dof: int
    model_version_major: int
    model_version_minor: int
    robot: Text
    joint_names_sha256: bytes
    control_json_sha256: bytes = _ZERO_SHA256  # all zero: the plant loaded no control JSON
    plant_kind: Text = ""


@dataclass
class Ack:
    """Core -> plant, command socket (section 5.3)."""

    plant_instance_id: int
    epoch: int
    core_instance_id: int
    mode: int = LinkMode.TORQUE
    servo_model: int = ServoModel.V1
    friction_model: int = FrictionModel.ENGINE
    observation_current: int = ObservationCurrent.FIRMWARE
    protection_enabled: int = 1
    control_json_sha256: bytes = _ZERO_SHA256
    core_version: Text = ""


@dataclass
class Reject:
    """Core -> plant, command socket (section 5.4)."""

    plant_instance_id: int
    epoch: int
    reason: int
    core_proto_major: int
    core_proto_minor: int
    expected_dof: int
    expected_model_version_major: int
    expected_model_version_minor: int
    expected_robot: Text
    expected_dt_ns: int
    expected_joint_names_sha256: bytes
    core_version: Text
    detail: Text


@dataclass
class Pause:
    """Plant -> Core (section 5.5)."""

    plant_instance_id: int
    epoch: int
    seq: int


@dataclass
class Resume:
    """Plant -> Core (section 5.5)."""

    plant_instance_id: int
    epoch: int
    seq: int


ControlMessage = Union[Hello, Ack, Reject, Pause, Resume]


@dataclass
class ControlHeader:
    proto_major: int
    proto_minor: int
    msg_type: int  # raw: a newer minor may add types
    flags: int
    body_len: int


@dataclass
class ControlDecodeResult:
    status: ControlDecodeStatus
    error: ProtocolError = ProtocolError.NONE
    header: Optional[ControlHeader] = None    # set from NO_IDENTITY on
    plant_instance_id: Optional[int] = None   # set for OK and PROTOCOL_ERROR
    epoch: Optional[int] = None
    message: Optional[ControlMessage] = None  # set for OK only

    @property
    def ok(self) -> bool:
        return self.status is ControlDecodeStatus.OK

    def is_answerable_hello(self) -> bool:
        """A HELLO Core must answer: decoded, or a protocol error with a readable identity (section 4)."""
        return (self.status in (ControlDecodeStatus.OK, ControlDecodeStatus.PROTOCOL_ERROR)
                and self.header is not None and self.header.msg_type == MessageType.HELLO)


# Body layouts after the 12-byte identity prefix (sections 5.2-5.5). 's' fields are text, 'B'/'H'/'I'/'Q'
# integers, '32s' digests, 'x' reserved (written as 0, checked on decode).
_IDENTITY = struct.Struct("<QI")
_BODIES = {
    MessageType.HELLO: struct.Struct("<QIIIBBB4sB32s32s16s"),
    MessageType.ACK: struct.Struct("<QIQBBBBB3s32s16s"),
    MessageType.REJECT: struct.Struct("<QIBBBBBB4s2sI32s16s64s"),
    MessageType.PAUSE: struct.Struct("<QII"),
    MessageType.RESUME: struct.Struct("<QII"),
}
_BODY_SIZES = {msg_type: layout.size for msg_type, layout in _BODIES.items()}
assert _BODY_SIZES == {MessageType.HELLO: 108, MessageType.ACK: 76, MessageType.REJECT: 140,
                       MessageType.PAUSE: 16, MessageType.RESUME: 16}
_HEADER = struct.Struct("<4sBBBBH")


def is_well_formed_text(field: bytes) -> bool:
    """Printable ASCII, then only NUL (section 2). Decoders do not enforce it; see `Text`."""
    text, _, padding = bytes(field).partition(b"\0")
    return not any(padding) and all(0x20 <= b <= 0x7E for b in text)


def _printable_field(value: str, size: int) -> Optional[bytes]:
    """The NUL-padded field of printable ASCII of at most `size` bytes, or None (C++ AssignText)."""
    if len(value) > size or any(not 0x20 <= ord(c) <= 0x7E for c in value):
        return None
    return value.encode("ascii").ljust(size, b"\0")


def _wire_text(value: Text, size: int) -> Optional[bytes]:
    """The field bytes `value` is sent as, or None if it does not fit a field of `size` bytes."""
    if isinstance(value, (bytes, bytearray)):
        return bytes(value).ljust(size, b"\0") if len(value) <= size else None
    return _printable_field(value, size)


def _text(value: Text, size: int, name: str) -> bytes:
    raw = _wire_text(value, size)
    if raw is None:
        raise ValueError(f"{name}: {value!r} is neither printable ASCII nor raw bytes of at most {size} bytes")
    return raw


def _untext(raw: bytes) -> Text:
    # A field that breaks the text rule stays raw: the decode is lossless and never yields what encode refuses.
    return raw.split(b"\0", 1)[0].decode("ascii") if is_well_formed_text(raw) else bytes(raw)


def _digest(value: bytes, name: str) -> bytes:
    if len(value) != 32:
        raise ValueError(f"{name}: a SHA-256 digest has 32 bytes, got {len(value)}")
    return bytes(value)


def _control(msg_type: MessageType, body: bytes) -> bytes:
    head = _HEADER.pack(CONTROL_MAGIC, PROTO_MAJOR, PROTO_MINOR, msg_type, 0, len(body)) + body
    return head + bytes((crc8(head),))


def encode(message: ControlMessage) -> bytes:
    """One complete control datagram: version 1.0, flags and reserved fields 0."""
    if isinstance(message, Hello):
        body = _BODIES[MessageType.HELLO].pack(
            message.plant_instance_id, message.epoch, message.dt_ns, message.capabilities, message.dof,
            message.model_version_major, message.model_version_minor, _text(message.robot, 4, "robot"), 0,
            _digest(message.joint_names_sha256, "joint_names_sha256"),
            _digest(message.control_json_sha256, "control_json_sha256"), _text(message.plant_kind, 16, "plant_kind"))
        return _control(MessageType.HELLO, body)
    if isinstance(message, Ack):
        body = _BODIES[MessageType.ACK].pack(
            message.plant_instance_id, message.epoch, message.core_instance_id, message.mode, message.servo_model,
            message.friction_model, message.observation_current, message.protection_enabled, bytes(3),
            _digest(message.control_json_sha256, "control_json_sha256"),
            _text(message.core_version, 16, "core_version"))
        return _control(MessageType.ACK, body)
    if isinstance(message, Reject):
        body = _BODIES[MessageType.REJECT].pack(
            message.plant_instance_id, message.epoch, message.reason, message.core_proto_major,
            message.core_proto_minor, message.expected_dof, message.expected_model_version_major,
            message.expected_model_version_minor, _text(message.expected_robot, 4, "expected_robot"), bytes(2),
            message.expected_dt_ns, _digest(message.expected_joint_names_sha256, "expected_joint_names_sha256"),
            _text(message.core_version, 16, "core_version"), _text(message.detail, 64, "detail"))
        return _control(MessageType.REJECT, body)
    if isinstance(message, (Pause, Resume)):
        msg_type = MessageType.PAUSE if isinstance(message, Pause) else MessageType.RESUME
        return _control(msg_type, _BODIES[msg_type].pack(message.plant_instance_id, message.epoch, message.seq))
    raise TypeError(f"not a plant protocol control message: {type(message).__name__}")


def classify_datagram(data: bytes) -> DatagramKind:
    """Kind by the first bytes only (section 4); the matching decoder does the full check."""
    if data[:4] == CONTROL_MAGIC:
        return DatagramKind.CONTROL
    if data[:2] == RT_HEADER:
        return DatagramKind.RT_PACKET
    return DatagramKind.UNKNOWN


def _decode_body(msg_type: MessageType, body: bytes) -> tuple[Optional[ControlMessage], bool]:
    """(message, reserved fields zero)."""
    values = _BODIES[msg_type].unpack(body)
    if msg_type is MessageType.HELLO:
        (pid, epoch, dt_ns, caps, dof, mv_major, mv_minor, robot, reserved0, joints, control, kind) = values
        return Hello(pid, epoch, dt_ns, caps, dof, mv_major, mv_minor, _untext(robot), joints, control,
                     _untext(kind)), reserved0 == 0
    if msg_type is MessageType.ACK:
        (pid, epoch, core_id, mode, servo, friction, observation, protection, reserved0, control, version) = values
        return Ack(pid, epoch, core_id, mode, servo, friction, observation, protection, control,
                   _untext(version)), not any(reserved0)
    if msg_type is MessageType.REJECT:
        (pid, epoch, reason, cp_major, cp_minor, dof, mv_major, mv_minor, robot, reserved0, dt_ns, joints, version,
         detail) = values
        return Reject(pid, epoch, reason, cp_major, cp_minor, dof, mv_major, mv_minor, _untext(robot), dt_ns, joints,
                      _untext(version), _untext(detail)), not any(reserved0)
    cls = Pause if msg_type is MessageType.PAUSE else Resume
    return cls(*values), True


def decode_control(data: bytes) -> ControlDecodeResult:
    """Strict v1.0 decode of one datagram (sections 4, 5.1-5.5)."""
    if classify_datagram(data) is not DatagramKind.CONTROL:
        return ControlDecodeResult(ControlDecodeStatus.NOT_CONTROL)
    if len(data) < CONTROL_OVERHEAD:
        return ControlDecodeResult(ControlDecodeStatus.BAD_LENGTH)
    _, major, minor, msg_type, flags, body_len = _HEADER.unpack_from(data)
    if len(data) != CONTROL_OVERHEAD + body_len:
        return ControlDecodeResult(ControlDecodeStatus.BAD_LENGTH)
    if data[-1] != crc8(data[:-1]):
        return ControlDecodeResult(ControlDecodeStatus.BAD_CRC)
    header = ControlHeader(major, minor, msg_type, flags, body_len)
    if body_len < IDENTITY_PREFIX_SIZE:
        return ControlDecodeResult(ControlDecodeStatus.NO_IDENTITY, header=header)
    pid, epoch = _IDENTITY.unpack_from(data, CONTROL_HEADER_SIZE)

    def fail(error: ProtocolError) -> ControlDecodeResult:
        return ControlDecodeResult(ControlDecodeStatus.PROTOCOL_ERROR, error, header, pid, epoch)

    if major != PROTO_MAJOR:
        return fail(ProtocolError.MAJOR_MISMATCH)
    if minor > PROTO_MINOR:
        return fail(ProtocolError.MINOR_NEWER)
    if msg_type not in _BODY_SIZES.keys():
        return fail(ProtocolError.UNKNOWN_MESSAGE_TYPE)
    if flags != 0:
        return fail(ProtocolError.FLAGS_NOT_ZERO)
    if body_len != _BODY_SIZES[MessageType(msg_type)]:
        return fail(ProtocolError.BODY_LEN_MISMATCH)
    message, reserved_zero = _decode_body(MessageType(msg_type), bytes(data[CONTROL_HEADER_SIZE:-1]))
    if not reserved_zero:
        return fail(ProtocolError.RESERVED_NOT_ZERO)
    return ControlDecodeResult(ControlDecodeStatus.OK, ProtocolError.NONE, header, pid, epoch, message)


# ---------------------------------------------------------------------------------------------------------------
# HELLO evaluation (section 5.4). Link rules (duplicate, new or stale epoch; section 9.2) stay with the caller.
# ---------------------------------------------------------------------------------------------------------------

_REASONS = {HelloCheck.ROBOT: RejectReason.MODEL, HelloCheck.MODEL_VERSION: RejectReason.VERSION,
            HelloCheck.DOF: RejectReason.DOF, HelloCheck.JOINTS: RejectReason.JOINTS, HelloCheck.DT: RejectReason.DT}

_DETAILS = {
    HelloCheck.PROTO_MAJOR: "protocol major version mismatch",
    HelloCheck.PROTO_MINOR: "protocol minor version newer than core",
    HelloCheck.RESERVED: "reserved field not zero",
    HelloCheck.UNKNOWN_CAPABILITY: "unknown capability bit",
    HelloCheck.NO_TORQUE_CAPABILITY: "torque plant capability missing",
    HelloCheck.CORE_LEGACY: "core runs legacy plant protocol",
    HelloCheck.ROBOT: "robot model mismatch",
    HelloCheck.MODEL_VERSION: "model version mismatch",
    HelloCheck.DOF: "dof mismatch",
    HelloCheck.JOINTS: "joint name list mismatch",
    HelloCheck.DT: "timestep mismatch",
    HelloCheck.NO_ENGINE_FRICTION: "engine friction capability missing",
}


def reason_of(check: HelloCheck) -> RejectReason:
    return _REASONS.get(check, RejectReason.PROTO)


def canonical_detail(check: HelloCheck) -> str:
    return _DETAILS.get(check, "")


@dataclass(frozen=True)
class CoreIdentity:
    """What Core compares a HELLO with and reports back in ACK and REJECT. Check it with core_identity_defect."""

    robot: str
    dof: int
    model_version: tuple[int, int]
    dt_ns: int
    joint_names_sha256: bytes
    core_version: str


@dataclass(frozen=True)
class HelloVerdict:
    action: HelloAction
    failed: HelloCheck = HelloCheck.NONE


def core_identity_defect(core: CoreIdentity) -> str:
    """Name of the first Core value that cannot go on the wire as it is, or "" (C++ CoreIdentityDefect).

    make_reject cannot report a bad value at send time, so Core checks its identity once at start-up (exit 3)."""
    if not core.robot or _printable_field(core.robot, 4) is None:
        return "robot"
    if not core.core_version or _printable_field(core.core_version, 16) is None:
        return "core_version"
    if tuple(core.model_version) == (0, 0):
        return "model_version"
    if not 0 < core.dof <= 0xFF:
        return "dof"
    if not 0 < core.dt_ns <= 0xFFFF_FFFF:
        return "dt_ns"
    return ""


def evaluate_hello(decoded: ControlDecodeResult, core: CoreIdentity, friction_model: int = FrictionModel.ENGINE,
                   runs_legacy: bool = False) -> HelloVerdict:
    """Section 5.4 in its order. `runs_legacy`: --plant-protocol legacy, or auto latched legacy."""
    if not decoded.is_answerable_hello():
        return HelloVerdict(HelloAction.DROP)

    def reject(check: HelloCheck) -> HelloVerdict:
        return HelloVerdict(HelloAction.REJECT, check)

    if decoded.status is ControlDecodeStatus.PROTOCOL_ERROR:
        if decoded.error is ProtocolError.MAJOR_MISMATCH:
            return reject(HelloCheck.PROTO_MAJOR)
        if decoded.error is ProtocolError.MINOR_NEWER:
            return reject(HelloCheck.PROTO_MINOR)
        return reject(HelloCheck.RESERVED)  # flags, body_len and reserved fields share check 3
    hello = decoded.message
    assert isinstance(hello, Hello)
    if hello.capabilities & ~KNOWN_CAPABILITIES:
        return reject(HelloCheck.UNKNOWN_CAPABILITY)
    if not hello.capabilities & CAP_TORQUE_PLANT:
        return reject(HelloCheck.NO_TORQUE_CAPABILITY)
    if runs_legacy:
        return reject(HelloCheck.CORE_LEGACY)
    # Raw field bytes on both sides, as the C++ codec and validate_vectors.py compare them: a robot field with
    # bytes after its NUL never matches.
    hello_robot, core_robot = _wire_text(hello.robot, 4), _printable_field(core.robot, 4)
    if hello_robot is None or core_robot is None or hello_robot != core_robot:
        return reject(HelloCheck.ROBOT)
    if (hello.model_version_major, hello.model_version_minor) != tuple(core.model_version):
        return reject(HelloCheck.MODEL_VERSION)
    if hello.dof != core.dof:
        return reject(HelloCheck.DOF)
    if hello.joint_names_sha256 != core.joint_names_sha256:
        return reject(HelloCheck.JOINTS)
    if hello.dt_ns != core.dt_ns:
        return reject(HelloCheck.DT)
    if friction_model == FrictionModel.ENGINE and not hello.capabilities & CAP_ENGINE_FRICTION:
        return reject(HelloCheck.NO_ENGINE_FRICTION)
    return HelloVerdict(HelloAction.ACCEPT)


def _fitting_text(value: str, size: int) -> str:
    return value if _printable_field(value, size) is not None else ""


def make_reject(plant_instance_id: int, epoch: int, failed: HelloCheck, core: CoreIdentity) -> Reject:
    """REJECT addressed to the HELLO's link, with the Core values filled in whatever the reason.

    Like the C++ MakeReject, a Core text that does not fit its field (see core_identity_defect) is sent empty
    rather than truncated, so a plant never reads a wrong name."""
    return Reject(plant_instance_id, epoch, reason_of(failed), PROTO_MAJOR, PROTO_MINOR, core.dof,
                  core.model_version[0], core.model_version[1], _fitting_text(core.robot, 4), core.dt_ns,
                  core.joint_names_sha256, _fitting_text(core.core_version, 16), canonical_detail(failed))


# ---------------------------------------------------------------------------------------------------------------
# RT packets (section 6): rby1-sdk layout, raw R, Mode and Finished bytes.
# ---------------------------------------------------------------------------------------------------------------

def rt_state_size(dof: int) -> int:
    return 16 + 33 * dof


def rt_command_size(dof: int) -> int:
    return 9 + 21 * dof


def tick_echo(state_index: int) -> int:
    """Finished byte of a torque-mode command answering state k (section 6.3)."""
    return state_index & 0xFF


@dataclass
class RtState:
    t: float
    status: list[int]  # R
    position: list[float]
    velocity: list[float]
    current: list[float]
    torque: list[float]

    @property
    def dof(self) -> int:
        return len(self.position)


@dataclass
class RtCommand:
    mode: list[int]
    target: list[float]
    feedback_gain: list[int]
    feedforward: list[float]
    finished: int = 0  # tick_echo in torque mode, 0 in legacy mode

    @property
    def dof(self) -> int:
        return len(self.target)


def classify_state_marking(status: Sequence[int]) -> StateMarking:
    """Torque-marked: bit 7 and no reserved bit everywhere; legacy-marked: all 0 or 1 (section 6.2)."""
    if status and all(b & STATUS_TORQUE_MARK and not b & STATUS_RESERVED for b in status):
        return StateMarking.TORQUE
    if status and all(b in (0, 1) for b in status):
        return StateMarking.LEGACY
    return StateMarking.MALFORMED


def _rt_frame(payload: bytes) -> bytes:
    packet = RT_HEADER + struct.pack("<H", len(payload) + 3) + payload
    return packet + bytes((crc8(packet),)) + RT_FOOTER


def _arrays_same_length(dof: int, **arrays: Sequence) -> None:
    if not 0 < dof <= 0xFF:
        raise ValueError(f"dof must be 1..255, got {dof}")
    for name, values in arrays.items():
        if len(values) != dof:
            raise ValueError(f"{name}: expected {dof} values, got {len(values)}")


def encode_rt_state(state: RtState) -> bytes:
    n = state.dof
    _arrays_same_length(n, status=state.status, velocity=state.velocity, current=state.current, torque=state.torque)
    payload = struct.pack(f"<Bd{n}B{4 * n}d", n, state.t, *state.status, *state.position, *state.velocity,
                          *state.current, *state.torque)
    return _rt_frame(payload)


def encode_rt_command(command: RtCommand) -> bytes:
    n = command.dof
    _arrays_same_length(n, mode=command.mode, feedback_gain=command.feedback_gain, feedforward=command.feedforward)
    payload = struct.pack(f"<B{n}B{n}d{n}I{n}dB", n, *command.mode, *command.target, *command.feedback_gain,
                          *command.feedforward, command.finished)
    return _rt_frame(payload)


def _check_rt(data: bytes, dof: int, size: int) -> RtDecodeStatus:
    if data[:2] != RT_HEADER:
        return RtDecodeStatus.NOT_RT
    if len(data) < 8 or struct.unpack_from("<H", data, 2)[0] != len(data) - 4:
        return RtDecodeStatus.BAD_LENGTH
    if data[-2:] != RT_FOOTER:
        return RtDecodeStatus.BAD_FOOTER
    if data[-3] != crc8(data[:-3]):
        return RtDecodeStatus.BAD_CRC
    if data[4] != dof:
        return RtDecodeStatus.DOF_MISMATCH
    if len(data) != size:
        return RtDecodeStatus.BAD_LENGTH  # e.g. the KP/KD tail the 4bb8828 plant tolerates
    return RtDecodeStatus.OK


def decode_rt_state(data: bytes, dof: int) -> tuple[RtDecodeStatus, Optional[RtState]]:
    status = _check_rt(data, dof, rt_state_size(dof))
    if status is not RtDecodeStatus.OK:
        return status, None
    t, = struct.unpack_from("<d", data, 5)
    r = list(data[13:13 + dof])
    floats = struct.unpack_from(f"<{4 * dof}d", data, 13 + dof)
    p, v, c, tq = (list(floats[i * dof:(i + 1) * dof]) for i in range(4))
    return status, RtState(t, r, p, v, c, tq)


def decode_rt_command(data: bytes, dof: int) -> tuple[RtDecodeStatus, Optional[RtCommand]]:
    status = _check_rt(data, dof, rt_command_size(dof))
    if status is not RtDecodeStatus.OK:
        return status, None
    mode = list(data[5:5 + dof])
    target = list(struct.unpack_from(f"<{dof}d", data, 5 + dof))
    fbg = list(struct.unpack_from(f"<{dof}I", data, 5 + 9 * dof))
    ff = list(struct.unpack_from(f"<{dof}d", data, 5 + 13 * dof))
    return status, RtCommand(mode, target, fbg, ff, data[5 + 21 * dof])

