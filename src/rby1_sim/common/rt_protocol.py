# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Codec for the RB-Y1 real-time UDP control protocol.

The wire format is defined by the public rby1-sdk header
``include/rby1-sdk/net/real_time_control_protocol.h``. Every multi-byte field is
little-endian, and one UDP datagram carries exactly one packet.

Robot state, sent by the plant (simulator or joint drivers) to Core::

    0x24 0x24 | len:u16 | N:u8 | t:f64 | is_ready[N]:u8
              | position[N]:f64 | velocity[N]:f64 | current[N]:f64 | torque[N]:f64
              | crc:u8 | 0x25 0x25

Robot command, sent by Core to the plant::

    0x24 0x24 | len:u16 | N:u8 | mode[N]:u8 | target[N]:f64
              | feedback_gain[N]:u32 | feedforward_torque[N]:f64 | finished:u8
              | crc:u8 | 0x25 0x25

``len`` counts the bytes after the ``len`` field. ``crc`` is CRC-8/NRSC-5
(polynomial 0x31, initial value 0xFF, no reflection, no final XOR) over every
byte before it. ``mode`` is 0 for a position target and 1 for a velocity target.

Encoders write into a buffer allocated once per DoF and return a read-only view
of it, so the control tick allocates no packet buffer. They reject an array
that does not hold exactly ``dof`` values. Parsers never raise on a malformed
datagram: they return ``None``, and the receive loop decides what to do with
it. :func:`validate` tells why a datagram was rejected.

The parsers are stricter than the SDK parser, on purpose. A datagram is
accepted only when ``len``, ``N`` and the datagram length all agree, and
trailing bytes are rejected. A byte flag counts as true only when it equals 1,
like the SDK parser. The command packet has no KP/KD fields: the SDK protocol
never defined them, so a command datagram that carries them is rejected.

Torque mode of plant protocol v1 (``rby1_sim.vendor.plant_protocol``, section 6) keeps this layout but
gives the ``is_ready``, ``mode`` and ``finished`` bytes other values: status bits (0x81 for a normal joint)
and ``tick_echo``. A bool field cannot carry them, so :class:`TorqueStatePacketEncoder` and
:class:`TorqueCommandParser` read and write those bytes raw.

Example, one plant tick::

    encoder = StatePacketEncoder(dof=26)
    sock.sendto(encoder.encode(t, is_ready, position, velocity, current, torque), core_addr)

    # Owned copies, safe to hand to another thread:
    size = sock.recv_into(receive_buffer)
    command = parse_robot_command_packet(memoryview(receive_buffer)[:size], expected_dof=26)
    if command is None:
        malformed_count += 1

    # Or, in a single receive thread, reuse the output arrays:
    parser = CommandPacketParser(dof=26)
    command = parser.parse(memoryview(receive_buffer)[:size])
    if command is None:
        rejected[parser.last_check] += 1
"""
from __future__ import annotations

import enum
import functools
import threading
from typing import NamedTuple

import numpy as np

__all__ = [
    "MAX_DOF",
    "CommandPacketEncoder",
    "TorqueCommandParser",
    "TorqueStatePacketEncoder",
    "CommandPacketParser",
    "PacketCheck",
    "PacketKind",
    "RobotCommand",
    "RobotState",
    "StatePacketEncoder",
    "build_robot_state_packet",
    "command_packet_size",
    "crc8",
    "parse_robot_command_packet",
    "parse_robot_state_packet",
    "state_packet_size",
    "validate",
]

# N is a single byte on the wire.
MAX_DOF = 0xFF

_START = 0x24
_END = 0x25
_HEADER_SIZE = 5  # start marker, len:u16, N:u8
_TRAILER_SIZE = 3  # crc:u8, end marker
_LEN_FIELD_END = 4  # len counts the bytes after this offset

_CRC8_POLY = 0x31
_CRC8_INIT = 0xFF

_F64 = np.dtype("<f8")
_U32 = np.dtype("<u4")
_U8 = np.dtype("u1")
# Writing through a bool view stores any non-zero input as 1, as the SDK's (flag ? 1 : 0) does.
_BOOL = np.dtype(np.bool_)


def _crc8_table(poly: int) -> bytes:
    table = bytearray(256)
    for byte in range(256):
        crc = byte
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
        table[byte] = crc
    return bytes(table)


_CRC8_TABLE = _crc8_table(_CRC8_POLY)
_CRC8_TABLE_NP = np.frombuffer(_CRC8_TABLE, dtype=_U8)


def crc8(data: bytes | bytearray | memoryview) -> int:
    """Return the CRC-8/NRSC-5 of ``data``, as the SDK's ``CalculateCRC8`` computes it."""
    crc = _CRC8_INIT
    table = _CRC8_TABLE
    # Iterating bytes is the fastest CPython loop; bytes() of a bytes object is not a copy.
    for byte in bytes(data):
        crc = table[crc ^ byte]
    return crc


def _crc8_step_powers() -> np.ndarray:
    """Rows T^0, T^1, ... of the table step T up to its period (127 for 0x31)."""
    rows = [np.arange(256, dtype=_U8)]
    while True:
        step = _CRC8_TABLE_NP[rows[-1]]
        if np.array_equal(step, rows[0]):
            return np.stack(rows)
        rows.append(step)


_CRC8_STEP_POWERS = _crc8_step_powers()


class _PositionalCrc8:
    """CRC-8/NRSC-5 over inputs of one fixed length, without a per-byte Python loop.

    Without a final XOR the CRC is affine over GF(2). With the table step ``T``,
    ``crc(d) = T^L(init) ^ XOR_k T^(L-k)(d[k])``. Precomputing ``T^(L-k)`` for
    every position turns the byte-serial loop into one gather and one XOR
    reduction, which runs several times faster than :func:`crc8` in CPython.
    That keeps the state build inside the 30 us tick budget (P1.02).

    Instances are immutable, so encoders and parsers share them through
    :func:`_positional_crc8`; each caller brings its own scratch arrays.
    """

    def __init__(self, length: int) -> None:
        period = len(_CRC8_STEP_POWERS)
        exponents = (length - np.arange(length)) % period
        self.length = length
        self._init_term = int(_CRC8_STEP_POWERS[length % period, _CRC8_INIT])
        self._powers = _CRC8_STEP_POWERS[exponents].reshape(-1)
        self._row_offsets = np.arange(length, dtype=np.intp) * 256
        self._powers.flags.writeable = False
        self._row_offsets.flags.writeable = False

    def new_scratch(self) -> tuple[np.ndarray, np.ndarray]:
        return np.empty(self.length, dtype=np.intp), np.empty(self.length, dtype=_U8)

    def compute(self, covered: np.ndarray, index: np.ndarray, terms: np.ndarray) -> int:
        np.add(self._row_offsets, covered, out=index)
        # mode="clip" skips the buffering that the default bounds check adds; indices are always in range.
        np.take(self._powers, index, out=terms, mode="clip")
        return self._init_term ^ int(np.bitwise_xor.reduce(terms))


@functools.lru_cache(maxsize=8)
def _positional_crc8(length: int) -> _PositionalCrc8:
    return _PositionalCrc8(length)


# ---------------------------------------------------------------------------
# Packet layouts
# ---------------------------------------------------------------------------


class _Field(NamedTuple):
    name: str
    dtype: np.dtype
    per_joint: bool


# Field order is the wire order of real_time_control_protocol.h.
_STATE_FIELDS = (
    _Field("t", _F64, per_joint=False),
    _Field("is_ready", _BOOL, per_joint=True),
    _Field("position", _F64, per_joint=True),
    _Field("velocity", _F64, per_joint=True),
    _Field("current", _F64, per_joint=True),
    _Field("torque", _F64, per_joint=True),
)
_COMMAND_FIELDS = (
    _Field("mode", _BOOL, per_joint=True),
    _Field("target", _F64, per_joint=True),
    _Field("feedback_gain", _U32, per_joint=True),
    _Field("feedforward_torque", _F64, per_joint=True),
    _Field("finished", _BOOL, per_joint=False),
)


class _PacketKind:
    """One packet type: its fields, its size rule and its record dtype per DoF."""

    def __init__(self, fields: tuple[_Field, ...]) -> None:
        self.fields = fields
        self.fixed_size = _HEADER_SIZE + _TRAILER_SIZE + sum(
            f.dtype.itemsize for f in fields if not f.per_joint
        )
        self.per_joint_size = sum(f.dtype.itemsize for f in fields if f.per_joint)
        self._record_dtypes: dict[int, np.dtype] = {}

    def size(self, dof: int) -> int:
        return self.fixed_size + self.per_joint_size * dof

    def record_dtype(self, dof: int) -> np.dtype:
        """Structured dtype that puts every field of a ``dof``-joint packet at its wire offset.

        Scalar fields are one-element arrays so that every field reads and writes alike.
        """
        dtype = self._record_dtypes.get(dof)
        if dtype is None:
            names, formats, offsets = [], [], []
            offset = _HEADER_SIZE
            for field in self.fields:
                count = dof if field.per_joint else 1
                names.append(field.name)
                formats.append((field.dtype, (count,)))
                offsets.append(offset)
                offset += field.dtype.itemsize * count
            dtype = np.dtype(
                {"names": names, "formats": formats, "offsets": offsets, "itemsize": self.size(dof)}
            )
            self._record_dtypes[dof] = dtype
        return dtype


# Torque mode (plant protocol v1, section 6.2-6.4): the same wire layout with the flag bytes kept raw.
_RAW_STATE_FIELDS = tuple(_Field(f.name, _U8, f.per_joint) if f.dtype == _BOOL else f for f in _STATE_FIELDS)
_RAW_COMMAND_FIELDS = tuple(_Field(f.name, _U8, f.per_joint) if f.dtype == _BOOL else f for f in _COMMAND_FIELDS)

_STATE = _PacketKind(_STATE_FIELDS)
_COMMAND = _PacketKind(_COMMAND_FIELDS)
_RAW_STATE = _PacketKind(_RAW_STATE_FIELDS)
_RAW_COMMAND = _PacketKind(_RAW_COMMAND_FIELDS)


class PacketKind(enum.Enum):
    """The two packet types of the protocol; the wire bytes do not say which one a datagram is."""

    STATE = "state"
    COMMAND = "command"


_LAYOUTS = {PacketKind.STATE: _STATE, PacketKind.COMMAND: _COMMAND}


def state_packet_size(dof: int) -> int:
    """Datagram size of a robot state packet: 33 * dof + 16 bytes."""
    return _STATE.size(dof)


def command_packet_size(dof: int) -> int:
    """Datagram size of a robot command packet: 21 * dof + 9 bytes."""
    return _COMMAND.size(dof)


# ---------------------------------------------------------------------------
# Encoders
# ---------------------------------------------------------------------------


def _require_valid_dof(dof: int) -> None:
    if not 0 <= dof <= MAX_DOF:
        raise ValueError(f"dof must be in [0, {MAX_DOF}], got {dof}")


def _require_joint_values(name: str, values, dof: int) -> None:
    # Slice assignment broadcasts a scalar or a 1-element array to every joint, which
    # would turn a shape bug in the plant into a valid packet with one value everywhere.
    try:
        count = len(values)
    except TypeError:
        count = None
    if count != dof:
        raise ValueError(f"{name} must hold {dof} values, got shape {np.shape(values)}")


class _PacketEncoder:
    """Owns one packet buffer for a fixed DoF; header, length and end marker are written once."""

    def __init__(self, kind: _PacketKind, dof: int) -> None:
        _require_valid_dof(dof)
        record_dtype = kind.record_dtype(dof)
        size = record_dtype.itemsize
        buffer = bytearray(size)
        length = size - _LEN_FIELD_END
        buffer[0:_HEADER_SIZE] = bytes((_START, _START, length & 0xFF, length >> 8, dof))
        buffer[size - 2 :] = bytes((_END, _END))

        self.dof = dof
        self.size = size
        self._buffer = buffer
        record = np.frombuffer(buffer, dtype=record_dtype, count=1)
        self._views = {field.name: record[field.name][0] for field in kind.fields}
        self._crc_offset = size - _TRAILER_SIZE
        self._crc = _positional_crc8(self._crc_offset)
        self._crc_input = np.frombuffer(buffer, dtype=_U8, count=self._crc_offset)
        self._crc_scratch = self._crc.new_scratch()
        self._packet = memoryview(buffer).toreadonly()

    def _seal(self) -> memoryview:
        self._buffer[self._crc_offset] = self._crc.compute(self._crc_input, *self._crc_scratch)
        return self._packet


class StatePacketEncoder(_PacketEncoder):
    """Builds robot state packets for a fixed number of joints.

    The returned view aliases the encoder's buffer: it is valid until the next
    :meth:`encode` call. Pass it straight to ``socket.sendto``, or copy it with
    ``bytes()`` to keep it.
    """

    def __init__(self, dof: int) -> None:
        super().__init__(_STATE, dof)
        views = self._views
        self._t = views["t"]
        self._is_ready = views["is_ready"]
        self._position = views["position"]
        self._velocity = views["velocity"]
        self._current = views["current"]
        self._torque = views["torque"]

    def encode(
        self,
        t: float,
        is_ready: np.ndarray,
        position: np.ndarray,
        velocity: np.ndarray,
        current: np.ndarray,
        torque: np.ndarray,
    ) -> memoryview:
        """Serialize one state; every array holds ``dof`` values in joint order.

        Raises ValueError when an array does not hold exactly ``dof`` values.
        """
        dof = self.dof
        _require_joint_values("is_ready", is_ready, dof)
        _require_joint_values("position", position, dof)
        _require_joint_values("velocity", velocity, dof)
        _require_joint_values("current", current, dof)
        _require_joint_values("torque", torque, dof)
        self._t[0] = t
        self._is_ready[:] = is_ready
        self._position[:] = position
        self._velocity[:] = velocity
        self._current[:] = current
        self._torque[:] = torque
        return self._seal()


class CommandPacketEncoder(_PacketEncoder):
    """Builds robot command packets for a fixed number of joints (the Core side).

    The plant never sends commands. This encoder exists for tests, fake Core
    peers and tools. The returned view is valid until the next :meth:`encode`.
    """

    def __init__(self, dof: int) -> None:
        super().__init__(_COMMAND, dof)
        views = self._views
        self._mode = views["mode"]
        self._target = views["target"]
        self._feedback_gain = views["feedback_gain"]
        self._feedforward_torque = views["feedforward_torque"]
        self._finished = views["finished"]

    def encode(
        self,
        mode: np.ndarray,
        target: np.ndarray,
        feedback_gain: np.ndarray,
        feedforward_torque: np.ndarray,
        finished: bool,
    ) -> memoryview:
        """Serialize one command; every array holds ``dof`` values in joint order.

        Raises ValueError when an array does not hold exactly ``dof`` values.
        """
        dof = self.dof
        _require_joint_values("mode", mode, dof)
        _require_joint_values("target", target, dof)
        _require_joint_values("feedback_gain", feedback_gain, dof)
        _require_joint_values("feedforward_torque", feedforward_torque, dof)
        self._mode[:] = mode
        self._target[:] = target
        self._feedback_gain[:] = feedback_gain
        self._feedforward_torque[:] = feedforward_torque
        self._finished[0] = finished
        return self._seal()


class TorqueStatePacketEncoder(_PacketEncoder):
    """Builds torque-mode robot state packets: the ``is_ready`` bytes carry raw status bits (protocol v1, 6.2).

    Same buffer rules as :class:`StatePacketEncoder`. :meth:`restatus` rewrites only the status bytes of the
    last packet, for the plant's FAULT state, which resends state ``k`` with fault bits and the same ``t``.
    """

    def __init__(self, dof: int) -> None:
        super().__init__(_RAW_STATE, dof)
        views = self._views
        self._t = views["t"]
        self._status = views["is_ready"]
        self._position = views["position"]
        self._velocity = views["velocity"]
        self._current = views["current"]
        self._torque = views["torque"]

    def encode(
        self,
        t: float,
        status: np.ndarray,
        position: np.ndarray,
        velocity: np.ndarray,
        current: np.ndarray,
        torque: np.ndarray,
    ) -> memoryview:
        """Serialize one state; ``status`` holds the raw R byte of every joint (uint8)."""
        dof = self.dof
        _require_joint_values("status", status, dof)
        _require_joint_values("position", position, dof)
        _require_joint_values("velocity", velocity, dof)
        _require_joint_values("current", current, dof)
        _require_joint_values("torque", torque, dof)
        self._t[0] = t
        self._status[:] = status
        self._position[:] = position
        self._velocity[:] = velocity
        self._current[:] = current
        self._torque[:] = torque
        return self._seal()

    def restatus(self, status: np.ndarray) -> memoryview:
        """The last packet with other status bytes; every other byte, ``t`` included, stays as it was."""
        _require_joint_values("status", status, self.dof)
        self._status[:] = status
        return self._seal()


_compat_encoders = threading.local()


def build_robot_state_packet(
    t: float,
    is_ready: np.ndarray,
    position: np.ndarray,
    velocity: np.ndarray,
    current: np.ndarray,
    torque: np.ndarray,
) -> bytes:
    """Build one robot state packet as ``bytes``; ``dof`` is ``len(position)``.

    Same call as the free function of the earlier codec, so its callers can switch
    modules unchanged. It copies the packet out of the encoder buffer, so a send
    loop that owns its DoF should hold a :class:`StatePacketEncoder` instead.
    """
    # Encoders own a mutable buffer; one per thread keeps this function thread-safe like the old one.
    encoders = _compat_encoders.__dict__.setdefault("by_dof", {})
    dof = len(position)
    encoder = encoders.get(dof)
    if encoder is None:
        encoder = encoders[dof] = StatePacketEncoder(dof)
    return bytes(encoder.encode(t, is_ready, position, velocity, current, torque))


# ---------------------------------------------------------------------------
# Validation
# ---------------------------------------------------------------------------


class PacketCheck(enum.IntEnum):
    """Result of :func:`validate`: OK, or the first check a datagram failed, in check order."""

    OK = 0
    SHORT = 1  # shorter than the header plus the trailer
    START = 2  # start marker is not 0x24 0x24
    LEN = 3  # len field is not the datagram size minus 4 (also catches trailing bytes)
    DOF = 4  # N is not the expected DoF
    SIZE = 5  # datagram size does not fit N joints of this packet kind
    END = 6  # end marker is not 0x25 0x25
    CRC = 7  # CRC-8 mismatch


def _check(
    packet, layout: _PacketKind, expected_dof: int | None, crc_scratch: tuple | None = None
) -> PacketCheck:
    """Check one datagram held in a bytes-like object whose items are single bytes."""
    size = len(packet)
    if size < _HEADER_SIZE + _TRAILER_SIZE:
        return PacketCheck.SHORT
    if packet[0] != _START or packet[1] != _START:
        return PacketCheck.START
    if packet[2] | (packet[3] << 8) != size - _LEN_FIELD_END:
        return PacketCheck.LEN
    dof = packet[4]
    if expected_dof is not None and dof != expected_dof:
        return PacketCheck.DOF
    if layout.size(dof) != size:
        return PacketCheck.SIZE
    if packet[size - 2] != _END or packet[size - 1] != _END:
        return PacketCheck.END
    # CRC last: it is the only check that walks the whole datagram.
    crc_length = size - _TRAILER_SIZE
    table = _positional_crc8(crc_length)
    # Fresh scratch unless the caller owns some, so that one-shot callers stay thread-safe.
    scratch = crc_scratch if crc_scratch is not None else table.new_scratch()
    covered = np.frombuffer(packet, dtype=_U8, count=crc_length)
    if packet[crc_length] != table.compute(covered, *scratch):
        return PacketCheck.CRC
    return PacketCheck.OK


def validate(
    data: bytes | bytearray | memoryview, kind: PacketKind, expected_dof: int | None = None
) -> PacketCheck:
    """Check one datagram of ``kind`` without raising; the parsers accept it exactly when this is OK.

    It covers what the SDK's ``ValidateRTProtocol`` checks (start marker, ``len``,
    end marker, CRC) and adds two stricter checks of its own: ``N`` must fit the
    datagram size of ``kind``, and the datagram must hold one packet and nothing
    else. A datagram with trailing bytes fails the ``len`` check.
    """
    return _check(memoryview(data).cast("B"), _LAYOUTS[kind], expected_dof)


# ---------------------------------------------------------------------------
# Parsers
# ---------------------------------------------------------------------------


class RobotState(NamedTuple):
    """A parsed robot state. Arrays are owned copies, safe to hand to another thread."""

    t: float
    is_ready: np.ndarray  # bool[N]
    position: np.ndarray  # float64[N], rad (m for linear joints)
    velocity: np.ndarray  # float64[N]
    current: np.ndarray  # float64[N], A
    torque: np.ndarray  # float64[N], N*m


class RobotCommand(NamedTuple):
    """A parsed robot command. Arrays are owned copies, safe to hand to another thread."""

    mode: np.ndarray  # bool[N], True = velocity target
    target: np.ndarray  # float64[N]
    feedback_gain: np.ndarray  # uint32[N]
    feedforward_torque: np.ndarray  # float64[N], N*m
    finished: bool


def _read_fields(packet: bytes, kind: _PacketKind, dof: int) -> dict[str, np.ndarray]:
    record = np.frombuffer(packet, dtype=kind.record_dtype(dof), count=1)[0]
    return {
        # The SDK parser reads a flag as (byte == 1); a bool view would call any non-zero byte true.
        field.name: record[field.name].view(_U8) == 1 if field.dtype == _BOOL else record[field.name].copy()
        for field in kind.fields
    }


def parse_robot_state_packet(
    data: bytes | bytearray | memoryview, expected_dof: int | None = None
) -> RobotState | None:
    """Parse one robot state datagram; ``None`` if it is malformed or not ``expected_dof`` wide."""
    # bytes() snapshots a reused receive buffer and is free for a bytes argument.
    packet = bytes(data)
    if _check(packet, _STATE, expected_dof) is not PacketCheck.OK:
        return None
    values = _read_fields(packet, _STATE, packet[4])
    return RobotState(
        t=float(values["t"][0]),
        is_ready=values["is_ready"],
        position=values["position"],
        velocity=values["velocity"],
        current=values["current"],
        torque=values["torque"],
    )


def parse_robot_command_packet(
    data: bytes | bytearray | memoryview, expected_dof: int | None = None
) -> RobotCommand | None:
    """Parse one robot command datagram; ``None`` if it is malformed or not ``expected_dof`` wide."""
    packet = bytes(data)
    if _check(packet, _COMMAND, expected_dof) is not PacketCheck.OK:
        return None
    values = _read_fields(packet, _COMMAND, packet[4])
    return RobotCommand(
        mode=values["mode"],
        target=values["target"],
        feedback_gain=values["feedback_gain"],
        feedforward_torque=values["feedforward_torque"],
        finished=bool(values["finished"][0]),
    )


class CommandPacketParser:
    """Parses command datagrams of one DoF into output arrays it allocates once.

    For a single receive thread that parses every tick. The returned arrays are
    read-only views of the parser's own arrays and are overwritten by the next
    successful :meth:`parse`; copy them, or use :func:`parse_robot_command_packet`,
    to keep a command or hand it to another thread. A rejected datagram leaves
    them untouched. Not thread-safe.
    """

    def __init__(self, dof: int) -> None:
        _require_valid_dof(dof)
        self.dof = dof
        # Why the last datagram was rejected, for per-reason counters in the receive loop.
        self.last_check = PacketCheck.OK
        self._record_dtype = _COMMAND.record_dtype(dof)
        self._crc_scratch = _positional_crc8(_COMMAND.size(dof) - _TRAILER_SIZE).new_scratch()
        self._mode = np.zeros(dof, dtype=_BOOL)
        self._target = np.zeros(dof, dtype=_F64)
        self._feedback_gain = np.zeros(dof, dtype=_U32)
        self._feedforward_torque = np.zeros(dof, dtype=_F64)
        self._outputs = tuple(
            _read_only_view(array)
            for array in (self._mode, self._target, self._feedback_gain, self._feedforward_torque)
        )

    def parse(self, data: bytes | bytearray | memoryview) -> RobotCommand | None:
        """Parse one command datagram; ``None`` if it is malformed or not ``dof`` wide."""
        # Reads the caller's buffer in place: no snapshot, the result is copied out below.
        packet = memoryview(data).cast("B")
        self.last_check = _check(packet, _COMMAND, self.dof, self._crc_scratch)
        if self.last_check is not PacketCheck.OK:
            return None
        record = np.frombuffer(packet, dtype=self._record_dtype, count=1)[0]
        # The SDK parser reads a flag as (byte == 1).
        np.equal(record["mode"].view(_U8), 1, out=self._mode)
        np.copyto(self._target, record["target"])
        np.copyto(self._feedback_gain, record["feedback_gain"])
        np.copyto(self._feedforward_torque, record["feedforward_torque"])
        finished = int(record["finished"].view(_U8)[0]) == 1
        return RobotCommand(*self._outputs, finished=finished)


class TorqueCommandParser:
    """Parses torque-mode command datagrams in place, in the one receive buffer it is bound to.

    For the plant's lockstep loop, which receives into a fixed buffer: the record views over that buffer, the
    output arrays and the CRC scratch are made once, so a parse creates no array and copies only on success.
    ``mode`` and ``finished`` stay raw bytes (``finished`` is ``tick_echo`` in torque mode, protocol v1 6.3).
    The checks and their order are those of :func:`validate`; ``last_check`` names the first that failed.
    The outputs are overwritten by the next successful :meth:`parse`. Not thread-safe.
    """

    def __init__(self, dof: int, buffer: bytearray) -> None:
        _require_valid_dof(dof)
        size = _RAW_COMMAND.size(dof)
        if len(buffer) < size:
            raise ValueError(f"the receive buffer holds {len(buffer)} bytes, a {dof}-joint command needs {size}")
        self.dof = dof
        self.size = size
        self.last_check = PacketCheck.OK
        self._buffer = buffer
        record = np.frombuffer(buffer, dtype=_RAW_COMMAND.record_dtype(dof), count=1)[0]
        self._in_mode = record["mode"]
        self._in_target = record["target"]
        self._in_feedback_gain = record["feedback_gain"]
        self._in_feedforward = record["feedforward_torque"]
        # The last field before the trailer: read as a plain int, not through a one-element view.
        self._finished_offset = size - _TRAILER_SIZE - 1
        self._crc_offset = size - _TRAILER_SIZE
        self._crc = _positional_crc8(self._crc_offset)
        self._crc_input = np.frombuffer(buffer, dtype=_U8, count=self._crc_offset)
        self._crc_scratch = self._crc.new_scratch()
        self._mode = np.zeros(dof, dtype=_U8)
        self._target = np.zeros(dof, dtype=_F64)
        self._feedback_gain = np.zeros(dof, dtype=_U32)
        self._feedforward = np.zeros(dof, dtype=_F64)
        self.mode, self.target, self.feedback_gain, self.feedforward_torque = (
            _read_only_view(array) for array in (self._mode, self._target, self._feedback_gain, self._feedforward)
        )
        self.finished = 0

    def check(self, length: int) -> PacketCheck:
        """Validate the ``length``-byte datagram at the start of the buffer (``validate`` order)."""
        b, size = self._buffer, self.size
        if length < _HEADER_SIZE + _TRAILER_SIZE:
            return PacketCheck.SHORT
        if b[0] != _START or b[1] != _START:
            return PacketCheck.START
        if b[2] | (b[3] << 8) != length - _LEN_FIELD_END:
            return PacketCheck.LEN
        if b[4] != self.dof:
            return PacketCheck.DOF
        if length != size:
            return PacketCheck.SIZE
        if b[size - 2] != _END or b[size - 1] != _END:
            return PacketCheck.END
        if b[self._crc_offset] != self._crc.compute(self._crc_input, *self._crc_scratch):
            return PacketCheck.CRC
        return PacketCheck.OK

    def parse(self, length: int) -> bool:
        """Parse the datagram at the start of the buffer into the outputs; False (outputs untouched) if malformed."""
        self.last_check = self.check(length)
        if self.last_check is not PacketCheck.OK:
            return False
        np.copyto(self._mode, self._in_mode)
        np.copyto(self._target, self._in_target)
        np.copyto(self._feedback_gain, self._in_feedback_gain)
        np.copyto(self._feedforward, self._in_feedforward)
        self.finished = self._buffer[self._finished_offset]
        return True


def _read_only_view(array: np.ndarray) -> np.ndarray:
    view = array.view()
    view.flags.writeable = False
    return view
