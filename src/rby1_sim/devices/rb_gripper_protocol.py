# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Wire format of the rb_gripper bridge between ``SimDynamixelBus`` (host) and ``RbGripperServer`` (plant).

UDP, little-endian. Values are dimensionless closeness (0 open, 1 closed), so the bus side owns the motor
calibration; forces are newtons along the closing direction of each finger.

Command packet (12 bytes), bus → plant::

    magic:u16 = 0x4743 ('GC')
    flags:u8       # bit0 homed, bit1 torque enable left, bit2 torque enable right,
                   # bit3 reply to sender (P3.12): send the state to the command's source address and port
    reserved:u8
    closeness_l:f32
    closeness_r:f32

State packet, plant → bus. Revision 0 is 16 bytes; revision 1 (P3.12) appends 16 bytes. A reader of
revision 0 reads the first 16 bytes and ignores the rest, so both revisions interoperate::

    magic:u16 = 0x4753 ('GS')
    revision:u16          # 0 before P3.12 (the field was "reserved"), 1 with the dynamics below
    closeness_l:f32
    closeness_r:f32
    timestamp:f32         # sim time [s]
    closeness_rate_l:f32  # revision 1: [1/s], positive while closing
    closeness_rate_r:f32
    closing_force_l:f32   # revision 1: [N], the finger joint's force along its closing direction
    closing_force_r:f32
"""
from __future__ import annotations

import enum
import struct
from dataclasses import dataclass

CMD_MAGIC = 0x4743    # 'GC'
STATE_MAGIC = 0x4753  # 'GS'

COMMAND = struct.Struct("<HBBff")
STATE_BASE = struct.Struct("<HHfff")
STATE_WITH_DYNAMICS = struct.Struct("<HHfffffff")
STATE_REVISION_BASE = 0
STATE_REVISION_DYNAMICS = 1
# Room for any revision this reader knows, plus slack for a longer future one.
MAX_PACKET_SIZE = 64


class CommandFlag(enum.IntFlag):
    HOMED = 0x1
    LEFT_TORQUE_ENABLE = 0x2
    RIGHT_TORQUE_ENABLE = 0x4
    # A server before P3.12 ignores this bit and keeps sending to its configured state address.
    REPLY_TO_SENDER = 0x8


@dataclass(frozen=True, slots=True)
class GripperCommand:
    flags: CommandFlag
    left_closeness: float
    right_closeness: float


@dataclass(frozen=True, slots=True)
class GripperState:
    left_closeness: float
    right_closeness: float
    sim_time: float
    # Zero with has_dynamics False: a revision-0 server sends position only.
    left_rate: float = 0.0
    right_rate: float = 0.0
    left_force: float = 0.0
    right_force: float = 0.0
    has_dynamics: bool = False


def encode_command(flags: CommandFlag, left_closeness: float, right_closeness: float) -> bytes:
    return COMMAND.pack(CMD_MAGIC, int(flags), 0, left_closeness, right_closeness)


def decode_command(data: bytes | bytearray | memoryview, size: int | None = None) -> GripperCommand | None:
    """The command in ``data[:size]``, None for a short or foreign packet."""
    size = len(data) if size is None else size
    if size < COMMAND.size:
        return None
    magic, flags, _reserved, left, right = COMMAND.unpack_from(data, 0)
    if magic != CMD_MAGIC:
        return None
    return GripperCommand(CommandFlag(flags & 0xFF), left, right)


def pack_state_into(buffer: bytearray, state: GripperState) -> int:
    """Write the state into the caller's reusable ``buffer`` and return the packet length.

    A state without dynamics goes out as revision 0, so a reader can tell "not measured" from a measured zero.
    """
    if not state.has_dynamics:
        STATE_BASE.pack_into(buffer, 0, STATE_MAGIC, STATE_REVISION_BASE, state.left_closeness,
                             state.right_closeness, state.sim_time)
        return STATE_BASE.size
    return pack_dynamics_state_into(buffer, state.left_closeness, state.right_closeness, state.sim_time,
                                    state.left_rate, state.right_rate, state.left_force, state.right_force)


def pack_dynamics_state_into(buffer: bytearray, left_closeness: float, right_closeness: float, sim_time: float,
                             left_rate: float, right_rate: float, left_force: float, right_force: float) -> int:
    """A revision-1 state (with dynamics) from plain values, for a physics loop that makes no state object."""
    STATE_WITH_DYNAMICS.pack_into(buffer, 0, STATE_MAGIC, STATE_REVISION_DYNAMICS, left_closeness, right_closeness,
                                  sim_time, left_rate, right_rate, left_force, right_force)
    return STATE_WITH_DYNAMICS.size


def decode_state(data: bytes | bytearray | memoryview, size: int | None = None) -> GripperState | None:
    """The state in ``data[:size]`` of either revision, None for a short or foreign packet."""
    size = len(data) if size is None else size
    if size < STATE_BASE.size:
        return None
    magic, revision, left, right, sim_time = STATE_BASE.unpack_from(data, 0)
    if magic != STATE_MAGIC:
        return None
    if revision >= STATE_REVISION_DYNAMICS and size >= STATE_WITH_DYNAMICS.size:
        *_, left_rate, right_rate, left_force, right_force = STATE_WITH_DYNAMICS.unpack_from(data, 0)
        return GripperState(left, right, sim_time, left_rate, right_rate, left_force, right_force, True)
    return GripperState(left, right, sim_time)
