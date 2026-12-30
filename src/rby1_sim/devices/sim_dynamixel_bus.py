# SPDX-FileCopyrightText: Copyright (c) 2020-2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""UDP bridge for the simulated RBY1 gripper.

The real RBY1 gripper is driven by Dynamixel motors over ``/dev/rby1_gripper``
via ``rby1_sdk.DynamixelBus``. To let user scripts target the simulator without
emulating a serial device, this module exposes:

* :class:`SimDynamixelBus`  — drop-in replacement for ``rby1_sdk.DynamixelBus``
  on the user (SDK) side. Sends commands over UDP and receives state back.
* :class:`SimGripperServer` — backwards-compatible alias for
  :class:`rby1_sim.devices.gripper_servers.rb_gripper.RbGripperServer` on the Isaac Sim side.

Endpoint: the defaults (cmd 5007, state 5008 on 127.0.0.1, or the ``RBY1_SIM_GRIPPER_*``
environment variables), a running ``rby1-sim run`` session (``SimDynamixelBus.for_session``
or ``session=``, read from its ``ready.json``), or explicit ``sim_host``/``cmd_port``/``state_port``.

Present values follow the robot's ``DynamixelBus`` (DEC-37): position [rad], velocity [rad/s] and
current [A] at the resolution of the Dynamixel registers, current = joint torque / torque constant,
and ``MotorState.torque`` left at 0.0 as the SDK leaves it. The wire format is
:mod:`rby1_sim.devices.rb_gripper_protocol`.
"""
from __future__ import annotations

import math
import os
import selectors
import socket
import threading
from collections.abc import Mapping
from typing import Dict, List, Optional, Tuple

from rby1_sim.devices import rb_gripper_protocol as protocol
from rby1_sim.devices.gripper_endpoint import GripperEndpoint
from rby1_sim.devices.gripper_servers.rb_gripper import (
    RB_GRIPPER_FINGER_TRAVEL_M,
    RB_GRIPPER_HOME_MAX_RAD,
    RB_GRIPPER_HOME_MIN_RAD,
    RB_GRIPPER_HOMING_STEP_RAD,
    RbGripperServer,
    closeness_to_finger_meter,
    finger_meter_to_closeness,
)

# Gripper motor IDs (rby1-sdk convention).
GRIPPER_IDS: Tuple[int, int] = (0, 1)

# DynamixelBus class constants (match the real SDK).
_TORQUE_DISABLE = 0
_TORQUE_ENABLE = 1
_CURRENT_CONTROL_MODE = 0
_CURRENT_BASED_POSITION_CONTROL_MODE = 5

# Fake model number (XM430-W350 = 1020) returned by ping.
_FAKE_MODEL_NUMBER = 1020

# Register resolution as rby1_sdk's DynamixelBus converts it (dynamixel_bus.cpp), with its own value of pi, so that
# a value read here equals what the SDK would compute from the same register.
_SDK_PI = 3.141592
_RAD_PER_POSITION_COUNT = 2.0 * _SDK_PI / 4096.0
_RAD_S_PER_VELOCITY_COUNT = 0.229 * 2.0 * _SDK_PI / 60.0
_AMPERE_PER_CURRENT_COUNT = 2.69 / 1000.0
_INT16_MIN, _INT16_MAX = -32768, 32767

# Fake calibration span of the motor angle; the fingers move RB_GRIPPER_FINGER_TRAVEL_M across it.
_SPAN_RAD = RB_GRIPPER_HOME_MAX_RAD - RB_GRIPPER_HOME_MIN_RAD
# Finger travel per motor radian: converts the finger's closing force into motor torque (virtual work).
_METER_PER_RAD = RB_GRIPPER_FINGER_TRAVEL_M / _SPAN_RAD
# Reported while the motor is not modelled thermally; a room value keeps over-temperature checks quiet.
_TEMPERATURE_C = 25
_RECV_POLL_S = 0.2


# ============================================================
# Internal motor state
# ============================================================

class _MotorState:
    __slots__ = (
        "torque_enable", "op_mode",
        "goal_position_rad", "goal_current_a", "goal_torque_nm",
        "present_position_rad", "present_velocity_rad_s", "present_torque_nm",
        "p_gain", "i_gain", "d_gain",
    )

    def __init__(self) -> None:
        self.torque_enable: int = 0
        self.op_mode: int = _CURRENT_BASED_POSITION_CONTROL_MODE
        self.goal_position_rad: float = 0.0
        self.goal_current_a: float = 0.0
        self.goal_torque_nm: float = 0.0
        self.present_position_rad: float = 0.0
        self.present_velocity_rad_s: float = 0.0
        # Motor-side torque that holds the finger's simulated force (current = torque / torque constant).
        self.present_torque_nm: float = 0.0
        self.p_gain: int = 800
        self.i_gain: int = 0
        self.d_gain: int = 0


class _FakeMotorState:
    """``rby1_sdk.DynamixelBus.MotorState`` compatible attribute container."""
    __slots__ = ("torque_enable", "position", "velocity", "current", "torque", "temperature")

    def __init__(self, torque_enable, position, velocity, current, torque, temperature):
        self.torque_enable = torque_enable
        self.position = position
        self.velocity = velocity
        self.current = current
        self.torque = torque
        self.temperature = temperature

    def __repr__(self) -> str:
        return (f"MotorState(torque_enable={self.torque_enable}, position={self.position}, velocity={self.velocity}, "
                f"current={self.current}, torque={self.torque}, temperature={self.temperature})")


# ============================================================
# SimDynamixelBus — shim used by user scripts (SDK consumer side)
# ============================================================

class SimDynamixelBus:
    """Simulation replacement for ``rby1_sdk.DynamixelBus``.

    Methods called by the SDK ``Gripper`` example are exposed with identical
    signatures. Commands (closeness, 0=open ~ 1=closed) are forwarded to Isaac
    Sim over UDP.

    The ``dev_name`` argument is accepted for API compatibility and ignored.
    Thread-safe: ``homing`` runs on the main thread, the position-control loop
    runs on a background thread; all state access is guarded by ``_lock``.
    """

    # --- Constants matching the real DynamixelBus ----------------------
    ProtocolVersion = 2.0
    DefaultBaudrate = 2_000_000
    TorqueEnable = _TORQUE_ENABLE
    TorqueDisable = _TORQUE_DISABLE
    CurrentControlMode = _CURRENT_CONTROL_MODE
    CurrentBasedPositionControlMode = _CURRENT_BASED_POSITION_CONTROL_MODE
    AddrTorqueEnable = 64
    AddrOperatingMode = 11
    AddrGoalPosition = 116
    AddrGoalCurrent = 102
    AddrPresentCurrent = 126
    AddrPresentVelocity = 128
    AddrPresentPosition = 132
    AddrCurrentTemperature = 146
    AddrPositionPGain = 84
    AddrPositionIGain = 82
    AddrPositionDGain = 80

    def __init__(
        self,
        dev_name: str = "sim",
        *,
        sim_host: Optional[str] = None,
        cmd_port: Optional[int] = None,
        state_port: Optional[int] = None,
        session: Optional[str] = None,
        ready_file: Optional[os.PathLike | str] = None,
        environ: Optional[Mapping[str, str]] = None,
    ) -> None:
        """Explicit ``sim_host``/``cmd_port``/``state_port`` win over the session's ``ready.json`` (``session`` or
        ``ready_file``), which wins over the defaults. A session that is not ready raises ConfigError."""
        self._dev_name = dev_name
        if ready_file is not None:
            base = GripperEndpoint.from_ready_file(ready_file)
        elif session is not None:
            base = GripperEndpoint.for_session(session, environ)
        else:
            base = GripperEndpoint()
        self._endpoint = base.with_overrides(sim_host, cmd_port, state_port)

        self._lock = threading.Lock()
        self._motors: Dict[int, _MotorState] = {i: _MotorState() for i in GRIPPER_IDS}
        self._torque_constants: List[float] = [1.0, 1.0]

        self._send_sock: Optional[socket.socket] = None
        self._recv_sock: Optional[socket.socket] = None
        self._recv_thread: Optional[threading.Thread] = None
        self._running = False

        # Tracks the direction in which to ramp present_position during homing.
        self._homing_dir: Dict[int, int] = {i: 0 for i in GRIPPER_IDS}  # +1, -1, 0

    @classmethod
    def for_session(cls, session: str = "default", dev_name: str = "sim", **kwargs) -> SimDynamixelBus:
        """The bus of a running ``rby1-sim run`` session, from its ``ready.json``."""
        return cls(dev_name, session=session, **kwargs)

    @property
    def endpoint(self) -> GripperEndpoint:
        return self._endpoint

    # ---------------- Lifecycle ----------------

    def open_port(self) -> bool:
        if self._send_sock is not None:
            return True
        # Commands leave from a socket of their own and ask the plant to answer there (REPLY_TO_SENDER), so the
        # state port need not be free on this host and every bus gets its own answers.
        self._send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._send_sock.bind(("0.0.0.0", 0))

        # A plant from before P3.12 ignores the reply request and sends to the state port only.
        self._recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._recv_sock.bind(("0.0.0.0", self._endpoint.state_port))
        except OSError:
            # Same-host setups may already hold the state port; the reply socket still receives a P3.12 plant.
            self._recv_sock.close()
            self._recv_sock = None
        self._running = True
        self._recv_thread = threading.Thread(target=self._recv_loop, name="SimDxlBus-recv", daemon=True)
        self._recv_thread.start()
        return True

    def close_port(self) -> None:
        self._running = False
        if self._recv_thread is not None:
            self._recv_thread.join(timeout=2 * _RECV_POLL_S + 0.5)
            self._recv_thread = None
        for sock_name in ("_send_sock", "_recv_sock"):
            sock = getattr(self, sock_name)
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
                setattr(self, sock_name, None)

    def set_baud_rate(self, baudrate: int) -> bool:  # noqa: ARG002
        return True

    def set_torque_constant(self, torque_constant: List[float]) -> None:
        with self._lock:
            self._torque_constants = list(torque_constant)

    # ---------------- Single-motor R/W ----------------

    def ping(self, id: int) -> Optional[int]:
        # Real SDK returns model_number or None (truthy/falsy).
        return _FAKE_MODEL_NUMBER if id in self._motors else None

    def send_torque_enable(self, id: int, onoff: int) -> None:
        with self._lock:
            m = self._motors.get(id)
            if m is None:
                return
            m.torque_enable = 1 if onoff else 0
        self._send_cmd_packet()

    def send_operating_mode(self, id: int, operating_mode: int) -> None:
        with self._lock:
            m = self._motors.get(id)
            if m is None:
                return
            m.op_mode = int(operating_mode)

    def send_goal_position(self, id: int, goal_position: float) -> None:
        with self._lock:
            m = self._motors.get(id)
            if m is None:
                return
            m.goal_position_rad = float(goal_position)
        self._send_cmd_packet()

    def send_goal_current(self, id: int, current: float) -> None:
        with self._lock:
            m = self._motors.get(id)
            if m is None:
                return
            m.goal_current_a = float(current)
            # During homing, current sign acts as a direction signal.
            if m.op_mode == _CURRENT_CONTROL_MODE:
                self._homing_dir[id] = _sign(current)

    def send_current(self, id: int, current: float) -> None:
        # SDK alias.
        self.send_goal_current(id, current)

    def send_torque(self, id: int, torque: float) -> None:
        with self._lock:
            self._set_goal_torque_locked(id, float(torque))

    def read_encoder(self, id: int) -> Optional[float]:
        with self._lock:
            m = self._motors.get(id)
            if m is None:
                return None
            self._advance_homing_position_locked(id)
            return _position_from_counts(_position_counts(m.present_position_rad))

    def read_operating_mode(self, id: int, use_cache: bool = False) -> Optional[int]:  # noqa: ARG002
        with self._lock:
            m = self._motors.get(id)
            return None if m is None else m.op_mode

    def read_torque_enable(self, id: int) -> Optional[int]:
        with self._lock:
            m = self._motors.get(id)
            return None if m is None else m.torque_enable

    def read_temperature(self, id: int) -> Optional[int]:
        return _TEMPERATURE_C if id in self._motors else None

    # ---------------- PID gain stubs ----------------

    def set_position_p_gain(self, id: int, p_gain: int) -> None:
        self._set_gain(id, "p_gain", p_gain)

    def set_position_i_gain(self, id: int, i_gain: int) -> None:
        self._set_gain(id, "i_gain", i_gain)

    def set_position_d_gain(self, id: int, d_gain: int) -> None:
        self._set_gain(id, "d_gain", d_gain)

    def set_position_pid_gain(self, id: int, p_gain=None, i_gain=None, d_gain=None) -> None:
        # Single-overload form only (PIDGain struct not supported).
        with self._lock:
            m = self._motors.get(id)
            if m is None:
                return
            if p_gain is not None:
                m.p_gain = int(p_gain)
            if i_gain is not None:
                m.i_gain = int(i_gain)
            if d_gain is not None:
                m.d_gain = int(d_gain)

    def get_position_p_gain(self, id: int) -> Optional[int]:
        return self._get_gain(id, "p_gain")

    def get_position_i_gain(self, id: int) -> Optional[int]:
        return self._get_gain(id, "i_gain")

    def get_position_d_gain(self, id: int) -> Optional[int]:
        return self._get_gain(id, "d_gain")

    def get_position_pid_gain(self, id: int) -> Optional[Tuple[int, int, int]]:
        with self._lock:
            m = self._motors.get(id)
            return None if m is None else (m.p_gain, m.i_gain, m.d_gain)

    def _set_gain(self, id: int, attr: str, value: int) -> None:
        with self._lock:
            m = self._motors.get(id)
            if m is not None:
                setattr(m, attr, int(value))

    def _get_gain(self, id: int, attr: str) -> Optional[int]:
        with self._lock:
            m = self._motors.get(id)
            return None if m is None else getattr(m, attr)

    # ---------------- Group ops ----------------

    def group_fast_sync_read(
        self, ids: List[int], addr: int, length: int
    ) -> Optional[List[Tuple[int, int]]]:
        """Raw register values as the SDK returns them (``(int)getData``): present current, velocity and
        position, torque enable, operating mode and temperature; 0 for any other register."""
        with self._lock:
            out = [(i, self._raw_register_locked(i, addr, length)) for i in ids if i in self._motors]
        return out or None

    def group_fast_sync_read_encoder(
        self, ids: List[int]
    ) -> Optional[List[Tuple[int, float]]]:
        out: List[Tuple[int, float]] = []
        with self._lock:
            for i in ids:
                m = self._motors.get(i)
                if m is None:
                    continue
                self._advance_homing_position_locked(i)
                out.append((i, _position_from_counts(_position_counts(m.present_position_rad))))
        return out if out else None

    def group_fast_sync_read_operating_mode(
        self, ids: List[int], use_cache: bool = False  # noqa: ARG002
    ) -> Optional[List[Tuple[int, int]]]:
        with self._lock:
            return [(i, self._motors[i].op_mode) for i in ids if i in self._motors] or None

    def group_fast_sync_read_torque_enable(
        self, ids: List[int]
    ) -> Optional[List[Tuple[int, int]]]:
        with self._lock:
            return [(i, self._motors[i].torque_enable) for i in ids if i in self._motors] or None

    def get_motor_states(self, ids: List[int]):
        """Returns a list compatible with ``rby1_sdk.DynamixelBus.MotorState``, in the robot's units and
        resolution; ``torque`` is 0.0 because the SDK does not fill it either."""
        out = []
        with self._lock:
            for i in ids:
                m = self._motors.get(i)
                if m is None:
                    continue
                out.append((i, _FakeMotorState(
                    torque_enable=bool(m.torque_enable),
                    position=_position_from_counts(_position_counts(m.present_position_rad)),
                    velocity=_velocity_from_counts(_velocity_counts(self._present_velocity_locked(m))),
                    current=_current_from_counts(_current_counts(self._present_current_locked(i, m))),
                    torque=0.0,
                    temperature=_TEMPERATURE_C,
                )))
        return out if out else None

    def group_sync_write_torque_enable(self, *args) -> None:
        """Supports both overloads::

            group_sync_write_torque_enable([(id, on), ...])
            group_sync_write_torque_enable([id, ...], on)
        """
        if len(args) == 1:
            pairs = args[0]
        elif len(args) == 2:
            ids, enable = args
            pairs = [(i, enable) for i in ids]
        else:
            raise TypeError("group_sync_write_torque_enable: bad arity")
        with self._lock:
            for id_, on in pairs:
                m = self._motors.get(id_)
                if m is not None:
                    m.torque_enable = 1 if on else 0
        self._send_cmd_packet()

    def group_sync_write_operating_mode(self, pairs) -> None:
        with self._lock:
            for id_, mode in pairs:
                m = self._motors.get(id_)
                if m is not None:
                    m.op_mode = int(mode)

    def group_sync_write_send_position(self, pairs) -> None:
        with self._lock:
            for id_, pos in pairs:
                m = self._motors.get(id_)
                if m is not None:
                    m.goal_position_rad = float(pos)
        self._send_cmd_packet()

    def group_sync_write_send_torque(self, pairs) -> None:
        with self._lock:
            for id_, tau in pairs:
                self._set_goal_torque_locked(id_, float(tau))

    def send_vibration(self, id: int, vibration: int) -> None:  # noqa: ARG002
        # Leader-arm haptics — no-op in simulation.
        return

    def read_button_status(self, id: int):  # noqa: ARG002
        # Leader-arm trigger — not modelled in simulation.
        return None

    # ---------------- Internal helpers ----------------

    def _torque_constant_locked(self, id: int) -> float:
        # The SDK divides by it; a missing or non-positive value would make its current meaningless, so 1 stands in.
        kt = self._torque_constants[id] if id < len(self._torque_constants) else 1.0
        return kt if kt > 0.0 else 1.0

    def _set_goal_torque_locked(self, id: int, torque: float) -> None:
        m = self._motors.get(id)
        if m is None:
            return
        m.goal_torque_nm = torque
        # As the SDK's SendTorque: the register it writes is the goal current, torque / torque constant.
        m.goal_current_a = torque / self._torque_constant_locked(id)
        if m.op_mode == _CURRENT_CONTROL_MODE:
            self._homing_dir[id] = _sign(torque)

    def _present_velocity_locked(self, m: _MotorState) -> float:
        # The fake homing ramp moves per read, not per time; it has no meaningful speed.
        return m.present_velocity_rad_s if m.op_mode == _CURRENT_BASED_POSITION_CONTROL_MODE else 0.0

    def _present_current_locked(self, id: int, m: _MotorState) -> float:
        if not m.torque_enable:
            return 0.0
        if m.op_mode == _CURRENT_CONTROL_MODE:
            # Homing pushes against the fake end stop, where a stalled motor draws its goal current.
            return m.goal_current_a
        return m.present_torque_nm / self._torque_constant_locked(id)

    def _raw_register_locked(self, id: int, addr: int, length: int) -> int:
        m = self._motors[id]
        match (addr, length):
            case (self.AddrPresentCurrent, 2):
                return _current_counts(self._present_current_locked(id, m)) & 0xFFFF
            case (self.AddrPresentVelocity, 4):
                return _as_int32(_velocity_counts(self._present_velocity_locked(m)))
            case (self.AddrPresentPosition, 4):
                self._advance_homing_position_locked(id)
                return _as_int32(_position_counts(m.present_position_rad))
            case (self.AddrTorqueEnable, 1):
                return m.torque_enable
            case (self.AddrOperatingMode, 1):
                return m.op_mode
            case (self.AddrCurrentTemperature, 1):
                return _TEMPERATURE_C
        return 0

    def _advance_homing_position_locked(self, id: int) -> None:
        """Ramp ``present_position`` one step toward the fake homing limit."""
        m = self._motors[id]
        if m.op_mode != _CURRENT_CONTROL_MODE:
            return
        d = self._homing_dir[id]
        if d > 0:
            m.present_position_rad = min(
                m.present_position_rad + RB_GRIPPER_HOMING_STEP_RAD,
                RB_GRIPPER_HOME_MAX_RAD,
            )
        elif d < 0:
            m.present_position_rad = max(
                m.present_position_rad - RB_GRIPPER_HOMING_STEP_RAD,
                RB_GRIPPER_HOME_MIN_RAD,
            )

    def _send_cmd_packet(self) -> None:
        """Snapshot under the lock, build the packet, then send outside the lock."""
        if self._send_sock is None:
            return

        with self._lock:
            m0, m1 = self._motors[0], self._motors[1]
            te0, te1 = m0.torque_enable, m1.torque_enable
            # The fake calibration is fixed, so goal_position always lies in
            # [RB_GRIPPER_HOME_MIN_RAD, RB_GRIPPER_HOME_MAX_RAD] after homing.
            c0 = _closeness_from_rad(m0.goal_position_rad)
            c1 = _closeness_from_rad(m1.goal_position_rad)

        # Always homed: the fake calibration is fixed.
        flags = protocol.CommandFlag.HOMED | protocol.CommandFlag.REPLY_TO_SENDER
        if te0:
            flags |= protocol.CommandFlag.LEFT_TORQUE_ENABLE
        if te1:
            flags |= protocol.CommandFlag.RIGHT_TORQUE_ENABLE
        try:
            self._send_sock.sendto(protocol.encode_command(flags, c0, c1),
                                   (self._endpoint.host, self._endpoint.cmd_port))
        except OSError:
            pass

    def _recv_loop(self) -> None:
        selector = selectors.DefaultSelector()
        for sock in (self._send_sock, self._recv_sock):
            if sock is not None:
                selector.register(sock, selectors.EVENT_READ)
        buf = bytearray(protocol.MAX_PACKET_SIZE)
        try:
            while self._running:
                for key, _ in selector.select(timeout=_RECV_POLL_S):
                    try:
                        n, _ = key.fileobj.recvfrom_into(buf)
                    except OSError:
                        continue
                    state = protocol.decode_state(buf, n)
                    if state is not None:
                        self._apply_state(state)
        finally:
            selector.close()

    def _apply_state(self, state: protocol.GripperState) -> None:
        # Only meaningful in position control mode (homing uses its own ramp).
        with self._lock:
            for motor_id, closeness, rate, force in ((0, state.left_closeness, state.left_rate, state.left_force),
                                                     (1, state.right_closeness, state.right_rate, state.right_force)):
                m = self._motors[motor_id]
                if m.op_mode != _CURRENT_BASED_POSITION_CONTROL_MODE:
                    continue
                m.present_position_rad = _rad_from_closeness(closeness)
                # rad = max - closeness * span: closing (rate > 0) turns the motor negative, and the closing force
                # is held by a negative motor torque (force * travel = torque * angle).
                m.present_velocity_rad_s = -rate * _SPAN_RAD
                m.present_torque_nm = -force * _METER_PER_RAD


# Backwards-compatible Isaac Sim side server name. New code should import
# RbGripperServer through the gripper_servers package.
SimGripperServer = RbGripperServer

__all__ = [
    "GripperEndpoint",
    "SimDynamixelBus",
    "SimGripperServer",
    "closeness_to_finger_meter",
    "finger_meter_to_closeness",
]


# ============================================================
# Closeness / radian conversions
# ============================================================

def _sign(x: float) -> int:
    if x > 1e-9:
        return 1
    if x < -1e-9:
        return -1
    return 0


def _closeness_from_rad(rad: float) -> float:
    """Fake calibration: max_rad = open (closeness 0), min_rad = closed (1)."""
    if _SPAN_RAD <= 0:
        return 0.0
    c = (RB_GRIPPER_HOME_MAX_RAD - float(rad)) / _SPAN_RAD
    return min(1.0, max(0.0, c))


def _rad_from_closeness(c: float) -> float:
    return RB_GRIPPER_HOME_MAX_RAD - float(c) * _SPAN_RAD


# ============================================================
# Dynamixel register resolution (as rby1_sdk converts it)
# ============================================================

def _counts(value: float, unit: float) -> int:
    return int(round(value / unit)) if math.isfinite(value) else 0


def _position_counts(rad: float) -> int:
    return _counts(rad, _RAD_PER_POSITION_COUNT)


def _velocity_counts(rad_s: float) -> int:
    return _counts(rad_s, _RAD_S_PER_VELOCITY_COUNT)


def _current_counts(ampere: float) -> int:
    # Present Current is a 2-byte register: the motor saturates there.
    return max(_INT16_MIN, min(_INT16_MAX, _counts(ampere, _AMPERE_PER_CURRENT_COUNT)))


def _position_from_counts(counts: int) -> float:
    return counts / 4096.0 * 2.0 * _SDK_PI


def _velocity_from_counts(counts: int) -> float:
    return counts * 0.229 * 2.0 * _SDK_PI / 60.0


def _current_from_counts(counts: int) -> float:
    return counts / 1000.0 * 2.69


def _as_int32(value: int) -> int:
    value &= 0xFFFFFFFF
    return value - (1 << 32) if value & 0x80000000 else value
