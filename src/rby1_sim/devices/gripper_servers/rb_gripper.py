# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""UDP command/state server for the Rainbow Robotics two-finger gripper (protocol: :mod:`..rb_gripper_protocol`)."""
from __future__ import annotations

import socket
import struct
import threading
import time
from collections.abc import Collection
from pathlib import Path
from typing import Dict, Final, Optional, Sequence

import numpy as np

from rby1_sim.common.constants import (
    GRIPPER_CMD_PORT,
    GRIPPER_HOST,
    GRIPPER_STATE_PORT,
)
from rby1_sim.devices import rb_gripper_protocol as protocol
from rby1_sim.devices.gripper_servers.base import BaseGripperServer, GripperJointState


# Fake homing range for SimDynamixelBus (emulates motor radian span at ~+/-45 deg).
RB_GRIPPER_HOME_MIN_RAD: Final[float] = -0.785398
RB_GRIPPER_HOME_MAX_RAD: Final[float] = +0.785398
RB_GRIPPER_HOMING_STEP_RAD: Final[float] = 0.1

# Finger prismatic joint travel. The v1.2 gripper URDF opens at -0.05 m (closed at
# 0.0 m); the v1.3 built-in gripper opens at +0.05 m, selected with ``open_sign``.
RB_GRIPPER_FINGER_TRAVEL_M: Final[float] = 0.05


def closeness_to_finger_meter(closeness: float, open_sign: float = -1.0) -> float:
    """0 (open) -> open_sign * 0.05 m, 1 (closed) -> 0.0 m."""
    c = max(0.0, min(1.0, float(closeness)))
    return open_sign * RB_GRIPPER_FINGER_TRAVEL_M * (1.0 - c)


def finger_meter_to_closeness(meter: float, open_sign: float = -1.0) -> float:
    """Inverse of :func:`closeness_to_finger_meter`."""
    return max(0.0, min(1.0, 1.0 - open_sign * float(meter) / RB_GRIPPER_FINGER_TRAVEL_M))


def finger_speed_to_closeness_rate(meter_per_s: float, open_sign: float = -1.0) -> float:
    """Finger joint speed [m/s] as closeness per second (positive while closing); the derivative of the above."""
    return -open_sign * float(meter_per_s) / RB_GRIPPER_FINGER_TRAVEL_M


def finger_effort_to_closing_force(effort_n: float, open_sign: float = -1.0) -> float:
    """Joint force along the finger axis [N] as force along the closing direction (closing is ``-open_sign``)."""
    return -open_sign * float(effort_n)


LOOPBACK_HOST: Final[str] = "127.0.0.1"
_ROUTE_TABLE = Path("/proc/net/route")
_RTF_GATEWAY = 0x2


def default_gateways(route_table: Path = _ROUTE_TABLE) -> frozenset[str]:
    """IPv4 default gateways of this network namespace. In a bridge-network container that is the host."""
    try:
        lines = route_table.read_text(encoding="ascii").splitlines()[1:]
    except OSError:
        return frozenset()
    gateways = set()
    for line in lines:
        fields = line.split()
        if len(fields) < 4 or fields[1] != "00000000" or not int(fields[3], 16) & _RTF_GATEWAY:
            continue
        # The kernel prints the address as a host-order (little-endian) hex word.
        gateways.add(socket.inet_ntoa(struct.pack("<I", int(fields[2], 16))))
    return frozenset(gateways)


def _resolve_ipv4(host: str) -> str:
    # Once at start: the container's host gateway is a name (/etc/hosts), and a name in sendto would be looked up
    # on every plant step.
    try:
        return socket.gethostbyname(host)
    except OSError:
        return host


class RbGripperServer(BaseGripperServer):
    """Receive rb_gripper commands from ``SimDynamixelBus`` over UDP and send the finger state back.

    The state goes to the sender of the latest command (P3.12): to its source port when the command asks for a
    reply (``CommandFlag.REPLY_TO_SENDER``), otherwise to its source address at ``state_send_port``. Inside a
    session container the source address is the bridge gateway, which is the host, so neither side needs a fixed
    address. Until the first command arrives the state goes to ``state_send_host``.

    Only a trusted sender moves the state stream: loopback, ``state_send_host`` and the default gateway (the host
    of a bridge-network container), or ``trusted_reply_hosts`` when given. With host networking the command port
    is reachable from the LAN, and an untrusted sender must not point the 500 Hz stream at a third address; its
    commands still apply, as before P3.12.
    """

    name = "rb_gripper"
    JOINT_NAMES = ("gripper_finger_l1", "gripper_finger_r1")

    def __init__(
        self,
        *,
        cmd_bind_host: str = "0.0.0.0",
        cmd_bind_port: int = GRIPPER_CMD_PORT,
        state_send_host: str = GRIPPER_HOST,
        state_send_port: int = GRIPPER_STATE_PORT,
        open_sign: float = -1.0,
        trusted_reply_hosts: Collection[str] | None = None,
    ) -> None:
        self._open_sign = float(open_sign)
        self._configured_reply_hosts = None if trusted_reply_hosts is None else frozenset(trusted_reply_hosts)
        self._reply_hosts: frozenset[str] = frozenset()
        self._ignored_sender_reported = False
        self._cmd_addr = (cmd_bind_host, cmd_bind_port)
        self._state_host = state_send_host
        self._state_port = int(state_send_port)
        self._state_addr = (state_send_host, self._state_port)

        self._lock = threading.Lock()
        self._left_closeness: float = 0.0
        self._right_closeness: float = 0.0
        self._left_torque_enable: bool = False
        self._right_torque_enable: bool = False
        self._homed: bool = False
        self._last_rx_time: float = 0.0
        # Written by the receive thread, read on the plant's step; a tuple swap is atomic under the GIL.
        self._reply_addr: Optional[tuple[str, int]] = None
        # (homed, left closeness, right closeness) of the latest command, swapped in whole by the receive thread, so a
        # physics loop reads it without the lock (finger_targets_into).
        self._command_snapshot: tuple[bool, float, float] = (False, 0.0, 0.0)

        self._recv_sock: Optional[socket.socket] = None
        self._send_sock: Optional[socket.socket] = None
        self._recv_thread: Optional[threading.Thread] = None
        self._running = False
        self._state_buffer = bytearray(protocol.STATE_WITH_DYNAMICS.size)

    def controlled_joint_names(self) -> Sequence[str]:
        return self.JOINT_NAMES

    @property
    def command_address(self) -> tuple[str, int]:
        """The bound command socket (its real port when ``cmd_bind_port`` was 0), or the configured one."""
        return self._recv_sock.getsockname() if self._recv_sock is not None else self._cmd_addr

    @property
    def state_destination(self) -> tuple[str, int]:
        """Where the next state packet goes."""
        return self._reply_addr or self._state_addr

    @property
    def trusted_reply_hosts(self) -> frozenset[str]:
        """Senders that may move the state stream (known once started)."""
        return self._reply_hosts

    def start(self) -> None:
        if self._running:
            return
        self._state_addr = (_resolve_ipv4(self._state_host), self._state_port)
        self._reply_hosts = (self._configured_reply_hosts if self._configured_reply_hosts is not None
                             else frozenset({LOOPBACK_HOST, self._state_addr[0]}) | default_gateways())
        self._recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._recv_sock.bind(self._cmd_addr)
        # Replies leave from the command socket, so a client that asked for them sees the address it sent to.
        self._send_sock = self._recv_sock
        self._running = True
        self._recv_thread = threading.Thread(
            target=self._recv_loop, name="RbGripperServer-recv", daemon=True
        )
        self._recv_thread.start()
        print(f"[RbGripperServer] cmd recv <- {self._cmd_addr[0]}:{self._cmd_addr[1]}, state send -> sender of the "
              f"latest command from {', '.join(sorted(self._reply_hosts))} (until then "
              f"{self._state_host}:{self._state_port})")

    def close(self) -> None:
        self._running = False
        if self._recv_sock is not None:
            try:
                self._recv_sock.close()
            except OSError:
                pass
        self._recv_sock = None
        self._send_sock = None
        if self._recv_thread is not None:
            self._recv_thread.join(timeout=0.5)
            self._recv_thread = None

    def get_targets(self) -> Dict[str, float]:
        """Latest command snapshot. Closeness values are clipped to [0, 1]."""
        with self._lock:
            return {
                "left": self._left_closeness,
                "right": self._right_closeness,
                "left_torque_enable": self._left_torque_enable,
                "right_torque_enable": self._right_torque_enable,
                "homed": self._homed,
                "last_rx_time": self._last_rx_time,
            }

    def get_target_positions(
        self,
        current_positions: Optional[np.ndarray],
        simulation_time: float,
    ) -> Optional[np.ndarray]:
        cmd = self.get_targets()
        if not cmd["homed"]:
            return None
        left_m = closeness_to_finger_meter(cmd["left"], self._open_sign)
        right_m = closeness_to_finger_meter(cmd["right"], self._open_sign)
        return np.array([left_m, right_m], dtype=np.float64)

    def finger_targets_into(self, out: np.ndarray) -> bool:
        """Write the latest command's finger targets [m] (left, right) into ``out``; False until the client homes.

        The physics loop's variant of :meth:`get_target_positions`: no lock and no new container per call.
        """
        homed, left, right = self._command_snapshot
        if not homed:
            return False
        out[0] = closeness_to_finger_meter(left, self._open_sign)
        out[1] = closeness_to_finger_meter(right, self._open_sign)
        return True

    def publish_finger_state(self, positions: np.ndarray, velocities: np.ndarray, efforts: np.ndarray,
                             simulation_time: float) -> None:
        """:meth:`publish_joint_state` of the two fingers from the engine's own buffers, without state objects."""
        sock = self._send_sock
        if sock is None:
            return
        sign = self._open_sign
        size = protocol.pack_dynamics_state_into(
            self._state_buffer,
            finger_meter_to_closeness(positions[0], sign), finger_meter_to_closeness(positions[1], sign),
            float(simulation_time),
            finger_speed_to_closeness_rate(velocities[0], sign), finger_speed_to_closeness_rate(velocities[1], sign),
            finger_effort_to_closing_force(efforts[0], sign), finger_effort_to_closing_force(efforts[1], sign))
        self._send_packet(sock, size)

    def publish_state(self, current_positions: np.ndarray, simulation_time: float) -> None:
        self.publish_joint_state(GripperJointState(positions=current_positions, simulation_time=simulation_time))

    def publish_joint_state(self, state: GripperJointState) -> None:
        if len(state.positions) < 2:
            return
        sign = self._open_sign
        rates = forces = (0.0, 0.0)
        if state.velocities is not None and len(state.velocities) >= 2:
            rates = tuple(finger_speed_to_closeness_rate(v, sign) for v in state.velocities[:2])
        if state.efforts is not None and len(state.efforts) >= 2:
            forces = tuple(finger_effort_to_closing_force(f, sign) for f in state.efforts[:2])
        self._send_state(protocol.GripperState(
            finger_meter_to_closeness(state.positions[0], sign),
            finger_meter_to_closeness(state.positions[1], sign),
            float(state.simulation_time),
            rates[0], rates[1], forces[0], forces[1], has_dynamics=True,
        ))

    def set_present(self, left_closeness: float, right_closeness: float, sim_time: float) -> None:
        """Send a position-only state (dynamics zero); kept for callers from before P3.12."""
        self._send_state(protocol.GripperState(
            float(np.clip(left_closeness, 0.0, 1.0)), float(np.clip(right_closeness, 0.0, 1.0)), float(sim_time),
        ))

    def _send_state(self, state: protocol.GripperState) -> None:
        sock = self._send_sock
        if sock is None:
            return
        self._send_packet(sock, protocol.pack_state_into(self._state_buffer, state))

    def _send_packet(self, sock: socket.socket, size: int) -> None:
        try:
            sock.sendto(memoryview(self._state_buffer)[:size], self.state_destination)
        except OSError:
            pass

    def _recv_loop(self) -> None:
        sock = self._recv_sock
        if sock is None:
            return
        buf = bytearray(protocol.MAX_PACKET_SIZE)
        while self._running:
            try:
                n, sender = sock.recvfrom_into(buf)
            except OSError:
                break
            command = protocol.decode_command(buf, n)
            if command is None:
                continue
            flags = command.flags
            with self._lock:
                self._homed = bool(flags & protocol.CommandFlag.HOMED)
                self._left_torque_enable = bool(flags & protocol.CommandFlag.LEFT_TORQUE_ENABLE)
                self._right_torque_enable = bool(flags & protocol.CommandFlag.RIGHT_TORQUE_ENABLE)
                self._left_closeness = float(np.clip(command.left_closeness, 0.0, 1.0))
                self._right_closeness = float(np.clip(command.right_closeness, 0.0, 1.0))
                self._last_rx_time = time.monotonic()
                self._command_snapshot = (self._homed, self._left_closeness, self._right_closeness)
            self._follow_sender(sender, flags)

    def _follow_sender(self, sender: tuple[str, int], flags: protocol.CommandFlag) -> None:
        if sender[0] not in self._reply_hosts:
            if not self._ignored_sender_reported:
                self._ignored_sender_reported = True
                print(f"[RbGripperServer] command from {sender[0]} applied, but the state keeps going to "
                      f"{self.state_destination[0]}: the sender is not a trusted reply address")
            return
        self._reply_addr = sender if flags & protocol.CommandFlag.REPLY_TO_SENDER else (sender[0], self._state_port)
