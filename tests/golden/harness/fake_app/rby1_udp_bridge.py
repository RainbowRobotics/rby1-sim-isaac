# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""In-memory stand-in for the 4bb8828 bridge: same module globals and the methods record_entry patches or calls.

A fake Core answers every state it receives with one command, but it misses the
very first state, as a real Core that is not bound yet does.
"""
from __future__ import annotations

import numpy as np

from udp_protocol import build_robot_state_packet, parse_robot_command_packet
from rby1_sim.common import rt_protocol


class _FakeSendSocket:
    def __init__(self, bridge: "RBY1UdpBridge") -> None:
        self._bridge = bridge

    def sendto(self, data: bytes, _addr) -> None:
        self._bridge._core_receives(data)


class RBY1UdpBridge:
    def __init__(self) -> None:
        self.state_send_addr = ("fake-core", 0)
        self._send_sock = _FakeSendSocket(self)
        self._running = True
        self._inbox: list[bytes] = []
        self._command = None
        self._command_seq = 0
        self.states_seen_by_core = 0

    def _core_receives(self, state: bytes) -> None:
        self.states_seen_by_core += 1
        if self.states_seen_by_core == 1:
            return  # lost: Core was not listening yet
        dof = state[4]
        target = np.full(dof, float(self.states_seen_by_core))
        self._inbox.append(
            bytes(rt_protocol.CommandPacketEncoder(dof).encode(
                np.zeros(dof, dtype=bool), target, np.zeros(dof, dtype=np.uint32), np.zeros(dof), False))
        )
        self._inbox.append(b"\x24\x24garbage")  # a malformed datagram the plant must reject

    def send_state(self, t, is_ready, position, velocity, current, torque) -> None:
        self._send_sock.sendto(build_robot_state_packet(t, is_ready, position, velocity, current, torque), None)

    def _drain(self) -> None:
        while self._inbox:
            result = parse_robot_command_packet(self._inbox.pop(0))
            if result is not None:
                self._command = result
                self._command_seq += 1

    def get_latest_command_with_status(self, last_seq: int = 0):
        self._drain()
        return self._command, self._command is not None and self._command_seq != last_seq, self._command_seq

    def wait_for_command_after(self, last_seq: int, timeout=None):
        self._drain()  # nothing else can arrive while this thread waits, so a real wait would only sleep
        return self._command, self._command is not None and self._command_seq != last_seq, self._command_seq
