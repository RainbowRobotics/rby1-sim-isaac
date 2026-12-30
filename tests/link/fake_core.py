# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""A fake rby1 Core for lockstep tests (P1.07): the Core side of the UDP link in a thread, on ephemeral ports."""
from __future__ import annotations

import socket
import threading
import time
from collections import deque
from collections.abc import Iterator
from contextlib import contextmanager
from typing import TYPE_CHECKING

import numpy as np

from rby1_sim.common import rt_protocol as rt
from rby1_sim.common.udp_link import LockstepTimeouts, RBY1UdpBridge

if TYPE_CHECKING:  # typing.Self needs Python 3.11; the package still supports 3.10
    from typing_extensions import Self

DOF = 26
# Never sent to: the link needs a state address before the fake Core exists, and gets the real one right after.
_PLACEHOLDER_STATE_ADDRESS = ("127.0.0.1", 9)


class FakeCore:
    """Core's side of the link in a thread: one command per state it accepts, like Core 0.12.0.

    ``start_after_s`` binds late (states sent before are lost, as with a Core that is not up yet),
    ``answer_states`` stops answering after that many states, ``stall_after``/``stall_s`` sleeps once
    without reading (states queue in the socket), ``command_dof`` answers for another joint count and
    ``core_dof`` ignores states of another count, as Core logs "DoF 불일치" and sends nothing.
    ``tick_s`` is the compute time of every tick, and ``name_answered_state`` puts the time of the answered
    state into every target, so a test can tell which state a command answers (see :func:`answered_state_time`).
    ``fall_behind_after`` withholds the answer to that state until the next datagram (normally the plant's
    resend) and from then on answers each datagram with the oldest unanswered state: the answers to a resent
    state reach the plant one by one after it took the first, without depending on thread timing.
    """

    def __init__(self, command_address, *, start_after_s=0.0, answer_states=None, stall_after=None, stall_s=0.0,
                 command_dof=DOF, core_dof=DOF, tick_s=0.0, name_answered_state=False, fall_behind_after=None):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.05)
        self.address = self.sock.getsockname()
        self._command_address = command_address
        self._start_after_s = start_after_s
        self._answer_states = answer_states
        self._stall_after = stall_after
        self._stall_s = stall_s
        self._core_dof = core_dof
        self._tick_s = tick_s
        self._name_answered_state = name_answered_state
        self._fall_behind_after = fall_behind_after
        self._unanswered: deque[float] = deque()  # times of accepted states, oldest first
        self._encoder = rt.CommandPacketEncoder(command_dof)
        self._zeros = np.zeros(command_dof)
        self.received: list[bytes] = []  # every datagram that reached the socket, in order
        self.answered = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def __enter__(self) -> Self:
        self._thread.start()
        return self

    def __exit__(self, *exc) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)
        self.sock.close()

    def _run(self) -> None:
        started = time.monotonic()
        while not self._stop.is_set():
            try:
                data = self.sock.recv(65535)
            except TimeoutError:
                continue
            if time.monotonic() - started < self._start_after_s:
                continue  # not "bound" yet: the datagram is lost
            self.received.append(data)
            state = rt.parse_robot_state_packet(data)
            if state is None or len(state.position) != self._core_dof:
                continue
            if self._answer_states is not None and self.answered >= self._answer_states:
                continue
            if self._stall_after is not None and self.answered == self._stall_after:
                self._stall_after = None
                time.sleep(self._stall_s)
            self._unanswered.append(state.t)
            if self._fall_behind_after is not None and self.answered == self._fall_behind_after:
                self._fall_behind_after = None
                continue
            if self._tick_s > 0.0:
                time.sleep(self._tick_s)
            answered_t = self._unanswered.popleft()
            target = np.full(len(self._zeros), answered_t) if self._name_answered_state else self._zeros
            command = self._encoder.encode(np.zeros(len(self._zeros), dtype=bool), target,
                                           np.full(len(self._zeros), 10, dtype=np.uint32), self._zeros, False)
            self.sock.sendto(bytes(command), self._command_address)
            self.answered += 1


def answered_state_time(command) -> float:
    """The time of the state a command of a ``name_answered_state`` fake Core answers."""
    return float(command.target[0])


@contextmanager
def core_linked_plant(timeouts: LockstepTimeouts, *, inline_recv: bool = True,
                      **core_options) -> Iterator[tuple[RBY1UdpBridge, FakeCore]]:
    """A plant link and a running fake Core that answers it (``core_options``: see :class:`FakeCore`)."""
    link = RBY1UdpBridge(*_PLACEHOLDER_STATE_ADDRESS, 0, inline_recv=inline_recv, cmd_recv_ip="127.0.0.1",
                         lockstep=timeouts)
    try:
        with FakeCore(link.command_recv_address, **core_options) as core:
            link.state_send_addr = core.address
            yield link, core
    finally:
        link.close()
