# SPDX-FileCopyrightText: Copyright (c) 2020-2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""UDP lockstep link between the plant and rby1 Core (real-time control protocol).

The plant sends one robot state per physics tick to Core and applies the robot
command Core answers with. The wire format is the public codec
:mod:`rby1_sim.common.rt_protocol`.

Every address is a constructor argument. The defaults are the protocol ports of
the default session (state 5005, command 5006); tests and harnesses that share
a host with other sessions pass their own, or port 0 for an ephemeral one.

A datagram the codec rejects (truncated, bad CRC, trailing bytes, ...) is
counted by reason and skipped; it never stops the receive loop and never
replaces the last valid command. :meth:`RBY1UdpBridge.rejected_packet_counts`
returns the counts. A well-formed command for another joint count is rejected
only when the link is given ``expected_dof``; without it, any ``N`` is accepted,
as the earlier bridge did, and the consumer must check the width itself.

A received command is a :class:`LinkCommand`: the five
:class:`~rby1_sim.common.rt_protocol.RobotCommand` fields, then ``kp`` and
``kd``, which are always ``None`` (see :class:`LinkCommand`).

Two receive modes, both kept from the earlier bridge:

- inline (default): the simulation thread reads the socket itself while it
  waits for the next command, so a lockstep tick has no thread handoff;
- threaded (``inline_recv=False`` or ``RBY1_UDP_INLINE_RECV=0``): a background
  thread receives and wakes the simulation thread through a condition variable.

Lockstep (P1.07, DEC-07): once a state is out, the plant never steps without a
new command. :meth:`RBY1UdpBridge.wait_for_lockstep_command` blocks for it and,
while it waits, resends the identical bytes of the last state (Core may not be
bound yet, or a datagram was lost), prints a ``waiting for rby1 core`` line every
few seconds, and raises :class:`~rby1_sim.common.errors.PeerLostError` (exit 5)
when Core does not answer in time: :class:`LockstepTimeouts` holds the limits.
The timers run only while the plant waits, so a paused simulation never times out.

``build_robot_state_packet`` and ``parse_robot_command_packet`` are looked up as
module globals on every call, so the P0 golden recorder (tools/golden) can wrap
them without touching this module. A resend sends the cached bytes again through
:meth:`RBY1UdpBridge.resend_state`, never through the builder, so a recorder
counts it as a resend and not as a new state tick.
"""
from __future__ import annotations

import math
import os
import select
import socket
import threading
import time
from dataclasses import dataclass
from typing import NamedTuple

import numpy as np

from rby1_sim.common.errors import PeerLostError
from rby1_sim.common.rt_protocol import (
    PacketCheck,
    PacketKind,
    build_robot_state_packet,
    parse_robot_command_packet,
    validate,
)

__all__ = [
    "DEFAULT_COMMAND_PORT",
    "DEFAULT_STATE_PORT",
    "WAITING_FOR_CORE_MARKER",
    "LinkCommand",
    "LockstepTimeouts",
    "RBY1UdpBridge",
]

# Ports of the default session (docs/decisions.md, port allocation). Harnesses never bind them.
DEFAULT_STATE_PORT = 5005
DEFAULT_COMMAND_PORT = 5006

# The largest UDP payload: a longer datagram cannot exist, so an oversized packet arrives whole and the codec
# rejects it by its length instead of the kernel truncating it into something that might look valid.
_RECV_BUFFER_SIZE = 65535

# Start of every line the link prints while it waits for Core; launch scripts and harnesses wait for it to know the
# plant is up (it no longer steps, so it no longer prints the step-rate line, until Core answers).
WAITING_FOR_CORE_MARKER = "[RBY1UdpBridge] waiting for rby1 core"


@dataclass(frozen=True)
class LockstepTimeouts:
    """Limits of :meth:`RBY1UdpBridge.wait_for_lockstep_command` in seconds (DEC-07); timers run only while waiting.

    The defaults are the published behaviour. Tests pass shorter ones; the profile has no keys for them.
    """

    # First resend of the last state when no command arrived (DEC-07: about 20 ms).
    resend_after_s: float = 0.02
    # The resend interval doubles up to this. Core 0.12.0 runs one control tick per state datagram it receives, so a
    # fixed 20 ms period would queue 150 ticks on the same state during a 3 s Core stall; the backoff keeps it to a
    # dozen while still answering a Core that binds late within a third of a second.
    resend_max_interval_s: float = 0.32
    # A "waiting for rby1 core" line this often while waiting.
    status_interval_s: float = 5.0
    # Waiting for the first command after the first state (Core not started yet). Long enough to start Core by hand.
    startup_timeout_s: float = 300.0
    # Waiting for a later command: Core exited or froze (DEC-07 counts 10 s of waiting).
    core_lost_timeout_s: float = 10.0

    def __post_init__(self) -> None:
        for name in ("resend_after_s", "resend_max_interval_s", "status_interval_s", "startup_timeout_s",
                     "core_lost_timeout_s"):
            value = getattr(self, name)
            # bool is an int subclass: True would silently mean 1 s.
            is_seconds = isinstance(value, (int, float)) and not isinstance(value, bool)
            if not (is_seconds and math.isfinite(value) and value > 0.0):
                raise ValueError(f"LockstepTimeouts.{name} must be a positive finite number of seconds, not {value!r}")
        if self.resend_max_interval_s < self.resend_after_s:
            raise ValueError("LockstepTimeouts.resend_max_interval_s must not be shorter than resend_after_s")


class LinkCommand(NamedTuple):
    """A received robot command: the fields of :class:`~rby1_sim.common.rt_protocol.RobotCommand`, then kp, kd.

    ``kp`` and ``kd`` are always ``None``: the protocol has no PID gains, and the public codec rejects a packet
    that carries them. They keep the seven-field shape the 0.12.0 bridge returned, so code that unpacks seven
    fields through the deprecated flat module ``rby1_udp_bridge`` keeps working for the deprecation window
    (DEC-16). They are removed together with the flat modules (``rby1_sim._compat.FLAT_MODULES_REMOVED_IN``);
    new code reads the fields by name.
    """

    mode: np.ndarray  # bool[N], True = velocity target
    target: np.ndarray  # float64[N]
    feedback_gain: np.ndarray  # uint32[N]
    feedforward_torque: np.ndarray  # float64[N]
    finished: bool
    kp: None = None
    kd: None = None


class RBY1UdpBridge:
    """UDP link between the plant (Isaac Sim) and rby1 Core.

    Plant side of the protocol:
      - sends RobotState packets to ``(state_send_ip, state_send_port)``;
      - receives RobotCommand packets on ``(cmd_recv_ip, cmd_recv_port)``.

    A received command is a :class:`LinkCommand`:
    ``(mode, target, feedback_gain, feedforward_torque, finished, kp=None, kd=None)``.
    """

    def __init__(
        self,
        state_send_ip: str = "127.0.0.1",
        state_send_port: int = DEFAULT_STATE_PORT,
        cmd_recv_port: int = DEFAULT_COMMAND_PORT,
        inline_recv: bool | None = None,
        *,
        cmd_recv_ip: str = "0.0.0.0",
        expected_dof: int | None = None,
        lockstep: LockstepTimeouts | None = None,
    ):
        """Open both sockets and bind the command port.

        ``cmd_recv_port=0`` binds an ephemeral port; :attr:`command_recv_address`
        tells which. ``expected_dof`` rejects commands for another joint count;
        ``None`` accepts any ``N``, as the earlier bridge did, so a well-formed
        command of the wrong width reaches the consumer. ``lockstep`` sets the
        limits of :meth:`wait_for_lockstep_command` (default: DEC-07).
        """
        self.state_send_addr = (state_send_ip, state_send_port)
        self._expected_dof = expected_dof
        self._lockstep = LockstepTimeouts() if lockstep is None else lockstep
        # Bytes of the last state sent, resent unchanged while the plant waits for its command.
        self._last_state_packet: bytes | None = None
        self._last_state_dof = 0
        # Written and read by the simulation thread only.
        self._state_resend_count = 0
        self._stall_count = 0

        self._send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._recv_sock.bind((cmd_recv_ip, cmd_recv_port))
        except OSError:
            self._send_sock.close()
            self._recv_sock.close()
            raise
        self._recv_sock.setblocking(False)
        self.cmd_recv_port = self._recv_sock.getsockname()[1]

        # latest received command (thread-safe)
        self._lock = threading.Lock()
        self._command_cv = threading.Condition(self._lock)
        self._command: LinkCommand | None = None
        self._command_seq = 0
        self._command_recv_time = 0.0
        self._command_ready_time = 0.0
        self._timing_wait_count = 0
        self._timing_immediate_count = 0
        self._timing_wait_total_sum = 0.0
        self._timing_wait_total_max = 0.0
        self._timing_recv_to_ready_sum = 0.0
        self._timing_recv_to_ready_max = 0.0
        self._timing_ready_to_return_sum = 0.0
        self._timing_ready_to_return_max = 0.0
        self._timing_recv_to_return_sum = 0.0
        self._timing_recv_to_return_max = 0.0

        # Written only by the receiving thread (one per mode), read by anyone: no lock needed for int slots.
        self._rejected_by_check = [0] * len(PacketCheck)
        self._rejected_total = 0

        # Inline receive (default): the simulation thread reads the socket itself while it waits for the next
        # command, which removes the receive-thread -> condition-variable handoff from every lockstep tick.
        # RBY1_UDP_INLINE_RECV=0 restores the background receive thread.
        if inline_recv is None:
            inline_recv = os.environ.get("RBY1_UDP_INLINE_RECV", "1") != "0"
        self._inline_recv = inline_recv
        self._recv_buf = bytearray(_RECV_BUFFER_SIZE)
        self._recv_view = memoryview(self._recv_buf)
        self._running = True
        self._recv_thread = None
        if not self._inline_recv:
            self._recv_thread = threading.Thread(target=self._recv_loop, daemon=True)
            self._recv_thread.start()

        print(f"[RBY1UdpBridge] State send -> {state_send_ip}:{state_send_port}")
        print(f"[RBY1UdpBridge] Command recv <- {cmd_recv_ip}:{self.cmd_recv_port}")

    @property
    def command_recv_address(self) -> tuple[str, int]:
        """Address the command socket is bound to (the real port when bound to port 0)."""
        return self._recv_sock.getsockname()

    def send_state(
        self,
        t: float,
        is_ready: np.ndarray,
        position: np.ndarray,
        velocity: np.ndarray,
        current: np.ndarray,
        torque: np.ndarray,
    ) -> None:
        """Send a RobotState packet to Core and keep its bytes for :meth:`resend_state`."""
        pkt = build_robot_state_packet(t, is_ready, position, velocity, current, torque)
        self._last_state_packet = pkt
        self._last_state_dof = len(position)
        try:
            self._send_sock.sendto(pkt, self.state_send_addr)
        except OSError:
            pass

    def resend_state(self) -> bool:
        """Send the bytes of the last state again, unchanged; False when no state was sent yet."""
        if self._last_state_packet is None:
            return False
        self._state_resend_count += 1
        try:
            self._send_sock.sendto(self._last_state_packet, self.state_send_addr)
        except OSError:
            pass
        return True

    @property
    def state_resend_count(self) -> int:
        """States resent while waiting for a command, since the link opened."""
        return self._state_resend_count

    @property
    def stall_count(self) -> int:
        """Lockstep waits that needed at least one resend (Core slower than the first resend), since the link opened."""
        return self._stall_count

    def wait_for_lockstep_command(self, last_seq: int, *, stream_started: bool) -> tuple[LinkCommand, bool, int]:
        """Block until a command newer than ``last_seq`` arrives; never return without one (DEC-07).

        Call it once a state is out. ``stream_started`` tells whether Core already answered since the
        plant (re)started: before that the wait is the start handshake and may last
        ``startup_timeout_s``, after it ``core_lost_timeout_s``. Meanwhile the last state is resent
        with backoff and a ``waiting for rby1 core`` line is printed every ``status_interval_s``.
        Raises :class:`PeerLostError` (exit 5) on timeout or when the link is closed.

        Known limit of the legacy protocol: Core answers each resend as well (Core 0.12.0 with an extra
        tick), and a command does not name the state it answers, so an answer to a resent state that
        arrives after this method returned is returned by a later call as if it answered a newer state.
        The plant then runs up to one step behind per resend until it finds several commands queued
        (``tests/link/test_lockstep.py`` pins it; the protocol-v2 ``tick_echo`` removes it).
        """
        limits = self._lockstep
        start = time.monotonic()
        if not stream_started:
            print(f"{WAITING_FOR_CORE_MARKER}: state 0 sent, no physics step until its first command")
        # Fast path: Core answers well within the first resend period.
        result = self.wait_for_command_after(last_seq, timeout=limits.resend_after_s)
        if result[1]:
            return result
        timeout = limits.core_lost_timeout_s if stream_started else limits.startup_timeout_s
        deadline = start + timeout
        next_status = start + limits.status_interval_s
        interval = limits.resend_after_s
        next_resend = start + interval
        resends = 0
        reported = False
        while True:
            if not self._running:
                raise PeerLostError("the UDP link to rby1 core was closed while waiting for a command")
            now = time.monotonic()
            if now >= deadline:
                raise PeerLostError(self._core_lost_message(stream_started, timeout))
            if now >= next_status:
                print(self._waiting_message(stream_started, now - start, timeout))
                reported = True
                next_status += limits.status_interval_s
            if now >= next_resend:
                self.resend_state()
                resends += 1
                if resends == 1:
                    self._stall_count += 1
                interval = min(2.0 * interval, limits.resend_max_interval_s)
                next_resend = now + interval
            result = self.wait_for_command_after(last_seq, timeout=max(0.0, min(next_resend, next_status, deadline)
                                                                       - time.monotonic()))
            if result[1]:
                if reported:
                    print(f"[RBY1UdpBridge] rby1 core answered after {time.monotonic() - start:.2f} s "
                          f"({resends} state resend(s))")
                return result

    def _waiting_message(self, stream_started: bool, waited: float, timeout: float) -> str:
        if stream_started:
            return (f"{WAITING_FOR_CORE_MARKER}: no command for {waited:.0f} s (Core stalled or exited); "
                    f"physics holds, exit after {timeout:g} s")
        return (f"{WAITING_FOR_CORE_MARKER}: no command {waited:.0f} s after state 0. Start 'app_main isaac'; a Core "
                f"built for another robot model ignores these {self._last_state_dof}-joint states. "
                f"Exit after {timeout:g} s")

    def _core_lost_message(self, stream_started: bool, timeout: float) -> str:
        if stream_started:
            return f"rby1 core lost: no command for {timeout:g} s (core exited or DoF mismatch)"
        return (f"no command from rby1 core within {timeout:g} s of state 0: Core did not start, exited, or runs "
                f"another robot model (it ignores states of another joint count; this plant sends "
                f"{self._last_state_dof})")

    def get_latest_command(self) -> LinkCommand | None:
        """Return the most recently received command, or None."""
        with self._lock:
            return self._command

    @property
    def rejected_packet_count(self) -> int:
        """Number of datagrams received on the command port and rejected by the codec."""
        return self._rejected_total

    def rejected_packet_counts(self) -> dict[PacketCheck, int]:
        """Rejected datagrams by the first check they failed (only reasons seen so far)."""
        return {check: count for check, count in zip(PacketCheck, self._rejected_by_check) if count}

    def _parse(self, size: int) -> LinkCommand | None:
        """Parse the datagram in the receive buffer; count and drop it when the codec rejects it."""
        # The allocating module-level parser, not the preallocated CommandPacketParser: the P0 recorder hooks this
        # global, the DoF is unknown unless expected_dof is given, and the consumer keeps the command across ticks
        # and threads, so it needs owned arrays. Accepted for the Python plant (P1.03 review F5).
        datagram = self._recv_view[:size]
        command = parse_robot_command_packet(datagram, expected_dof=self._expected_dof)
        if command is None:
            self._count_rejected(datagram)
            return None
        return LinkCommand(*command)

    def _count_rejected(self, datagram: memoryview) -> None:
        # Cold path: validate() only runs for a datagram that was already rejected, to name the reason.
        check = validate(datagram, PacketKind.COMMAND, self._expected_dof)
        self._rejected_by_check[check] += 1
        self._rejected_total += 1
        if self._rejected_total == 1:
            print(
                f"[RBY1UdpBridge] Dropped a malformed command datagram ({check.name}, {len(datagram)} bytes); "
                "further ones are only counted"
            )

    def _drain_socket(self, timeout: float | None) -> bool:
        """Inline mode: read every queued command packet, waiting up to ``timeout`` for the first one.

        Returns True if at least one command was parsed. ``timeout=None`` blocks.
        """
        got = False
        wait = timeout
        while True:
            try:
                readable, _, _ = select.select([self._recv_sock], [], [], wait)
                if not readable:
                    return got
                n, _ = self._recv_sock.recvfrom_into(self._recv_buf)
            except BlockingIOError:
                return got
            except (OSError, ValueError):  # ValueError: select() on a socket closed by close()
                self._running = False
                return got
            recv_time = time.perf_counter()
            result = self._parse(n)
            if result is not None:
                with self._lock:
                    self._command = result
                    self._command_seq += 1
                    self._command_recv_time = recv_time
                    self._command_ready_time = recv_time
                got = True
            wait = 0.0  # keep draining whatever is already queued, then return

    def get_latest_command_with_status(self, last_seq: int = 0) -> tuple[LinkCommand | None, bool, int]:
        """Return the latest command plus whether a new one arrived after ``last_seq``."""
        if self._inline_recv and self._running:
            self._drain_socket(0.0)
        with self._lock:
            return self._command, self._command is not None and self._command_seq != last_seq, self._command_seq

    def wait_for_command_after(
        self, last_seq: int, timeout: float | None = None
    ) -> tuple[LinkCommand | None, bool, int]:
        """Block until a command newer than ``last_seq`` arrives. ``timeout=None`` waits indefinitely."""
        deadline = None if timeout is None else time.monotonic() + timeout
        wait_start = time.perf_counter()
        if self._inline_recv:
            self._drain_socket(0.0)
            while self._running and self._command_seq == last_seq:
                remaining = None if deadline is None else deadline - time.monotonic()
                if remaining is not None and remaining <= 0.0:
                    break
                # wake up at least every 100 ms so close() is noticed
                self._drain_socket(0.1 if remaining is None else min(remaining, 0.1))
        with self._command_cv:
            waited = self._command_seq == last_seq
            while self._running and self._command_seq == last_seq:
                if deadline is None:
                    self._command_cv.wait()
                else:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0.0:
                        break
                    self._command_cv.wait(timeout=remaining)
            wait_done = time.perf_counter()
            new_command = self._command is not None and self._command_seq != last_seq
            if new_command:
                if waited:
                    wait_total = wait_done - wait_start
                    recv_to_ready = self._command_ready_time - self._command_recv_time
                    ready_to_return = wait_done - self._command_ready_time
                    recv_to_return = wait_done - self._command_recv_time
                    self._timing_wait_count += 1
                    self._timing_wait_total_sum += wait_total
                    self._timing_wait_total_max = max(self._timing_wait_total_max, wait_total)
                    self._timing_recv_to_ready_sum += recv_to_ready
                    self._timing_recv_to_ready_max = max(self._timing_recv_to_ready_max, recv_to_ready)
                    self._timing_ready_to_return_sum += ready_to_return
                    self._timing_ready_to_return_max = max(self._timing_ready_to_return_max, ready_to_return)
                    self._timing_recv_to_return_sum += recv_to_return
                    self._timing_recv_to_return_max = max(self._timing_recv_to_return_max, recv_to_return)
                else:
                    self._timing_immediate_count += 1
            return self._command, new_command, self._command_seq

    def consume_timing_stats(self) -> dict:
        """Return accumulated wait_for_command_after timing stats (ms) and reset them."""
        with self._lock:
            count = self._timing_wait_count
            immediate = self._timing_immediate_count

            def avg_ms(value: float) -> float:
                return value / count * 1000.0 if count > 0 else 0.0

            stats = {
                "wait_count": count,
                "immediate_count": immediate,
                "wait_total_avg_ms": avg_ms(self._timing_wait_total_sum),
                "wait_total_max_ms": self._timing_wait_total_max * 1000.0,
                "recv_to_ready_avg_ms": avg_ms(self._timing_recv_to_ready_sum),
                "recv_to_ready_max_ms": self._timing_recv_to_ready_max * 1000.0,
                "ready_to_return_avg_ms": avg_ms(self._timing_ready_to_return_sum),
                "ready_to_return_max_ms": self._timing_ready_to_return_max * 1000.0,
                "recv_to_return_avg_ms": avg_ms(self._timing_recv_to_return_sum),
                "recv_to_return_max_ms": self._timing_recv_to_return_max * 1000.0,
            }

            self._timing_wait_count = 0
            self._timing_immediate_count = 0
            self._timing_wait_total_sum = 0.0
            self._timing_wait_total_max = 0.0
            self._timing_recv_to_ready_sum = 0.0
            self._timing_recv_to_ready_max = 0.0
            self._timing_ready_to_return_sum = 0.0
            self._timing_ready_to_return_max = 0.0
            self._timing_recv_to_return_sum = 0.0
            self._timing_recv_to_return_max = 0.0
            return stats

    def _recv_loop(self) -> None:
        """Background thread: receive command packets from Core and update ``_command``."""
        while self._running:
            try:
                readable, _, _ = select.select([self._recv_sock], [], [], 0.1)
                if not readable:
                    continue
                n, _ = self._recv_sock.recvfrom_into(self._recv_buf)
            except BlockingIOError:
                continue
            except (OSError, ValueError):  # the socket was closed: close() is tearing the link down
                break
            recv_time = time.perf_counter()
            # Outside the try: a datagram the codec rejects is counted in _parse and the loop keeps going.
            result = self._parse(n)
            if result is not None:
                with self._command_cv:
                    self._command = result
                    self._command_seq += 1
                    self._command_recv_time = recv_time
                    self._command_ready_time = time.perf_counter()
                    self._command_cv.notify_all()

    def close(self) -> None:
        """Tear down sockets and the receive thread."""
        with self._command_cv:
            self._running = False
            self._command_cv.notify_all()
        if self._recv_thread is not None:
            self._recv_thread.join(timeout=0.5)
        self._send_sock.close()
        self._recv_sock.close()
