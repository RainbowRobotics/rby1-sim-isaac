# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""A mock rby1 Core that speaks plant protocol v1 in torque mode (P3.01 tests), on ephemeral loopback ports.

It follows the Core side of the vendored spec with the vendored reference codec: the HELLO checks of 5.4, the
link rules of 9.2 and the duplicate rules of 10.3. Its "servo" is a fixed rule so that a test can tell which
state a command answers: the feedforward of the command for state ``k`` of a link is ``ff_of(epoch, k)``.
"""
from __future__ import annotations

import os
import socket
import threading
import time
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

from rby1_sim.models import registry
from rby1_sim.vendor.plant_protocol import plant_protocol as pp

if TYPE_CHECKING:  # typing.Self needs Python 3.11
    from typing_extensions import Self

M13_JOINTS = registry.model_config(registry.parse_model("m_1.3")).cpp_joint_names
A12_JOINTS = registry.model_config(registry.parse_model("a_1.2")).cpp_joint_names


def core_identity(robot: str = "M", version: tuple[int, int] = (1, 3), joints=M13_JOINTS) -> pp.CoreIdentity:
    import hashlib

    return pp.CoreIdentity(robot=robot, dof=len(joints), model_version=version, dt_ns=2_000_000,
                           joint_names_sha256=hashlib.sha256("\n".join(joints).encode()).digest(),
                           core_version="0.13.0")


def ff_of(epoch: int, k: int, joint: int = 0) -> float:
    """The feedforward the mock sends for state ``k`` of the link of ``epoch`` (joint 0; joint j adds j/1000)."""
    return epoch * 1000.0 + k + joint / 1000.0


@dataclass
class Received:
    """What reached the mock, in order: ("hello"|"pause"|"resume"|"state"|"other", decoded or raw)."""

    events: list[tuple[str, object]] = field(default_factory=list)

    def of(self, kind: str) -> list:
        return [value for name, value in self.events if name == kind]


class MockCoreV1:
    """Core's side in a thread. Options select the behaviours the P3.01 tests need.

    ``answer_hello=False`` is a Core 0.12.0 or older: it ignores HELLO and never answers. ``runs_legacy`` answers
    HELLO with REJECT(PROTO, legacy). ``feedback_gain`` puts that value in every command (a legacy source).
    ``answer_states`` stops answering after that many new states of a link (Core lost, socket kept).
    ``stall_after``/``stall_s`` sleeps once without reading after that many states. ``tick_s`` delays every
    answer. ``garbage_before`` sends these datagrams to the plant before every ACK and every command.
    ``friction_model`` goes into the ACK. ``lose_answer_to`` holds state indices whose first answer is lost on
    the way (Core caches it and sends it again for the duplicate state). ``plant_lost_s`` turns on Core's
    liveness check of spec 10.2 (Core's ``T_PLANT_LOST``): when it fires the mock records ``plant_lost`` and stops,
    as Core exits 5. ``ff_rule(epoch, k, joint)`` replaces :func:`ff_of` (the P3.02 tests send torques within or
    beyond the plant's safety bound).
    """

    def __init__(self, plant_command_address, *, identity: pp.CoreIdentity | None = None, answer_hello=True,
                 runs_legacy=False, feedback_gain=0, answer_states=None, stall_after=None, stall_s=0.0, tick_s=0.0,
                 garbage_before=(), friction_model=pp.FrictionModel.ENGINE, port: int = 0,
                 instance_id: int | None = None, lose_answer_to=(), plant_lost_s: float | None = None,
                 ff_rule=ff_of):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.sock.settimeout(0.02)
        self.address = self.sock.getsockname()
        self.identity = identity or core_identity()
        self.instance_id = instance_id or (int.from_bytes(os.urandom(8), "little") | 1)
        self._plant = plant_command_address
        self._answer_hello = answer_hello
        self._runs_legacy = runs_legacy
        self._feedback_gain = feedback_gain
        self._answer_states = answer_states
        self._stall_after = stall_after
        self._stall_s = stall_s
        self._tick_s = tick_s
        self._garbage = tuple(garbage_before)
        self._friction = friction_model
        self._lose = set(lose_answer_to)
        self._plant_lost_s = plant_lost_s
        self._ff_rule = ff_rule
        # Spec 10.2 liveness, as Core's PlantLink keeps it: waiting from a command until the next new state.
        self._waiting = False
        self._paused = False
        self._last_pause_seq: int | None = None
        self._liveness_start = 0.0
        self.plant_lost = False
        # 9.2 link state
        self.link: tuple[int, int] | None = None
        self._ack = b""
        self._k = 0
        self._last_t: float | None = None
        self._cached = b""
        self.resets = 0  # Reset hook runs (one per new link)
        self.ticks = 0  # new states answered, over all links
        self.duplicates = 0
        self.faults: list[str] = []
        self.received = Received()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def __enter__(self) -> Self:
        self._thread.start()
        return self

    def __exit__(self, *exc) -> None:
        self.stop()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)
        self.sock.close()

    def _send(self, data: bytes) -> None:
        for junk in self._garbage:
            self.sock.sendto(junk, self._plant)
        self.sock.sendto(data, self._plant)

    def _run(self) -> None:
        while not self._stop.is_set():
            if self._plant_lost_expired():
                self.plant_lost = True
                return
            try:
                data = self.sock.recv(65535)
            except (TimeoutError, socket.timeout):
                continue
            except OSError:
                return
            kind = pp.classify_datagram(data)
            if kind is pp.DatagramKind.CONTROL:
                self._on_control(data)
            elif kind is pp.DatagramKind.RT_PACKET:
                self._on_state(data)
            else:
                self.received.events.append(("other", data))

    def _plant_lost_expired(self) -> bool:
        return (self._plant_lost_s is not None and self.link is not None and self._waiting and not self._paused
                and time.monotonic() >= self._liveness_start + self._plant_lost_s)

    def _on_pause_or_resume(self, message, pause: bool) -> None:
        # Spec 5.5: only the current link, never a seq below the last accepted one.
        if self.link != (message.plant_instance_id, message.epoch) \
                or (self._last_pause_seq is not None and message.seq < self._last_pause_seq):
            return
        self._last_pause_seq = message.seq
        self._paused = pause
        self._liveness_start = time.monotonic()

    def _on_control(self, data: bytes) -> None:
        decoded = pp.decode_control(data)
        message = decoded.message
        if isinstance(message, pp.Pause):
            self.received.events.append(("pause", message))
            self._on_pause_or_resume(message, pause=True)
            return
        if isinstance(message, pp.Resume):
            self.received.events.append(("resume", message))
            self._on_pause_or_resume(message, pause=False)
            return
        if decoded.is_answerable_hello():
            self.received.events.append(("hello", message))
            if self._answer_hello:
                self._on_hello(decoded)
            return
        self.received.events.append(("other", data))

    def _on_hello(self, decoded: pp.ControlDecodeResult) -> None:
        verdict = pp.evaluate_hello(decoded, self.identity, self._friction, runs_legacy=self._runs_legacy)
        pid, epoch = decoded.plant_instance_id, decoded.epoch
        if verdict.action is pp.HelloAction.REJECT:
            self._send(pp.encode(pp.make_reject(pid, epoch, verdict.failed, self.identity)))
            return
        if verdict.action is not pp.HelloAction.ACCEPT:
            return
        if self.link == (pid, epoch):
            self._liveness_start = time.monotonic()  # a HELLO of the link is a valid datagram of it (10.2)
            self._send(self._ack)  # identical HELLO: the same ACK, no reset
            return
        if self.link is not None and self.link[0] == pid and epoch < self.link[1]:
            return  # stale
        self.link = (pid, epoch)
        self.resets += 1
        self._k, self._last_t, self._cached = 0, None, b""
        self._waiting, self._paused, self._last_pause_seq = False, False, None
        self._ack = pp.encode(pp.Ack(pid, epoch, self.instance_id, friction_model=self._friction,
                                     core_version=self.identity.core_version))
        self._send(self._ack)

    def _on_state(self, data: bytes) -> None:
        status, state = pp.decode_rt_state(data, self.identity.dof)
        if state is None:
            self.received.events.append(("other", data))
            return
        self.received.events.append(("state", state))
        if self.link is None:
            return  # no link: dropped (spec 8)
        if any(b & (pp.STATUS_BOUND | pp.STATUS_NONFINITE) for b in state.status):
            self.faults.append(f"epoch {self.link[1]} t {state.t}")
        if self._last_t is not None and state.t == self._last_t:
            self._liveness_start = time.monotonic()  # a duplicate restarts the count but does not end waiting
            self.duplicates += 1
            if self._cached:
                self._send(self._cached)
            return
        if self._last_t is not None and not state.t > self._last_t:
            self.faults.append(f"t regression {state.t} after {self._last_t}")
            return
        self._waiting, self._paused = False, False  # a new state ends waiting and a pause (10.2)
        if self._answer_states is not None and self._k >= self._answer_states:
            return
        if self._stall_after is not None and self._k == self._stall_after:
            self._stall_after = None
            time.sleep(self._stall_s)
        if self._tick_s:
            time.sleep(self._tick_s)
        n = self.identity.dof
        epoch = self.link[1]
        self._cached = pp.encode_rt_command(pp.RtCommand(
            mode=[0] * n, target=[0.0] * n, feedback_gain=[self._feedback_gain] * n,
            feedforward=[self._ff_rule(epoch, self._k, j) for j in range(n)], finished=pp.tick_echo(self._k)))
        self._last_t = state.t
        lost = self._k in self._lose
        self._lose.discard(self._k)
        self._k += 1
        self.ticks += 1
        self._waiting, self._liveness_start = True, time.monotonic()
        if not lost:
            self._send(self._cached)
