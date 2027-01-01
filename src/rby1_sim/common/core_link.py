# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Plant side of plant protocol v1 in torque mode: handshake, lockstep, liveness and relink (P3.01).

The spec is ``rby1_sim/vendor/plant_protocol/PLANT_PROTOCOL.md``, a byte-identical snapshot of what Core ships
(sections cited as "spec 9.1" below). Control datagrams (HELLO, ACK, REJECT, PAUSE, RESUME) go through the
vendored reference codec; RT packets through :mod:`rby1_sim.common.rt_protocol` with raw status and
``tick_echo`` bytes.

What the plant does (spec 9.1)::

    LINK   --ACK-->  START  --command 0-->  RUN  <--> PAUSED
      ^                |                     |
      +--- relink -----+---------------------+   (no valid RT command for T_RELINK: epoch + 1)
      +--- reset() ---------------------------  (world reset: PAUSE on the old link, epoch + 1)
                                       FAULT -+  (reset() only)

- Before an ACK the plant sends only HELLO, every ``T_RESEND``; it never sends a state and drops RT commands.
  A Core that never answers (not started, or older than protocol v1) is waited for without limit, with a hint
  after 2 s and every 10 s; a matching REJECT ends the plant with exit 4 (spec 12).
- After the ACK the caller sends state 0, the current physics state before any step, and
  :meth:`CoreLink.wait_command` returns the command whose ``tick_echo`` names that state. Each later state
  ``k`` gets the command echoing ``k``; resends of state ``k`` are byte-identical, so Core answers a duplicate
  with the same command and the lockstep never shifts.
- A command with a feedback gain other than 0 comes from a legacy Core: exit 4 (spec 7.3).
- No valid RT command for ``T_RELINK`` while waiting: Core was lost. Physics holds, the plant sends HELLO with
  ``epoch + 1`` and, after the new ACK, offers the unchanged state again as state 0 of the new link. With
  ``core_restart_ok`` (default) it waits for that ACK without limit; without it, exit 5 after ``T_PLANT_LOST``.
- A world reset (:meth:`CoreLink.reset`, P3.10) is not a relink: Core still runs and still holds the old link,
  waiting for the next state. The plant first sends PAUSE on that link, so Core's plant-lost timer stays stopped
  however long the GUI waits for Play (spec 10.2), then HELLO with ``epoch + 1`` on the next :meth:`connect`. The
  reset handshake waits for its ACK without limit, like the first link: exit 5 is only for a lost Core (spec 12).
- Malformed datagrams (truncated, bad CRC, wrong joint count, stray bytes) are counted and dropped; the link
  never raises on received bytes.

GUI stalls: the relink timer adds the time of each pass of the wait loop, capped at
:attr:`CoreLinkTimeouts.stall_step_cap_s`. A loop pass that takes longer means this process did not run (a
renderer stall, a debugger, a busy host), not that Core was silent, so it counts only the cap and the loop
resends and drains again before it can declare Core lost. A GUI pause is announced to Core with PAUSE
(resent every second) so that Core's own plant-lost timer stops too.

Not thread-safe: the simulation thread owns the link. Receive is inline (no thread), into one buffer that
:class:`~rby1_sim.common.rt_protocol.TorqueCommandParser` parses in place.
"""
from __future__ import annotations

import enum
import hashlib
import math
import os
import select
import socket
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field, fields

import numpy as np

from rby1_sim.common.errors import MismatchError, PeerLostError
from rby1_sim.common.link_status import LinkPhase
from rby1_sim.common.rt_protocol import MAX_DOF, PacketCheck, TorqueCommandParser, TorqueStatePacketEncoder
from rby1_sim.common.udp_link import DEFAULT_COMMAND_PORT, DEFAULT_STATE_PORT, WAITING_FOR_CORE_MARKER
from rby1_sim.vendor.plant_protocol import plant_protocol as pp

__all__ = [
    "CoreLink",
    "CoreLinkTimeouts",
    "LinkInfo",
    "LinkState",
    "PlantIdentity",
    "joint_names_sha256",
]

_LOG = "[CoreLink]"
_RECV_BUFFER_SIZE = 65535  # the largest UDP payload: an oversized datagram arrives whole and fails its length check
_NORMAL_STATUS = pp.STATUS_TORQUE_MARK | pp.STATUS_READY  # 0x81, spec 6.2
_FAULT_BITS = pp.STATUS_BOUND | pp.STATUS_NONFINITE
# wait_paused() looks this many times per T_PAUSE_KEEPALIVE: a PAUSE goes out at most 1/10 of the period late.
_PAUSE_WAIT_SLICES = 10
_REJECT_REMEDY = {
    pp.RejectReason.MODEL: "start the Core image of this robot model, or the plant of Core's model",
    pp.RejectReason.VERSION: "start the Core image of this robot version, or the plant of Core's version",
    pp.RejectReason.DOF: "start the Core image of this robot model, or the plant of Core's model",
    pp.RejectReason.JOINTS: "the plant and Core disagree on the joint list: use matching releases",
    pp.RejectReason.DT: "the plant and Core disagree on the physics step: use matching releases",
}


def joint_names_sha256(names: Sequence[str]) -> bytes:
    """Digest of a joint list in Core order, as HELLO carries it (spec 5.2): names joined with '\\n', ASCII."""
    return hashlib.sha256("\n".join(names).encode("ascii")).digest()


@dataclass(frozen=True)
class PlantIdentity:
    """What the plant claims in HELLO (spec 5.2)."""

    robot: str  # SDK model name: "A", "M"
    model_version: tuple[int, int]  # (1, 3) for v1.3
    joint_names: tuple[str, ...]  # Core order (RobotModel::kRobotJointNames)
    dt_ns: int = 2_000_000
    # The plant can apply engine joint friction (capability bit 1); Core rejects a plant without it when its
    # friction model is "engine" (spec 5.4 check 12).
    engine_friction: bool = True
    control_json_sha256: bytes = bytes(32)  # all zero: no control JSON loaded
    plant_kind: str = "isaac"

    @property
    def dof(self) -> int:
        return len(self.joint_names)

    @property
    def capabilities(self) -> int:
        return pp.CAP_TORQUE_PLANT | (pp.CAP_ENGINE_FRICTION if self.engine_friction else 0)

    def hello(self, plant_instance_id: int, epoch: int) -> bytes:
        return pp.encode(pp.Hello(
            plant_instance_id=plant_instance_id, epoch=epoch, dt_ns=self.dt_ns, capabilities=self.capabilities,
            dof=self.dof, model_version_major=self.model_version[0], model_version_minor=self.model_version[1],
            robot=self.robot, joint_names_sha256=joint_names_sha256(self.joint_names),
            control_json_sha256=self.control_json_sha256, plant_kind=self.plant_kind))


@dataclass(frozen=True)
class CoreLinkTimeouts:
    """Timing constants of spec 10.1, in seconds. Tests pass shorter ones; the profile has no keys for them."""

    resend_s: float = 0.020  # T_RESEND: HELLO before ACK, state while waiting, FAULT state
    relink_s: float = 1.0  # T_RELINK: no valid RT command while waiting in RUN
    # START (state 0 sent after an ACK, no command yet) gets its own, longer limit: Core's first tick after an
    # ACK may wait on its own start-up, which is no reason to throw the fresh link away (P3.01 risk "GUI stall
    # false positive", draft mitigation "a separate start-up deadline").
    start_relink_s: float = 10.0
    link_hint_first_s: float = 2.0  # T_LINK_HINT
    link_hint_interval_s: float = 10.0
    pause_keepalive_s: float = 1.0  # T_PAUSE_KEEPALIVE
    plant_lost_s: float = 10.0  # T_PLANT_LOST: a relink without ACK when core_restart_ok is off
    # The most one pass of a wait loop adds to the relink timer (see the module docstring, GUI stalls).
    stall_step_cap_s: float = 0.1

    def __post_init__(self) -> None:
        for item in fields(self):
            value = getattr(self, item.name)
            is_seconds = isinstance(value, (int, float)) and not isinstance(value, bool)
            if not (is_seconds and math.isfinite(value) and value > 0.0):
                raise ValueError(f"CoreLinkTimeouts.{item.name} must be a positive finite number of seconds, "
                                 f"not {value!r}")


class _Handshake(enum.Enum):
    """Why the plant is in LINK; it decides the log lines, the counter and whether a deadline applies."""

    FIRST = "first"  # no link yet in this process
    RELINK = "relink"  # Core fell silent for T_RELINK: lost or stalled
    RESET = "reset"  # world reset (P3.10): Core still runs


class LinkState(enum.Enum):
    LINK = "link"  # HELLO until ACK
    START = "start"  # ACK received; state 0 out (or about to be), waiting for command 0
    RUN = "run"
    FAULT = "fault"


@dataclass(frozen=True)
class LinkInfo:
    """The ACK of the current link (spec 5.3)."""

    epoch: int
    core_instance_id: int
    servo_model: int
    friction_model: int
    observation_current: int
    protection_enabled: bool
    control_json_sha256: bytes
    core_version: str
    core_restarted: bool  # another Core process than the one of the previous link


@dataclass
class _Counters:
    """Dropped datagrams on the command socket, by reason (cold path: only on a drop)."""

    rt_rejected: dict[PacketCheck, int] = field(default_factory=dict)
    stale_commands: int = 0  # valid commands whose tick_echo is not the awaited state
    control_ignored: int = 0  # ACK/REJECT for another link, duplicates, malformed control datagrams
    unknown: int = 0  # neither an RT packet nor RBYS
    commands_before_ack: int = 0
    state_resends: int = 0
    relinks: int = 0  # Core lost or stalled (T_RELINK)
    resets: int = 0  # world resets that linked again


class CoreLink:
    """The plant's end of plant protocol v1 in torque mode; see the module docstring for the rules.

    One instance per plant process: its ``plant_instance_id`` is random and fixed, its epoch starts at 1 and
    grows with every relink and every :meth:`reset`.

    ``configure_friction`` is called with the ACK's friction model before the link is used. It applies it to the
    engine, or raises :class:`MismatchError` (exit 4) when the plant cannot (spec 5.3). Without it, the plant
    is taken to apply engine friction exactly when ``identity.engine_friction`` is set and to have none
    otherwise, so only an ``engine`` ACK to a plant without engine friction is refused.

    ``on_phase`` (Observer) is told when a link begins, stands and is closed: phase, epoch, Core version. An error
    it raises ends the plant.
    """

    def __init__(
        self,
        identity: PlantIdentity,
        state_send_ip: str = "127.0.0.1",
        state_send_port: int = DEFAULT_STATE_PORT,
        cmd_recv_port: int = DEFAULT_COMMAND_PORT,
        *,
        cmd_recv_ip: str = "127.0.0.1",
        core_restart_ok: bool = True,
        timeouts: CoreLinkTimeouts | None = None,
        configure_friction: Callable[[pp.FrictionModel], None] | None = None,
        plant_instance_id: int | None = None,
        on_phase: Callable[[LinkPhase, int, str], None] | None = None,
    ) -> None:
        """Open both sockets and bind the command port (``cmd_recv_port=0``: an ephemeral one).

        The command socket binds 127.0.0.1 by default (spec 3, S0.02 proposal 9); a plant that Core reaches
        over a network passes another ``cmd_recv_ip``.
        """
        if not 0 < identity.dof <= MAX_DOF:
            raise ValueError(f"identity has {identity.dof} joints; HELLO carries 1 to {MAX_DOF}")
        self.identity = identity
        self.state_send_addr = (state_send_ip, state_send_port)
        self._timeouts = CoreLinkTimeouts() if timeouts is None else timeouts
        self._core_restart_ok = core_restart_ok
        self._configure_friction = configure_friction
        self._on_phase = on_phase
        # Random and non-zero (spec 5.2, S0.02 proposal 11): tells a plant restart from a reset in Core's log.
        self.plant_instance_id = plant_instance_id or (int.from_bytes(os.urandom(8), "little") | 1)

        self._state = LinkState.LINK
        self._epoch = 1
        self._hello_sent = False  # in the current epoch
        self._hello = b""
        self._link_info: LinkInfo | None = None
        self._last_core_instance_id: int | None = None
        self._ever_linked = False
        self._handshake = _Handshake.FIRST  # what the next connect() is
        # (epoch, seq) of the PAUSE that holds Core's old link after a reset, until the new HELLO replaces it.
        self._held_link: tuple[int, int] | None = None
        self._k = 0  # index of the next state (START, RUN) within the link
        self._awaiting_command = False  # state k is out and its command has not arrived
        self._has_state = False
        self._paused = False
        self._seq = 0  # PAUSE/RESUME counter of the link
        self._last_pause_send = 0.0
        self._last_fault_send = 0.0
        self._valid_rt_seen = False  # set by _receive_command: any valid RT command in the last drain
        self._warned_mode_target = False
        self.counters = _Counters()

        dof = identity.dof
        self._status = np.full(dof, _NORMAL_STATUS, dtype=np.uint8)
        self._zero_current = np.zeros(dof)
        self._encoder = TorqueStatePacketEncoder(dof)
        self._last_state: memoryview | None = None
        self._recv_buf = bytearray(_RECV_BUFFER_SIZE)
        self._recv_view = memoryview(self._recv_buf)
        self._parser = TorqueCommandParser(dof, self._recv_buf)
        # The command handed to the caller: owned, so a later receive into the buffer cannot change it.
        self._command_ff = np.zeros(dof)
        self._command_ff_view = self._command_ff.view()
        self._command_ff_view.flags.writeable = False

        self._send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._recv_sock.bind((cmd_recv_ip, cmd_recv_port))
        except OSError:
            self._send_sock.close()
            self._recv_sock.close()
            raise
        self._recv_sock.setblocking(False)
        self._running = True
        self._closed = False
        print(f"{_LOG} plant protocol v1 (torque): HELLO/state -> {state_send_ip}:{state_send_port}, "
              f"commands <- {cmd_recv_ip}:{self.command_recv_address[1]}")

    # ------------------------------------------------------------------------------------------------------------
    # Properties
    # ------------------------------------------------------------------------------------------------------------

    @property
    def command_recv_address(self) -> tuple[str, int]:
        return self._recv_sock.getsockname()

    @property
    def state(self) -> LinkState:
        return self._state

    @property
    def epoch(self) -> int:
        return self._epoch

    @property
    def link_info(self) -> LinkInfo | None:
        """The ACK of the current link; None in LINK."""
        return self._link_info

    @property
    def needs_link(self) -> bool:
        """True in LINK: call :meth:`connect`, then send state 0."""
        return self._state is LinkState.LINK

    @property
    def in_fault(self) -> bool:
        """True in FAULT: physics must not step; call :meth:`hold_fault` until :meth:`reset` (spec 11)."""
        return self._state is LinkState.FAULT

    @property
    def paused(self) -> bool:
        return self._paused

    @property
    def state_index(self) -> int:
        """Index ``k`` of the next state within the link (0 right after the ACK)."""
        return self._k

    # ------------------------------------------------------------------------------------------------------------
    # Handshake
    # ------------------------------------------------------------------------------------------------------------

    def connect(self) -> LinkInfo:
        """LINK: send HELLO every ``T_RESEND`` until a matching ACK; returns it. The caller then sends state 0.

        Raises :class:`MismatchError` (exit 4) on a matching REJECT or an ACK the plant cannot follow, and
        :class:`PeerLostError` (exit 5) when the link is closed meanwhile, or when a relink gets no ACK within
        ``T_PLANT_LOST`` and ``core_restart_ok`` is off.
        """
        if self._state is not LinkState.LINK:
            raise RuntimeError(f"connect() in state {self._state.value}; call reset() first")
        timeouts = self._timeouts
        handshake = self._handshake
        # The new HELLO replaces the held link at Core (spec 9.2), which ends its pause there.
        self._held_link = None
        self._hello = self.identity.hello(self.plant_instance_id, self._epoch)
        start = time.monotonic()
        next_hint = start + timeouts.link_hint_first_s
        lost_core_deadline = handshake is _Handshake.RELINK and not self._core_restart_ok
        deadline = start + timeouts.plant_lost_s if lost_core_deadline else math.inf
        if handshake is _Handshake.RELINK:
            print(f"{_LOG} relinking with rby1 core: HELLO epoch {self._epoch}, physics holds")
        elif handshake is _Handshake.RESET:
            print(f"{_LOG} world reset: HELLO epoch {self._epoch}, physics holds until rby1 core acknowledges it",
                  flush=True)
        else:
            print(f"{WAITING_FOR_CORE_MARKER}: HELLO sent (plant protocol v1, epoch {self._epoch}), "
                  "no physics step until Core acknowledges it", flush=True)
        self._announce(LinkPhase.WAITING)
        next_hello = start
        while True:
            self._require_open()
            now = time.monotonic()
            if now >= next_hello:
                self._send(self._hello)
                self._hello_sent = True
                next_hello = now + timeouts.resend_s
            if now >= deadline:
                raise PeerLostError(f"rby1 core lost: no ACK to the relink HELLO within {timeouts.plant_lost_s:g} s "
                                    "(--no-core-restart-ok)")
            if now >= next_hint:
                print(self._no_ack_hint(handshake, now - start), flush=True)
                next_hint = now + timeouts.link_hint_interval_s
            info = self._receive_handshake(min(next_hello, next_hint, deadline) - time.monotonic())
            if info is not None:
                return info

    def _no_ack_hint(self, handshake: _Handshake, waited: float) -> str:
        host, port = self.state_send_addr
        if handshake is _Handshake.FIRST:
            return (f"{WAITING_FOR_CORE_MARKER}: no ACK from Core at {host}:{port} after {waited:.0f} s: Core not "
                    "started, or a Core image older than plant protocol v1 (a Core 0.12.0 or older ignores HELLO; "
                    "run this plant with --plant-protocol legacy for it)")
        # This Core spoke protocol v1 a moment ago, so the legacy advice of the first link would be wrong here.
        previous = self._last_core_instance_id or 0
        what = "lost" if handshake is _Handshake.RELINK else "did not answer the reset"
        return (f"{WAITING_FOR_CORE_MARKER}: rby1 core at {host}:{port} (instance {previous:016x}, epoch "
                f"{self._epoch - 1}) {what}; waiting {waited:.0f} s so far for it to come back (HELLO epoch "
                f"{self._epoch})")

    def _receive_handshake(self, timeout: float) -> LinkInfo | None:
        """Drain the command socket for up to ``timeout``; the ACK of the current HELLO ends the handshake."""
        for size in self._datagrams(timeout):
            view = self._recv_view[:size]
            kind = pp.classify_datagram(view)
            if kind is pp.DatagramKind.RT_PACKET:
                self.counters.commands_before_ack += 1  # spec 9.1 LINK: dropped
                continue
            if kind is not pp.DatagramKind.CONTROL:
                self.counters.unknown += 1
                continue
            decoded = pp.decode_control(bytes(view))
            message = decoded.message
            if not decoded.ok or decoded.plant_instance_id != self.plant_instance_id or decoded.epoch != self._epoch:
                self.counters.control_ignored += 1  # malformed, stale, or meant for another plant
                continue
            if isinstance(message, pp.Reject):
                raise MismatchError(self._reject_message(message))
            if isinstance(message, pp.Ack):
                return self._accept(message)
            self.counters.control_ignored += 1
        return None

    def _accept(self, ack: pp.Ack) -> LinkInfo:
        if ack.mode != pp.LinkMode.TORQUE:
            raise MismatchError(f"rby1 core acknowledged in mode {ack.mode}, not torque (1): an incompatible Core")
        try:
            friction = pp.FrictionModel(ack.friction_model)
        except ValueError:
            raise MismatchError(f"rby1 core asks for friction model {ack.friction_model}, which plant protocol 1.0 "
                                "does not define") from None
        self._apply_friction(friction)
        zero = bytes(32)
        if ack.control_json_sha256 != zero and self.identity.control_json_sha256 != zero \
                and ack.control_json_sha256 != self.identity.control_json_sha256:
            print(f"{_LOG} warning: control JSON differs: Core {ack.control_json_sha256.hex()}, plant "
                  f"{self.identity.control_json_sha256.hex()}")
        restarted = self._last_core_instance_id is not None and ack.core_instance_id != self._last_core_instance_id
        version = ack.core_version if isinstance(ack.core_version, str) else ack.core_version.hex()
        info = LinkInfo(self._epoch, ack.core_instance_id, ack.servo_model, int(friction), ack.observation_current,
                        bool(ack.protection_enabled), bytes(ack.control_json_sha256), version, restarted)
        core = "rby1 core restarted (new instance)" if restarted else "the same rby1 core"
        if self._handshake is _Handshake.RELINK:
            self.counters.relinks += 1
            print(f"{_LOG} relinked at epoch {self._epoch}: {core}")
        elif self._handshake is _Handshake.RESET:
            self.counters.resets += 1
            print(f"{_LOG} linked again after the world reset at epoch {self._epoch}: {core}")
        print(f"{_LOG} linked with rby1 core {version or '?'} (epoch {self._epoch}, friction "
              f"{friction.name.lower()}, servo model {ack.servo_model}, protection "
              f"{'on' if ack.protection_enabled else 'off'})", flush=True)
        self._announce(LinkPhase.LINKED, version)
        self._link_info = info
        self._last_core_instance_id = ack.core_instance_id
        self._ever_linked = True
        self._handshake = _Handshake.FIRST  # until the next relink or reset says otherwise
        self._state = LinkState.START
        self._k = 0
        self._awaiting_command = False
        self._seq = 0
        self._paused = False
        return info

    def _apply_friction(self, friction: pp.FrictionModel) -> None:
        if self._configure_friction is not None:
            self._configure_friction(friction)
        elif friction is pp.FrictionModel.ENGINE and not self.identity.engine_friction:
            raise MismatchError("rby1 core asks for engine friction, which this plant cannot apply")
        elif friction is not pp.FrictionModel.ENGINE and self.identity.engine_friction:
            raise MismatchError(f"rby1 core applies friction itself ({friction.name.lower()}), but this plant has "
                                "engine joint friction it cannot turn off")

    def _reject_message(self, reject: pp.Reject) -> str:
        try:
            reason = pp.RejectReason(reject.reason)
            name = reason.name
        except ValueError:
            reason, name = None, f"reason {reject.reason}"
        mine = self.identity
        message = (f"rby1 core rejected this plant ({name}: {reject.detail}). Core expects robot "
                   f"{reject.expected_robot} v{reject.expected_model_version_major}."
                   f"{reject.expected_model_version_minor}, {reject.expected_dof} joints, dt "
                   f"{reject.expected_dt_ns} ns, plant protocol {reject.core_proto_major}.{reject.core_proto_minor} "
                   f"(core {reject.core_version or '?'}); this plant is robot {mine.robot} v{mine.model_version[0]}."
                   f"{mine.model_version[1]}, {mine.dof} joints, dt {mine.dt_ns} ns, protocol "
                   f"{pp.PROTO_MAJOR}.{pp.PROTO_MINOR}")
        if reject.detail == pp.canonical_detail(pp.HelloCheck.CORE_LEGACY):
            remedy = ("Core runs the legacy plant protocol: start it with --plant-protocol auto or torque, or run "
                      "this plant with --plant-protocol legacy")
        else:
            remedy = _REJECT_REMEDY.get(reason, "use a plant and a Core of matching releases")
        return f"{message}. {remedy}"

    # ------------------------------------------------------------------------------------------------------------
    # Lockstep
    # ------------------------------------------------------------------------------------------------------------

    def send_state(self, t: float, position: np.ndarray, velocity: np.ndarray, torque: np.ndarray) -> None:
        """Send state ``k`` of the link (START: state 0, before any step) and keep its bytes for resends.

        ``torque`` is the effort the plant applied in the step that produced this sample (spec 7.1; zeros for
        state 0). Current is always 0: the plant has no motor model.
        """
        if self._state not in (LinkState.START, LinkState.RUN):
            raise RuntimeError(f"send_state() in state {self._state.value}")
        self._last_state = self._encoder.encode(t, self._status, position, velocity, self._zero_current, torque)
        self._has_state = True
        self._awaiting_command = True
        self._send(self._last_state)

    def resend_state(self) -> bool:
        """Send the bytes of the last state again (byte-identical, spec 9.1); False before any state."""
        if not self._has_state or self._last_state is None:
            return False
        self.counters.state_resends += 1
        self._send(self._last_state)
        return True

    def wait_command(self) -> np.ndarray:
        """Block until the command for the last state arrives and return its feedforward torque (read-only).

        Resends the state every ``T_RESEND`` meanwhile. When Core falls silent for ``T_RELINK`` it relinks
        (epoch + 1) and offers the same state as state 0 of the new link, so physics never steps without a
        command of the current link. The returned array is reused by the next call.
        """
        if self._state not in (LinkState.START, LinkState.RUN) or not self._awaiting_command:
            raise RuntimeError(f"wait_command() needs a state to answer (state {self._state.value})")
        timeouts = self._timeouts
        now = time.monotonic()
        last_pass = now
        silence = 0.0
        next_resend = now + timeouts.resend_s
        while True:
            self._require_open()
            if self._receive_command(max(0.0, next_resend - time.monotonic())):
                self._awaiting_command = False
                self._k += 1
                self._state = LinkState.RUN
                return self._command_ff_view
            now = time.monotonic()
            if self._valid_rt_seen:
                silence = 0.0
            else:
                silence += min(now - last_pass, timeouts.stall_step_cap_s)
            last_pass = now
            limit = timeouts.relink_s if self._state is LinkState.RUN else timeouts.start_relink_s
            if silence >= limit:
                self._relink(silence)
                now = time.monotonic()
                last_pass, silence = now, 0.0
            if now >= next_resend:
                self.resend_state()
                next_resend = now + timeouts.resend_s

    def _relink(self, silence: float) -> None:
        print(f"{_LOG} no command from rby1 core for {silence:.2f} s while waiting for state {self._k}'s answer: "
              "Core lost or stalled; physics holds", flush=True)
        state_bytes = self._last_state
        self._epoch += 1
        self._hello_sent = False
        self._handshake = _Handshake.RELINK
        self._state = LinkState.LINK
        self._link_info = None
        self.connect()
        # Physics did not step: the state already sent is the current one, offered as state 0 of the new link.
        self._last_state = state_bytes
        self._awaiting_command = True
        self.resend_state()

    def _receive_command(self, timeout: float) -> bool:
        """Drain the socket for up to ``timeout``; True once the awaited command is in ``_command_ff``."""
        self._valid_rt_seen = False
        expected = pp.tick_echo(self._k)
        parser = self._parser
        for size in self._datagrams(timeout):
            if size >= 2 and self._recv_buf[0] == 0x24 and self._recv_buf[1] == 0x24:
                if not parser.parse(size):
                    check = parser.last_check
                    self.counters.rt_rejected[check] = self.counters.rt_rejected.get(check, 0) + 1
                    continue
                self._valid_rt_seen = True  # any tick_echo restarts the relink timer (spec 10.1 T_RELINK)
                if parser.feedback_gain.any():
                    raise MismatchError(
                        "rby1 core sent a feedback gain other than 0: it runs the legacy plant protocol (Core "
                        "0.12.0 or older, or --plant-protocol legacy). Run this plant with --plant-protocol legacy, "
                        "or start Core with --plant-protocol auto or torque")
                if parser.finished != expected:
                    self.counters.stale_commands += 1
                    continue
                if not self._warned_mode_target and (parser.mode.any() or parser.target.any()):
                    self._warned_mode_target = True
                    print(f"{_LOG} warning: torque-mode command with a non-zero mode or target; ignored (spec 7.3)")
                np.copyto(self._command_ff, parser.feedforward_torque)
                return True
            if bytes(self._recv_view[:4]) == pp.CONTROL_MAGIC:
                self.counters.control_ignored += 1  # duplicate ACK of the current link, or a stale REJECT
            else:
                self.counters.unknown += 1
        return False

    # ------------------------------------------------------------------------------------------------------------
    # Pause, fault, reset
    # ------------------------------------------------------------------------------------------------------------

    def pause(self) -> None:
        """Call on every loop pass while the simulation is paused: PAUSE once, then again every second.

        In LINK after a world reset it keeps the PAUSE of the held link alive (see :meth:`reset`); in LINK
        before the first link or during a relink Core holds no link of this plant, so there is nothing to pause.
        """
        now = time.monotonic()
        if self._state is LinkState.LINK:
            if self._held_link is not None and now - self._last_pause_send >= self._timeouts.pause_keepalive_s:
                self._send_pause(*self._held_link, now)
            return
        if self._state not in (LinkState.START, LinkState.RUN):
            return
        if not self._paused:
            self._paused = True
            self._seq += 1
        elif now - self._last_pause_send < self._timeouts.pause_keepalive_s:
            return
        self._send_pause(self._epoch, self._seq, now)

    def wait_paused(self, seconds: float) -> None:
        """Block for ``seconds`` with Core's link paused, the PAUSE resent every ``T_PAUSE_KEEPALIVE``.

        Only after :meth:`reset` (state LINK), for a wait that sends no state, such as the Core settle between
        :meth:`reset` and the world reset (``core.reset_settle_s``, up to 60 s, longer than Core's
        ``T_PLANT_LOST``). Core keeps its count stopped after one PAUSE, but that one is a UDP datagram: the
        keepalive makes the first one that arrives enough. Sends nothing when Core holds no link of this plant
        (see :meth:`pause`).

        Raises :class:`RuntimeError` in START, RUN or FAULT: there a pause belongs to the running link and needs
        :meth:`resume`, which this wait would never send.
        """
        if self._state is not LinkState.LINK:
            raise RuntimeError(f"wait_paused() in state {self._state.value}; call reset() first")
        deadline = time.monotonic() + seconds
        while True:
            self.pause()
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return
            time.sleep(min(remaining, self._timeouts.pause_keepalive_s / _PAUSE_WAIT_SLICES))

    def _send_pause(self, epoch: int, seq: int, now: float) -> None:
        self._last_pause_send = now
        self._send(pp.encode(pp.Pause(self.plant_instance_id, epoch, seq)))

    def resume(self) -> None:
        """Call when the simulation plays again: RESUME, and the awaited state once more (spec 9.1 PAUSED)."""
        if not self._paused:
            return
        self._paused = False
        self._seq += 1
        self._send(pp.encode(pp.Resume(self.plant_instance_id, self._epoch, self._seq)))
        if self._awaiting_command:
            self.resend_state()

    def fault(self, joint_bits: np.ndarray) -> None:
        """Enter FAULT: state ``k`` again, same ``t``, with ``BOUND``/``NONFINITE`` bits per joint (spec 11).

        ``joint_bits`` holds, per joint in Core order, ``STATUS_BOUND`` and/or ``STATUS_NONFINITE``. The
        command that caused it is not applied and physics does not step; call :meth:`hold_fault` on every loop
        pass until :meth:`reset`.
        """
        if not self._has_state:
            raise RuntimeError("fault() needs a state to mark")
        bits = np.asarray(joint_bits, dtype=np.uint8) & _FAULT_BITS
        np.bitwise_or(bits, _NORMAL_STATUS, out=self._status)
        self._last_state = self._encoder.restatus(self._status)
        self._state = LinkState.FAULT
        self._last_fault_send = time.monotonic()
        self._send(self._last_state)

    def fault_joints(self, over_bound: np.ndarray, non_finite: np.ndarray) -> None:
        """:meth:`fault` from per-joint masks: ``BOUND`` where ``over_bound``, ``NONFINITE`` where ``non_finite``.

        For plants that check with :class:`rby1_sim.models.torque_plant.SafetyBound`, which knows no status bits.
        """
        bits = np.where(np.asarray(over_bound, dtype=bool), pp.STATUS_BOUND, 0) \
            | np.where(np.asarray(non_finite, dtype=bool), pp.STATUS_NONFINITE, 0)
        self.fault(bits.astype(np.uint8))

    def hold_fault(self, timeout: float | None = None) -> None:
        """FAULT: read and ignore commands for up to ``timeout`` (default ``T_RESEND``), resending the state."""
        if self._state is not LinkState.FAULT:
            raise RuntimeError("hold_fault() outside FAULT")
        for _ in self._datagrams(self._timeouts.resend_s if timeout is None else timeout):
            pass
        now = time.monotonic()
        if now - self._last_fault_send >= self._timeouts.resend_s:
            self._last_fault_send = now
            self.resend_state()

    def reset(self) -> None:
        """World reset (P3.10): back to LINK; the next HELLO carries ``epoch + 1`` if this epoch sent one.

        Core keeps the current link until that HELLO and, having answered the last state, waits for the next
        one. A GUI shows the reset paused until Play, which can take longer than ``T_PLANT_LOST``. So a linked
        plant first sends PAUSE on the current link (Core stops its timer, spec 10.2) and :meth:`pause` keeps it
        alive while the GUI waits; :meth:`connect` then replaces the link.
        """
        if self._state in (LinkState.START, LinkState.RUN, LinkState.FAULT):
            if not self._paused:
                self._seq += 1  # an already announced pause keeps its seq (spec 5.5)
            self._held_link = (self._epoch, self._seq)
            self._send_pause(self._epoch, self._seq, time.monotonic())
        if self._ever_linked:
            self._handshake = _Handshake.RESET
        if self._hello_sent:
            self._epoch += 1
        self._hello_sent = False
        self._state = LinkState.LINK
        self._link_info = None
        self._awaiting_command = False
        self._has_state = False
        self._last_state = None
        self._paused = False
        self._status.fill(_NORMAL_STATUS)

    # ------------------------------------------------------------------------------------------------------------
    # Sockets
    # ------------------------------------------------------------------------------------------------------------

    def _send(self, datagram) -> None:
        try:
            self._send_sock.sendto(datagram, self.state_send_addr)
        except OSError:
            pass  # spec 3: ICMP port unreachable before Core binds is normal; the resend covers it

    def _datagrams(self, timeout: float):
        """Yield the size of each datagram received into the buffer: the first within ``timeout``, then the queue.

        Each datagram is valid only until the next one is received.
        """
        wait = max(0.0, timeout)
        while self._running:
            try:
                readable, _, _ = select.select([self._recv_sock], [], [], wait)
                if not readable:
                    return
                size = self._recv_sock.recv_into(self._recv_buf)
            except BlockingIOError:
                return
            except (OSError, ValueError):  # closed by close()
                self._running = False
                return
            yield size
            wait = 0.0

    def _require_open(self) -> None:
        if not self._running:
            raise PeerLostError("the link to rby1 core was closed")

    def describe_drops(self) -> str | None:
        """One line on the datagrams the link dropped, or None when it dropped none."""
        c = self.counters
        parts = [f"{check.name} {count}" for check, count in c.rt_rejected.items()]
        for label, count in (("stale tick_echo", c.stale_commands), ("control", c.control_ignored),
                             ("unknown", c.unknown), ("before ACK", c.commands_before_ack)):
            if count:
                parts.append(f"{label} {count}")
        if not parts:
            return None
        resets = f", {c.resets} reset link(s)" if c.resets else ""
        return f"CoreLink dropped datagrams: {', '.join(parts)} ({c.state_resends} state resend(s), " \
               f"{c.relinks} relink(s){resets})"

    def _announce(self, phase: LinkPhase, core_version: str = "") -> None:
        if self._on_phase is not None:
            self._on_phase(phase, self._epoch, core_version)

    def close(self) -> None:
        if not self._closed:
            self._closed = True
            self._announce(LinkPhase.CLOSED)
        self._running = False
        self._send_sock.close()
        self._recv_sock.close()
