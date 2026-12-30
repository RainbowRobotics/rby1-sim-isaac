# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The Core half of a simulator reset: bring the control manager to Idle and power off, on our own Core only (P1.08).

The plant calls :meth:`CoreResetter.reset` before it resets the physics world. The client connects at
that moment, not when the plant starts: the plant starts before Core (P1.07), so a connection made at
startup found no Core, and the reset never reached it. Each reset builds a new client and checks again,
because Core may have been restarted, or another one may have taken the port, since the last reset.

Order: ownership of the address (no connection at all to a Core that fails it), connect (bounded at
2 s), identity, then cancel any running command, disable the control manager once it is Idle, and power
off. Core refuses to disable while a command runs, and a power-off with the control manager still
Enabled is a fault to Core (MajorFault); so the command is cancelled first and power_off waits for
Idle. Core winds a cancelled command down in about 0.1 s of its own time, and in lockstep its time
advances only while the plant steps: :class:`BackgroundCoreReset` runs the reset on a thread so the plant
can keep stepping meanwhile. Every way out is a :class:`CoreResetReport`; the plant goes on with its own
reset whatever the outcome.
"""
from __future__ import annotations

import contextlib
import enum
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol

from rby1_sim.common.grpc_address import GrpcAddress
from rby1_sim.core.ownership import CoreIdentity, LocalCoreProbe

CONNECT_TIMEOUT_MS = 2000  # one attempt: a missing Core must not hold the reset for long
POWER_DEVICES = ".*"
MANAGER_IDLE_TIMEOUT_S = 1.5  # wall time for a cancelled command to end: many times its 0.1 s, for a slow plant
MANAGER_POLL_S = 0.02
# The whole Core reset, after which the plant resets its world without it: connect, the Idle wait and margin.
BACKGROUND_TIMEOUT_S = 6.0
# How a plant that reads the profile waives the ownership check; a plant configured otherwise names its own way.
PROFILE_SHARED_HOST_HINT = "Set core.allow_shared_host = true in a profile only if that Core is this simulator's."


class CoreClient(Protocol):
    """The part of ``rby1_sdk.Robot_*`` a reset uses (the SDK object satisfies it as is)."""

    def connect(self, max_retries: int, timeout_ms: int) -> bool: ...
    def get_robot_info(self): ...
    def get_control_manager_state(self): ...
    def cancel_control(self) -> bool: ...
    def disable_control_manager(self) -> bool: ...
    def power_off(self, dev_name: str) -> bool: ...
    def disconnect(self) -> None: ...


class ResetOutcome(enum.Enum):
    RESET = "reset"  # control manager Idle (disabled, or already) and powered off
    RESET_WITH_FAULT = "reset with fault"  # powered off, but the control manager was not Idle: Core is in a fault
    NOT_OWNED = "not owned"  # the address check failed: nothing was sent
    UNREACHABLE = "unreachable"  # no Core answered within the connect timeout
    OTHER_ROBOT = "other robot"  # Core is built for another model, version or DoF: nothing was sent
    FAILED = "failed"  # a call raised or Core refused power_off
    TIMED_OUT = "timed out"  # the reset did not end within BACKGROUND_TIMEOUT_S; the plant went on without it


@dataclass(frozen=True)
class CoreResetReport:
    outcome: ResetOutcome
    detail: str

    @property
    def core_was_reset(self) -> bool:
        return self.outcome is ResetOutcome.RESET

    @property
    def powered_off(self) -> bool:
        """Core took power_off, so the plant waits for it to settle (core.reset_settle_s)."""
        return self.outcome in (ResetOutcome.RESET, ResetOutcome.RESET_WITH_FAULT)

    @property
    def is_warning(self) -> bool:
        """Every outcome but RESET leaves Core other than a clean reset would, which the user should hear about."""
        return not self.core_was_reset


@dataclass(frozen=True)
class _ManagerResult:
    idle: bool
    detail: str


def _enum_name(value) -> str:
    """``State.Idle`` -> "Idle" for an rby1_sdk (pybind11) enum; this module does not import the SDK."""
    return getattr(value, "name", None) or str(value).rpartition(".")[2]


def _never() -> bool:
    return False


class CoreResetter:
    """Resets the Core at ``address`` when it is shown to be this plant's (rby1_sim.core.ownership).

    ``client_factory(address)`` returns an unconnected client; the Isaac app passes one that builds an
    rby1_sdk robot, tests pass fakes or the real SDK against a fake gRPC server (Dependency Injection:
    this module imports no SDK, so it loads where rby1_sdk is not installed). ``clock`` and ``sleep``
    are injected for the same reason: tests run the Idle wait without waiting. ``shared_host_hint`` ends
    the refusal of a Core the plant cannot show is its own: how this plant waives the check.
    """

    def __init__(self, address: GrpcAddress, expected: CoreIdentity, client_factory: Callable[[str], CoreClient], *,
                 allow_shared_host: bool = False, probe: LocalCoreProbe | None = None,
                 idle_timeout_s: float = MANAGER_IDLE_TIMEOUT_S, clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep,
                 shared_host_hint: str = PROFILE_SHARED_HOST_HINT) -> None:
        self.address = address
        self.expected = expected
        self._client_factory = client_factory
        self._allow_shared_host = allow_shared_host
        self._probe = probe or LocalCoreProbe()
        self._idle_timeout_s = idle_timeout_s
        self._clock = clock
        self._sleep = sleep
        self._shared_host_hint = shared_host_hint

    def create_client(self) -> CoreClient:
        """A new, unconnected client for the address (reset() makes one per reset)."""
        return self._client_factory(str(self.address))

    def reset(self, abandoned: Callable[[], bool] = _never) -> CoreResetReport:
        """``abandoned()`` true: the caller has given up on this reset, so no further command goes to Core."""
        if not self._allow_shared_host:
            reason = self._probe.why_not_local(self.address)
            if reason is not None:
                return CoreResetReport(ResetOutcome.NOT_OWNED, (
                    f"Core at {self.address} left as it is: {reason}. {self._shared_host_hint}"))
        client: CoreClient | None = None
        try:
            client = self.create_client()
            if not client.connect(max_retries=1, timeout_ms=CONNECT_TIMEOUT_MS):
                return CoreResetReport(ResetOutcome.UNREACHABLE,
                                       f"no Core answered at {self.address} within {CONNECT_TIMEOUT_MS / 1000:g} s")
            actual = CoreIdentity.from_robot_info(client.get_robot_info())
            if actual != self.expected:
                return CoreResetReport(ResetOutcome.OTHER_ROBOT, (
                    f"Core at {self.address} left as it is: it runs {actual}, this simulator {self.expected}"))
            manager = self._bring_manager_to_idle(client, abandoned)
            if abandoned():
                return self._abandoned_report()
            # power_off goes out even when the manager is not Idle: the robot must be off before the world jumps
            # back to the start pose, or Core would drive it from the old pose; the fault this causes is reported.
            if not client.power_off(POWER_DEVICES):
                return CoreResetReport(ResetOutcome.FAILED, f"Core at {self.address} refused power_off")
            if manager.idle:
                return CoreResetReport(ResetOutcome.RESET,
                                       f"Core at {self.address} ({actual}): {manager.detail}, power off")
            return CoreResetReport(ResetOutcome.RESET_WITH_FAULT, (
                f"Core at {self.address} ({actual}): control manager NOT disabled ({manager.detail}), power off "
                "anyway, so Core reports a control manager fault: call reset_fault_control_manager() before "
                "enable_control_manager()"))
        except Exception as error:  # noqa: BLE001 - the SDK raises RuntimeError; a reset must not end the run
            return CoreResetReport(ResetOutcome.FAILED, f"Core reset at {self.address} failed: {error}")
        finally:
            if client is not None:
                with contextlib.suppress(Exception):
                    client.disconnect()

    def _bring_manager_to_idle(self, client: CoreClient, abandoned: Callable[[], bool]) -> _ManagerResult:
        """Cancel a running command, then disable the control manager once no command runs, within the timeout."""
        cancelled = cancel_pending = False
        deadline = self._clock() + self._idle_timeout_s
        while not abandoned():
            manager = client.get_control_manager_state()
            state = _enum_name(manager.state)
            if state == "Idle":
                return _ManagerResult(True, "control manager disabled" if cancelled else "control manager idle")
            if state != "Enabled":
                return _ManagerResult(False, f"it is in {state}")
            if _enum_name(manager.control_state) != "Idle":
                if not cancel_pending:
                    client.cancel_control()  # its answer is not used: the loop watches the control state instead
                    cancelled = cancel_pending = True
            elif client.disable_control_manager():
                return _ManagerResult(True, "running command cancelled, control manager disabled" if cancelled
                                      else "control manager disabled")
            else:
                cancel_pending = False  # a command arrived between the two calls: cancel it as well
            if self._clock() >= deadline:
                return _ManagerResult(False, (
                    f"a command still ran {self._idle_timeout_s:g} s after cancel_control; Core's control loop "
                    "advances only while physics steps"))
            self._sleep(MANAGER_POLL_S)
        return _ManagerResult(False, "abandoned")

    def _abandoned_report(self) -> CoreResetReport:
        return CoreResetReport(ResetOutcome.TIMED_OUT, f"Core reset at {self.address} abandoned")


class BackgroundCoreReset:
    """One :meth:`CoreResetter.reset` on a daemon thread; the plant polls it from its main loop and keeps stepping.

    Lockstep: Core's control loop ticks once per plant state, so a command the reset cancels can end only
    while physics steps; a reset that blocked the main loop would wait for a Core that cannot move. The
    thread is a daemon and the wait is bounded, because rby1_sdk calls after connect have no deadline: a
    Core that hangs must neither keep the plant waiting nor keep the process alive. A reset given up on is
    told so (``abandoned``) and starts no further call, so it does not power off the robot after the world
    reset; a call already under way may still reach Core. Limit: rby1_sdk 0.10.2 holds the GIL in
    ``get_robot_info`` and ``get_control_manager_state``, so a Core that hangs inside one of them stops the
    main loop as well.
    """

    def __init__(self, resetter: CoreResetter, timeout_s: float = BACKGROUND_TIMEOUT_S,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._resetter = resetter
        self._timeout_s = timeout_s
        self._clock = clock
        self._deadline = clock() + timeout_s
        self._abandoned = threading.Event()
        self._done = threading.Event()
        self._report: CoreResetReport | None = None
        self._thread = threading.Thread(target=self._run, name="rby1-sim-core-reset", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        try:
            self._report = self._resetter.reset(abandoned=self._abandoned.is_set)
        except Exception as error:  # noqa: BLE001 - reset() reports the SDK's errors; this is a bug, kept in the report
            self._report = CoreResetReport(ResetOutcome.FAILED,
                                           f"Core reset at {self._resetter.address} failed: {error!r}")
        finally:
            self._done.set()

    def poll(self) -> CoreResetReport | None:
        """The report once the reset has ended or timed out, else None (call again on the next loop pass)."""
        if self._done.is_set():
            return self._report
        if self._clock() < self._deadline:
            return None
        self._abandoned.set()
        return CoreResetReport(ResetOutcome.TIMED_OUT, (
            f"Core at {self._resetter.address} did not finish its reset within {self._timeout_s:g} s; the simulator "
            "resets without it and sends it nothing more"))

    def abandon(self) -> None:
        """The caller gives up on this reset (it stops): no further call goes to Core; one under way may finish."""
        self._abandoned.set()

    def wait(self, timeout: float | None = None) -> bool:
        """Tests and shutdown: block until the thread has ended."""
        return self._done.wait(timeout)
