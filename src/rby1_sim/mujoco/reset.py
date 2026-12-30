# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""World reset of the MuJoCo plant (P3.10 for MuJoCo) and its test-only FAULT trigger.

A reset takes the Isaac plant's path (P1.08, P3.10), so ``rby1-sim reset`` and the reset marker work alike on both
engines:

.. code-block:: text

    marker      touch /tmp/rby1-sim/reset (rby1-sim reset does it with docker exec)
    Core reset  on a thread while physics keeps stepping: cancel the running command, disable the control manager,
                power off; only a Core shown to be this plant's (rby1_sim.core.reset, rby1_sim.core.ownership)
    PAUSE       on the current link (spec 10.2), so Core does not count what follows as a lost plant
    settle      after a power-off, core.reset_settle_s (--core-reset-settle-s) for Core to take it
    world       the plant back to the model's start, the link back to LINK: the next HELLO carries epoch + 1, which
                resets Core's joint driver (DEC-06, P2.16); a FAULT ends here
    power on    rby1-sim reset powers the robot on again and clears a control manager fault (session_power)

Physics keeps stepping during the Core reset because Core's control loop advances only with the plant's states
(lockstep): a cancelled command winds down only while physics steps. In FAULT physics does not step, so Core may not
reach Idle in time; the power-off then goes out anyway and Core reports a control manager fault, which the power-on
step of ``rby1-sim reset`` clears, as on the Isaac plant.

The Core reset needs rby1_sdk. The MuJoCo engine image ships its wheel; a plant whose Python has none resets the
world and the link only, and says so on every reset.
"""
from __future__ import annotations

import importlib.util
import math
import sys
from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

from rby1_sim.common.grpc_address import GrpcAddress
from rby1_sim.common.reset_marker import DEBUG_FAULT_MARKER, ResetMarker
from rby1_sim.core.ownership import CoreIdentity
from rby1_sim.config import schema as profile_schema
from rby1_sim.core.reset import BackgroundCoreReset, CoreClient, CoreResetter
from rby1_sim.models import registry

if TYPE_CHECKING:
    from rby1_sim.models.torque_plant import SafetyBound

__all__ = [
    "DEBUG_FAULT_JOINT",
    "DEBUG_FAULT_MARKER",
    "DEFAULT_RESET_SETTLE_S",
    "SHARED_HOST_HINT",
    "DebugFaultMarker",
    "DebugFaultTrigger",
    "MujocoResetMarker",
    "ResetReady",
    "WorldReset",
    "build_core_resetter",
    "sdk_available",
]

_LOG = "[MuJoCo plant]"
# Every RB-Y1 model has it (registry._BODY_JOINT_NAMES), and its bound is small, so the trigger reads like a real
# fault of an arm joint.
DEBUG_FAULT_JOINT = "right_arm_6"
# The trigger's torque over the joint's bound: clearly beyond it, still finite, so the FAULT is a BOUND one.
_DEBUG_FAULT_FACTOR = 2.0
# The profile's default (core.reset_settle_s), the Isaac plant's settle: the plant takes it as a flag instead.
DEFAULT_RESET_SETTLE_S = float(profile_schema.KEY_BY_NAME["core.reset_settle_s"].default)
# This plant reads no profile: its waiver is a flag, which rby1-sim run sets from the profile key.
SHARED_HOST_HINT = ("Start the plant with --core-allow-shared-host (rby1-sim run passes it for "
                    "core.allow_shared_host = true) only if that Core is this simulator's.")


class MujocoResetMarker(ResetMarker):
    """The reset marker with the MuJoCo plant's log prefix (it has no Backspace)."""

    STALE = f"{_LOG} removed a stale reset marker {{path}}"
    UNAVAILABLE = f"{_LOG} reset marker {{path}} unavailable ({{error}}); this plant cannot be reset"
    READY = f"{_LOG} headless reset: touch {{path}}"
    REFUSED = f"{_LOG} cannot take the reset marker {{path}} ({{error}}); marker resets are off"


class DebugFaultMarker(ResetMarker):
    """The marker of :class:`DebugFaultTrigger`: one ``touch`` is one FAULT."""

    STALE = f"{_LOG} removed a stale debug FAULT marker {{path}}"
    UNAVAILABLE = f"{_LOG} debug FAULT marker {{path}} unavailable ({{error}}); the trigger is off"
    READY = f"{_LOG} TEST ONLY: FAULT trigger armed, touch {{path}} to fault {DEBUG_FAULT_JOINT}"
    REFUSED = f"{_LOG} cannot take the debug FAULT marker {{path}} ({{error}}); the trigger is off"


def sdk_available() -> bool:
    """Whether this Python can import rby1_sdk, without importing it (it loads gRPC)."""
    return importlib.util.find_spec("rby1_sdk") is not None


def _sdk_client_factory(base_model: str) -> Callable[[str], CoreClient]:
    """``address -> unconnected rby1_sdk robot``; rby1_sdk takes the base model name ("a", "m")."""
    def create(address: str) -> CoreClient:
        from rby1_sdk import create_robot

        return create_robot(address, base_model)

    return create


def build_core_resetter(model: registry.ModelId, grpc_address: str, allow_shared_host: bool = False, *,
                        client_factory: Callable[[str], CoreClient] | None = None) -> CoreResetter:
    """The Core half of a reset: only a Core that reports the model this plant simulates is reset."""
    config = registry.model_config(model)
    expected = CoreIdentity(model=model.robot, version=model.version, dof=len(config.cpp_joint_names))
    return CoreResetter(GrpcAddress.parse(grpc_address), expected,
                        client_factory or _sdk_client_factory(config.base_model),
                        allow_shared_host=allow_shared_host, shared_host_hint=SHARED_HOST_HINT)


@dataclass(frozen=True)
class ResetReady:
    """The Core half is done (or skipped): the world may reset now. ``detail`` says what happened to Core, and
    ``settle_s`` how long to wait after the PAUSE before the world resets (0 unless Core took a power-off)."""

    detail: str
    warning: bool
    settle_s: float = 0.0


class WorldReset:
    """The reset's two states, idle and Core reset pending; the runner polls it once per loop pass.

    :meth:`poll` takes the marker, starts the Core reset (``start_core_reset``, a :class:`BackgroundCoreReset` unless
    a test passes another) and returns :class:`ResetReady` once it ended; the runner then resets the world and the
    link. Without a ``core_resetter`` (no rby1_sdk) the world resets at once and the result is a warning. After a
    power-off the result asks for ``settle_s``, as the Isaac plant waits ``core.reset_settle_s`` (P1.08).
    """

    def __init__(self, marker: ResetMarker, core_resetter: CoreResetter | None, *,
                 settle_s: float = DEFAULT_RESET_SETTLE_S,
                 start_core_reset: Callable[[CoreResetter], BackgroundCoreReset] = BackgroundCoreReset,
                 log: Callable[[str], None] = print):
        if not (math.isfinite(settle_s) and settle_s >= 0.0):
            raise ValueError(f"settle_s must be a finite time >= 0 s, not {settle_s}")
        self.marker = marker
        self.core_resetter = core_resetter
        self.settle_s = settle_s
        self._start_core_reset = start_core_reset
        self._log = log
        self._pending: BackgroundCoreReset | None = None

    @property
    def pending(self) -> bool:
        return self._pending is not None

    def poll(self) -> ResetReady | None:
        if self._pending is None:
            if not self.marker.poll():
                return None
            if self.core_resetter is None:
                return ResetReady("Core was not reset (rby1_sdk is not importable in this plant's Python): only the "
                                  "world and the link reset; power Core off and on yourself", warning=True)
            self._log(f"{_LOG} Reset requested; resetting Core first, physics steps until it is done")
            self._pending = self._start_core_reset(self.core_resetter)
            return None
        report = self._pending.poll()
        if report is None:
            return None
        self._pending = None
        return ResetReady(report.detail, report.is_warning, self.settle_s if report.powered_off else 0.0)

    def close(self) -> None:
        """The plant stops: a pending Core reset sends Core nothing more."""
        if self._pending is not None:
            self._pending.abandon()
            self._pending = None


class DebugFaultTrigger:
    """TEST ONLY: a deterministic FAULT (spec 11) on demand, for session-level FAULT-hold and exit-5 checks.

    On its marker the next command of :data:`DEBUG_FAULT_JOINT` is replaced by twice that joint's safety bound, so
    the plant's own bound check enters FAULT and every later step (fault bits to Core, hold, exit 5 or reset) is the
    real path. A default run never has one: only the hidden ``--debug-fault-marker`` flag of the plant arms it,
    which ``rby1-sim run`` passes only with its hidden ``--debug-fault-trigger``.
    """

    def __init__(self, marker: ResetMarker, bound: SafetyBound, joint: str = DEBUG_FAULT_JOINT):
        if joint not in bound.joint_names:
            raise ValueError(f"no joint {joint!r} to fault in this model")
        self.marker = marker
        self.joint = joint
        self._index = bound.joint_names.index(joint)
        self._torque = _DEBUG_FAULT_FACTOR * float(bound.bounds[self._index])
        # The link's command is a read-only view; the replaced command goes into this buffer instead.
        self._command = np.zeros(len(bound.joint_names))

    def __call__(self, torque: np.ndarray) -> np.ndarray:
        """Called with each command before the bound check; returns it unchanged unless the marker is there."""
        if not self.marker.poll():
            return torque
        print(f"{_LOG} TEST ONLY: debug FAULT trigger: {self.joint} commanded {self._torque!r} N*m",
              file=sys.stderr, flush=True)
        self._command[:] = torque
        self._command[self._index] = self._torque
        return self._command
