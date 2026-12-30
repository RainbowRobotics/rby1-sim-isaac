# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The one place that touches Isaac Sim's private physics-step interface (P5.01).

The physics owner thread steps PhysX itself instead of letting ``World.step`` do it, so that only that thread ever
steps physics. Isaac Sim 6.2 has no public call for one bare physics step; ``World.step(render=False)`` and
``SimulationManager.step`` both end in ``SimulationManager._physics_sim_interface.simulate(dt, time)``, a private
class attribute. Adapter pattern: :class:`PhysicsStepInterface` wraps it behind ``simulate(dt, time)`` and refuses
an Isaac Sim version it was not checked against, so an upgrade that moves the attribute fails at start with a
clear message (exit 4) instead of stepping wrongly. The default single-thread loop does not use it.
"""
from __future__ import annotations

from collections.abc import Callable
from typing import Protocol

from rby1_sim.common.errors import MismatchError

__all__ = ["CHECKED_ISAAC_SIM_VERSIONS", "PhysicsStepInterface", "isaac_sim_version", "parse_version"]

# Isaac Sim (major, minor) releases whose SimulationManager._physics_sim_interface.simulate(dt, time) was checked:
# 6.2 (isaacsim.core.simulation_manager 1.17, PhysicsContext._step and SimulationManager.step call it the same way).
CHECKED_ISAAC_SIM_VERSIONS: frozenset[tuple[int, int]] = frozenset({(6, 2)})


class _Simulate(Protocol):
    def simulate(self, dt: float, current_time: float) -> None: ...


def parse_version(text: str) -> tuple[int, int] | None:
    """(major, minor) of an Isaac Sim version such as ``6.2.0-rc.14+release...``; None when it has no such form."""
    parts = text.strip().split(".")
    try:
        return int(parts[0]), int(parts[1])
    except (IndexError, ValueError):
        return None


def isaac_sim_version() -> str:
    """The running Isaac Sim's version (its VERSION file), '' when unknown."""
    from isaacsim.core.version import get_version

    return get_version()[0]


class PhysicsStepInterface:
    """``simulate(dt, time)`` of the running PhysX scene; see the module docstring."""

    def __init__(self, interface: _Simulate, version: str):
        self._simulate = interface.simulate
        self.version = version

    @classmethod
    def from_isaac(cls, simulation_manager: object | None = None,
                   read_version: Callable[[], str] = isaac_sim_version) -> "PhysicsStepInterface":
        """The interface of this process's ``SimulationManager``; MismatchError (exit 4) when it cannot be trusted."""
        version = read_version()
        parsed = parse_version(version)
        checked = ", ".join(f"{major}.{minor}" for major, minor in sorted(CHECKED_ISAAC_SIM_VERSIONS))
        if parsed not in CHECKED_ISAAC_SIM_VERSIONS:
            raise MismatchError(
                f"the physics thread steps PhysX through Isaac Sim's private "
                f"SimulationManager._physics_sim_interface, checked only on Isaac Sim {checked}; this image runs "
                f"Isaac Sim {version or 'of unknown version'}. Run without --physics-thread (the default loop needs "
                f"no private interface), or use an image of Isaac Sim {checked}")
        if simulation_manager is None:
            from isaacsim.core.simulation_manager import SimulationManager as simulation_manager
        interface = getattr(simulation_manager, "_physics_sim_interface", None)
        if not callable(getattr(interface, "simulate", None)):
            raise MismatchError(f"Isaac Sim {version} has no SimulationManager._physics_sim_interface.simulate(); "
                                "run without --physics-thread")
        return cls(interface, version)

    def simulate(self, dt: float, current_time: float) -> None:
        self._simulate(dt, current_time)
