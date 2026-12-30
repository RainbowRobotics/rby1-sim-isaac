# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``rby1-sim reset``: power-cycle a session's own Core and reset its world (P3.10).

Both plants already know how to reset (P1.08, P3.01; the MuJoCo plant since P3.10 for MuJoCo,
:mod:`rby1_sim.mujoco.reset`): on its reset marker the plant cancels Core's command, disables the control manager
and powers off, on its own Core only, then resets the world and links again with epoch + 1, which resets Core's
joint driver (delay line, previous q, wheel target; DEC-06). A reset also ends a plant FAULT (spec 11). This command
triggers that from the host and finishes the power cycle:

1. ``touch`` the plant's reset marker in the session container (``docker exec``).
2. Wait until the owning ``rby1-sim run`` records the new epoch in ready.json, relaying the plant's own report of
   the Core reset meanwhile.
3. Power the robot on again in the session container (:mod:`rby1_sim.isaac.session_power`, sent as source to the
   image's Python, ``EngineRuntime.image_python``), which clears the simulated protection latches as a power cycle
   of the robot does (DEC-31), clear a control manager fault, and check that no fault is left.

Every Core call happens inside the session's network namespace, so a reset can never reach the host's Core at
50051 or another session's.
"""
from __future__ import annotations

import json
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import TextIO

from rby1_sim.cli import diagnostics, sessions
from rby1_sim.cli.docker import last_line
from rby1_sim.cli.sessions import OpsHost, SessionState
from rby1_sim.cli.isolation import EngineRuntime
from rby1_sim.cli.session import ISAAC_ENGINE
from rby1_sim.common.errors import ConfigError, ExitCode, PeerLostError
from rby1_sim.common.reset_marker import DEFAULT_RESET_MARKER

DEFAULT_TIMEOUT_S = 120.0
POLL_S = 0.2
# The plants' log prefixes (rby1_sim.isaac.app, rby1_sim.mujoco.runner): their reset lines are repeated on the
# terminal of the reset, and their warnings collected.
_PLANT_PREFIXES = ("[Simulation] ", "[MuJoCo plant] ")
_WARNING = "WARNING: "
# The power-on helper's result line (rby1_sim.isaac.session_power.RESULT_PREFIX; tests keep the two equal).
RESULT_PREFIX = "rby1-sim-reset-result: "


def _helper_source() -> str:
    # Read as text, never imported: it imports rby1_sdk, which only the image has (see its docstring).
    return (Path(__file__).resolve().parents[1] / "isaac" / "session_power.py").read_text(encoding="utf-8")


@dataclass(frozen=True)
class ResetResult:
    epoch_before: int
    epoch_after: int
    # The power-on helper's report (rby1_sim.isaac.session_power.finish_reset), None when it printed none.
    power: dict | None
    plant_warnings: tuple[str, ...]

    @property
    def fault(self) -> bool:
        return self.power is None or bool(self.power.get("fault")) or bool(self.power.get("error"))

    @property
    def exit_code(self) -> int:
        # DEC-08: a fault Core keeps after the reset, or a Core that did not answer, is a peer fault.
        return int(ExitCode.PEER_LOST if self.fault else ExitCode.OK)


def reset_session(ops: OpsHost, name: str, *, power_on: bool = True, timeout_s: float = DEFAULT_TIMEOUT_S,
                  err: TextIO, say: Callable[[str], None]) -> ResetResult:
    """Reset a ready session; raises ConfigError (3) when it is not ready, PeerLostError (5) when it ends or stalls."""
    view = sessions.inspect_session(ops, name)
    if view.state is not SessionState.READY or view.epoch is None:
        hint = sessions.HINTS.get(view.state, "start it with rby1-sim run")
        raise ConfigError(f"session {name!r} is {view.state.value}, not ready; {hint.format(name=name)}")
    runtime = sessions.container_runtime(ops, view.container)
    epoch = view.epoch
    tail = diagnostics.LogTail(view.state_dir / "plant.log")
    marker = ops.docker.call("exec", view.container, "touch", DEFAULT_RESET_MARKER.as_posix())
    if marker.returncode != 0:
        raise ConfigError(f"cannot write the reset marker in {view.container}: {last_line(marker)}")
    say(f"reset requested (epoch {epoch}); the plant resets Core (power off) and the world")
    if not view.headless and runtime.engine == ISAAC_ENGINE:
        say("the world waits paused after the reset: press Play in the Isaac Sim window")
    warnings = []
    deadline = ops.clock() + timeout_s
    while True:
        for line in tail.lines():
            prefix = next((prefix for prefix in _PLANT_PREFIXES if line.startswith(prefix)), None)
            if prefix is not None:
                print(line, file=err, flush=True)
                if line.startswith(prefix + _WARNING):
                    warnings.append(line.removeprefix(prefix + _WARNING))
        current = sessions.inspect_session(ops, name)
        if current.state is not SessionState.READY:
            # The run stops the session when Core or the plant ends (Core gives up on a plant that stalls).
            raise PeerLostError(f"session {name!r} stopped being ready during the reset (now "
                                f"{current.state.value}); see {view.state_dir / 'plant.log'} and "
                                f"{view.state_dir / 'core.log'}")
        if current.epoch is not None and current.epoch > epoch:
            break
        if ops.clock() >= deadline:
            dump = diagnostics.request_thread_dump(ops.docker, view.container, view.state_dir / "plant.log")
            raise PeerLostError(f"the plant did not link again within {timeout_s:g} s of the reset (epoch still "
                                f"{epoch}); {dump}; see {view.state_dir / 'plant.log'}")
        ops.sleep(POLL_S)
    say(f"linked again at epoch {current.epoch}")
    power = _finish_power_cycle(ops, current, runtime, power_on)
    return ResetResult(epoch, current.epoch, power, tuple(warnings))


def _finish_power_cycle(ops: OpsHost, view: sessions.SessionView, runtime: EngineRuntime,
                        power_on: bool) -> dict | None:
    robot = (view.ready or {}).get("robot") or {}
    args = ["exec", view.container, runtime.image_python, "-c", _helper_source(), "--model",
            str(robot.get("model")), "--version", str(robot.get("version"))]
    if not power_on:
        args.append("--no-power-on")
    result = ops.docker.call(*args)
    for line in reversed((result.stdout or "").splitlines()):
        if line.startswith(RESULT_PREFIX):
            try:
                document = json.loads(line.removeprefix(RESULT_PREFIX))
            except ValueError:
                break
            return document if isinstance(document, dict) else None
    return {"error": f"the power-on step printed no result ({last_line(result)})", "fault": True}


def describe(result: ResetResult, power_on: bool) -> list[str]:
    """What the reset left, for the terminal."""
    power = result.power or {}
    after = power.get("after") or {}
    lines = []
    if power.get("error"):
        lines.append(f"ERROR: {power['error']}")
    if after:
        powered = "powered on" if after.get("powered") else "powered off"
        lines.append(f"Core after the reset: control manager {after.get('control_manager')}, {powered}"
                     f"{', fault reset' if power.get('fault_reset') else ''}")
        for joint, bits in sorted((after.get("trips") or {}).items()):
            lines.append(f"  {joint}: protection latch {'/'.join(bits)} still set")
        if not power_on and result.fault:
            lines.append("--no-power-on leaves a fault as it is: run rby1-sim reset without it to power cycle")
    if not result.fault:
        what, next_step = (("power cycled", "servo on") if power_on
                           else ("powered off (--no-power-on)", "power on, servo on"))
        lines.append(f"reset done: epoch {result.epoch_before} -> {result.epoch_after}, {what}, no fault; "
                     f"{next_step} and enable the control manager to move again")
    return lines
