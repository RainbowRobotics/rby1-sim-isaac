# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Lockstep runner of the MuJoCo torque plant (plan task P4.03): ``python -m rby1_sim.mujoco``.

rby1 Core runs in ``isaac`` mode with the torque plant protocol (``app_main isaac --plant-protocol torque``, or
``auto``) and the plant links to it with :class:`~rby1_sim.common.core_link.CoreLink` (P3.01). One loop pass::

    reset?  the reset marker (rby1-sim reset): Core reset while physics steps, PAUSE, settle, world + LINK (epoch + 1)
    LINK?   connect, send state 0 (the present physics state, zero torque)
    wait for the command that answers the last state (CoreLink resends and relinks by itself)
    safety bound (spec 11)  --fail-->  FAULT: no step, state k resent with the fault bits until a reset
    step with the torque unchanged, send state k + 1, wait for the next wall-clock slot (--realtime)

Physics never steps without a command of the current link. ``--viewer`` opens MuJoCo's window
(:mod:`rby1_sim.mujoco.viewer`) and ``--gripper`` drives the RB gripper over the ``rb_gripper`` UDP bridge
(:mod:`rby1_sim.mujoco.gripper`); both run as device observers after each physics step, once Core has the state,
and again on every pass of the FAULT hold. While the plant waits for Core (LINK, or a command that does not come)
they do not run: the window is not refreshed and the gripper state pauses until Core answers.

A world reset (:mod:`rby1_sim.mujoco.reset`) takes the Isaac plant's path: the reset marker, the Core reset on a
thread while physics steps, PAUSE on the link, the settle after a power-off (``--core-reset-settle-s``, the
profile's ``core.reset_settle_s``), then the world back to its start and the link to LINK, so the next HELLO carries
epoch + 1 (DEC-06). It also ends a FAULT. As on the Isaac plant a FAULT therefore holds until a reset (Core sees the
fault bits meanwhile); ``--fault-hold-s`` bounds the hold for a supervisor or CI job, after which the run exits 5,
DEC-08's unrecoverable fault. A run that ends in FAULT for any reason exits 5.

Paths are the engine image's (DEC-10): Core's install is ``/opt/rby1/core/app`` with the MJCF, the URDF, the
control JSON and ``libmujoco.so.<version>``; ``--core-dir`` names another one (a Core build tree on a host).
"""
from __future__ import annotations

import argparse
import ipaddress
import json
import math
import os
import signal
import socket
import sys
import time
import traceback
from collections.abc import Callable, Sequence
from contextlib import ExitStack
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any

from rby1_sim.common import loop_runtime
from rby1_sim.common.constants import (
    GRIPPER_CMD_PORT,
    GRIPPER_HOST,
    GRIPPER_STATE_PORT,
    ROBOT_CMD_PORT,
    ROBOT_STATE_HOST,
    ROBOT_STATE_PORT,
)
from rby1_sim.common.core_link import CoreLink, CoreLinkTimeouts
from rby1_sim.common.errors import ConfigError, ExitCode, exit_on_sim_error
from rby1_sim.common.link_status import LinkStatusFile
from rby1_sim.common.reset_marker import DEFAULT_RESET_MARKER
from rby1_sim.config import core_command
from rby1_sim.config import schema as profile_schema
from rby1_sim.models import control as control_json
from rby1_sim.models import registry
from rby1_sim.models import torque_plant
from rby1_sim.mujoco.viewer import DEFAULT_RENDER_HZ

if TYPE_CHECKING:
    import numpy as np

    from rby1_sim.models.torque_plant import SafetyBound
    from rby1_sim.mujoco.plant import MujocoTorquePlant
    from rby1_sim.mujoco.reset import ResetReady, WorldReset

__all__ = [
    "PLANT_KIND",
    "MujocoRunner",
    "RunReport",
    "StopRequested",
    "build_parser",
    "chain_observers",
    "main",
]

PLANT_KIND = "mujoco"  # HELLO plant_kind, Core's log label (spec 5.2)
_LOG = "[MuJoCo plant]"
RATE_LOG_STEPS = 500  # one line per simulated second, as the Isaac plant prints it
# None: a FAULT holds until a reset or a stop, as on the Isaac plant (spec 11: no step until a reset).
DEFAULT_FAULT_HOLD_S: float | None = None
# The profile's default (core.grpc_address): Core in the plant's own container.
_DEFAULT_GRPC_ADDRESS = str(profile_schema.KEY_BY_NAME["core.grpc_address"].default)
# The profile's default and bound of core.reset_settle_s, so the flag takes what the profile key takes.
_SETTLE_KEY = profile_schema.KEY_BY_NAME["core.reset_settle_s"]
_DEFAULT_RESET_SETTLE_S = float(_SETTLE_KEY.default)
_MAX_RESET_SETTLE_S = float(_SETTLE_KEY.maximum)


class StopRequested(Exception):
    """SIGINT or SIGTERM: leave the loop wherever it waits and end the run normally (exit 0, 5 in FAULT)."""


@dataclass
class RunReport:
    """What one run did; ``python -m rby1_sim.mujoco --output FILE`` writes it as JSON."""

    status: str  # "ok", or "fault" when the run ended in FAULT (spec 11); the process then exits 5
    stop_reason: str  # "signal", "step_limit", "stop", "fault" (--fault-hold-s ended the hold)
    model: str
    steps: int  # physics steps of the whole run, across resets
    simulation_time_s: float
    # From the end of the first physics step to the end of the last: steps - 1 periods, without the wait for Core.
    wall_time_s: float
    # Simulated over wall time of those same steps - 1 periods. Real-time pacing caps it at 1.0: it shows that the
    # plant kept up, not that it ran ahead.
    realtime_factor: float | None
    # The lowest factor of a rate window (RATE_LOG_STEPS steps, the rate lines); None before the first full window.
    realtime_factor_min: float | None
    realtime: bool
    pacer_restarts: int
    epoch: int
    relinks: int
    state_resends: int
    link_drops: str | None
    fault: str | None
    scheduler: dict
    joint_names: list[str]
    joint_positions: list[float]
    isaac_modules_loaded: bool = field(default=False)
    # P4.04, appended so older readers keep their fields: whether the window and the RB gripper drive ran.
    viewer: bool = field(default=False)
    gripper: bool = field(default=False)
    # P3.10 for MuJoCo, appended likewise: world resets done, and FAULTs entered (a reset may have ended them).
    resets: int = field(default=0)
    faults: int = field(default=0)

    def to_json(self) -> str:
        return json.dumps(asdict(self), indent=2) + "\n"


class MujocoRunner:
    """One plant session: ``run()`` until the step limit, :meth:`request_stop` or :class:`StopRequested`.

    ``step_observer(plant)`` runs after every physics step, before the state goes out (tests, telemetry).
    ``device_observer(plant)`` runs after the state went out, so the window and the gripper bridge do not delay
    Core's state, and ``hold_observer(plant)`` on every pass of the FAULT hold (about every ``T_RESEND``), where
    physics no longer steps. ``world_reset`` (:class:`~rby1_sim.mujoco.reset.WorldReset`) is polled once per pass;
    ``reset_observer(plant)`` runs after each world reset (the gripper drive holds its new pose).
    ``command_filter(torque)`` returns the command to check and apply, before the bound check: only the test-only
    :class:`~rby1_sim.mujoco.reset.DebugFaultTrigger` uses it. The plant's step makes no numpy array; Python, the
    MuJoCo binding and the link keep their own small overhead. The rate line every :data:`RATE_LOG_STEPS` steps
    is the loop's only output in a run without reset or FAULT.
    """

    def __init__(self, plant: MujocoTorquePlant, link: CoreLink, bound: SafetyBound, *,
                 pacer: loop_runtime.RealtimePacer | None = None, max_steps: int = 0,
                 step_observer: Callable[[MujocoTorquePlant], None] | None = None, rate_log: bool = True,
                 fault_hold_s: float | None = DEFAULT_FAULT_HOLD_S,
                 device_observer: Callable[[MujocoTorquePlant], None] | None = None,
                 hold_observer: Callable[[MujocoTorquePlant], None] | None = None,
                 world_reset: WorldReset | None = None,
                 reset_observer: Callable[[MujocoTorquePlant], None] | None = None,
                 command_filter: Callable[[np.ndarray], np.ndarray] | None = None):
        if bound.joint_names != plant.joint_names or link.identity.joint_names != plant.joint_names:
            raise ValueError("the plant, its safety bound and its link must list the same joints in Core order")
        if max_steps < 0:
            raise ValueError(f"max_steps must be 0 (no limit) or positive, not {max_steps}")
        if fault_hold_s is not None and not (math.isfinite(fault_hold_s) and fault_hold_s >= 0.0):
            raise ValueError(f"fault_hold_s must be None (until a reset) or a finite time >= 0 s, not {fault_hold_s}")
        self.plant = plant
        self.link = link
        self.bound = bound
        self.pacer = pacer
        self.max_steps = max_steps
        self.step_observer = step_observer
        self.device_observer = device_observer
        self.hold_observer = hold_observer
        self.world_reset = world_reset
        self.reset_observer = reset_observer
        self.command_filter = command_filter
        self.rate_log = rate_log
        self.fault_hold_s = fault_hold_s
        self._stop = False
        self.fault: str | None = None
        self._fault_wall = 0.0
        # The whole run's physics steps: the plant's own count restarts at each world reset.
        self.steps = 0
        self.resets = 0
        self.faults = 0
        # Wall clock and step count at the end of the first physics step, and the end of the last one.
        self._first_step_wall: float | None = None
        self._first_step = 0
        self._last_step_wall: float | None = None
        self._rate_window_wall = 0.0
        self._rate_window_time = 0.0
        # Set by a world reset: the next LINK (its HELLO/ACK and the settle before it) starts a new rate window.
        self._restart_rate_window = False
        self.realtime_factor_min: float | None = None

    def request_stop(self) -> None:
        """End the run after the present loop pass (from another thread or a callback)."""
        self._stop = True

    def run(self) -> str:
        """The physics loop; returns why it stopped ("step_limit", "stop", "signal" or "fault")."""
        plant, link, bound, pacer = self.plant, self.link, self.bound, self.pacer
        max_steps, observer = self.max_steps, self.step_observer
        device_observer, hold_observer = self.device_observer, self.hold_observer
        world_reset, command_filter = self.world_reset, self.command_filter
        fault_hold_s = self.fault_hold_s
        try:
            while not self._stop:
                if max_steps and self.steps >= max_steps:
                    return "step_limit"
                if world_reset is not None:
                    ready = world_reset.poll()
                    if ready is not None:
                        self._reset_world(ready)
                if link.in_fault:
                    if fault_hold_s is not None and time.monotonic() - self._fault_wall >= fault_hold_s:
                        return "fault"
                    link.hold_fault()
                    if hold_observer is not None:
                        hold_observer(plant)
                    continue
                if link.needs_link:
                    self._link()
                torque = link.wait_command()
                if command_filter is not None:
                    torque = command_filter(torque)
                if not bound.check(torque):
                    self._enter_fault(torque)
                    continue
                plant.step(torque)
                self.steps += 1
                if observer is not None:
                    observer(plant)
                link.send_state(plant.time, plant.position, plant.velocity, plant.applied_torque)
                if device_observer is not None:
                    device_observer(plant)
                self._last_step_wall = now = time.monotonic()
                if self._first_step_wall is None:
                    self._start_rate_clock(now)
                elif self.steps % RATE_LOG_STEPS == 0:
                    self._close_rate_window(now)
                if pacer is not None:
                    pacer.wait()
            return "stop"
        except StopRequested:
            return "signal"

    def _link(self) -> None:
        """LINK: HELLO until ACK, then state 0 = the present physics state with zero torque (spec 9.1)."""
        self.link.connect()
        self.plant.clear_applied_torque()
        self.link.send_state(self.plant.time, self.plant.position, self.plant.velocity, self.plant.applied_torque)
        if self.pacer is not None:
            self.pacer.reset()
        if self._restart_rate_window:
            # A reset's wall time is not a rate window's (the settle, the relink): the next window starts here.
            self._restart_rate_window = False
            self._rate_window_wall, self._rate_window_time = time.monotonic(), self._simulated_time

    def _enter_fault(self, torque) -> None:
        """Spec 11: name the joints, then FAULT (state k again with the fault bits, no step until a reset)."""
        bound = self.bound
        self.fault = bound.describe(torque)
        self.faults += 1
        until = ("a reset (rby1-sim reset)" if self.fault_hold_s is None
                 else f"a reset, for at most {self.fault_hold_s:g} s (--fault-hold-s), then the plant exits 5")
        print(f"{_LOG} FAULT: rby1 core commanded a joint torque beyond the plant's safety bound (torque_limit + "
              f"friction at 1.5x the URDF velocity limit) or not finite: {self.fault}. The command is not applied "
              f"and physics holds until {until}.", flush=True)
        self.link.fault_joints(bound.over_bound, bound.non_finite)
        self._fault_wall = time.monotonic()

    def _reset_world(self, ready: ResetReady) -> None:
        """The world half of a reset (P3.10), after the Core half: start pose, LINK with epoch + 1, no FAULT."""
        plant = self.plant
        # PAUSE on the current link first (spec 10.2), so Core does not count the reset as a lost plant.
        self.link.reset()
        if ready.warning:
            print(f"{_LOG} WARNING: {ready.detail}", file=sys.stderr, flush=True)
        else:
            print(f"{_LOG} {ready.detail}", flush=True)
        if ready.settle_s > 0.0:
            # As the Isaac plant (P1.08): Core takes the power-off before the world jumps back. No state goes out
            # meanwhile, so the PAUSE is kept alive: a settle longer than Core's T_PLANT_LOST does not end Core.
            print(f"{_LOG} Waiting {ready.settle_s:.3f}s for the Core reset to settle.", flush=True)
            self.link.wait_paused(ready.settle_s)
        plant.reset()
        if self.reset_observer is not None:
            self.reset_observer(plant)
        if self.fault is not None:
            print(f"{_LOG} the reset ends the FAULT ({self.fault})", flush=True)
            self.fault = None
        self.resets += 1
        self._restart_rate_window = self._first_step_wall is not None
        print(f"{_LOG} Reset; physics resumes with the next command from Core (epoch {self.link.epoch})",
              flush=True)

    @property
    def _simulated_time(self) -> float:
        return self.steps * self.plant.dt

    def _start_rate_clock(self, now: float) -> None:
        """The end of the first step starts every rate interval: the pacer's schedule starts there too."""
        self._first_step_wall = self._rate_window_wall = now
        self._first_step = self.steps
        self._rate_window_time = self._simulated_time

    def _close_rate_window(self, now: float) -> None:
        sim_time = self._simulated_time
        wall_dt, sim_dt = now - self._rate_window_wall, sim_time - self._rate_window_time
        if wall_dt > 0.0:
            rtf = sim_dt / wall_dt
            if self.realtime_factor_min is None or rtf < self.realtime_factor_min:
                self.realtime_factor_min = rtf
            if self.rate_log:
                print(f"wall_dt={wall_dt:.3f}s, sim_dt={sim_dt:.3f}s, rtf={rtf:.3f}", flush=True)
        self._rate_window_wall, self._rate_window_time = now, sim_time

    def report(self, stop_reason: str, model: registry.ModelId, scheduler: dict | None = None, *,
               viewer: bool = False, gripper: bool = False) -> RunReport:
        plant, link = self.plant, self.link
        simulation_time = self._simulated_time
        wall = 0.0
        if self._first_step_wall is not None and self._last_step_wall is not None:
            wall = max(0.0, self._last_step_wall - self._first_step_wall)
        # Simulated time of the steps after the first, over the same interval (no N/(N-1) fencepost). A reset's or a
        # relink's wall time counts in this interval, so they lower the factor.
        paced_time = (self.steps - self._first_step) * plant.dt
        return RunReport(
            status="fault" if self.fault is not None else "ok", stop_reason=stop_reason, model=str(model),
            steps=self.steps, simulation_time_s=simulation_time, wall_time_s=wall,
            realtime_factor=paced_time / wall if wall > 0.0 else None,
            realtime_factor_min=self.realtime_factor_min, realtime=self.pacer is not None,
            pacer_restarts=0 if self.pacer is None else self.pacer.restarts, epoch=link.epoch,
            relinks=link.counters.relinks, state_resends=link.counters.state_resends,
            link_drops=link.describe_drops(), fault=self.fault, scheduler=scheduler or loop_runtime.scheduler_state(),
            joint_names=list(plant.joint_names), joint_positions=plant.position.tolist(),
            isaac_modules_loaded=any(name == "isaacsim" or name.startswith("omni.") for name in sys.modules),
            viewer=viewer, gripper=gripper, resets=self.resets, faults=self.faults)


def chain_observers(observers: Sequence[Callable[[MujocoTorquePlant], None]],
                    ) -> Callable[[MujocoTorquePlant], None] | None:
    """One step observer that calls ``observers`` in order (None for none, the observer itself for one)."""
    observers = tuple(observers)
    if not observers:
        return None
    if len(observers) == 1:
        return observers[0]

    def observe(plant: MujocoTorquePlant) -> None:
        for observer in observers:
            observer(plant)

    return observe


# ------------------------------------------------------------------------------------------------------------------
# Command line
# ------------------------------------------------------------------------------------------------------------------


def _non_negative_int(text: str) -> int:
    value = int(text)
    if value < 0:
        raise argparse.ArgumentTypeError(f"must be 0 or positive, not {value}")
    return value


def _hold_seconds(text: str) -> float | None:
    if text.strip().lower() == "none":
        return None
    value = float(text)
    if not (math.isfinite(value) and value >= 0.0):
        raise argparse.ArgumentTypeError(f"must be a time >= 0 s, not {text}")
    return value


def _settle_seconds(text: str) -> float:
    value = float(text)
    if not (math.isfinite(value) and 0.0 <= value <= _MAX_RESET_SETTLE_S):
        raise argparse.ArgumentTypeError(f"must be a time from 0 to {_MAX_RESET_SETTLE_S:g} s, not {text}")
    return value


def _port(text: str) -> int:
    value = int(text)
    if not 0 < value < 65536:
        raise argparse.ArgumentTypeError(f"must be a UDP port 1-65535, not {value}")
    return value


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m rby1_sim.mujoco",
        description="RB-Y1 MuJoCo torque plant: applies the joint torques of rby1 Core in isaac mode "
                    "(plant protocol v1, torque mode). Headless preview (docs/mujoco.md).")
    parser.add_argument("--model", help=f"robot model ({registry.model_names()}); default: the image's "
                                        "(ROBOT_MODEL_NAME/ROBOT_MODEL_VERSION), else m_1.2")
    parser.add_argument("--core-dir", type=Path, default=control_json.IMAGE_EXE_DIR,
                        help="rby1 Core's install directory, app_main's <exe_dir> with models/, sim/control/ and "
                             "libmujoco.so.<version> (default %(default)s)")
    parser.add_argument("--control-json", type=Path,
                        help="control JSON (default: <core-dir>/sim/control/<robot>_<version>.json, Core's)")
    parser.add_argument("--control-override", action="append", default=[], metavar="JSON",
                        help="RFC 7386 merge patch on the control JSON; repeatable. Start Core with the same "
                             "effective document")
    parser.add_argument("--state-host", default=ROBOT_STATE_HOST,
                        help="where rby1 Core receives plant state (app_main --plant-bind/--state-port side; "
                             "default %(default)s)")
    parser.add_argument("--state-port", type=_port, default=ROBOT_STATE_PORT, help="default %(default)s")
    parser.add_argument("--cmd-port", type=_port, default=ROBOT_CMD_PORT,
                        help="UDP port this plant receives commands on (default %(default)s)")
    parser.add_argument("--cmd-bind", help="address the command port binds (default: 127.0.0.1 when "
                                           "--state-host is a loopback address, else 0.0.0.0)")
    parser.add_argument("--realtime", action=argparse.BooleanOptionalAction, default=True,
                        help="pace one physics step per 2 ms of wall-clock time (default); --no-realtime steps as "
                             "fast as Core answers")
    parser.add_argument("--core-restart-ok", action=argparse.BooleanOptionalAction, default=True,
                        help="after Core is lost, wait for it without limit (default); --no-core-restart-ok exits "
                             "5 after 10 s")
    parser.add_argument("--steps", type=_non_negative_int, default=0,
                        help="stop after this many physics steps; 0 runs until SIGINT/SIGTERM (default)")
    parser.add_argument("--fault-hold-s", type=_hold_seconds, default=DEFAULT_FAULT_HOLD_S, metavar="SECONDS",
                        help="after a FAULT, hold the faulted state at most this long, then stop with exit 5; a reset "
                             "within it ends the FAULT. Default (or 'none'): hold until a reset or a stop")
    parser.add_argument("--fifo-priority", type=_non_negative_int, default=0,
                        help="run the physics loop on SCHED_FIFO at this priority (Linux; 0: off, default); "
                             "optional, see docs/mujoco.md")
    parser.add_argument("--output", type=Path, help="write the run report (JSON) here when the plant stops")
    parser.add_argument("--control-work-dir", type=Path, default=control_json.IMAGE_CONTROL_WORK_DIR,
                        help="with --control-override: where the effective control JSON for Core is written "
                             "(start Core with --control-json <this dir>/<robot>_<version>.effective.json; "
                             "default %(default)s)")

    reset = parser.add_argument_group("world reset (P3.10)")
    reset.add_argument("--reset-marker", type=Path, default=DEFAULT_RESET_MARKER,
                       help="touching this file resets Core (cancel, disable, power off), then the world and the link "
                            "(epoch + 1); rby1-sim reset does it. Default %(default)s")
    reset.add_argument("--core-grpc-address", default=_DEFAULT_GRPC_ADDRESS,
                       help="Core's SDK address the reset powers off (default %(default)s, Core in the same "
                            "container); only a Core shown to be this plant's is touched")
    reset.add_argument("--core-reset-settle-s", type=_settle_seconds, default=_DEFAULT_RESET_SETTLE_S,
                       metavar="SECONDS",
                       help="after Core took the power-off, wait this long before the world resets (the profile's "
                            "core.reset_settle_s, 0-60; default %(default)g)")
    reset.add_argument("--core-allow-shared-host", action="store_true",
                       help="reset a Core whose socket this plant cannot see (another container or machine); only "
                            "when that Core is this plant's (rby1-sim run passes it for core.allow_shared_host)")
    # TEST ONLY, hidden: a deterministic FAULT on demand (rby1_sim.mujoco.reset.DebugFaultTrigger).
    reset.add_argument("--debug-fault-marker", type=Path, default=None, help=argparse.SUPPRESS)

    window = parser.add_argument_group("viewer (P4.04)")
    window.add_argument("--viewer", action=argparse.BooleanOptionalAction, default=False,
                        help="open MuJoCo's window (Linux: needs DISPLAY; macOS: start with mjpython); closing it "
                             "stops the plant. Default: headless")
    window.add_argument("--render-hz", type=float, default=DEFAULT_RENDER_HZ,
                        help="window refresh rate with --viewer (default %(default)g)")

    hand = parser.add_argument_group("RB gripper (P4.04)")
    hand.add_argument("--gripper", action=argparse.BooleanOptionalAction, default=False,
                      help="drive the RB gripper of the model (A and M v1.2: modular, M v1.3: built in); default off, "
                           "the MJCF then loads as Core's own MuJoCo loads it")
    hand.add_argument("--gripper-bridge", action=argparse.BooleanOptionalAction, default=True,
                      help="with --gripper: serve SimDynamixelBus over the rb_gripper UDP bridge (default); "
                           "--no-gripper-bridge leaves the fingers holding")
    hand.add_argument("--gripper-cmd-bind", default="0.0.0.0",
                      help="address the gripper command port binds (default %(default)s, as the Isaac plant)")
    hand.add_argument("--gripper-cmd-port", type=_port, default=GRIPPER_CMD_PORT, help="default %(default)s")
    hand.add_argument("--gripper-state-ip", default=GRIPPER_HOST,
                      help="where gripper state goes until a client's command names its own address "
                           "(default %(default)s)")
    hand.add_argument("--gripper-state-port", type=_port, default=GRIPPER_STATE_PORT, help="default %(default)s")
    return parser


def _command_bind_address(state_host: str, cmd_bind: str | None) -> str:
    """The command port binds loopback only when Core is on this host (spec 3), every address otherwise."""
    if cmd_bind is not None:
        return cmd_bind
    try:
        is_local = state_host == "localhost" or ipaddress.ip_address(state_host).is_loopback
    except ValueError:  # a host name: Core is reached over a network
        is_local = False
    return "127.0.0.1" if is_local else "0.0.0.0"


def install_stop_signals() -> dict[int, Any]:
    """SIGINT and SIGTERM raise :class:`StopRequested` in the loop; returns the previous handlers."""
    def stop(signum, _frame):
        raise StopRequested(signal.Signals(signum).name)

    previous = {}
    for signum in (signal.SIGINT, signal.SIGTERM):
        previous[signum] = signal.signal(signum, stop)
    return previous


def main(argv: list[str] | None = None) -> None:
    """DEC-08 exit codes: a SimError's own, 130 for Ctrl-C before the loop, 70 for any other exception (a bug)."""
    try:
        with exit_on_sim_error(_LOG):
            code = _run(argv)
    except KeyboardInterrupt:  # SIGINT before install_stop_signals, e.g. while MuJoCo loads
        code = 128 + signal.SIGINT
    except Exception:  # noqa: BLE001 - DEC-08: an unexpected exception is reported as 70, not Python's 1
        traceback.print_exc()
        code = ExitCode.INTERNAL
    raise SystemExit(int(code))


def _open_link(args: argparse.Namespace, identity, control, link_status: LinkStatusFile | None) -> CoreLink:
    """The link with the command port bound; a port in use or a bad address is a configuration error (exit 3)."""
    cmd_bind = _command_bind_address(args.state_host, args.cmd_bind)
    try:
        socket.getaddrinfo(args.state_host, args.state_port, type=socket.SOCK_DGRAM)
    except OSError as error:
        raise ConfigError(f"--state-host {args.state_host!r} is not an address this host can send to: {error}") \
            from error
    try:
        return CoreLink(identity, args.state_host, args.state_port, args.cmd_port, cmd_recv_ip=cmd_bind,
                        core_restart_ok=args.core_restart_ok, timeouts=CoreLinkTimeouts(),
                        configure_friction=torque_plant.friction_model_check(control),
                        on_phase=None if link_status is None else link_status.publish)
    except OSError as error:
        raise ConfigError(f"cannot bind the command port {cmd_bind}:{args.cmd_port} (--cmd-bind, --cmd-port): "
                          f"{error}. Another plant may hold it; pick a free port and start Core with the same one") \
            from error


def _start_gripper_server(args: argparse.Namespace, model: registry.ModelId):
    """The rb_gripper UDP server of the bridge, started; a port in use is a configuration error (exit 3)."""
    from rby1_sim.devices.gripper_servers import create_gripper_server

    server = create_gripper_server("rb_gripper", cmd_bind_host=args.gripper_cmd_bind,
                                   cmd_bind_port=args.gripper_cmd_port, state_send_host=args.gripper_state_ip,
                                   state_send_port=args.gripper_state_port,
                                   open_sign=registry.model_config(model).finger_open_sign)
    try:
        server.start()
    except OSError as error:
        server.close()
        raise ConfigError(f"cannot bind the gripper command port {args.gripper_cmd_bind}:{args.gripper_cmd_port} "
                          f"(--gripper-cmd-bind, --gripper-cmd-port): {error}") from error
    return server


def _run(argv: list[str] | None) -> ExitCode:
    args = build_parser().parse_args(argv)
    # Before anything heavy: the model, MuJoCo's version against Core's, the control JSON.
    from rby1_sim.mujoco.physics import load_plant_model
    from rby1_sim.mujoco.plant import MujocoTorquePlant, mujoco_safety_bound
    from rby1_sim.mujoco.reset import (
        DebugFaultMarker,
        DebugFaultTrigger,
        MujocoResetMarker,
        WorldReset,
        build_core_resetter,
        sdk_available,
    )
    from rby1_sim.mujoco.version import check_plant_mujoco
    from rby1_sim.mujoco.viewer import render_period_steps

    render_period = render_period_steps(args.render_hz, control_json.CONTROL_PERIOD_S) if args.viewer else 0
    model = registry.select_model(args.model, os.environ)
    core_dir = Path(args.core_dir)
    mujoco_version = check_plant_mujoco(core_dir)
    overrides = tuple(control_json.ControlOverride(source="--control-override", text=text)
                      for text in args.control_override)
    control = control_json.load_control(model, control_json=args.control_json,
                                        control_dir=control_json.image_control_dir(core_dir), overrides=overrides)
    plant = MujocoTorquePlant(load_plant_model(model, control, root=core_dir, gripper=args.gripper))
    bound = mujoco_safety_bound(control, torque_plant.core_urdf_velocity_limits(control, core_dir))
    print(f"{_LOG} {model.display_name}, MuJoCo {mujoco_version}, control JSON {control.source} (effective sha256 "
          f"{control.sha256}, friction model '{control.friction_model}')", flush=True)
    if overrides:
        # Written before the link exists, so a launcher that starts Core on the waiting line finds the file.
        print(f"{_LOG} control overrides applied: start rby1 core with "
              f"{' '.join(control.core_arguments(args.control_work_dir))}, or HELLO and ACK digests differ",
              flush=True)

    link_status = core_command.link_status_file(
        os.environ, control=control, work_dir=args.control_work_dir, reset_settle_s=args.core_reset_settle_s,
        reset_marker=args.reset_marker, headless=not args.viewer, state_host=args.state_host,
        endpoints={"link.state_port": args.state_port, "link.cmd_port": args.cmd_port,
                   "core.grpc_address": args.core_grpc_address})

    with ExitStack() as resources:
        # Device observers after each step, and their FAULT-hold variants (the hold has no step to wait for).
        observers: list[Callable[[MujocoTorquePlant], None]] = []
        hold_observers: list[Callable[[MujocoTorquePlant], None]] = []
        reset_observers: list[Callable[[MujocoTorquePlant], None]] = []
        window = None
        if args.viewer:
            from rby1_sim.mujoco.viewer import open_viewer

            window = open_viewer(plant.model, plant.data, platform=sys.platform, environ=os.environ)
            resources.callback(window.close)
            plant.reset()  # launch_passive ran mj_forward on the live data; start from the state Core expects
        if args.gripper:
            from rby1_sim.mujoco.gripper import GripperBridge, GripperDrive

            drive = GripperDrive(plant.model, plant.data)
            reset_observers.append(lambda _plant: drive.hold())  # mj_resetData zeroed ctrl, which would close it
            if args.gripper_bridge:
                server = _start_gripper_server(args, model)
                resources.callback(server.close)
                bridge = GripperBridge(server, drive)
                observers.append(bridge)
                hold_observers.append(bridge)  # the client's bus keeps getting the (held) finger state
            print(f"{_LOG} RB gripper driven"
                  + (f", bridge on UDP {args.gripper_cmd_bind}:{args.gripper_cmd_port}" if args.gripper_bridge
                     else ", no bridge (the fingers hold)"), flush=True)
        link = _open_link(args, torque_plant.plant_identity(model, control, PLANT_KIND), control, link_status)
        resources.callback(_close_link, link)
        marker = MujocoResetMarker(args.reset_marker)
        marker.prepare()
        resetter = None
        if sdk_available():
            resetter = build_core_resetter(model, args.core_grpc_address, args.core_allow_shared_host)
        else:
            print(f"{_LOG} note: rby1_sdk is not importable here, so a reset resets the world and the link but not "
                  "Core", flush=True)
        world_reset = WorldReset(marker, resetter, settle_s=args.core_reset_settle_s)
        resources.callback(world_reset.close)
        command_filter = None
        if args.debug_fault_marker is not None:
            fault_marker = DebugFaultMarker(args.debug_fault_marker)
            fault_marker.prepare()
            command_filter = DebugFaultTrigger(fault_marker, bound)
        if args.fifo_priority:
            # After every thread exists (the viewer's and the gripper receiver's): FIFO applies to this thread only.
            loop_runtime.apply_fifo_scheduler(args.fifo_priority)
        scheduler = loop_runtime.scheduler_state()
        pacer = loop_runtime.RealtimePacer(plant.dt) if args.realtime else None
        runner = MujocoRunner(plant, link, bound, pacer=pacer, max_steps=args.steps, fault_hold_s=args.fault_hold_s,
                              world_reset=world_reset, reset_observer=chain_observers(reset_observers),
                              command_filter=command_filter)
        if window is not None:
            from rby1_sim.mujoco.viewer import ViewerSync

            sync = ViewerSync(window, render_period, runner.request_stop)
            observers.append(sync)
            hold_observers.append(sync.while_held)
        runner.device_observer = chain_observers(observers)
        runner.hold_observer = chain_observers(hold_observers)
        previous = install_stop_signals()
        try:
            stop_reason = runner.run()
        except StopRequested:  # a signal between installing the handlers and entering the loop
            stop_reason = "signal"
        finally:
            for signum, handler in previous.items():
                signal.signal(signum, handler)
        report = runner.report(stop_reason, model, scheduler, viewer=window is not None, gripper=args.gripper)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(report.to_json(), encoding="utf-8")
    print(f"{_LOG} stopped ({report.stop_reason}): {report.steps} steps, {report.simulation_time_s:.3f} s simulated"
          + (f", real-time factor {report.realtime_factor:.4f}" if report.realtime_factor else ""), flush=True)
    if report.status == "fault":
        # DEC-08: an unrecoverable fault is 5, whatever ended the run, so a supervisor does not read it as success.
        print(f"{_LOG} ERROR: the run ended in FAULT ({report.fault}) without a reset", file=sys.stderr)
        return ExitCode.PEER_LOST
    return ExitCode.OK


def _close_link(link: CoreLink) -> None:
    drops = link.describe_drops()
    if drops is not None:
        print(f"{_LOG} {drops}")
    link.close()


if __name__ == "__main__":  # pragma: no cover - python -m rby1_sim.mujoco.runner
    main()
