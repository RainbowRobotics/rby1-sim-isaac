# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The physics owner thread (P5.01): one thread that alone steps physics, every 2 ms, for one epoch.

Engine-neutral and standard library only: the engine side is an :class:`OwnerPlant` (Isaac:
``rby1_sim.isaac.physics_process``). One pass of the loop, in order::

    playing?  --no-->  plant.hold()        (GUI pause: PAUSE to Core, no step)
    plant.prepare()  --False-->  plant.hold_fault()   (FAULT, spec 11: no step until a reset)
    plant.step()       torque applied, physics stepped, state k+1 sent to Core
    plant.publish()    the step's body poses (pose stream, P5.02)
    pacing             one step per period of wall-clock time (engine.realtime)

The thread is the only caller of ``step``: the main thread keeps Kit, resets and rendering, and starts a new owner
per epoch (from startup or a reset to the next reset or stop), so a world reset never races a physics step.

Real-time measures, all taken in the thread itself and undone when it ends:

- ``SCHED_FIFO`` only on request (``fifo_priority`` > 0). A refusal (no rtprio limit, rootless Docker, Docker
  Desktop) prints a warning and the loop runs on ``SCHED_OTHER``: the opt-in must not stop a run that works without
  it. Not recommended with PhysX (DEC-92): ``step`` waits for worker threads with a busy CPU, and a worker on that
  same CPU never runs below a FIFO thread (docs/cli.md, "Real-time priority of the physics thread").
- ``gc.freeze()`` then ``gc.disable()``: the objects built so far leave the collector's reach and no automatic
  collection can stop a step. The switch is process-wide in CPython, so the owner of the main thread collects the
  young generations at its own moments (:meth:`PhysicsOwner.collect_garbage`), never inside a step.
  :meth:`PhysicsOwner.start` runs a full collection first and :meth:`PhysicsOwner.stop` unfreezes: what an epoch
  froze and later dropped is collected before the next epoch, instead of staying frozen for the process's life.

Stall scope (DEC-77): ``stats`` holds the periods between two steps of one owner, so a stall is a gap inside an
epoch. The gap across a reset (the last step of one owner to the first of the next) and the first period after a
pause or a FAULT hold are not periods; ``first_step_ns`` and ``last_step_ns`` let the caller measure the reset gap
itself.
"""
from __future__ import annotations

import gc
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol

from rby1_sim.common.errors import ConfigError
from rby1_sim.common.loop_runtime import RealtimePacer, apply_fifo_scheduler, scheduler_state
from rby1_sim.common.step_stats import DEFAULT_STALL_NS, StepStats

__all__ = ["OwnerPlant", "OwnerSettings", "PhysicsOwner", "THREAD_NAME"]

THREAD_NAME = "RBY1PhysicsOwner"


class OwnerPlant(Protocol):
    """What the owner thread needs from an engine; every method is called from the owner thread only."""

    def playing(self) -> bool:
        """False while the simulation is paused (GUI): the owner then calls :meth:`hold` instead of stepping."""

    def hold(self) -> None:
        """One paused pass: tell Core (PAUSE keep-alive) and wait briefly, so the loop does not spin."""

    def prepare(self) -> bool:
        """Link if needed and wait for Core's command of the last state; False in FAULT (do not step)."""

    def hold_fault(self) -> None:
        """One FAULT pass: hold the faulted state for Core (it returns within a resend period)."""

    def step(self) -> None:
        """Apply the prepared command, step physics once and send the new state to Core."""

    def publish(self, sequence: int, completed_ns: int) -> None:
        """Publish the poses of the step that completed at ``completed_ns`` (CLOCK_MONOTONIC)."""


@dataclass(frozen=True)
class OwnerSettings:
    period_s: float
    realtime: bool = True
    fifo_priority: int = 0
    stall_ns: int = DEFAULT_STALL_NS

    def __post_init__(self) -> None:
        if not self.period_s > 0.0:
            raise ValueError(f"period_s must be positive, not {self.period_s!r}")
        if not 0 <= self.fifo_priority <= 99:
            raise ValueError(f"fifo_priority must be 0 (off) to 99, not {self.fifo_priority}")


class PhysicsOwner:
    """The physics thread of one epoch; see the module docstring.

    ``stats`` belongs to the thread while it runs; read it after :meth:`stop` (or accept a slightly torn read for a
    progress line). ``error`` holds what ended the thread early, for the main thread to raise.
    """

    def __init__(self, plant: OwnerPlant, settings: OwnerSettings, *,
                 apply_scheduler: Callable[[int], dict] = apply_fifo_scheduler,
                 read_scheduler: Callable[[], dict] = scheduler_state,
                 warn: Callable[[str], None] = print,
                 clock_ns: Callable[[], int] = time.monotonic_ns,
                 pacer: RealtimePacer | None = None):
        self._plant = plant
        self.settings = settings
        self._apply_scheduler = apply_scheduler
        self._read_scheduler = read_scheduler
        self._warn = warn
        self._clock_ns = clock_ns
        self._pacer = pacer or RealtimePacer(settings.period_s)
        self._cancel = threading.Event()
        self._thread: threading.Thread | None = None
        self.stats = StepStats(stall_ns=settings.stall_ns)
        self.scheduling: dict | None = None  # the policy the thread actually ran with
        self.error: BaseException | None = None
        # CLOCK_MONOTONIC ends of this owner's first and last step, -1 before the first; for the reset gap.
        self.first_step_ns = -1
        self.last_step_ns = -1
        self.full_collect_s = 0.0  # the full collection start() ran before the thread

    # --- main thread ------------------------------------------------------------------------------------------------

    def start(self) -> None:
        if self._thread is not None:
            raise RuntimeError("a PhysicsOwner runs one epoch; build a new one after a reset")
        # A full collection while no step runs: the thread freezes what is left, so garbage must not be in it.
        started = time.perf_counter()
        gc.collect()
        self.full_collect_s = time.perf_counter() - started
        # Daemon: a thread blocked in Core's handshake must not keep a closing process alive.
        self._thread = threading.Thread(target=self.run, name=THREAD_NAME, daemon=True)
        self._thread.start()

    def stop(self, timeout: float) -> bool:
        """Ask the thread to end after its current pass and wait up to ``timeout`` s; True once it has ended.

        An ended thread's freeze is undone, so the next owner's full collection reaches what this epoch froze.
        """
        self._cancel.set()
        if self._thread is None or self._thread is threading.current_thread():
            return self._thread is None
        self._thread.join(timeout)
        if self._thread.is_alive():
            return False
        gc.unfreeze()
        return True

    def is_alive(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def join(self, timeout: float) -> None:
        if self._thread is not None:
            self._thread.join(timeout)

    @staticmethod
    def collect_garbage() -> float:
        """Collect generations 0 and 1 from the main thread (automatic collection is off); returns the seconds taken.

        What was frozen at start is out of reach; the young generations hold only what was allocated since, so this
        stays short. Generation 2 (what survives these) is collected between epochs, by :meth:`start`: a full
        collection here would hold the GIL long enough to stall a step. Call it between frames, about once a second.
        """
        started = time.perf_counter()
        gc.collect(1)
        return time.perf_counter() - started

    # --- owner thread -----------------------------------------------------------------------------------------------

    def run(self) -> None:
        """Thread body; also callable directly (tests). Never raises: an exception ends up in ``error``."""
        gc_was_enabled = gc.isenabled()
        try:
            self._enter_realtime()
            gc.freeze()
            gc.disable()
            self._loop()
        except BaseException as error:  # noqa: BLE001 - the main thread raises it (DEC-08 exit code kept)
            self.error = error
        finally:
            if gc_was_enabled:
                gc.enable()

    def _enter_realtime(self) -> None:
        if self.settings.fifo_priority:
            try:
                self.scheduling = self._apply_scheduler(self.settings.fifo_priority)
                return
            except ConfigError as error:
                self._warn(f"WARNING: physics thread stays on the normal scheduler: {error}")
        self.scheduling = self._read_scheduler()

    def _loop(self) -> None:
        plant, stats, pacer, clock = self._plant, self.stats, self._pacer, self._clock_ns
        realtime = self.settings.realtime
        cancelled = self._cancel.is_set
        last_end = -1  # end of the previous step of this run; -1 after a pause or FAULT hold
        sequence = 0
        while not cancelled():
            if not plant.playing():
                last_end = -1
                pacer.reset()
                plant.hold()
                continue
            if not plant.prepare():
                last_end = -1
                pacer.reset()
                plant.hold_fault()
                continue
            started = clock()
            plant.step()
            completed = clock()
            sequence += 1
            plant.publish(sequence, completed)
            stats.record(completed - started, completed - last_end if last_end >= 0 else -1)
            if self.first_step_ns < 0:
                self.first_step_ns = completed
            self.last_step_ns = last_end = completed
            if realtime:
                pacer.wait()
