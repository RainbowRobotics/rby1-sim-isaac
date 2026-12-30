# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Wall-clock pacing and the optional real-time scheduler of a plant's physics loop (P4.03).

Engine-neutral and standard library only. :class:`RealtimePacer` holds one physics step per period of wall-clock
time; :func:`apply_fifo_scheduler` puts the calling thread on ``SCHED_FIFO``. The scheduler calls exist on Linux
only, so they are guarded: on another system a FIFO request is a configuration error (exit 3), never an
``AttributeError`` (macOS and Windows hosts run the plant without it, P4.09).
"""
from __future__ import annotations

import os
import sys
import time

from rby1_sim.common.errors import ConfigError

__all__ = [
    "MAX_PACING_LAG_S",
    "RealtimePacer",
    "apply_fifo_scheduler",
    "fifo_supported",
    "scheduler_state",
]

# A step that ends this late restarts the schedule instead of catching up: after a stall (debugger, a Core that
# was away) a burst of back-to-back steps would run the robot faster than real time.
MAX_PACING_LAG_S = 0.05
# Sleep until this close to the deadline, then spin: time.sleep overshoots by about 50-100 us on Linux.
_SLEEP_THRESHOLD_S = 0.0003
_FINAL_SPIN_S = 0.0002


class RealtimePacer:
    """One step per ``period`` of wall-clock time on an absolute schedule (no drift), as the Isaac plant paces.

    Call :meth:`wait` once after every step. A step that ends early waits for its slot; a late step does not wait,
    so the loop catches up; more than :data:`MAX_PACING_LAG_S` behind, the schedule restarts from now. Allocation
    free.
    """

    def __init__(self, period: float, clock=time.perf_counter, sleep=time.sleep):
        if not period > 0.0:
            raise ValueError(f"pacing period must be positive, not {period!r}")
        self.period = float(period)
        self._clock = clock
        self._sleep = sleep
        self._deadline: float | None = None
        self.restarts = 0  # schedule restarts after a lag beyond MAX_PACING_LAG_S

    def reset(self) -> None:
        """Forget the schedule (after a pause): the next :meth:`wait` starts a new one."""
        self._deadline = None

    def wait(self) -> None:
        now = self._clock()
        if self._deadline is None or now - self._deadline > MAX_PACING_LAG_S:
            if self._deadline is not None:
                self.restarts += 1
            self._deadline = now
        self._deadline += self.period
        remaining = self._deadline - self._clock()
        if remaining > _SLEEP_THRESHOLD_S:
            self._sleep(remaining - _FINAL_SPIN_S)
        while self._clock() < self._deadline:
            pass


def fifo_supported(platform: str | None = None) -> bool:
    """True where the plant can request ``SCHED_FIFO``: Linux with the ``os.sched_*`` calls."""
    platform = sys.platform if platform is None else platform
    return platform.startswith("linux") and hasattr(os, "sched_setscheduler") and hasattr(os, "SCHED_FIFO")


def scheduler_state(thread_id: int = 0) -> dict:
    """Policy and priority of a thread (0: the caller); ``{"policy": "unsupported"}`` off Linux."""
    if not fifo_supported():
        return {"policy": "unsupported", "priority": 0}
    policy = os.sched_getscheduler(thread_id)
    return {"policy": "SCHED_FIFO" if policy == os.SCHED_FIFO else "SCHED_OTHER",
            "priority": os.sched_getparam(thread_id).sched_priority}


def apply_fifo_scheduler(priority: int, platform: str | None = None) -> dict:
    """Put the calling thread (only: threads made before keep theirs) on ``SCHED_FIFO`` at ``priority``.

    Raises :class:`ConfigError` (exit 3) off Linux, for a priority outside 1-99, and when the kernel refuses it
    (no ``rtprio`` limit, no ``CAP_SYS_NICE``), rather than run on ``SCHED_OTHER`` and report success.
    """
    if not fifo_supported(platform):
        raise ConfigError("SCHED_FIFO scheduling is available on Linux only; run without --fifo-priority here")
    if not 1 <= priority <= 99:
        raise ConfigError(f"FIFO priority must be 1 to 99, not {priority}")
    try:
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(priority))
    except PermissionError as error:
        raise ConfigError(f"Cannot apply SCHED_FIFO priority {priority} ({error}): give the process an rtprio limit "
                          f"of at least {priority} (docker run --ulimit rtprio={priority}) or "
                          "run without --fifo-priority") from None
    state = scheduler_state()
    if state != {"policy": "SCHED_FIFO", "priority": priority}:
        raise ConfigError(f"the kernel left this thread on {state}, not SCHED_FIFO priority {priority}")
    return state
