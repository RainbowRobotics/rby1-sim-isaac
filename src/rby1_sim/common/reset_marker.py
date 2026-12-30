# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Headless reset trigger: a marker file the simulation loop polls (P1.08).

Backspace resets the simulation only when there is a window. Creating the marker file does the same
in any run, from a shell or a test::

    touch /tmp/rby1-sim/reset                                     # inside the simulator's container
    docker exec <container> touch /tmp/rby1-sim/reset             # from the host

The loop removes the marker when it takes it, so one ``touch`` is one reset. Removing is the test:
``unlink`` either succeeds (the marker was there and is now consumed) or fails with
FileNotFoundError, in one system call and without a race between checking and removing.

The path is fixed so that the command above is all a user needs to know. Each container has its own
/tmp; simulators run outside a container on one host share the marker, so one ``touch`` resets
whichever of them polls first, and the directory belongs to the user who created it first. The plant
prints the path at start, and turns marker resets off with a message when it may not use the directory.
"""
from __future__ import annotations

import os
import time
from collections.abc import Callable
from pathlib import Path

DEFAULT_RESET_MARKER = Path("/tmp/rby1-sim/reset")
# TEST ONLY: the MuJoCo plant's FAULT trigger (rby1_sim.mujoco.reset.DebugFaultTrigger), armed only by its hidden
# --debug-fault-marker flag; next to the reset marker, so `docker exec <container> touch` reaches both alike.
DEBUG_FAULT_MARKER = DEFAULT_RESET_MARKER.with_name("debug-fault")
POLL_HZ = 30.0


class ResetMarker:
    """Polls ``path`` at most ``poll_hz`` times per second; the loop calls :meth:`poll` every step.

    The lines it prints are class attributes (Template Method): a plant with another log prefix, or a marker that
    triggers something else, subclasses it with its own wording and keeps the polling.
    """

    STALE = "[Simulation] removed a stale reset marker {path}"
    UNAVAILABLE = "[Simulation] reset marker {path} unavailable ({error}); Backspace still resets"
    READY = "[Simulation] headless reset: touch {path}"
    REFUSED = "[Simulation] cannot take the reset marker {path} ({error}); marker resets are off"

    def __init__(self, path: Path = DEFAULT_RESET_MARKER, poll_hz: float = POLL_HZ,
                 clock: Callable[[], float] = time.monotonic, log: Callable[[str], None] = print) -> None:
        if poll_hz <= 0.0:
            raise ValueError("poll_hz must be positive")
        self.path = Path(path)
        self._period = 1.0 / poll_hz
        self._clock = clock
        self._log = log
        self._next_poll = 0.0
        self._failed = False

    def prepare(self) -> None:
        """Create the marker's directory, so a user only has to ``touch`` the file, and drop a stale marker.

        A marker left from an earlier run (the container's /tmp survives a restart) would otherwise reset
        the simulation as soon as it starts.
        """
        directory = self.path.parent
        try:
            directory.mkdir(parents=True, exist_ok=True)
            if not os.access(directory, os.W_OK | os.X_OK):
                # Another user's directory: nobody else could create a marker there, and the plant could not take
                # one. Said once now, rather than leaving every touch without effect and without a word.
                raise PermissionError(f"{directory} belongs to another user")
            self.path.unlink()
            self._log(self.STALE.format(path=self.path))
        except FileNotFoundError:
            pass
        except OSError as error:
            self._log(self.UNAVAILABLE.format(path=self.path, error=error))
            self._failed = True
            return
        self._log(self.READY.format(path=self.path))

    def poll(self) -> bool:
        """True once per marker file; at most one system call per poll period."""
        if self._failed:
            return False
        now = self._clock()
        if now < self._next_poll:
            return False
        self._next_poll = now + self._period
        try:
            os.unlink(self.path)
        except FileNotFoundError:
            return False
        except OSError as error:
            # Reported once: a marker the plant may not remove would otherwise print 30 lines a second.
            self._log(self.REFUSED.format(path=self.path, error=error))
            self._failed = True
            return False
        return True
