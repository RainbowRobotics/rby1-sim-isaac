# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""SIGINT and SIGTERM as a request to stop through the plant's own close path, within a bounded time.

Used by the plant (``rby1_sim.isaac.app``) and the renderer (``rby1_sim.isaac.renderer``), the two processes of
this package that start Kit: Kit's ``SimulationApp`` installs a SIGINT handler that ends the process with 0 at once.

Without a handler of the plant's, Kit's shutdown ends the process at once: the physics thread is never stopped,
its total statistics and the final ``physics.json`` are never written, and Core gets no orderly end of the link.
:class:`StopRequest` turns the signal into a flag the plant's loops poll, so ``simulation_loop`` leaves through its
``finally`` (``ThreadedPhysicsLoop.close()``, link and gripper close, Kit close with the signal's exit code).

The close path can hang (a physics thread that waits for Core, a Kit that does not return), so the first signal
also starts a deadline after which the process exits with the same code anyway; a second signal exits at once.
Both use ``os._exit``: nothing that could hang runs after the deadline. Exit code 128 + signal number, as the
MuJoCo plant and ``rby1-sim run`` end on a signal.

No allocation or lock in the handler beyond starting the deadline thread once; it runs in the main thread
between bytecodes, as every Python signal handler does.
"""
from __future__ import annotations

import os
import signal
import sys
import threading
from collections.abc import Callable, Iterable
from types import FrameType

# Below the session's docker stop timeout (rby1_sim.cli.isolation.STOP_TIMEOUT_S, 30 s), so the plant's own exit,
# not docker's SIGKILL, ends the container: the physics thread gets PhysicsThreadOptions.stop_timeout_s (5 s) and
# Kit the rest to close.
CLOSE_DEADLINE_S = 15.0
STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM)


def _stderr(message: str) -> None:
    print(message, file=sys.stderr, flush=True)


class StopRequest:
    """The first INT or TERM asks the loops to stop; ``deadline_s`` later, or at a second signal, the process ends."""

    def __init__(self, deadline_s: float = CLOSE_DEADLINE_S, *, hard_exit: Callable[[int], None] = os._exit,
                 log: Callable[[str], None] = _stderr, prefix: str = "[Simulation]",
                 closing: str = "the physics thread and the link close first"):
        self._deadline_s = deadline_s
        self._hard_exit = hard_exit
        self._log = log
        self._prefix = prefix
        self._closing = closing
        self._signum: int | None = None
        self._event = threading.Event()
        self._deadline: threading.Timer | None = None

    @property
    def requested(self) -> bool:
        return self._event.is_set()

    @property
    def signal_name(self) -> str | None:
        return None if self._signum is None else signal.Signals(self._signum).name

    @property
    def exit_code(self) -> int | None:
        """128 + the signal number once a signal arrived, else None."""
        return None if self._signum is None else 128 + self._signum

    def install(self, signals: Iterable[int] = STOP_SIGNALS) -> dict[int, object]:
        """Install the handler (main thread only, as signal.signal requires); returns the previous handlers.

        Called once Kit runs, so that no handler Kit installs at startup replaces it.
        """
        return {number: signal.signal(number, self.handle) for number in signals}

    @staticmethod
    def restore(previous: dict[int, object]) -> None:
        for number, handler in previous.items():
            signal.signal(number, handler)

    def handle(self, signum: int, _frame: FrameType | None = None) -> None:
        if self._signum is not None:
            self._log(f"{self._prefix} {signal.Signals(signum).name} again: exiting now")
            self._hard_exit(128 + signum)
            return
        self._signum = signum
        self._event.set()
        self._log(f"{self._prefix} {signal.Signals(signum).name}: stopping; {self._closing} "
                  f"(at most {self._deadline_s:g} s)")
        self._deadline = threading.Timer(self._deadline_s, self._expire)
        self._deadline.daemon = True
        self._deadline.start()

    def cancel(self) -> None:
        """Stop the deadline (a close path that returned and leaves by itself, and tests)."""
        if self._deadline is not None:
            self._deadline.cancel()

    def _expire(self) -> None:
        code = self.exit_code
        assert code is not None
        self._log(f"{self._prefix} the close path did not end within {self._deadline_s:g} s after "
                  f"{self.signal_name}: exiting with {code}")
        self._hard_exit(code)
