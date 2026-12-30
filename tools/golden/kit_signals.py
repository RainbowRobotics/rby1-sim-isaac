# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Ctrl-C and exit codes of the tools that start Kit (``SimulationApp``) in their own process.

Shared by the golden recorder (``record_entry.py``), the acceptance replays (``tools/acceptance``) and the effort
clamp measurement (``tools/torque_plant``). The plant and the renderer, which live in the ``rby1_sim`` package, use
``rby1_sim.common.stop_request`` instead; these tools also run against images whose package has no such module
(the 0.12.0 images of the P0 harness).

Two things of Kit's would lose a tool's DEC-08 code:

- ``SimulationApp.__init__`` installs its own SIGINT handler (Isaac Sim 6.2 ``simulation_app.py``), even with
  ``--/app/installSignalHandlers=0``. It shuts Kit down and ends the process with 0 at once: a Ctrl-C leaves no
  output and looks like a clean run. Python's own handler does not serve either: Kit logs and swallows a
  ``KeyboardInterrupt`` that lands in one of its update callbacks, and the run goes on. :class:`CtrlC` replaces
  Kit's handler with a flag the tool's loop polls (:func:`guard_stepping` turns it into exit 130).
- ``SimulationApp.close()`` ends the process itself under fast shutdown (the default), with 0 unless it is given
  another code, so a ``return code`` after it is never seen: :func:`close_app` hands the code to it.

A tool whose loop it does not own (the recorder runs the image's ``simulation.py``) installs its own handler
right after Kit starts with :func:`after_kit_starts`.

Standard library only, imported before Kit starts.
"""
from __future__ import annotations

import inspect
import os
import signal
import sys
import traceback
from collections.abc import Callable
from typing import Any

# DEC-08 (the tools run outside the rby1_sim package's import path until --app-dir is read).
EXIT_OK, EXIT_CONFIG, EXIT_MISMATCH, EXIT_INTERNAL = 0, 3, 4, 70
EXIT_INTERRUPTED = 128 + signal.SIGINT  # Ctrl-C, as a shell reports it


class CtrlC:
    """Ctrl-C (SIGINT) as a request the tool's loop polls, so its output so far is written and Kit closed.

    Install it right after ``SimulationApp`` is built, which replaces any handler installed before. A second
    Ctrl-C ends the process at once with 130 (``hard_exit``: ``os._exit``, nothing that could hang runs).
    """

    def __init__(self, hard_exit: Callable[[int], object] = os._exit, *, prefix: str = "[torque_replay]",
                 keeps: str = "the states so far are written") -> None:
        self.requested = False
        self._hard_exit = hard_exit
        self._message = f"{prefix} SIGINT: stopping; {keeps} (Ctrl-C again ends at once)"

    def install(self) -> None:
        signal.signal(signal.SIGINT, self._handle)

    def _handle(self, _number, _frame) -> None:
        if self.requested:
            self._hard_exit(int(EXIT_INTERRUPTED))
            return
        self.requested = True
        print(self._message, file=sys.stderr, flush=True)


def guard_stepping(step: Callable[[], None], interrupted: Callable[[], bool] = lambda: False, *,
                   interrupted_text: str = "SIGINT (Ctrl-C) while stepping; the states before it are kept",
                   during: str = "stepping") -> tuple[int, str] | None:
    """Run ``step``; None when it ends normally, else (exit code, error text) for whatever broke it off: an
    exception (its text names ``during``), or ``interrupted()`` (a Ctrl-C the step polled and stopped for,
    ``interrupted_text``).

    BaseException, not Exception: a KeyboardInterrupt or a SystemExit inside the loop must still leave the output
    recorded so far, labelled, and close the link and Kit, as an error does."""
    try:
        step()
    except BaseException as error:  # noqa: BLE001 - the caller writes the output and closes, then exits with the code
        traceback.print_exc()
        if isinstance(error, KeyboardInterrupt):
            code = int(EXIT_INTERRUPTED)
        elif isinstance(error, SystemExit) and isinstance(error.code, int) and error.code != EXIT_OK:
            code = error.code
        else:
            code = EXIT_INTERNAL  # a SystemExit(0) mid-sequence still leaves the output short
        return code, f"{type(error).__name__} while {during} (traceback above)"
    if interrupted():
        return int(EXIT_INTERRUPTED), interrupted_text
    return None


def close_app(simulation_app, code: int) -> None:
    """Close Kit with ``code``: under fast shutdown close() ends the process with the code it is given (0 without
    one), so a ``return`` after it would never be seen."""
    if "exit_code" in inspect.signature(simulation_app.close).parameters:
        simulation_app.close(exit_code=int(code))
    else:
        simulation_app.close()


def after_kit_starts(hook: Callable[[], None], isaacsim_module: Any | None = None) -> bool:
    """Run ``hook`` right after every ``SimulationApp`` of this process has started Kit, so a signal handler it
    installs replaces Kit's (Decorator pattern on ``isaacsim.SimulationApp``: code that builds the app, such as the
    image's ``simulation.py``, stays unchanged; it looks the name up at call time and ``isinstance`` stays true).

    False, and nothing installed, where Isaac Sim cannot be imported (offline tests with an Isaac-free app).
    """
    if isaacsim_module is None:
        try:
            import isaacsim as isaacsim_module
        except ImportError:
            return False
    base_app = isaacsim_module.SimulationApp

    class SignalSafeSimulationApp(base_app):  # type: ignore[misc, valid-type]
        def __init__(self, *args: Any, **kwargs: Any) -> None:
            super().__init__(*args, **kwargs)
            hook()

    isaacsim_module.SimulationApp = SignalSafeSimulationApp
    return True
