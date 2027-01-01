# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""PID 1 of an engine image started with plain ``docker run``: one simulator out of two processes (DEC-93).

::

    python -m rby1_sim.container.supervisor -- PLANT [ARGUMENTS...]

It starts the plant, starts rby1 Core once when the plant says that it waits for one (the order ``rby1-sim run``
keeps too), says when the SDK port can be used, and ends the container as soon as either of them ends: a simulator
with half of it gone must not look alive. Nothing is restarted, since the robot's state would be gone anyway.

Both processes write to the container's own output; nothing is piped through here, so a slow reader of ``docker logs``
stalls physics no more than it does without this process. Standard library only.
"""
from __future__ import annotations

import contextlib
import os
import signal
import socket
import subprocess
import sys
import time
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path

from rby1_sim.common import session_end
from rby1_sim.common.errors import ExitCode
from rby1_sim.common.link_status import (
    REQUIRED_VARIABLE,
    STATUS_FILE_VARIABLE,
    LinkPhase,
    LinkStatus,
    read_status,
)
from rby1_sim.config.core_command import SDK_PORT
from rby1_sim.models.control import IMAGE_EXE_DIR

_LOG = "[rby1-sim]"
POLL_S = 0.1
READY_PROBE_INTERVAL_S = 0.5
# Isaac Sim needs up to 15 s to close. Together the two limits stay below the documented `docker run --stop-timeout 30`.
PLANT_STOP_GRACE_S = 20.0
CORE_STOP_GRACE_S = 5.0
# A plant whose Core is gone waits for it and may not look at the first signal; the second one ends it at once.
SECOND_SIGNAL_S = 2.0
# Core links within a second; later than this, something is wrong that only its own lines can explain.
LINK_HINT_S = 60.0
STOP_SIGNALS = tuple(getattr(signal, name) for name in ("SIGINT", "SIGTERM", "SIGHUP") if hasattr(signal, name))


class _Child:
    """A process in a session of its own: a terminal's Ctrl-C reaches it only through the supervisor."""

    def __init__(self, name: str, argv: Sequence[str], *, cwd: Path | None = None,
                 env: Mapping[str, str] | None = None) -> None:
        self.name = name
        self._process = subprocess.Popen(argv, cwd=cwd, env=env, start_new_session=True)
        self.returncode: int | None = None

    @property
    def pid(self) -> int:
        return self._process.pid

    @property
    def running(self) -> bool:
        return self.returncode is None

    def ended(self, status: int) -> None:
        self.returncode = self._process.returncode = os.waitstatus_to_exitcode(status)

    def signal(self, signum: int) -> None:
        if self.running:
            with contextlib.suppress(ProcessLookupError):
                os.kill(self.pid, signum)


@dataclass
class Supervisor:
    plant_argv: Sequence[str]
    status_file: Path
    core_dir: Path = Path(IMAGE_EXE_DIR)
    sdk_port: int = SDK_PORT
    plant_grace_s: float = PLANT_STOP_GRACE_S
    core_grace_s: float = CORE_STOP_GRACE_S
    environ: Mapping[str, str] = field(default_factory=lambda: dict(os.environ))

    def __post_init__(self) -> None:
        self._signals: list[int] = []  # received and not acted on yet
        self._plant: _Child | None = None
        self._core: _Child | None = None
        self._ready = False
        self._next_probe = 0.0
        self._core_started_at = 0.0
        self._hinted = False

    # --- the run ---------------------------------------------------------------------------------------------------

    def run(self) -> int:
        """Until one of the two ends or a signal asks for the end; returns the container's exit code."""
        # A restarted container keeps its /tmp: the last run's "linked" must not start anything.
        self.status_file.unlink(missing_ok=True)
        for signum in STOP_SIGNALS:
            signal.signal(signum, self._on_signal)
        self._plant = _Child("the simulator", self.plant_argv, env={**self.environ, REQUIRED_VARIABLE: "1"})
        try:
            while True:
                self._reap()
                status = read_status(self.status_file)
                code = self._end(status)
                if code is not None:
                    return code
                self._advance(status)
                time.sleep(POLL_S)
        finally:
            self._kill_rest()

    def _on_signal(self, signum: int, _frame) -> None:
        self._signals.append(signum)

    def _advance(self, status: LinkStatus | None) -> None:
        now = time.monotonic()
        if status is None:
            return
        if self._core is None:
            if status.phase is LinkPhase.WAITING:
                self._start_core(status)
            return
        if status.phase is LinkPhase.LINKED:
            if not self._ready and now >= self._next_probe:
                self._next_probe = now + READY_PROBE_INTERVAL_S
                if self._sdk_port_open():
                    self._ready = True
                    _say(f"ready: SDK on port {self.sdk_port} of this container (rby1 core "
                         f"{status.core_version or '?'}, epoch {status.epoch}); servo on and enable the control "
                         "manager to move the robot")
        elif not status.ever_linked and not self._hinted and now - self._core_started_at > LINK_HINT_S:
            self._hinted = True
            _say(f"rby1 core runs for {LINK_HINT_S:.0f} s and has not answered the simulator; see its lines above")

    def _start_core(self, status: LinkStatus) -> None:
        argv = ["./app_main", *status.core_args]
        _say(f"the simulator waits for rby1 core: starting {' '.join(argv)}")
        # For Core alone: in the MuJoCo image this directory's libmujoco would replace the wheel's in the plant.
        self._core = _Child("rby1 core", argv, cwd=self.core_dir,
                            env={**self.environ, "LD_LIBRARY_PATH": str(self.core_dir)})
        self._core_started_at = time.monotonic()

    def _sdk_port_open(self) -> bool:
        try:
            with socket.create_connection(("127.0.0.1", self.sdk_port), timeout=1.0):
                return True
        except OSError:
            return False

    # --- the end -----------------------------------------------------------------------------------------------------

    def _end(self, status: LinkStatus | None) -> int | None:
        """The exit code once the run is over (the other process stopped), None while it goes on.

        The order of the questions decides who is to blame. A plant that is closing comes before a Core that ended:
        Isaac Sim closes for about as long as Core waits for a lost plant, so Core may well be gone first.
        """
        plant, core = self._plant, self._core
        assert plant is not None
        if self._signals:
            asked = self._signals.pop(0)
            _say(f"{signal.Signals(asked).name}: stopping the simulator")
            plant.signal(_plant_signal(asked))
            self._stop_both()
            return session_end.stopped_by(asked)
        if not plant.running or (status is not None and status.phase is LinkPhase.CLOSED):
            self._stop_both()
            # Without a link nobody could use it, whatever it says: 0 then counts as a failure. (--help and
            # --print-config do not come through here, see the entry points.)
            served = status is not None and status.ever_linked
            code = session_end.plant_ended(plant.returncode or 0, served=served)
            _say(f"the simulator ended with {code}")
            return code
        if core is not None and not core.running:
            code = session_end.core_ended(core.returncode or 0)
            _say(f"rby1 core ended with {session_end.shell_code(core.returncode or 0)}; stopping the simulator")
            plant.signal(signal.SIGTERM)
            self._stop_both(second_signal=signal.SIGTERM)
            return code
        return None

    def _stop_both(self, second_signal: int | None = None) -> None:
        """Wait for the plant, which is ending or was asked to, then end Core. The plant goes first: it closes the
        link, while a plant without its Core would only wait. INT is Core's own way to end with its log written.

        ``second_signal`` goes to a plant that has not begun to close after SECOND_SIGNAL_S.
        """
        plant, core = self._plant, self._core
        plant_deadline = time.monotonic() + self.plant_grace_s
        if second_signal is not None:
            self._wait(plant, time.monotonic() + SECOND_SIGNAL_S, until_closed=True)
            if not self._plant_closing():
                plant.signal(second_signal)
        self._wait_or_kill(plant, plant_deadline, until_closed=core is not None)
        if core is not None:
            core.signal(signal.SIGINT)
            self._wait_or_kill(core, time.monotonic() + self.core_grace_s)
        self._wait_or_kill(plant, plant_deadline)

    def _plant_closing(self) -> bool:
        status = read_status(self.status_file)
        return status is not None and status.phase is LinkPhase.CLOSED

    def _wait(self, child: _Child, deadline: float, *, until_closed: bool = False) -> bool:
        """Until ``child`` has ended, or with ``until_closed`` until the plant has closed the link (Core can go then,
        while the plant takes its time); False at the deadline."""
        while child.running:
            if until_closed and self._plant_closing():
                return True
            if time.monotonic() >= deadline:
                return False
            # An impatient Ctrl-C or docker stop while the end is under way: the plant ends at once on a second one.
            while self._signals:
                self._plant.signal(_plant_signal(self._signals.pop(0)))
            time.sleep(POLL_S / 2)
            self._reap()
        return True

    def _wait_or_kill(self, child: _Child, deadline: float, *, until_closed: bool = False) -> None:
        if not self._wait(child, deadline, until_closed=until_closed):
            _say(f"{child.name} did not end in time: killing it")
            child.signal(signal.SIGKILL)
            while child.running:
                time.sleep(POLL_S / 10)
                self._reap()

    def _reap(self) -> None:
        """Collect every ended process: the two children, and as PID 1 also what they left behind."""
        while True:
            try:
                pid, status = os.waitpid(-1, os.WNOHANG)
            except ChildProcessError:
                return
            if pid == 0:
                return
            for child in (self._plant, self._core):
                if child is not None and child.pid == pid:
                    child.ended(status)

    def _kill_rest(self) -> None:
        """Only after an error of the supervisor itself: outside a container nothing else would end them."""
        for child in (self._plant, self._core):
            if child is not None:
                child.signal(signal.SIGKILL)


def _plant_signal(signum: int) -> int:
    """A closed terminal (HUP) is a stop like any other; the plants know only the other two."""
    return signal.SIGINT if signum == signal.SIGINT else signal.SIGTERM


def _say(text: str) -> None:
    print(f"{_LOG} {text}", flush=True)


def main(argv: Sequence[str] | None = None) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    if args[:1] != ["--"] or len(args) < 2:
        print("usage: python -m rby1_sim.container.supervisor -- PLANT [ARGUMENTS...]", file=sys.stderr)
        return int(ExitCode.USAGE)
    status_file = os.environ.get(STATUS_FILE_VARIABLE)
    if not status_file:
        print(f"{_LOG} ERROR: {STATUS_FILE_VARIABLE} is not set: this runs in an engine image", file=sys.stderr)
        return int(ExitCode.CONFIG)
    try:
        return Supervisor(args[1:], Path(status_file)).run()
    except Exception as error:  # noqa: BLE001 - DEC-08: a bug, or an image without app_main
        print(f"{_LOG} ERROR: {type(error).__name__}: {error}", file=sys.stderr, flush=True)
        return int(ExitCode.INTERNAL)


if __name__ == "__main__":
    sys.exit(main())
