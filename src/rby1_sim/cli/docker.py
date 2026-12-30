# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The ``docker`` command line, the only process ``rby1-sim`` starts.

The host install stays the standard library plus ``tomli``: no docker-py, so whatever ``docker`` is on
PATH (Docker Desktop, a rootless daemon, a remote context) works as it does in the user's shell.
"""
from __future__ import annotations

import subprocess
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import IO, Protocol

from rby1_sim.common.errors import ConfigError

Runner = Callable[[Sequence[str]], int]


class Process(Protocol):
    """The part of :class:`subprocess.Popen` a session uses: a ``docker logs -f`` or ``docker exec`` child."""

    stdout: IO[str] | None
    returncode: int | None

    def poll(self) -> int | None: ...

    def wait(self, timeout: float | None = None) -> int: ...

    def terminate(self) -> None: ...

    def kill(self) -> None: ...


CaptureRunner = Callable[[Sequence[str]], subprocess.CompletedProcess]
Spawner = Callable[[Sequence[str], "IO[str] | int | None"], Process]
TiedSpawner = Callable[[Sequence[str]], Process]


def _run_inheriting_terminal(argv: Sequence[str]) -> int:
    # Inherit stdout/stderr so docker's own progress and errors reach the user unchanged.
    return subprocess.run(list(argv), check=False).returncode


def _run_captured(argv: Sequence[str]) -> subprocess.CompletedProcess:
    # stdin closed: no docker call of a session may wait for the terminal.
    return subprocess.run(list(argv), capture_output=True, text=True, stdin=subprocess.DEVNULL, check=False)


def _spawn(argv: Sequence[str], stdout: IO[str] | int | None) -> Process:
    # Own session: Ctrl-C reaches the process group of the terminal, and the session stops its children itself, in
    # order (the engine first), instead of having every docker client killed at once.
    return subprocess.Popen(list(argv), stdout=stdout, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                            text=True, errors="replace", bufsize=1, start_new_session=True)


def _spawn_tied(argv: Sequence[str]) -> Process:
    # stdin is a pipe that only this process holds open (Popen does not pass it to other children): when this
    # process ends, however it ends, the child reads end-of-file. Output is dropped; the child only waits.
    return subprocess.Popen(list(argv), stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            start_new_session=True)


@dataclass(frozen=True)
class DockerCli:
    executable: str = "docker"
    run: Runner = _run_inheriting_terminal
    capture: CaptureRunner = _run_captured
    spawner: Spawner = _spawn
    tied_spawner: TiedSpawner = _spawn_tied

    def pull_argv(self, pinned_ref: str) -> list[str]:
        return [self.executable, "pull", pinned_ref]

    def pull(self, pinned_ref: str) -> None:
        """``docker pull`` by digest; a missing docker or a failed pull is an environment error (DEC-08: 3)."""
        argv = self.pull_argv(pinned_ref)
        try:
            code = self.run(argv)
        except FileNotFoundError:
            raise self._missing() from None
        if code != 0:
            raise ConfigError(f"{' '.join(argv)} failed with exit code {code}")

    def call(self, *args: str) -> subprocess.CompletedProcess:
        """``docker ARGS`` with its output captured (text); the caller judges the exit code."""
        try:
            return self.capture([self.executable, *args])
        except FileNotFoundError:
            raise self._missing() from None

    def spawn(self, args: Sequence[str], stdout: IO[str] | int | None) -> Process:
        """``docker ARGS`` as a child process, stderr joined to ``stdout``."""
        try:
            return self.spawner([self.executable, *args], stdout)
        except FileNotFoundError:
            raise self._missing() from None

    def spawn_tied(self, args: Sequence[str]) -> Process:
        """``docker ARGS`` as a child whose stdin reaches end-of-file once this process is gone, even after a
        SIGKILL that skips every cleanup (the session watchdog, docs/cli.md)."""
        try:
            return self.tied_spawner([self.executable, *args])
        except FileNotFoundError:
            raise self._missing() from None

    def _missing(self) -> ConfigError:
        return ConfigError(f"'{self.executable}' not found on PATH; install Docker and try again")


def last_line(result: subprocess.CompletedProcess) -> str:
    """The last line docker wrote on stderr (its error), else the exit code."""
    text = (result.stderr or "").strip()
    return text.splitlines()[-1] if text else f"exit {result.returncode}"
