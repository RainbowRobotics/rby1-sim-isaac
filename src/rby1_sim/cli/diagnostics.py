# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""What ``reset`` and ``core restart`` read from a running session when it does not answer: its plant.log, and a
thread dump of the plant.

The plant registers :func:`faulthandler.register` for SIGUSR1 and says so with :data:`THREAD_DUMP_MARKER` and its
PID in the container (rby1_sim.isaac.app). A dump is requested only when the current run's part of plant.log has
that line: an older plant has no handler, and SIGUSR1 would end it. plant.log keeps the earlier runs of a session
name, whose PIDs repeat in a new container, so the run starts its part with :data:`RUN_START_MARKER`.
"""
from __future__ import annotations

import re
from pathlib import Path

from rby1_sim.cli.docker import DockerCli, last_line

# rby1_sim.isaac.app prints this with its PID (tests keep the two equal).
THREAD_DUMP_MARKER = "[Simulation] thread dump on request: SIGUSR1 to pid"
# rby1-sim run writes this line, with the container name, before the plant's first line of the run.
RUN_START_MARKER = "[rby1-sim] session run started: container"
_MARKER_PID = re.compile(re.escape(THREAD_DUMP_MARKER) + r" (\d+)\b")


class LogTail:
    """New complete lines of a log the session run writes (plant.log) since this object was made."""

    def __init__(self, path: Path):
        self.path = path
        try:
            self.offset = path.stat().st_size
        except OSError:
            self.offset = 0
        self._partial = ""

    def lines(self) -> list[str]:
        try:
            with self.path.open("r", encoding="utf-8", errors="replace") as log:
                log.seek(self.offset)
                text = log.read()
                self.offset = log.tell()
        except OSError:
            return []
        text, self._partial = self._partial + text, ""
        lines = text.split("\n")
        self._partial = lines.pop()
        return lines


def plant_pid(plant_log: Path) -> int | None:
    """The plant's PID in its container, from its thread-dump line in the current run's part of plant.log; None
    when that part has none, or plant.log has no run start (a run older than the dump support)."""
    try:
        text = plant_log.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None
    start = text.rfind(RUN_START_MARKER)
    if start < 0:
        return None
    found = _MARKER_PID.findall(text, start)
    return int(found[-1]) if found else None


def request_thread_dump(docker: DockerCli, container: str, plant_log: Path) -> str:
    """Ask the plant for a dump of its Python threads (into plant.log); returns what happened, for a message."""
    pid = plant_pid(plant_log)
    if pid is None:
        return ("no thread dump: this run's plant announced no SIGUSR1 handler (an image older than the dump "
                "support)")
    result = docker.call("exec", container, "kill", "-USR1", str(pid))
    if result.returncode != 0:
        return f"no thread dump: signalling the plant failed ({last_line(result)})"
    return f"the plant's Python threads were dumped into {plant_log} (look for 'Current thread' / 'Thread 0x')"
