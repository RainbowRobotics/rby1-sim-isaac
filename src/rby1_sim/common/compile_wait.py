# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""How long a first start may take: the plant and the programs that start it share these limits.

On a first start Isaac Sim compiles GPU code for minutes (:mod:`rby1_sim.isaac.compile_settle`): 6.6 min were
measured on 4 CPUs. The plant links with rby1 core once that is done, and prints a line with
:data:`COMPILE_PROGRESS_MARKER` as long as the compile makes progress. A launcher that waits for the session gives it
more time on each such line (:class:`ReadyDeadline`), so a slow machine is not taken for a hung simulator, while a
plant that stops making progress still times out.

Only the standard library: the host command imports it.
"""
from __future__ import annotations

# In every line of the plant that says the compile is under way and progressing. A line that reports no progress
# must not contain it.
COMPILE_PROGRESS_MARKER = "still compiling GPU code"
# The plant links with rby1 core at the latest this long after its start, also while the compile still progresses.
# Three times the slowest compile measured; a compile that takes longer has a problem the user should see.
MAX_LINK_DEADLINE_S = 1200.0
# The plant takes the compile for stuck when nothing new reached the caches for this long. The slowest compile
# measured (4 CPUs) added at least 2 MB in every 30 s.
COMPILE_STALL_S = 90.0
# What one progress line is worth to a launcher: until the plant gives up on a stuck compile (COMPILE_STALL_S), or
# prints its next line (every 30 s), and Core has linked.
READY_GRACE_S = 180.0
# The longest a launcher waits for a session that keeps reporting progress: the plant's own limit, plus the container
# start before it and the start of Core after it.
MAX_READY_WAIT_S = 1500.0


# What a launcher does outside its ready wait: checks and the container start before it, stopping after it.
LAUNCHER_MARGIN_S = 60.0


def longest_ready_wait_s(timeout_s: float) -> float:
    """The longest a launcher with this ready timeout waits for its session."""
    return max(timeout_s, MAX_READY_WAIT_S)


def launcher_hang_limit_s(timeout_s: float) -> float:
    """For a program that starts ``rby1-sim run`` with this ``--ready-timeout``: when to take the run for hung.

    The run ends by itself when its session does not get ready, and it alone sees the progress lines; a program that
    applied the timeout again would give up on a first start that the run still waits for.
    """
    return longest_ready_wait_s(timeout_s) + LAUNCHER_MARGIN_S


class ReadyDeadline:
    """The ready timeout of a launcher, extended while the plant reports compile progress.

    Never past :data:`MAX_READY_WAIT_S`, unless the user's own timeout is longer.
    """

    def __init__(self, start_s: float, timeout_s: float):
        self.timeout_s = timeout_s
        self.limit_s = longest_ready_wait_s(timeout_s)
        self._start = start_s
        self._deadline = start_s + timeout_s
        self.extended = False

    def on_plant_line(self, line: str, now_s: float) -> bool:
        """Take one line of the plant's output; True when it is the first to move the deadline."""
        if COMPILE_PROGRESS_MARKER not in line:
            return False
        extended = min(now_s + READY_GRACE_S, self._start + self.limit_s)
        if extended <= self._deadline:
            return False
        self._deadline = extended
        first, self.extended = not self.extended, True
        return first

    def expired(self, now_s: float) -> bool:
        return now_s >= self._deadline

    def explain(self, now_s: float, option: str) -> str:
        """Why the wait ended, for the user; ``option`` names the launcher's timeout setting."""
        if not self.extended:
            return f"did not get ready within {self.timeout_s:g} s ({option})"
        waited = now_s - self._start
        if waited >= self.limit_s:
            return (f"did not get ready within {self.limit_s:g} s, the longest wait for a first start that compiles "
                    "GPU code")
        return (f"did not get ready: {option} ({self.timeout_s:g} s) was extended while Isaac Sim compiled GPU code, "
                f"but it has reported no more progress ({waited:.0f} s after the start)")
