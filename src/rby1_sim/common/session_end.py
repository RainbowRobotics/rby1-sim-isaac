# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Exit code of a plant and a Core that run together (DEC-08, DEC-93).

Shared by ``rby1-sim run`` (rby1_sim.cli.runner) and the supervisor of the engine images
(rby1_sim.container.supervisor), so that both ways to start a simulator report an end with the same code.
"""
from __future__ import annotations

from rby1_sim.common.errors import ExitCode


def shell_code(returncode: int) -> int:
    """``128 + n`` for a process that signal ``n`` ended (subprocess reports it as ``-n``), else the code itself."""
    return 128 - returncode if returncode < 0 else returncode


def plant_ended(returncode: int, *, served: bool) -> int:
    """The plant ended first: its own code. An end without an error before it served anyone is a lost peer."""
    code = shell_code(returncode)
    return int(ExitCode.PEER_LOST) if code == ExitCode.OK and not served else code


def core_ended(returncode: int) -> int:
    """Core ended by itself: its code, or a lost peer when it ended without an error (nobody asked it to)."""
    return shell_code(returncode) or int(ExitCode.PEER_LOST)


def stopped_by(signum: int) -> int:
    """Somebody asked for the end: 130 for Ctrl-C, 143 for TERM, whatever the plant and Core then returned."""
    return 128 + signum
