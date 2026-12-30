# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Exit codes shared by every entry point (DEC-08) and the errors that carry them."""
from __future__ import annotations

import contextlib
import enum
import sys
from collections.abc import Iterator


class ExitCode(enum.IntEnum):
    OK = 0
    USAGE = 2  # unknown flag or value
    CONFIG = 3  # environment or configuration error: port in use, invalid profile or setting
    MISMATCH = 4  # version, model or protocol mismatch: image model != --model, DoF, release pins
    PEER_LOST = 5  # Core or plant lost, liveness timeout
    INTERNAL = 70  # bug or unexpected exception


class SimError(Exception):
    """An error an entry point reports as one line and its exit code, without a traceback."""

    exit_code: ExitCode = ExitCode.INTERNAL


class UsageError(SimError):
    """Invalid command line that argparse cannot see on its own (a flag combination, a flag value checked later)."""

    exit_code = ExitCode.USAGE


class ConfigError(SimError, ValueError):
    """Invalid setting or file (a ValueError too, which is what callers caught before)."""

    exit_code = ExitCode.CONFIG


class MismatchError(SimError):
    """Two things that must agree do not (image vs --model, command vs DoF, schema versions)."""

    exit_code = ExitCode.MISMATCH


class PeerLostError(SimError):
    """The peer of a link stopped answering: rby1 Core never started, exited or stalled past the timeout."""

    exit_code = ExitCode.PEER_LOST


@contextlib.contextmanager
def exit_on_sim_error(prefix: str) -> Iterator[None]:
    """Turn a SimError raised inside the block into its message on stderr and its exit code."""
    try:
        yield
    except SimError as error:
        print(f"{prefix} ERROR: {error}", file=sys.stderr)
        raise SystemExit(int(error.exit_code)) from None
