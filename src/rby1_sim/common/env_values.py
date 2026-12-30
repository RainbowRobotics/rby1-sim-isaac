# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Strict parsers for the values of the simulator's environment variables.

One parser per value type, shared by every reader of a variable (the profile resolver and the
module constants that host-side tools import), so the two can never accept different values.
Each parser takes the raw text and returns the value, or raises :class:`ConfigError` (exit 3):
an invalid value is never replaced by a default, because the run would then use another
setting than the one asked for without saying so.
"""
from __future__ import annotations

import math
from collections.abc import Mapping

from rby1_sim.common.errors import ConfigError

_TRUE = frozenset({"1", "true"})
_FALSE = frozenset({"0", "false"})


def env_text(environ: Mapping[str, str], name: str) -> str | None:
    """The stripped value of ``name``, or None when it is unset or empty (an empty value counts as unset)."""
    value = environ.get(name, "").strip()
    return value or None


def parse_bool(name: str, text: str) -> bool:
    lowered = text.strip().lower()
    if lowered in _TRUE:
        return True
    if lowered in _FALSE:
        return False
    raise ConfigError(f"{name}={text!r}: not a boolean (use 0, 1, true or false)")


def parse_choice(name: str, text: str, choices: tuple[str, ...]) -> str:
    """Letter case and surrounding spaces are ignored, as the servo mode variables always did."""
    lowered = text.strip().lower()
    if lowered not in choices:
        valid = ", ".join(f"'{choice}'" for choice in choices)
        raise ConfigError(f"Unknown {name} '{lowered}'. Valid: {valid}")
    return lowered


def parse_port(name: str, text: str) -> int:
    try:
        port = int(text.strip())
    except ValueError:
        raise ConfigError(f"{name}={text!r}: not a port number (an integer from 1 to 65535)") from None
    if not 1 <= port <= 65535:
        raise ConfigError(f"{name}={text!r}: not a port number (an integer from 1 to 65535)")
    return port


def parse_int_at_least(name: str, text: str, minimum: int) -> int:
    try:
        value = int(text.strip())
    except ValueError:
        raise ConfigError(f"{name}={text!r}: not an integer") from None
    if value < minimum:
        raise ConfigError(f"{name}={text!r}: must be at least {minimum}")
    return value


def parse_finite_number(
    name: str, text: str, *, minimum: float | None = None, maximum: float | None = None, exclusive_minimum: bool = False
) -> float:
    try:
        value = float(text.strip())
    except ValueError:
        raise ConfigError(f"{name}={text!r}: not a number") from None
    if not math.isfinite(value):
        raise ConfigError(f"{name}={text!r}: must be a finite number")
    if minimum is not None and (value <= minimum if exclusive_minimum else value < minimum):
        relation = "greater than" if exclusive_minimum else "at least"
        raise ConfigError(f"{name}={text!r}: must be {relation} {minimum:g}")
    if maximum is not None and value > maximum:
        raise ConfigError(f"{name}={text!r}: must be at most {maximum:g}")
    return value
