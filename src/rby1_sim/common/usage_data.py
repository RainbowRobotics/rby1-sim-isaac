# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""NVIDIA usage data of a Kit process: off unless the run opted in (DEC-88).

Two things of Isaac Sim 6.2 can turn it on, and each needs its own answer (kit/dev/include/omni/structuredlog/,
Telemetry.h and StructuredLogSettingsUtils.h):

- The Isaac Sim apps set ``/telemetry/enableAnonymousData = true``. :data:`TELEMETRY_OFF_VARIABLE` overrides that.
- With anonymous data off, Kit follows ``~/.nvidia-omniverse/config/privacy.toml``, which other Omniverse software
  writes. The file named by ``/structuredLog/privacySettingsFile`` is read after it and wins.
"""
from __future__ import annotations

from collections.abc import MutableMapping
from pathlib import Path

# Kit's own switch: a true value turns anonymous data off, any other one leaves the app's setting, on, in force.
TELEMETRY_OFF_VARIABLE = "OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA"
PRIVACY_FILE_SETTING = "/structuredLog/privacySettingsFile"
NO_CONSENT_FILE = Path(__file__).with_name("usage_data_off.toml")
# The first characters Kit takes as true (Telemetry.h).
_TRUE_INITIALS = tuple("1tTyY")


def keep_off_without_opt_in(environ: MutableMapping[str, str]) -> tuple[str, ...]:
    """Prepare ``environ`` for Kit, which is about to start in this process, and return the Kit arguments to add.

    The commands that take ``--privacy-consent`` set the variable to ``0`` for a run that opted in. Unset means that
    nobody asked, as in a plant started by hand, so it is set here. Give the arguments last: of a repeated setting Kit
    keeps the last one.
    """
    if not environ.get(TELEMETRY_OFF_VARIABLE):
        environ[TELEMETRY_OFF_VARIABLE] = "1"
    if not environ[TELEMETRY_OFF_VARIABLE].startswith(_TRUE_INITIALS):
        return ()
    return (f"--{PRIVACY_FILE_SETTING}={NO_CONSENT_FILE}",)
