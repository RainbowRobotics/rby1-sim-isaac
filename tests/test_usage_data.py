# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""NVIDIA usage data of a Kit process without and with the opt-in (DEC-88)."""
from __future__ import annotations

import pytest

from rby1_sim.cli import host
from rby1_sim.common import usage_data

try:
    import tomllib
except ModuleNotFoundError:  # Python < 3.11 (Ubuntu 22.04)
    import tomli as tomllib

OFF_ARGUMENTS = (f"--/structuredLog/privacySettingsFile={usage_data.NO_CONSENT_FILE}",)


@pytest.mark.parametrize("environ", [{}, {usage_data.TELEMETRY_OFF_VARIABLE: ""}])
def test_a_plant_nobody_opted_in_for_keeps_the_data_off(environ) -> None:
    assert usage_data.keep_off_without_opt_in(environ) == OFF_ARGUMENTS
    assert environ == {usage_data.TELEMETRY_OFF_VARIABLE: "1"}


@pytest.mark.parametrize("consent, arguments", [(False, OFF_ARGUMENTS), (True, ())])
def test_a_session_container_says_whether_the_run_opted_in(consent, arguments) -> None:
    environ = host.usage_data_environment(consent)
    before = dict(environ)
    assert usage_data.keep_off_without_opt_in(environ) == arguments
    assert environ == before


def test_the_file_kit_reads_consents_to_nothing() -> None:
    privacy = tomllib.loads(usage_data.NO_CONSENT_FILE.read_text(encoding="utf-8"))["privacy"]
    assert {key: privacy[key] for key in ("performance", "personalization", "usage")} == \
        {"performance": False, "personalization": False, "usage": False}
