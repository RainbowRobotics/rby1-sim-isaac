# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""What ``rby1-sim`` honours: Core keys only with a Core newer than 0.12.0, and the P1 entry point unchanged."""
from __future__ import annotations

import pytest
from cli_host import NEW_CORE_RELEASE_TEXT, RELEASE_TEXT

from rby1_sim import release
from rby1_sim.cli import session
from rby1_sim.common.errors import MismatchError
from rby1_sim.config import profile, schema


@pytest.mark.parametrize("version, expected", [
    ("0.10.7", False), ("0.12.0", False), ("0.12.1", True), ("0.13.0", True), ("1.0.0", True), ("0.12.x", False),
])
def test_core_has_control_json(version, expected) -> None:
    assert session.core_has_control_json(version) is expected


def test_honoured_needs_follow_the_release_core() -> None:
    old, new = release.parse(RELEASE_TEXT), release.parse(NEW_CORE_RELEASE_TEXT)
    base = {schema.Needs.P1, schema.Needs.P3, schema.Needs.P3_12B, schema.Needs.P4}
    assert session.honoured_needs(old) == base
    assert session.honoured_needs(new) == base | {schema.Needs.CORE}


def _p1_resolve(*argv: str) -> profile.ResolvedConfig:
    namespace = profile.build_entry_parser("test").parse_args(list(argv))
    return profile.resolve_config(namespace, {}, warn=lambda message: None)


@pytest.mark.parametrize("argv", [("--sdk-port", "50681"), ("--no-protection",)])
def test_p1_entry_point_still_refuses_later_keys(argv) -> None:
    with pytest.raises(MismatchError, match="cannot honour"):
        _p1_resolve(*argv)


def test_p1_entry_point_sees_only_defaults_of_later_keys() -> None:
    config = _p1_resolve()
    assert (config.profile.core.sdk_port, config.profile.link.core_restart_ok, config.profile.link.plant_protocol) \
        == (50051, True, "auto")
    assert config.control_overrides == ()


def test_availability_honours_what_it_is_given() -> None:
    values = {"core.sdk_port": 50681, schema.CONTROL_OVERRIDE: {}}
    with pytest.raises(MismatchError) as refused:
        schema.check_availability(values, lambda key: "cli")
    assert "core.sdk_port = 50681" in str(refused.value) and "control_override" in str(refused.value)
    schema.check_availability(values, lambda key: "cli", {schema.Needs.P1, schema.Needs.P3, schema.Needs.CORE})


def test_session_names() -> None:
    assert session.SESSION_NAME_PATTERN.fullmatch("a" * session.SESSION_NAME_MAX_LENGTH)
    for bad in ("", "-a", ".a", "a b", "a/b", "a" * (session.SESSION_NAME_MAX_LENGTH + 1)):
        assert session.SESSION_NAME_PATTERN.fullmatch(bad) is None
