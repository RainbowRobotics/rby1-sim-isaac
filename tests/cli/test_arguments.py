# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The argument contract of ``rby1-sim`` (P3.08): strict parsing, DEC-08 exit codes, the later-stage stubs."""
from __future__ import annotations

import pytest

from rby1_sim import __version__
from rby1_sim.common.errors import ExitCode

USAGE, CONFIG, MISMATCH = int(ExitCode.USAGE), int(ExitCode.CONFIG), int(ExitCode.MISMATCH)


@pytest.mark.parametrize("argv, message", [
    # misspelled or missing command
    (("rnu",), 'unknown command \'rnu\' (did you mean "run"?)'),
    (("stauts",), 'did you mean "status"?'),
    ((), "required: COMMAND"),
    (("core",), "required: ACTION"),
    (("core", "rstart"), "invalid choice: 'rstart'"),
    # misspelled, abbreviated or foreign flags
    (("run", "--headles"), 'unrecognized arguments: --headles (did you mean "--headless"?)'),
    (("run", "--head"), "unrecognized arguments: --head"),
    (("run", "--gripper-n", "x"), "unrecognized arguments: --gripper-n x"),
    (("run", "--udp"), "unrecognized arguments: --udp"),
    (("run", "--state-ip", "127.0.0.1"), "unrecognized arguments: --state-ip"),
    (("run", "--print-config"), "rby1-sim run --dry-run prints the resolved settings"),
    (("pull", "--headless"), "unrecognized arguments: --headless"),
    (("stop", "--sesion", "a"), 'did you mean "--session"?'),
    (("core", "restart", "--dry-run"), "unrecognized arguments: --dry-run"),
    (("--bogus", "run"), "unrecognized arguments: --bogus"),
    # invalid values
    (("run", "--model", "z"), "Unsupported RBY1 model 'z'"),
    (("run", "--engine", "physx"), "invalid choice: 'physx'"),
    (("run", "--sdk-port", "0"), "is not a port number"),
    (("run", "--render-hz", "nan"), "is not a number from 0 to 500"),
    (("run", "--session", "a/b"), "is not a session name"),
    (("run", "--session", "x" * 49), "is not a session name"),
    # the names a renderer session derives from its own (P5.03)
    (("run", "--session", "foo-renderer"), "ends in '-renderer'"),
    (("run", "--session", "foo-run"), "ends in '-run'"),
    (("doctor", "--session", "foo-renderer"), "ends in '-renderer'"),
    (("status", "--session", "-x"), "expected one argument"),
    (("reset", "--timeout", "0"), "is not a positive number of seconds"),
    (("reset", "--no-power"), 'did you mean "--no-power-on"?'),
    (("doctor", "--jsn"), 'did you mean "--json"?'),
    (("doctor", "--print-config"), "unrecognized arguments: --print-config"),
    (("run", "--kit-args", "'unclosed"), "No closing quotation"),
])
def test_usage_errors_exit_2(host, capsys, argv, message) -> None:
    result = host.run(*argv)
    assert result.code == USAGE
    assert message in capsys.readouterr().err
    assert result.stdout == ""
    assert host.docker.calls == []


@pytest.mark.parametrize("command", ["stop", "reset", "status"])
def test_commands_that_start_no_session_still_reach_one_with_a_reserved_suffix(command) -> None:
    from rby1_sim.cli.main import build_parser

    assert build_parser().parse_args([command, "--session", "foo-renderer"]).session == "foo-renderer"


@pytest.mark.parametrize("argv, stage", [
    (("pull", "--build-local"), "P3.06"),
])
def test_later_stage_commands_exit_4_and_name_the_stage(host, argv, stage) -> None:
    result = host.run(*argv)
    assert result.code == MISMATCH
    assert result.stderr.startswith("[rby1-sim] ERROR: ")
    assert "not in this release yet" in result.stderr and f"plan stage {stage}" in result.stderr
    assert result.stdout == ""
    assert host.docker.calls == []


def test_run_resolves_before_it_refuses(host) -> None:
    """A broken setting reports its own code, not the stub's: the stub never hides a usable error."""
    profile = host.profile("bad.toml", 'schema_version = "1.0"\n[engine]\nheadles = true\n')
    result = host.run("run", "--profile", profile)
    assert result.code == CONFIG
    assert 'engine.headles: unknown key (did you mean "headless"?)' in result.stderr


@pytest.mark.parametrize("argv", [
    ("--help",), ("run", "--help"), ("doctor", "-h"), ("pull", "--help"), ("stop", "-h"), ("reset", "-h"),
    ("status", "-h"), ("core", "-h"), ("core", "restart", "-h"),
])
def test_help_exits_0(host, capsys, argv) -> None:
    assert host.run(*argv).code == 0
    assert "usage: rby1-sim" in capsys.readouterr().out


def test_version(host, capsys) -> None:
    assert host.run("--version").code == 0
    assert capsys.readouterr().out.strip() == f"rby1-sim {__version__}"


def test_unexpected_exception_exits_70(host, monkeypatch) -> None:
    def broken(*args, **kwargs):
        raise RuntimeError("bug")

    monkeypatch.setattr("rby1_sim.cli.session.plan_session", broken)
    result = host.run("run", "--dry-run")
    assert result.code == int(ExitCode.INTERNAL)
    assert "RuntimeError: bug" in result.stderr


def test_missing_release_file_exits_3(monkeypatch, tmp_path) -> None:
    from rby1_sim.cli import main as cli_main

    monkeypatch.setattr(cli_main, "SRC_DIR", str(tmp_path / "src"))
    with pytest.raises(cli_main.ConfigError, match="pip install -e <checkout>"):
        cli_main.checkout_release()
