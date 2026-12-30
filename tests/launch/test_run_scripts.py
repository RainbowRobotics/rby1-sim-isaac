# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The shell half of docker/run.sh and docker/run_sdk.sh (P3.13): they find a Python and become rby1-sim.

What becomes of their flags and variables is in tests/cli/test_launch_scripts.py.
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
from pathlib import Path

import pytest
from launch_env import BASH, REPO, Launch

from rby1_sim.cli.launch_scripts import REMOVED_IN
from rby1_sim.common.errors import ExitCode

SCRIPTS = ("run.sh", "run_sdk.sh")
# Named like a local build (python -m rby1_sim.image build), which the scripts leave to rby1-sim to find.
LOCAL_IMAGE = "rby1-sim-isaac-local:0.12.0-m_v1.3-isaac6.2.0"


@pytest.mark.parametrize("script", [*SCRIPTS, "lib/launch.sh"])
def test_scripts_parse(script: str) -> None:
    subprocess.run([BASH, "-n", str(REPO / "docker" / script)], check=True)


@pytest.mark.parametrize("script", SCRIPTS)
def test_a_dry_run_from_any_directory_prints_only_the_plan(launch: Launch, script: str) -> None:
    result = launch.run(script, "--image", LOCAL_IMAGE, "--dry-run", HEADLESS="1")
    assert result.returncode == 0, result.stderr
    plan = json.loads(result.stdout)
    assert plan["robot"]["model"] == "m" and plan["settings"]["engine"]["headless"] is True
    assert result.stderr.count(f"FutureWarning: docker/{script} is deprecated") == 1
    assert REMOVED_IN in result.stderr
    assert not any(call.startswith("run") for call in launch.docker_calls())


@pytest.mark.parametrize("env", [{}, {"PYTHONSAFEPATH": "1"}])
def test_modules_of_the_callers_directory_are_not_imported(launch: Launch, env: dict[str, str]) -> None:
    """A json.py of the user, or the src/ of another checkout, must not replace a module of this one."""
    here = launch.root / "here"
    (here / "rby1_sim").mkdir(parents=True)
    for decoy in ("json.py", "tomli.py", "rby1_sim/__init__.py"):
        (here / decoy).write_text("raise SystemExit('imported from the working directory')\n")
    result = launch.run("run_sdk.sh", "--image", LOCAL_IMAGE, "--headless", "--dry-run", cwd=here, **env)
    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout)["robot"]["model"] == "m"


def test_arguments_arrive_unchanged(launch: Launch) -> None:
    result = launch.run("run_sdk.sh", "--image", LOCAL_IMAGE, "--dry-run", "--headless",
                        "--kit-args", "--/a/b='x y' --no-window")
    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout)["settings"]["engine"]["kit_args"] == ["--/a/b=x y", "--no-window"]


@pytest.mark.parametrize("args, env, code", [
    (["--image"], {}, ExitCode.USAGE),
    (["--image", LOCAL_IMAGE, "--bogus"], {}, ExitCode.USAGE),
    (["--image", LOCAL_IMAGE, "--headless"], {"RBY1_FF_DELAY": "equal"}, ExitCode.CONFIG),
    (["--image", LOCAL_IMAGE, "--headless"], {}, ExitCode.CONFIG),  # no license consent
    (["--image", "0.12.0-m_v1.3-isaac6.2.0"], {}, ExitCode.MISMATCH),
])
def test_exit_codes(launch: Launch, args: list[str], env: dict[str, str], code: ExitCode) -> None:
    result = launch.run("run_sdk.sh", *args, **env)
    assert result.returncode == code, result.stderr
    assert not any(call.startswith("run") for call in launch.docker_calls())


def _python(path: Path, exit_code: int) -> None:
    path.write_text(f"#!/bin/sh\ncat >/dev/null\nexit {exit_code}\n")
    path.chmod(0o755)


def _path_without_python(root: Path) -> str:
    """A PATH with the tools the scripts use and no Python."""
    tools = root / "tools"
    tools.mkdir()
    for tool in ("dirname", "cat", "bash", "sh"):
        os.symlink(shutil.which(tool), tools / tool)
    return str(tools)


def test_no_usable_python_is_an_environment_error(launch: Launch) -> None:
    path = _path_without_python(launch.root)
    _python(Path(path) / "python3", 1)  # too old, or 3.10 without tomli
    result = launch.run("run.sh", PATH=path)
    assert result.returncode == ExitCode.CONFIG
    assert "Python 3.11 or newer" in result.stderr and "tomli" in result.stderr


def test_an_unusable_python3_is_passed_over(launch: Launch) -> None:
    old = launch.root / "old"
    old.mkdir()
    _python(old / "python3", 1)
    newer = launch.root / "newer"
    newer.mkdir()
    python = shutil.which("python3", path=launch.env["PATH"])
    # A script, not a link: a linked interpreter would not find the packages of its virtual environment.
    (newer / "python3.10").write_text(f'#!/bin/sh\nexec "{python}" "$@"\n')
    (newer / "python3.10").chmod(0o755)
    path = os.pathsep.join([str(newer), str(old), _path_without_python(launch.root)])
    result = launch.run("run_sdk.sh", "--help", PATH=path)
    assert result.returncode == 0, result.stderr
    assert "usage: docker/run_sdk.sh" in result.stdout
