# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Servo sources from git for the golden regression tests.

The rby1_sim package has no Python servo since P3.03 (the rby1 core runs it), so the servo goldens
regenerate from the frozen 4bb8828 sources, which come out of this checkout's git history.

A shallow clone lacks them and the tests that need them skip. ``RBY1_SIM_REQUIRE_GIT_HISTORY=1`` (the CI unit job,
which checks out the full history) turns that skip into a failure, so the P1.13 regression cannot pass as a skip.

The package-layout support of the tools is tested against the last commit that still had ``rby1_sim.servo_legacy``.
That layout existed only during development: the published history goes from 4bb8828 straight to the tree without a
Python servo, so those tests always skip there.
"""
from __future__ import annotations

import os
import subprocess
import tarfile
from io import BytesIO
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
FROZEN_SERVO_COMMIT = "4bb8828"
PACKAGE_SERVO_FILE = "src/rby1_sim/servo_legacy/controller.py"


def _missing_history(reason: str) -> None:
    if os.environ.get("RBY1_SIM_REQUIRE_GIT_HISTORY") == "1":
        pytest.fail(f"{reason}; RBY1_SIM_REQUIRE_GIT_HISTORY=1 needs the full history (git fetch --unshallow)")
    pytest.skip(reason)


def _git(*args: str) -> subprocess.CompletedProcess[bytes]:
    return subprocess.run(["git", "-C", str(REPO_ROOT), *args], capture_output=True, check=False)


def _extract_src(commit: str, root: Path) -> Path:
    archive = _git("archive", "--format=tar", commit, "src")
    if archive.returncode != 0:
        _missing_history(f"{commit} is not in this checkout's history")
    with tarfile.open(fileobj=BytesIO(archive.stdout)) as tar:
        tar.extractall(root, filter="data")
    return root / "src"


def _last_package_servo_commit() -> str | None:
    """The newest commit whose tree still has the P1 package servo: the parent of the commit that removed it, or
    HEAD while the removal is not committed. Older P1 commits would not match the module list of the tools."""
    removed = _git("log", "-1", "--format=%H", "--diff-filter=D", "HEAD", "--", PACKAGE_SERVO_FILE)
    commit = f"{removed.stdout.decode().strip()}^" if removed.stdout.strip() else "HEAD"
    if _git("cat-file", "-e", f"{commit}:{PACKAGE_SERVO_FILE}").returncode == 0:
        return commit
    return None


@pytest.fixture(scope="session")
def frozen_servo_src(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """src/ of 4bb8828, the flat layout the committed servo goldens were generated from (DEC-29)."""
    return _extract_src(FROZEN_SERVO_COMMIT, tmp_path_factory.mktemp("frozen_servo"))


@pytest.fixture(scope="session")
def package_servo_src(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """src/ of the last P1 package layout with ``rby1_sim.servo_legacy``."""
    commit = _last_package_servo_commit()
    if commit is None:
        pytest.skip("no commit with the package-layout servo in this checkout's history")
    return _extract_src(commit, tmp_path_factory.mktemp("package_servo"))
