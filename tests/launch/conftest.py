# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Fixture of the launch-script tests: one isolated host per test (see launch_env)."""
from __future__ import annotations

import os
import shutil
import sys
from pathlib import Path

import pytest
from launch_env import BASH, FAKES, Launch


@pytest.fixture
def launch(tmp_path: Path) -> Launch:
    if shutil.which(BASH) is None:
        pytest.skip(f"{BASH} not found")
    # The scripts take python3 from PATH: the Python of the tests, with its tomli on 3.10.
    path = os.pathsep.join([str(FAKES), str(Path(sys.executable).parent), "/usr/bin", "/bin"])
    return Launch(tmp_path, {"PATH": path, "HOME": str(tmp_path), "FAKE_DOCKER_CALLS": str(tmp_path / "docker_calls")})
