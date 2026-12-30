# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Fixtures of the MuJoCo plant tests: the mujoco package and the rby1-sdk checkout (see mujoco_fixtures.py).

The runner tests (P4.03) talk to the mock Core of the link tests (tests/link/mock_core_v1.py) on ephemeral loopback
ports, under the link tests' guard: a test that binds or sends to gRPC 50051 or UDP 5005-5008, which the default
session of the host owns, fails instead of reaching a running Core.
"""
from __future__ import annotations

import importlib.util
import os
import subprocess
import sys
from pathlib import Path

import pytest
from mujoco_fixtures import REPO_ROOT, missing

from rby1_sim.mujoco.sdk_models import SDK_MODELS_COMMIT

LINK_TESTS = REPO_ROOT / "tests" / "link"
if str(LINK_TESTS) not in sys.path:
    sys.path.append(str(LINK_TESTS))  # mock_core_v1; appended, so this directory's modules come first


def _load_port_guard():
    spec = importlib.util.spec_from_file_location("link_port_guard", LINK_TESTS / "conftest.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


_PORT_GUARD = _load_port_guard()
no_reserved_ports = _PORT_GUARD.no_reserved_ports  # autouse: every test of this directory
RESERVED_PORTS = _PORT_GUARD.RESERVED_PORTS


@pytest.fixture
def mujoco():
    try:
        import mujoco as module
    except ImportError as error:
        missing(f"mujoco is not installed ({error})")
    # Without the package, a directory named mujoco on sys.path imports as an empty namespace package.
    if not hasattr(module, "MjModel") or not hasattr(module, "__version__"):
        missing(f"'import mujoco' found {module!r}, not the MuJoCo package")
    return module


@pytest.fixture(scope="session")
def sdk_root() -> Path:
    configured = os.environ.get("RBY1_SIM_SDK_DIR")
    root = Path(configured) if configured else REPO_ROOT / "_deps" / "rby1-sdk"
    if not (root / "models").is_dir():
        missing(f"no rby1-sdk checkout with models/ at {root} (set RBY1_SIM_SDK_DIR)")
    try:
        head = subprocess.run(["git", "-C", str(root), "rev-parse", "HEAD"], capture_output=True, text=True,
                              check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        head = ""
    if head != SDK_MODELS_COMMIT:
        pytest.fail(f"{root} is at rby1-sdk '{head}', not the release pin {SDK_MODELS_COMMIT}")
    # Absolute: the rigs link Core installs to it from tmp_path, and CI names it relative to the checkout.
    return root.absolute()
