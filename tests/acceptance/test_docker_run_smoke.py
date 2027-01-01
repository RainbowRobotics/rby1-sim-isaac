# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""tools/acceptance/docker_run_smoke.py starts an image as docs/docker.md tells the user to [오프]."""
from __future__ import annotations

import importlib.util
import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def smoke_tool():
    spec = importlib.util.spec_from_file_location("docker_run_smoke", REPO / "tools/acceptance/docker_run_smoke.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    yield module
    del sys.modules[spec.name]


def test_isaac_needs_the_consent_of_the_person_who_runs_it(smoke_tool) -> None:
    with pytest.raises(SystemExit) as stopped:
        smoke_tool.main(["--image", "i", "--engine", "isaac", "--model", "m_v1.3"])
    assert stopped.value.code == 2


def test_it_runs_isaac_sim_with_the_options_of_the_documented_command(smoke_tool, tmp_path) -> None:
    text = (REPO / "docs" / "docker.md").read_text(encoding="utf-8")
    command = re.search(r"docker run --rm --name rby1 --gpus all.*?IMAGE", text, re.DOTALL)[0].replace("\\\n", " ").split()
    smoke = smoke_tool.Smoke("IMAGE", "isaac", "m_v1.3", True, "rby1-isaac-cache-6.2.0-", tmp_path, 1.0)
    used = smoke.run_args(eula=True)
    documented = [part for part in command if part not in ("docker", "run", "--rm", "--name", "rby1", "-p",
                                                           "127.0.0.1:50051:50051", "IMAGE")]
    assert sorted(used) == sorted(documented)
    assert smoke_tool.Smoke("IMAGE", "mujoco", "m_v1.3", False, None, tmp_path, 1.0).run_args(eula=True) == []
