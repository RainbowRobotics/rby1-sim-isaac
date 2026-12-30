# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The command as a user starts it: a separate process on the checkout's own release.toml."""
from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

from rby1_sim import release
from rby1_sim.common.errors import ExitCode

REPO_ROOT = Path(__file__).resolve().parents[2]


def _rby1_sim(*argv: str, tmp_path: Path) -> subprocess.CompletedProcess:
    env = {key: value for key, value in os.environ.items() if not key.startswith(("RBY1_", "ROBOT_MODEL_"))}
    env.update({"PYTHONPATH": str(REPO_ROOT / "src"), "HOME": str(tmp_path), "XDG_CONFIG_HOME": str(tmp_path)})
    return subprocess.run([sys.executable, "-m", "rby1_sim.cli", *argv], capture_output=True, text=True, env=env,
                          cwd=tmp_path, timeout=60, check=False)


def test_dry_run_on_the_checkout_pins(tmp_path) -> None:
    pins = release.load(REPO_ROOT)
    result = _rby1_sim("run", "--dry-run", tmp_path=tmp_path)
    assert result.returncode == 0, result.stderr
    document = json.loads(result.stdout)
    assert document["image"]["pinned_ref"] == pins.default_image.pinned_ref
    assert (document["robot"]["model"], document["robot"]["version"]) == (pins.default_image.robot,
                                                                         pins.default_image.version)


def test_every_pinned_image_has_a_dry_run(tmp_path) -> None:
    for image in release.load(REPO_ROOT).images:
        result = _rby1_sim("pull", "--dry-run", "--model", f"{image.robot}_{image.version}", tmp_path=tmp_path)
        assert result.returncode == 0, result.stderr
        assert json.loads(result.stdout)["docker"] == ["docker", "pull", image.pinned_ref]


def test_typo_exits_2(tmp_path) -> None:
    assert _rby1_sim("rnu", tmp_path=tmp_path).returncode == ExitCode.USAGE
    result = _rby1_sim("run", "--dry-runn", tmp_path=tmp_path)
    assert result.returncode == ExitCode.USAGE
    assert 'did you mean "--dry-run"?' in result.stderr
