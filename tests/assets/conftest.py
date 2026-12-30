# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The asset tools are scripts in tools/, not a package; they need usd-core (the [dev] extra)."""
import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
TOOLS = REPO_ROOT / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

pytest.importorskip("pxr", reason="the USD asset tools need usd-core")


@pytest.fixture(scope="session")
def frozen_crate(tmp_path_factory: pytest.TempPathFactory):
    """The 4bb8828 crate of a robot asset from git history; skips (or fails in CI) on a shallow clone."""
    directory = tmp_path_factory.mktemp("frozen")

    def load(asset) -> Path:
        destination = directory / f"{asset.model}.usd"
        if not destination.exists():
            _git_blob(asset.frozen_blob, destination)
        return destination

    return load


def _git_blob(blob: str, destination: Path) -> None:
    result = subprocess.run(["git", "-C", str(REPO_ROOT), "cat-file", "blob", blob], capture_output=True, check=False)
    if result.returncode != 0:
        reason = f"blob {blob} is not in this checkout's history"
        if os.environ.get("RBY1_SIM_REQUIRE_GIT_HISTORY") == "1":
            pytest.fail(f"{reason}; RBY1_SIM_REQUIRE_GIT_HISTORY=1 needs the full history (git fetch --unshallow)")
        pytest.skip(reason)
    destination.write_bytes(result.stdout)
