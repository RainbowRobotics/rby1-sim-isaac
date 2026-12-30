# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Helpers of the black-box tests of docker/run.sh and docker/run_sdk.sh, run against a fake docker.

``RBY1_TEST_BASH`` selects the bash that runs the scripts (the oldest supported one is 3.2, macOS /bin/bash).
"""
from __future__ import annotations

import os
import shutil
import subprocess
from dataclasses import dataclass, field
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
FAKES = Path(__file__).resolve().parent / "fakes"
BASH = os.environ.get("RBY1_TEST_BASH", "bash")


@dataclass
class Launch:
    """One isolated host: its own home, PATH and state of the fake docker, and nothing of the tester's shell."""

    root: Path
    env: dict[str, str] = field(default_factory=dict)

    def run(self, script: str, *args: str, timeout: float = 60, cwd: Path | None = None,
            **env: str) -> subprocess.CompletedProcess[str]:
        # The full path: subprocess looks a bare name up in the PATH of ``env``, which a test may empty.
        return subprocess.run([shutil.which(BASH), str(REPO / "docker" / script), *args], env={**self.env, **env},
                              capture_output=True, text=True, timeout=timeout, cwd=cwd or self.root)

    def docker_calls(self) -> list[str]:
        path = self.root / "docker_calls"
        return path.read_text().splitlines() if path.exists() else []
