# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
# The CI checks are scripts in tools/ci, not a package.
CI_TOOLS = REPO_ROOT / "tools" / "ci"
if str(CI_TOOLS) not in sys.path:
    sys.path.insert(0, str(CI_TOOLS))


@pytest.fixture
def git_repo(tmp_path: Path):
    """A git checkout factory: write {path: bytes | str} and add every file to the index."""

    def make(files: dict[str, bytes | str]) -> Path:
        root = tmp_path / "repo"
        root.mkdir(exist_ok=True)
        subprocess.run(["git", "init", "-q", str(root)], check=True)
        for name, content in files.items():
            path = root / name
            path.parent.mkdir(parents=True, exist_ok=True)
            if isinstance(content, str):
                path.write_text(content, encoding="utf-8")
            else:
                path.write_bytes(content)
        subprocess.run(["git", "-C", str(root), "add", "-A"], check=True)
        return root

    return make
