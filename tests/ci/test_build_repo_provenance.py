# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""P3.14: nothing of the former build repository's codec protection came over, and its file table is complete [오프]."""
from __future__ import annotations

import subprocess
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
PROVENANCE = REPO_ROOT / "docs" / "provenance" / "build-repo.md"
# Split, so that this file does not match its own search.
PROTECTION_MARKERS = ("setup_" + "udp_protocol", "cython" + "ize(")
# Every entry the build repository tracked, as the table names it.
BUILD_REPO_ENTRIES = (
    "`docker/sim.dockerfile`", "`python/udp_protocol.py`", "Cython setup script", "`build_and_push_rby1_isaac_sim.sh`",
    "`docker/build.sh`", "`docker/run.sh`", "`README.md`", "`ISAAC_SIM_README.md`", "`.gitmodules`",
    "`rby1` (submodule)", "`.dockerignore`", "`.gitignore`",
)


def test_no_tracked_file_carries_the_codec_protection_build() -> None:
    for marker in PROTECTION_MARKERS:
        found = subprocess.run(["git", "-C", str(REPO_ROOT), "grep", "-I", "-l", "-F", marker],
                               capture_output=True, text=True, check=False)
        assert found.returncode == 1, f"{marker!r} in {found.stdout.split()}"


def test_the_provenance_table_names_every_build_repository_entry() -> None:
    table = PROVENANCE.read_text(encoding="utf-8").split("## For the manual", 1)[0]
    assert [entry for entry in BUILD_REPO_ENTRIES if entry not in table] == []
