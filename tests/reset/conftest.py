# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Tests of the simulator reset (P1.08): the headless trigger, Core ownership and the Core reset.

Nothing here reaches a real Core: the ownership probe reads a /proc tree the test writes (or the test's
own sockets), and the gRPC tests use the fake server of ``fake_core_grpc.py`` on an ephemeral port.
"""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
_REPO = HERE.parents[1]
for path in (_REPO / "src", HERE):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from reset_helpers import ProcTree  # noqa: E402


@pytest.fixture
def proc_tree(tmp_path: Path) -> ProcTree:
    return ProcTree(tmp_path / "proc")
