# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Offline tests of the closed-loop scenarios (P0.06) and the torque-stream export (P0.10).

No Isaac Sim, Docker, Core or rby1-sdk: the scenarios run against a fake session.
"""
from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[2]
for path in (REPO_ROOT / "tools" / "golden" / "scenarios", REPO_ROOT / "tools" / "golden", REPO_ROOT / "src"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))
