# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The P3.16 acceptance tools are scripts under tools/acceptance; their tests import them from there."""
from __future__ import annotations

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
for path in (REPO / "tools" / "acceptance", REPO / "tools" / "golden", REPO / "tests" / "cli"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))
