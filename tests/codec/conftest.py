# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Make the codec and its test tools importable without installing the package.

pytest already adds src/ (pyproject ``pythonpath``); this keeps ``pytest tests/codec`` working
from another root directory as well.
"""
from __future__ import annotations

import sys
from pathlib import Path

_REPO = Path(__file__).resolve().parents[2]
for path in (_REPO / "src", _REPO / "tools" / "codec"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))
