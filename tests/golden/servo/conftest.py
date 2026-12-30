# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[2]

# check_reference.py lives here; the generators live in tools/golden (not a package).
for path in (HERE, REPO_ROOT / "tools" / "golden"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))
