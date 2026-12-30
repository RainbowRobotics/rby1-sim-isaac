# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""RB-Y1 simulator.

Subpackages: ``common`` (engine-independent runtime: real-time codec, links, paths, rates and ports),
``isaac`` (Isaac Sim plant, torque only: the rby1 core runs the joint servo),
``devices`` (gripper servers and the host-side ``SimDynamixelBus``), ``models`` (robot
models), ``config`` (run profile), ``cli`` (``rby1-sim`` command) and ``mujoco`` (MuJoCo plant).
Only ``isaac`` imports Isaac Sim; ``tests/test_import_boundaries.py`` enforces the boundaries.
"""
from __future__ import annotations

from importlib import metadata as _metadata

try:
    __version__ = _metadata.version("rby1-sim")
except _metadata.PackageNotFoundError:
    # Running from a checkout or the image's source mount, not an installed distribution.
    __version__ = "0+unknown"
