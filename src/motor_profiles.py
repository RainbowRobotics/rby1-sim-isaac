# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Removed flat name of the Python servo's motor profiles (gains, delays, armature, friction); see :mod:`rby1_sim._compat`."""
from rby1_sim._compat import refuse_removed_flat_module

refuse_removed_flat_module(
    __name__,
    "Set the servo in the control JSON (docs/control-json.md, --control-override); the frozen v1 reference for "
    "tests is tools/golden/reference_servo.py in the repository.",
)
