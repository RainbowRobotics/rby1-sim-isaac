# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Deprecated name of :mod:`rby1_sim.devices.gripper_servers`; see :mod:`rby1_sim._compat`."""
from rby1_sim._compat import alias_flat_module

alias_flat_module(__name__, "rby1_sim.devices.gripper_servers", submodules=("base", "custom_gripper", "rb_gripper"))
