# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""What ``engine.physics_device`` really selects, in the words the plant, the CLI and the docs share (DEC-23).

The simulator runs PhysX dynamics on the CPU, with either value: on Isaac Sim 6.2 ``"gpu"`` only turns off the
readback of the physics state into the USD stage (docs/acceptance/p5.09.md, finding 1). The value and the default
stay as they are until the release named here, so that existing profiles run exactly as before; the plant says which
device its physics scene uses, and ``rby1-sim run`` and ``status`` pass that on.

Only the standard library: the host command reads the plant's line without Isaac Sim.
"""
from __future__ import annotations

import re

CPU, GPU = "cpu", "gpu"
# A changed default is a major release (docs/RELEASING.md), announced at least one release before.
DEFAULT_CHANGES_IN = "rby1-sim 2.0.0"

_LINE = "[Simulation] PhysX dynamics device: "
_DYNAMICS = re.compile(re.escape(_LINE) + r"(?P<device>cpu|gpu)\b")

GPU_SETTING_WARNING = (
    "engine.physics_device = \"gpu\" (also the default) runs the dynamics on the CPU, as \"cpu\" does; it only turns "
    f"off the USD readback of the physics state. The default changes to \"cpu\" in {DEFAULT_CHANGES_IN}. To use it now, "
    "with the same physics, set engine.physics_device = \"cpu\" in the profile or pass --physics-device cpu.")


def dynamics_line(device: str | None, setting: str) -> str:
    """The plant's line about the device its physics scene uses (None: it could not be read) and the setting."""
    readback = "off" if setting == GPU else "on"
    return f"{_LINE}{device or 'unknown'} (engine.physics_device = {setting!r}: USD readback {readback})"


def dynamics_of_line(line: str) -> str | None:
    """The device a line of the plant's output names, None for any other line."""
    match = _DYNAMICS.search(line)
    return match["device"] if match else None
