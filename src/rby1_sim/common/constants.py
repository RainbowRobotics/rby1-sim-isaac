# SPDX-FileCopyrightText: Copyright (c) 2020-2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Simulation rates and default link ports of the RBY1 simulator.

Gripper-specific calibration belongs to each gripper adapter. The joint servo and its tables left the plant in
P3.03: the rby1 core runs the servo and the plant applies its joint torque (``rby1_sim.models.torque_plant``).
"""
from __future__ import annotations

import os
from typing import Final

from rby1_sim.common import env_values

# Names of the Python servo that this module (and its flat alias ``config``) had until P3.03, and what replaces
# them. Module __getattr__ only runs for missing names, so it explains them without slowing the others down.
_REMOVED_SERVO_NAMES: Final[dict[str, str]] = {
    **dict.fromkeys(("SERVO_PROFILE", "SERVO_PROFILES", "COMMAND_DELAY_TICKS", "MEASURED_DRIVER_DELAY_TICKS"),
                    "control JSON joints.<joint>.servo.command_delay_ticks"),
    **dict.fromkeys(("FEEDFORWARD_DELAY_TICKS", "FEEDFORWARD_DELAY_MODE", "FEEDFORWARD_DELAY_MODES"),
                    "control JSON joints.<joint>.servo.feedforward_delay_ticks"),
    "PD_VELOCITY_AVG_WINDOW": "control JSON pd_velocity_window",
    "STATE_VELOCITY_AVG_WINDOW": "the velocity rby1 core estimates and reports",
    **dict.fromkeys(("FRICTION_MODEL", "FRICTION_MODELS"), "control JSON friction.model"),
    "FRICTION_VELOCITY_EPS": "control JSON friction.velocity_eps",
    "PD_CONTROL_DT": "control JSON dt (the plant steps at PHYSICS_DT)",
    "require_choice": "rby1_sim.common.env_values.parse_choice",
}


def __getattr__(name: str) -> object:
    replacement = _REMOVED_SERVO_NAMES.get(name)
    if replacement is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    # The release is rby1_sim._compat.FLAT_MODULES_REMOVED_IN, spelled out because common may not import _compat.
    raise AttributeError(f"{name} is no longer available: the simulator's Python servo was removed in P3.03 "
                         f"(DEC-64), the joint servo runs in rby1 core. Use {replacement} instead. This message goes "
                         f"away with the flat module names in rby1-sim 2.0.0.")



def _env_port(name: str, default: int) -> int:
    text = env_values.env_text(os.environ, name)
    return default if text is None else env_values.parse_port(name, text)


# ============================================================
# Simulation configuration
# ============================================================

PHYSICS_HZ: Final[float] = 500.0
RENDER_HZ: Final[float] = 30.0

PHYSICS_DT: Final[float] = 1.0 / PHYSICS_HZ
RENDER_DT: Final[float] = 1.0 / RENDER_HZ
STAGE_UNITS_IN_METERS: Final[float] = 1.0

# Note: the RBY1 USD asset is selected automatically per robot model.
# See ``RBY1_MODEL_CONFIGS`` and ``_resolve_model_usd_path`` in ``rby1_sim.isaac.task``.


# ============================================================
# UDP bridge defaults (rby1-sdk integration)
# ============================================================

# Robot state/command bridge (matches rby1-sdk real_time_control_protocol.h)
ROBOT_STATE_HOST: Final[str] = "127.0.0.1"   # Isaac Sim → C++ rby1-sdk
ROBOT_STATE_PORT: Final[int] = 5005
ROBOT_CMD_PORT: Final[int] = 5006            # C++ rby1-sdk → Isaac Sim

# Gripper bridge defaults (SimDynamixelBus ↔ gripper-specific server)
# The host-side SimDynamixelBus reads these too, so they keep honouring the environment here, read when this module
# loads (tools set them before the import) and checked by the profile resolver's parser (exit 3 when invalid). The
# simulator itself takes them from the resolved profile (rby1_sim.config).
GRIPPER_HOST: Final[str] = env_values.env_text(os.environ, "RBY1_SIM_GRIPPER_HOST") or "127.0.0.1"
GRIPPER_CMD_PORT: Final[int] = _env_port("RBY1_SIM_GRIPPER_CMD_PORT", 5007)
GRIPPER_STATE_PORT: Final[int] = _env_port("RBY1_SIM_GRIPPER_STATE_PORT", 5008)
