# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""MuJoCo plant (preview, docs/mujoco.md): the MJCF registry, the control JSON physics mapping, the version guard,
the torque pass-through plant and its lockstep runner (``python -m rby1_sim.mujoco``).

Each module imports ``mujoco`` only inside the functions that need it, so the registry and the guard load without
the simulator.
"""
