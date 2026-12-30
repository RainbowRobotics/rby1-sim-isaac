# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
import numpy as np


class _Server:
    def get_target_positions(self, current_positions, simulation_time):
        return np.array([0.02, -0.02])


def create_gripper_server(gripper_name, **kwargs):
    return _Server()
