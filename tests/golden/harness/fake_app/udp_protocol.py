# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Stand-in for the image's private codec module, with the same two functions and result shape."""
from rby1_sim.common import rt_protocol

build_robot_state_packet = rt_protocol.build_robot_state_packet


def parse_robot_command_packet(data):
    command = rt_protocol.parse_robot_command_packet(data)
    if command is None:
        return None
    return (command.mode, command.target, command.feedback_gain, command.feedforward_torque, command.finished, None, None)
