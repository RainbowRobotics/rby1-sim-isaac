# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Stand-in for simulation.py: the pre_step / post_physics_step order of the 4bb8828 task, without Isaac."""
import argparse

import numpy as np

from gripper_servers import create_gripper_server
from rby1_udp_bridge import RBY1UdpBridge


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--steps", type=int, default=6)
    args, _ = p.parse_known_args()
    bridge = RBY1UdpBridge()
    gripper = create_gripper_server("rb_gripper")
    dof = 24
    last_seq = 0
    for step in range(args.steps):
        _, new, seq = bridge.get_latest_command_with_status(last_seq)  # pre_step
        if new:
            last_seq = seq
        gripper.get_target_positions(None, step * 0.002)
        q = np.full(dof, 0.01 * step)
        bridge.send_state(0.002 * (step + 1), np.ones(dof, dtype=bool), q, q, q * 0, q)  # post_physics_step


if __name__ == "__main__":
    main()
