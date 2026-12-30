# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""G7 helper: open and close the simulated rb_gripper from inside the plant container (P0.06).

The gripper bridge listens on UDP 5007/5008 inside the container only (those
ports are never published), so this runs there, with the image's Python::

    /isaac-sim/python.sh /opt/p0/scenarios/gripper_cycle.py --app-dir /opt/rby1-sim-isaac/app

It drives the bridge through ``SimDynamixelBus``, the drop-in for the SDK's
``DynamixelBus`` that user gripper scripts use: current-based position mode,
torque on, then open / close / open goals.

Exit codes (DEC-08): 0 done, 3 the simulator sources are missing, 70 internal error.
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

GRIPPER_IDS = (0, 1)
# (goal, seconds held): open, close, open
CYCLE = (("open", 1.5), ("closed", 2.0), ("open", 2.0))


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--app-dir", default="/opt/rby1-sim-isaac/app", help="simulator src/ (default: %(default)s)")
    p.add_argument("--delay", type=float, default=1.0, help="seconds to wait before the first goal")
    args = p.parse_args(argv)
    app_dir = Path(args.app_dir)
    if not (app_dir / "sim_gripper_bridge.py").is_file():
        print(f"gripper_cycle: {app_dir}/sim_gripper_bridge.py not found", file=sys.stderr)
        return 3
    sys.path.insert(0, str(app_dir))
    from gripper_servers.rb_gripper import RB_GRIPPER_HOME_MAX_RAD, RB_GRIPPER_HOME_MIN_RAD

    from sim_gripper_bridge import SimDynamixelBus

    # The bridge's fake calibration: the upper homing limit is open, the lower one closed.
    goals = {"open": RB_GRIPPER_HOME_MAX_RAD, "closed": RB_GRIPPER_HOME_MIN_RAD}
    bus = SimDynamixelBus()
    bus.open_port()
    try:
        time.sleep(args.delay)
        for motor in GRIPPER_IDS:
            bus.send_operating_mode(motor, SimDynamixelBus.CurrentBasedPositionControlMode)
            bus.send_torque_enable(motor, SimDynamixelBus.TorqueEnable)
        for goal, seconds in CYCLE:
            for motor in GRIPPER_IDS:
                bus.send_goal_position(motor, goals[goal])
            print(f"[gripper_cycle] {goal} t={time.monotonic_ns()}", flush=True)
            time.sleep(seconds)
    finally:
        bus.close_port()
    print("[p0-helper] done", flush=True)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except SystemExit:
        raise
    except Exception as exc:  # DEC-08
        import traceback

        traceback.print_exc()
        print(f"gripper_cycle: internal error: {exc!r}", file=sys.stderr)
        sys.exit(70)
