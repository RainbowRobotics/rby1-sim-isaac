# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Check that a Core answers on a gRPC address with the expected joint count (P0.01).

Runs on the host (a venv with rby1-sdk) against the published harness port, or
inside the harness container against 127.0.0.1:50051, where the image's own
rby1-sdk is used. It only reads robot info; it sends no motion command.

Exit codes (DEC-08): 0 match, 2 usage, 3 rby1-sdk missing, 4 joint count
differs, 5 no Core answered within --timeout.
"""
from __future__ import annotations

import argparse
import json
import sys
import time

# Joint count of get_robot_info() per SDK base model; M v1.3 reports the M count.
EXPECTED_JOINTS = {"a": 24, "m": 26, "m_v1.3": 26}


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--address", required=True, help="host:port of the Core gRPC server")
    p.add_argument("--model", required=True, choices=sorted(EXPECTED_JOINTS))
    p.add_argument("--timeout", type=float, default=60.0, help="keep retrying the connection this long [s]")
    args = p.parse_args(argv)

    try:
        import rby1_sdk
    except ImportError as exc:
        print(f"sdk_probe: rby1-sdk is not installed: {exc}", file=sys.stderr)
        return 3

    # rby1_sdk takes the base model name; it rejects a versioned key such as "m_v1.3".
    base_model = args.model.split("_v")[0]
    deadline = time.monotonic() + args.timeout
    robot = rby1_sdk.create_robot(args.address, base_model)
    while not robot.connect():
        if time.monotonic() > deadline:
            print(f"sdk_probe: no Core answered on {args.address} within {args.timeout:.0f} s", file=sys.stderr)
            return 5
        time.sleep(1.0)
    info = robot.get_robot_info()
    names = [joint.name for joint in info.joint_infos]
    expected = EXPECTED_JOINTS[args.model]
    print(
        json.dumps(
            {
                "address": args.address,
                "model": args.model,
                "robot_model_name": getattr(info, "robot_model_name", None),
                "robot_model_version": getattr(info, "robot_model_version", None),
                "sdk_version": getattr(info, "sdk_version", None),
                "joints": len(names),
                "expected_joints": expected,
                "first_joints": names[:3],
            }
        ),
        flush=True,
    )
    return 0 if len(names) == expected else 4


if __name__ == "__main__":
    sys.exit(main())
