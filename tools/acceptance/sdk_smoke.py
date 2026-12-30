# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""SDK smoke check of one simulator session (P3.16 e/g/h): joints, bring-up, one move, state stream timing.

    python tools/acceptance/sdk_smoke.py --address 127.0.0.1:50681 --model m_v1.3 [--json OUT]

Through rby1-sdk, the way a user starts: ``get_robot_info`` joint count, power on, servo on, enable the control
manager, a ``right_arm_6`` joint position move of +0.2 rad (2 s), the settled error, then 10 s of the 100 Hz state
stream (largest gap between Core state timestamps and repeated stamps) and power off. It moves the simulated
robot, so it accepts only loopback addresses on the ports the P0 harness (``harness.sh --port``, 50651-50659) or an
``rby1-sim run`` session (``--sdk-port``, 50681-50690) can publish (DEC-18), never Core's own 50051.

Exit codes (DEC-08): 0 pass, 2 usage (including a refused address), 3 rby1-sdk missing, 4 a check failed,
5 Core refused a step.
"""
from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[0] / "golden" / "scenarios"))

HARNESS_PORTS = range(50651, 50660)  # tools/golden/harness.sh --port check (harness.md, DEC-18)
SESSION_PORTS = range(50681, 50691)  # rby1_sim.cli.isolation.SESSION_SDK_PORTS (DEC-18)
EXPECTED_JOINTS = {"a_v1.2": 24, "m_v1.2": 26, "m_v1.3": 26}
SDK_MODEL_KEY = {"a_v1.2": "a", "m_v1.2": "m", "m_v1.3": "m_v1.3"}
MOVE_JOINT = "right_arm_6"
MOVE_RAD = 0.2
SETTLED_RAD = 5e-3
STREAM_S = 10.0
STREAM_HZ = 100.0
MAX_STAMP_GAP_MS = 50.0  # five periods of the 100 Hz stream: a stall, not jitter


def check_address(address: str) -> None:
    host, _, port = address.rpartition(":")
    if host != "127.0.0.1" or not port.isdigit() or not (int(port) in HARNESS_PORTS or int(port) in SESSION_PORTS):
        raise ValueError(f"refusing {address!r}: only 127.0.0.1 on the harness (50651-50659) or session "
                         "(50681-50690) ports")


def stream_timing(robot, seconds: float) -> dict:
    stamps: list[float] = []
    lock = threading.Lock()

    def on_state(state) -> None:
        with lock:
            stamps.append(state.timestamp.timestamp())

    robot.start_state_update(on_state, STREAM_HZ)
    time.sleep(seconds)
    robot.stop_state_update()
    with lock:
        values = list(stamps)
    gaps = [b - a for a, b in zip(values, values[1:])]
    return {"states": len(values), "max_gap_ms": 1e3 * max(gaps, default=float("nan")),
            "repeated_stamps": sum(1 for g in gaps if g == 0.0)}


def smoke(address: str, model: str) -> dict:
    import sdk_session  # tools/golden/scenarios: the P0 adapter onto rby1-sdk

    session = sdk_session.SdkSession(address, SDK_MODEL_KEY[model])
    robot = session.robot
    result: dict = {"address": address, "model": model, "joints": len(session.joint_names)}
    failures = []
    if result["joints"] != EXPECTED_JOINTS[model]:
        failures.append(f"{result['joints']} joints, expected {EXPECTED_JOINTS[model]}")
    info = robot.get_robot_info()
    result["robot_info"] = {"version": str(getattr(info, "version", "")), "sdk_joints": len(info.joint_infos)}
    session.bring_up()
    joint = session.joint_names.index(MOVE_JOINT)
    start = session.position()
    target = float(start[joint] + MOVE_RAD)
    t0 = time.monotonic()
    session.move_joints({MOVE_JOINT: target}, 2.0)
    result["move_s"] = round(time.monotonic() - t0, 3)
    time.sleep(0.5)
    result["settled_error_rad"] = abs(float(session.position()[joint]) - target)
    if not result["settled_error_rad"] <= SETTLED_RAD:
        failures.append(f"{MOVE_JOINT} settled {result['settled_error_rad']:.3e} rad from the target")
    result["stream"] = stream_timing(robot, STREAM_S)
    if not result["stream"]["max_gap_ms"] <= MAX_STAMP_GAP_MS:
        failures.append(f"state stamp gap {result['stream']['max_gap_ms']:.1f} ms")
    robot.disable_control_manager()
    robot.power_off(".*")
    result["failures"] = failures
    result["passed"] = not failures
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("--address", required=True)
    parser.add_argument("--model", required=True, choices=sorted(EXPECTED_JOINTS))
    parser.add_argument("--json", type=Path)
    args = parser.parse_args(argv)
    try:
        check_address(args.address)
    except ValueError as error:
        parser.error(str(error))
    try:
        import rby1_sdk  # noqa: F401
    except ImportError:
        print("sdk_smoke: rby1-sdk is not installed", file=sys.stderr)
        return 3
    import sdk_session

    try:
        result = smoke(args.address, args.model)
    except sdk_session.ScenarioError as error:
        print(f"sdk_smoke: {error}", file=sys.stderr)
        return 5
    text = json.dumps(result, indent=1, sort_keys=True)
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(text + "\n")
    print(text)
    return 0 if result["passed"] else 4


if __name__ == "__main__":
    sys.exit(main())
