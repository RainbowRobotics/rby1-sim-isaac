# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Reset check of one MuJoCo session (P3.10 for MuJoCo, P4.10): SDK motion, reset, motion again; FAULT and reset.

    python tools/acceptance/mujoco_reset.py --session NAME --address 127.0.0.1:50685 --model m_v1.3 \
        [--fault] [--json OUT] [--rby1-sim "rby1-sim"] [--docker docker]

The port of the release's ``test_mujoco_sdk.py::test_sdk_position_resets_resumes_and_moves_again``, against a
session that ``rby1-sim run --engine mujoco --session NAME --sdk-port PORT`` started:

1. bring-up and a joint position move of both arms away from the start pose (rby1-sdk);
2. ``rby1-sim reset --no-power-on``: the body is back at the start pose, and the plant left Core with its control
   manager Idle and every device powered off (no fault: it disabled the manager before the power-off);
3. bring-up and the same move again.

With ``--fault`` (the session must run with the hidden, test-only ``--debug-fault-trigger``):

4. the debug FAULT marker in the session container (``docker exec ... touch``): the plant faults ``right_arm_6``
   through its own bound check, holds the world (the body does not move at all) and the session stays up;
5. ``rby1-sim reset`` (with its power-on): the FAULT ends, the body is back at the start pose, Core has no fault;
6. bring-up and the move again.

It moves the simulated robot, so it accepts only loopback addresses on the session ports (50681-50690, DEC-18),
never Core's own 50051.

Exit codes (DEC-08): 0 pass, 2 usage (including a refused address), 3 rby1-sdk missing, 4 a check failed,
5 Core refused a step.
"""
from __future__ import annotations

import argparse
import json
import shlex
import subprocess
import sys
import time
from math import radians
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[0] / "golden" / "scenarios"))

SESSION_PORTS = range(50681, 50691)  # rby1_sim.cli.isolation.SESSION_SDK_PORTS (DEC-18)
SDK_MODEL_KEY = {"a_v1.2": "a", "m_v1.2": "m", "m_v1.3": "m_v1.3"}
# Off the start pose on both arms, away from the limits just above 0 of arm_1 and arm_3 (catalog.READY_POSTURE).
POSTURE = {"right_arm_1": radians(-10.0), "right_arm_3": radians(-60.0),
           "left_arm_1": radians(10.0), "left_arm_3": radians(-60.0)}
MOVE_S = 2.0
SETTLED_RAD = 5e-3
START_POSE_RAD = 0.01  # sdk_session.RESET_POSE_TOLERANCE: the world was reset
FAULT_SETTLE_S = 0.5
FAULT_HOLD_S = 2.0
RESET_TIMEOUT_S = 120.0
# rby1_sim.common.reset_marker.DEBUG_FAULT_MARKER, inside the session container (TEST ONLY).
DEBUG_FAULT_MARKER = "/tmp/rby1-sim/debug-fault"


def check_address(address: str) -> None:
    host, _, port = address.rpartition(":")
    if host != "127.0.0.1" or not port.isdigit() or int(port) not in SESSION_PORTS:
        raise ValueError(f"refusing {address!r}: only 127.0.0.1 on the session ports (50681-50690)")


class ResetCheck:
    """The steps above on one session; each appends to ``failures`` instead of stopping at the first."""

    def __init__(self, session, name: str, rby1_sim: list[str], docker: list[str]):
        self.session = session
        self.name = name
        self.rby1_sim = rby1_sim
        self.docker = docker
        self.failures: list[str] = []
        self.result: dict = {"session": name, "steps": []}
        self.body = np.array(["wheel" not in joint for joint in session.joint_names])
        self.start = session.position()[self.body]

    def step(self, name: str, **detail) -> None:
        self.result["steps"].append({"step": name, **detail})

    def fail(self, message: str) -> None:
        self.failures.append(message)

    def from_start(self) -> float:
        return float(np.max(np.abs(self.session.position()[self.body] - self.start)))

    def move(self, label: str) -> None:
        session = self.session
        session.bring_up()
        session.move_joints(POSTURE, MOVE_S)
        time.sleep(0.5)
        position = session.position()
        errors = {joint: abs(float(position[session.joint_names.index(joint)]) - target)
                  for joint, target in POSTURE.items()}
        worst = max(errors, key=errors.get)
        self.step(label, worst_joint=worst, settled_error_rad=errors[worst], from_start_rad=self.from_start())
        if errors[worst] > SETTLED_RAD:
            self.fail(f"{label}: {worst} settled {errors[worst]:.3e} rad from its target")

    def reset(self, label: str, *, power_on: bool) -> None:
        argv = [*self.rby1_sim, "reset", "--session", self.name, "--timeout", f"{RESET_TIMEOUT_S:g}"]
        if not power_on:
            argv.append("--no-power-on")
        process = subprocess.run(argv, capture_output=True, text=True, timeout=RESET_TIMEOUT_S + 30)
        lines = [line for line in process.stderr.splitlines() if line.strip()]
        self.step(label, exit_code=process.returncode, from_start_rad=self.from_start(), output=lines[-6:])
        if process.returncode != 0:
            self.fail(f"{label}: rby1-sim reset exited with {process.returncode}: {lines[-1:] or process.stdout}")
            return
        if self.from_start() > START_POSE_RAD:
            self.fail(f"{label}: the body is {self.from_start():.3e} rad from the start pose after the reset")
        sdk = self.session._sdk
        manager = self.session.robot.get_control_manager_state().state
        powered = bool(self.session.robot.is_power_on(".*"))
        self.step(f"{label} core", control_manager=str(manager), power_on=powered)
        if manager != sdk.ControlManagerState.State.Idle:
            self.fail(f"{label}: Core's control manager is {manager} after the reset, not Idle")
        if powered != power_on:
            self.fail(f"{label}: Core power is {'on' if powered else 'off'} after the reset")

    def fault(self) -> None:
        container = f"rby1-sim-{self.name}"
        process = subprocess.run([*self.docker, "exec", container, "touch", DEBUG_FAULT_MARKER],
                                 capture_output=True, text=True, timeout=30)
        if process.returncode != 0:
            self.fail(f"debug FAULT marker: docker exec exited with {process.returncode}: {process.stderr.strip()}")
            return
        time.sleep(FAULT_SETTLE_S)
        held = self.session.position()[self.body]
        time.sleep(FAULT_HOLD_S)
        moved = float(np.max(np.abs(self.session.position()[self.body] - held)))
        logs = subprocess.run([*self.docker, "logs", "--tail", "200", container], capture_output=True, text=True,
                              timeout=30)
        faulted = "FAULT" in logs.stdout + logs.stderr and "TEST ONLY: debug FAULT trigger" in logs.stdout + logs.stderr
        self.step("debug fault", moved_during_hold_rad=moved, plant_reported_fault=faulted,
                  from_start_rad=self.from_start())
        if not faulted:
            self.fail("debug fault: the plant log has no FAULT from the debug trigger")
        if moved != 0.0:
            self.fail(f"debug fault: the body moved {moved:.3e} rad while the plant held the FAULT")


def run_check(args: argparse.Namespace) -> dict:
    import sdk_session  # tools/golden/scenarios: the P0 adapter onto rby1-sdk

    session = sdk_session.SdkSession(args.address, SDK_MODEL_KEY[args.model])
    check = ResetCheck(session, args.session, shlex.split(args.rby1_sim), shlex.split(args.docker))
    check.move("move")
    check.reset("reset", power_on=False)
    check.move("move after reset")
    if args.fault:
        check.fault()
        check.reset("reset after fault", power_on=True)
        check.move("move after fault reset")
    session.robot.disable_control_manager()
    session.robot.power_off(".*")
    result = {"address": args.address, "model": args.model, **check.result, "failures": check.failures,
              "passed": not check.failures}
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("--session", required=True)
    parser.add_argument("--address", required=True)
    parser.add_argument("--model", required=True, choices=sorted(SDK_MODEL_KEY))
    parser.add_argument("--fault", action="store_true",
                        help="also fault the plant through its test-only trigger and reset out of the FAULT")
    parser.add_argument("--rby1-sim", default="rby1-sim", help="the rby1-sim command (default: %(default)s)")
    parser.add_argument("--docker", default="docker", help="the docker command (default: %(default)s)")
    parser.add_argument("--json", type=Path)
    args = parser.parse_args(argv)
    try:
        check_address(args.address)
    except ValueError as error:
        parser.error(str(error))
    try:
        import rby1_sdk  # noqa: F401
    except ImportError:
        print("mujoco_reset: rby1-sdk is not installed", file=sys.stderr)
        return 3
    import sdk_session

    try:
        result = run_check(args)
    except sdk_session.ScenarioError as error:
        print(f"mujoco_reset: {error}", file=sys.stderr)
        return 5
    text = json.dumps(result, indent=1, sort_keys=True, default=str)
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(text + "\n")
    print(text)
    return 0 if result["passed"] else 4


if __name__ == "__main__":
    sys.exit(main())
