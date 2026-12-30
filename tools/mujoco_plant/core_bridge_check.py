# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Run the MuJoCo torque plant against a real rby1 Core in isaac torque mode, in one container (P4.03, [sim]).

Runs inside the developer check image (core_bridge.Dockerfile) started by core_bridge.sh; Core and the plant talk
over the container's own loopback (Core's default ports), so nothing on the host is touched. The check:

1. starts ``python -m rby1_sim.mujoco --steps N`` (N = seconds / 2 ms, real-time pacing on) and
   ``app_main isaac --headless --plant-protocol torque``;
2. while the plant runs, drives Core with rby1-sdk: power on, servo on, enable the control manager, move one joint
   (default ``right_arm_3``) by ``--delta`` rad with a joint position command, then back;
3. lets the plant stop after its N steps, stops Core, and writes ``summary.json`` with the plant's run report, the
   two motions (target, reached position, finish code) and both exit codes.

The pass conditions (``summary.json`` "pass"): plant exit 0 after N steps, no plant fault, no relink, both motions
finished Ok and reached their target within ``--tolerance`` rad, and the plant kept up with real time: real-time
factor >= ``--min-rtf`` and, when paced, no pacer restart. Pacing caps the factor at 1.0, so the gate asks that the
plant kept up, not that it reached 1.0; the lowest per-second factor is reported (``realtime_factor_min``).
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

CORE_APP = Path("/opt/rby1/core/app/app_main")
CORE_ADDRESS = "127.0.0.1:50051"  # inside the container's network namespace only


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=60.0, help="simulated seconds the plant runs")
    parser.add_argument("--joint", default="right_arm_3")
    parser.add_argument("--delta", type=float, default=-0.3, help="joint motion [rad]")
    parser.add_argument("--move-seconds", type=float, default=2.0, help="minimum time of each motion")
    parser.add_argument("--tolerance", type=float, default=0.01, help="reached-position tolerance [rad]")
    parser.add_argument("--min-rtf", type=float, default=0.999,
                        help="lowest accepted real-time factor (pacing caps it at 1.0; a stall lowers it)")
    parser.add_argument("--plant-args", default="", help="extra arguments of python -m rby1_sim.mujoco")
    return parser.parse_args(argv)


def connect(sdk, model: str, deadline: float):
    robot = sdk.create_robot(CORE_ADDRESS, model)
    while not robot.connect():
        if time.monotonic() > deadline:
            raise RuntimeError(f"no gRPC connection to Core at {CORE_ADDRESS}")
        time.sleep(0.2)
    return robot


def bring_up(sdk, robot) -> None:
    for name, ok in (("power_on", robot.power_on(".*")), ("servo_on", robot.servo_on(".*"))):
        if not ok:
            raise RuntimeError(f"{name} was refused")
    states = sdk.ControlManagerState.State
    if robot.get_control_manager_state().state in (states.MajorFault, states.MinorFault):
        robot.reset_fault_control_manager()
    if not robot.enable_control_manager():
        raise RuntimeError("enable_control_manager was refused")


def move_joint(sdk, robot, joint: str, target_value: float, minimum_time: float) -> dict:
    """One body joint position command: ``joint`` to ``target_value``, every other body joint where it is."""
    names = list(robot.model().robot_joint_names)
    body = [index for index, name in enumerate(names) if name.startswith(("torso_", "right_arm_", "left_arm_"))]
    before = np.asarray(robot.get_state().position, dtype=float)
    target = before[body].copy()
    target[body.index(names.index(joint))] = target_value
    command = sdk.RobotCommandBuilder().set_command(sdk.ComponentBasedCommandBuilder().set_body_command(
        sdk.BodyCommandBuilder().set_command(
            sdk.JointPositionCommandBuilder().set_position(target).set_minimum_time(minimum_time))))
    handler = robot.send_command(command)
    finished = handler.wait_for(int((minimum_time + 10.0) * 1000))
    feedback = handler.get()
    time.sleep(0.5)  # settle before reading the reached position
    after = np.asarray(robot.get_state().position, dtype=float)
    index = names.index(joint)
    return {"joint": joint, "before": float(before[index]), "target": float(target_value),
            "reached": float(after[index]), "error": float(after[index] - target_value),
            "finished": bool(finished), "finish_code": str(feedback.finish_code),
            "ok": bool(finished) and feedback.finish_code == sdk.RobotCommandFeedback.FinishCode.Ok}


def stop(process: subprocess.Popen, timeout: float = 15.0) -> int:
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
    return process.returncode


def main(argv=None) -> int:
    args = parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    import rby1_sdk as sdk

    from rby1_sim.models import registry

    model = registry.select_model(None, os.environ)
    steps = round(args.seconds / 0.002)
    plant_report = args.out / "plant.json"
    plant_log = (args.out / "plant.log").open("w")
    core_log = (args.out / "core.log").open("w")
    plant = subprocess.Popen([sys.executable, "-m", "rby1_sim.mujoco", "--steps", str(steps), "--output",
                              str(plant_report), *args.plant_args.split()],
                             stdout=plant_log, stderr=subprocess.STDOUT)
    core = subprocess.Popen([str(CORE_APP), "isaac", "--headless", "--plant-protocol", "torque"],
                            cwd=CORE_APP.parent, stdout=core_log, stderr=subprocess.STDOUT)
    summary: dict = {"model": str(model), "steps": steps, "motions": [], "error": None}
    try:
        robot = connect(sdk, registry.model_config(model).base_model, time.monotonic() + 60.0)
        bring_up(sdk, robot)
        names = list(robot.model().robot_joint_names)
        start = float(np.asarray(robot.get_state().position)[names.index(args.joint)])
        summary["motions"].append(move_joint(sdk, robot, args.joint, start + args.delta, args.move_seconds))
        summary["motions"].append(move_joint(sdk, robot, args.joint, start, args.move_seconds))
        robot.disconnect()
    except Exception as error:  # noqa: BLE001 - reported in the summary; the processes are stopped below
        summary["error"] = f"{type(error).__name__}: {error}"
    try:
        summary["plant_exit"] = plant.wait(timeout=args.seconds * 3 + 60.0)
    except subprocess.TimeoutExpired:
        summary["plant_exit"] = stop(plant)
    summary["core_exit"] = stop(core)
    plant_log.close()
    core_log.close()
    report = json.loads(plant_report.read_text()) if plant_report.exists() else None
    summary["plant_report"] = report
    rtf = None if report is None else report["realtime_factor"]
    summary["realtime_factor"] = rtf
    summary["realtime_factor_min"] = None if report is None else report.get("realtime_factor_min")
    kept_up = rtf is not None and rtf >= args.min_rtf and not (report["realtime"] and report["pacer_restarts"])
    summary["pass"] = bool(
        summary["error"] is None and summary["plant_exit"] == 0 and report is not None
        and report["steps"] == steps and report["status"] == "ok" and report["relinks"] == 0
        and kept_up and len(summary["motions"]) == 2
        and all(motion["ok"] and abs(motion["error"]) <= args.tolerance for motion in summary["motions"]))
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps({key: summary[key] for key in ("pass", "plant_exit", "core_exit", "error", "realtime_factor",
                                                     "realtime_factor_min")}))
    return 0 if summary["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
