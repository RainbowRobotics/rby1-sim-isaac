# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Runs configured only through the environment (and the wrappers' flags) resolve exactly as at 4bb8828 (P1.06).

``profile_capture.py`` runs both entry points up to their simulation loop with Isaac Sim, sockets,
``rby1_sdk`` and the gripper server replaced by recorders, and reports everything the run would be
built with: the SimulationApp config, the World arguments, the Simulation settings, the UDP and
gripper ports and the start line. The 4bb8828 tree comes from git, so the test is skipped in a
checkout without that commit (a shallow clone).

The cases cover the values both versions accept with the same meaning. Values whose meaning changed
on purpose (DEC-64: ``RBY1_TIMING_LOG=false`` was on, invalid values fell back) are tested in
``test_profile.py`` instead. P3.03 removed standalone mode (DEC-22) and the servo variables, so every
case runs with ``--udp`` in both trees, the servo variables are tested in ``test_removed_servo_env.py``,
and the start line differs only by the plant protocol it names. The plant also gives Kit an argument of its own that
keeps NVIDIA usage data off (DEC-88), which 4bb8828 did not have.
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import tarfile
from io import BytesIO
from pathlib import Path

import pytest

from rby1_sim.common.usage_data import keep_off_without_opt_in

REPO = Path(__file__).resolve().parents[1]
BASELINE = "4bb8828"
CAPTURE = Path(__file__).resolve().parent / "profile_capture.py"

M13 = {"ROBOT_MODEL_NAME": "M", "ROBOT_MODEL_VERSION": "1.3"}
A12 = {"ROBOT_MODEL_NAME": "A", "ROBOT_MODEL_VERSION": "1.2"}
USAGE_DATA_OFF = keep_off_without_opt_in({})
# The start line of the torque plant names its protocol; 4bb8828 had only the legacy link.
TORQUE_START_SUFFIX = ", plant protocol v1 torque)"
# docker/run_sdk.sh -> docker/run.sh (HEADLESS=1, a gripper, SIM_GRIPPER default) as they build the command line.
SDK_ARGS = ("--headless", "--udp", "--state-ip", "127.0.0.1", "--state-port", "5005", "--cmd-port", "5006")
SDK_GRIPPER_ARGS = ("--sim-gripper", "--gripper", "--headless", "--udp", "--state-ip", "127.0.0.1",
                    "--state-port", "5005", "--cmd-port", "5006", "--gripper-name", "rb_gripper")

CASES: dict[str, tuple[tuple[str, ...], dict[str, str]]] = {
    "nothing": ((), {}),
    "image m_1.3": ((), M13),
    "image a_1.2": ((), A12),
    "image m (old image env)": ((), {"ROBOT_MODEL_NAME": "M"}),
    "realtime 0": ((), {"RBY1_REALTIME": "0"}),
    "realtime 1": ((), {"RBY1_REALTIME": "1"}),
    "realtime true": ((), {"RBY1_REALTIME": "true"}),
    "realtime false udp": (("--udp",), {"RBY1_REALTIME": "false"}),
    "realtime 0 udp": (("--udp",), {"RBY1_REALTIME": "0"}),
    "timing log 1": ((), {"RBY1_TIMING_LOG": "1"}),
    "timing log true": ((), {"RBY1_TIMING_LOG": "true"}),
    "timing log 0": ((), {"RBY1_TIMING_LOG": "0"}),
    "inline recv 0": (("--udp",), {"RBY1_UDP_INLINE_RECV": "0"}),
    "inline recv 1": (("--udp",), {"RBY1_UDP_INLINE_RECV": "1"}),
    "physics cpu": ((), {"RBY1_PHYSICS_DEVICE": "cpu"}),
    "physics gpu": ((), {"RBY1_PHYSICS_DEVICE": "gpu"}),
    "reset settle 0": ((), {"RBY1_GRPC_RESET_SETTLE_SECONDS": "0"}),
    "reset settle 2.25": ((), {"RBY1_GRPC_RESET_SETTLE_SECONDS": "2.25"}),
    "gripper env": (("--gripper", "--sim-gripper"),
                    {"RBY1_SIM_GRIPPER_HOST": "10.1.2.3", "RBY1_SIM_GRIPPER_CMD_PORT": "6007",
                     "RBY1_SIM_GRIPPER_STATE_PORT": "6008"}),
    "everything": (("--udp",), {**M13, "RBY1_REALTIME": "0", "RBY1_TIMING_LOG": "1",
                                "RBY1_UDP_INLINE_RECV": "0", "RBY1_PHYSICS_DEVICE": "cpu",
                                "RBY1_GRPC_RESET_SETTLE_SECONDS": "1", "RBY1_SIM_GRIPPER_CMD_PORT": "6007"}),
    "run_sdk.sh": (SDK_ARGS, M13),
    "run_sdk.sh + gripper": (SDK_GRIPPER_ARGS, A12),
    "run.sh SIM_GRIPPER=0": (("--no-sim-gripper", "--gripper", "--gripper-name", "rb_gripper"), {}),
    "flags": (("--model", "a", "--physics-device", "cpu", "--render-hz", "12.5", "--gripper",
               "--sim-gripper", "--no-sim-gripper", "--gripper-cmd-port", "6100", "--gripper-state-ip",
               "10.0.0.5"), {}),
    "no gripper with sim-gripper": (("--sim-gripper",), {}),
    "no gripper with sim-gripper and no-sim-gripper": (("--sim-gripper", "--no-sim-gripper"), {}),
    "no gripper with no-sim-gripper": (("--no-sim-gripper",), {}),
}


@pytest.fixture(scope="module")
def baseline_src(tmp_path_factory: pytest.TempPathFactory) -> Path:
    archive = subprocess.run(["git", "-C", str(REPO), "archive", "--format=tar", BASELINE, "src"],
                             capture_output=True, check=False)
    if archive.returncode != 0:
        pytest.skip(f"{BASELINE} is not in this checkout's history")
    root = tmp_path_factory.mktemp("baseline")
    with tarfile.open(fileobj=BytesIO(archive.stdout)) as tar:
        tar.extractall(root, filter="data")
    return root / "src"


def capture(src: Path, argv: tuple[str, ...], env: dict[str, str]) -> tuple[dict, list[str]]:
    base = {key: value for key, value in os.environ.items()
            if not key.startswith(("RBY1_", "ROBOT_MODEL_", "PYTHONPATH"))}
    result = subprocess.run([sys.executable, str(CAPTURE), str(src), *argv], capture_output=True, text=True,
                            env={**base, **env}, check=False, timeout=120)
    assert result.returncode == 0, result.stdout + result.stderr
    lines = result.stdout.splitlines()
    captured = json.loads(lines[-1].removeprefix("CAPTURE "))
    # The task gets the torque link and the control JSON instead of the legacy bridge (P3.03), and the gripper
    # folder the app located (P3.12b) instead of looking it up itself.
    for key in ("udp_bridge", "core_link", "control", "gripper_asset"):
        captured.get("task", {}).pop(key, None)
    notices = [line.replace(TORQUE_START_SUFFIX, ")") for line in lines
               if line.startswith(("[Simulation] Starting", "[Simulation] --sim-gripper"))]
    return captured, notices


@pytest.mark.parametrize("case", CASES)
def test_resolves_as_4bb8828(case: str, baseline_src: Path) -> None:
    argv, env = CASES[case]
    argv = argv if "--udp" in argv else ("--udp", *argv)  # standalone mode is gone (DEC-22)
    captured, notices = capture(REPO / "src", argv, env)
    assert captured["simulation_app"].pop("extra_args") == list(USAGE_DATA_OFF)
    assert (captured, notices) == capture(baseline_src, argv, env)
