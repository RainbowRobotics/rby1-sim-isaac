#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Smoke run of a built MuJoCo engine image, inside the image and without network (P4.05 CI acceptance).

``tools/ci/image_build.py mujoco`` loads the image and runs this file with the image's own Python, as the
container user, with ``--network none``:

1. the plant's ``mujoco`` is the pinned version and runs its wheel's library, not Core's copy (DEC-11);
2. ``python -m rby1_sim.mujoco --help`` starts (the entry point and its imports);
3. with a real Core (not the CI stub, which has no robot model): the plant loads the image's robot with Core's
   control JSON and the RB gripper, then links to a mock Core (``tests/link/mock_core_v1.py``, plant protocol v1)
   over loopback and runs ``--steps`` lockstep steps; the run must end ``ok`` with every Core joint reported.

    python mujoco_image_smoke.py --mock-core-dir DIR [--stub-core] [--steps 50]

Exit codes (DEC-08): 0 ok, 4 a check failed; a plant failure is reported with its own output.
"""
from __future__ import annotations

import argparse
import json
import os
import socket
import subprocess
import sys
import tempfile
from pathlib import Path

from rby1_sim.common.errors import ExitCode, MismatchError, exit_on_sim_error
from rby1_sim.models import control, registry
from rby1_sim.mujoco.version import MUJOCO_VERSION, check_plant_mujoco_library, plant_mujoco_version

_LOG = "[image smoke]"
PLANT = [sys.executable, "-B", "-m", "rby1_sim.mujoco"]


def check_library() -> None:
    version = plant_mujoco_version()
    if version != MUJOCO_VERSION:
        raise MismatchError(f"the image's mujoco is {version}, the pin is {MUJOCO_VERSION} (DEC-11)")
    print(f"{_LOG} mujoco {version} from {check_plant_mujoco_library()}", flush=True)


def check_entry_point() -> None:
    result = subprocess.run([*PLANT, "--help"], capture_output=True, text=True, timeout=120, check=False)
    if result.returncode != 0:
        raise MismatchError(f"python -m rby1_sim.mujoco --help exited {result.returncode}: {result.stderr.strip()}")
    print(f"{_LOG} python -m rby1_sim.mujoco --help: ok", flush=True)


def _free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def run_with_mock_core(mock_core_dir: Path, steps: int) -> None:
    sys.path.insert(0, str(mock_core_dir))
    from mock_core_v1 import MockCoreV1, core_identity

    model = registry.select_model(None, os.environ)
    joints = registry.model_config(model).cpp_joint_names
    major, minor = (int(part) for part in model.version.split("."))
    cmd_port = _free_udp_port()
    with tempfile.TemporaryDirectory(prefix="rby1-smoke-") as work:
        output = Path(work) / "result.json"
        identity = core_identity(model.robot.upper(), (major, minor), joints)
        with MockCoreV1(("127.0.0.1", cmd_port), identity=identity, ff_rule=lambda epoch, k, joint: 0.0) as core:
            result = subprocess.run(
                [*PLANT, "--model", f"{model.robot}_{model.version}", "--core-dir", str(control.IMAGE_EXE_DIR),
                 "--state-port", str(core.address[1]), "--cmd-port", str(cmd_port), "--no-realtime",
                 "--steps", str(steps), "--gripper", "--no-gripper-bridge", "--output", str(output)],
                capture_output=True, text=True, timeout=300, check=False)
        if result.returncode != 0 or not output.is_file():
            print(result.stdout, result.stderr, sep="\n", file=sys.stderr)
            raise MismatchError(f"the plant exited {result.returncode} against the mock Core")
        report = json.loads(output.read_text(encoding="utf-8"))
    if (report["status"], report["steps"], len(report["joint_positions"])) != ("ok", steps, len(joints)):
        raise MismatchError(f"the plant's run against the mock Core reported {report['status']}, "
                            f"{report['steps']} steps and {len(report['joint_positions'])} joints; expected ok, "
                            f"{steps} and {len(joints)}")
    print(f"{_LOG} {model.display_name}: {steps} lockstep steps with the mock Core, {len(joints)} Core joints, "
          f"RB gripper loaded", flush=True)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--mock-core-dir", type=Path, required=True, help="directory with mock_core_v1.py")
    parser.add_argument("--stub-core", action="store_true",
                        help="the image holds the CI stub Core (no robot model): skip the run with the mock Core")
    parser.add_argument("--steps", type=int, default=50, help="lockstep steps with the mock Core (default 50)")
    args = parser.parse_args(argv)
    with exit_on_sim_error(_LOG):
        check_library()
        check_entry_point()
        if args.stub_core:
            print(f"{_LOG} stub Core: no robot model in the image, the run with the mock Core is skipped", flush=True)
        else:
            run_with_mock_core(args.mock_core_dir, args.steps)
    return ExitCode.OK


if __name__ == "__main__":
    sys.exit(main())
