#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``rby1-sim run`` for a SIL plant (P4.07): the user's session, with the engine image's Core standing in for the
Core release.toml pins.

``rby1-sim run`` honours ``--control-override`` only when release.toml pins a Core that reads control JSON
(availability ``Needs.CORE``, docs/profile-schema.md); the pinned Core is still 0.12.0. The SIL plants run local
engine builds on a newer Core and need overrides. Two changes, nothing else (isolation, port locks, ready.json,
logs and cleanup stay ``rby1-sim run``'s own):

- When release.toml's Core predates control JSON, the shim checks that the image installs Core's control JSON for
  the robot (only a Core that reads it does) and plans the session with release.toml's Core version replaced by
  the first version after the last one without control JSON. ``--control-override`` then reaches the MuJoCo plant
  and Core. Once release.toml pins such a Core, this changes nothing.
- ``--core-override JSON`` (repeatable) hands a merge patch to Core only (Decorator pattern on
  ``isolation.plan_launch``: the session is planned as before, only Core's command line grows). The Isaac Sim
  plant of this release refuses ``--control-override`` whatever the Core (its entry point honours only P1 keys),
  so the Core-side keys (``observation``) reach an Isaac session this way. Plant-side keys (joint physics) cannot.

    session_shim.py [--core-override JSON]... -- run --engine mujoco --model m_v1.3 --image IMAGE ...
"""
from __future__ import annotations

import dataclasses
import json
import os
import subprocess
import sys

from rby1_sim.cli import isolation, session
from rby1_sim.cli import main as cli
from rby1_sim.common.errors import ExitCode
from rby1_sim.models import registry

CORE_CONTROL_DIR = "/opt/rby1/core/app/sim/control"  # DEC-10: Core's <exe_dir>/sim/control in the engine images
_LOG = "[sil session]"


def _option(argv: list[str], name: str) -> str | None:
    for index, argument in enumerate(argv):
        if argument == name and index + 1 < len(argv):
            return argv[index + 1]
        if argument.startswith(f"{name}="):
            return argument.split("=", 1)[1]
    return None


def image_installs_control_json(image: str, model: registry.ModelId) -> bool:
    path = f"{CORE_CONTROL_DIR}/{model.robot}_{model.version}.json"
    result = subprocess.run(["docker", "run", "--rm", "--network", "none", "--entrypoint", "test", image, "-f", path],
                            capture_output=True, check=False)
    return result.returncode == 0


def stand_in_version() -> str:
    major, minor, patch = session.LAST_CORE_WITHOUT_CONTROL_JSON
    return f"{major}.{minor}.{patch + 1}"


@dataclasses.dataclass(frozen=True)
class CoreOverrideLaunch(isolation.SessionLaunch):
    """A session whose Core gets extra ``--control-override`` patches; the plant is started as before."""

    core_overrides: tuple[str, ...] = ()

    def core_exec_args(self) -> list[str]:
        args = super().core_exec_args()
        for patch in self.core_overrides:
            args += ["--control-override", patch]
        return args


def with_core_overrides(plan_launch, core_overrides: tuple[str, ...]):
    def plan_launch_with_core_overrides(*args, **kwargs) -> CoreOverrideLaunch:
        launch = plan_launch(*args, **kwargs)
        fields = {item.name: getattr(launch, item.name) for item in dataclasses.fields(launch)}
        return CoreOverrideLaunch(**fields, core_overrides=core_overrides)

    return plan_launch_with_core_overrides


def _split(argv: list[str]) -> tuple[list[str], list[str]]:
    """The shim's own ``--core-override`` values and the rby1-sim arguments after ``--``."""
    if "--" not in argv:
        return [], argv
    at = argv.index("--")
    own, rest = argv[:at], argv[at + 1:]
    if len(own) % 2 or any(flag != "--core-override" for flag in own[::2]):
        raise SystemExit(f"{_LOG} usage: session_shim.py [--core-override JSON]... -- run ...")
    for patch in own[1::2]:
        json.loads(patch)  # a typo fails here, not inside the container
    return own[1::2], rest


def main(argv: list[str] | None = None) -> int:
    core_overrides, argv = _split(list(sys.argv[1:] if argv is None else argv))
    if core_overrides:
        isolation.plan_launch = with_core_overrides(isolation.plan_launch, tuple(core_overrides))
    release = cli.checkout_release()
    image, model = _option(argv, "--image"), _option(argv, "--model")
    if not session.core_has_control_json(release.core.version):
        if image is None or model is None:
            print(f"{_LOG} ERROR: give --image and --model", file=sys.stderr)
            return ExitCode.USAGE
        if not image_installs_control_json(image, registry.parse_model(model)):
            print(f"{_LOG} ERROR: {image} installs no Core control JSON for {model}: its Core cannot honour "
                  "control overrides (needs a P2 or later Core)", file=sys.stderr)
            return ExitCode.MISMATCH
        release = dataclasses.replace(release, core=dataclasses.replace(release.core, version=stand_in_version()))
    context = cli.Context(environ=os.environ, platform=sys.platform, stdout=sys.stdout, stderr=sys.stderr,
                          load_release=lambda: release)
    return cli.main(argv, context)


if __name__ == "__main__":
    sys.exit(main())
