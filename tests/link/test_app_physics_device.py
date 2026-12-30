# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""engine.physics_device says what it does (DEC-23): the default still loads and runs as before, its FutureWarning
announces the coming default, and the plant names the device its physics scene really uses.

The app parts run in a subprocess because importing the app needs ``tests/isaac_stubs.py``.
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

from rby1_sim.common import physics_dynamics
from rby1_sim.config import schema

REPO = Path(__file__).resolve().parents[2]

_SCRIPT = textwrap.dedent(
    """
    import json, sys

    sys.path[:0] = [sys.argv[1], sys.argv[2]]
    import isaac_stubs
    isaac_stubs.install()
    import isaacsim
    from rby1_sim.isaac import app

    seen = {}

    class FakeSimulation:
        wait_for_background_compile = staticmethod(lambda gate: None)

        def __init__(self, *args, physics_device, **kwargs):
            seen["physics_device"] = physics_device

        def initial_reset(self):
            pass

        def simulation_loop(self):
            pass

    isaacsim.SimulationApp = lambda config, *args, **kwargs: None
    app.Simulation = FakeSimulation
    app.load_torque_plant_control = lambda *args, **kwargs: None
    app.describe_torque_plant_control = lambda *args, **kwargs: "control JSON (none)"
    app._run(["--udp", "--headless", *sys.argv[3:]])

    class Context:
        def __init__(self, dynamics, broadphase):
            self.dynamics, self.broadphase = dynamics, broadphase

        def is_gpu_dynamics_enabled(self):
            return self.dynamics

        def get_broadphase_type(self):
            return self.broadphase

    class World:
        def __init__(self, *flags):
            self.flags = flags

        def get_physics_context(self):
            return Context(*self.flags)

    seen["devices"] = [app.scene_dynamics_device(world)
                       for world in (World(False, "MBP"), World(True, "GPU"), World(True, "MBP"), object())]
    print(json.dumps(seen))
    """
)


def _run_app(*argv: str) -> tuple[dict, str]:
    env = {key: value for key, value in os.environ.items() if not key.startswith(("RBY1_", "ROBOT_MODEL_", "PYTHONW"))}
    result = subprocess.run([sys.executable, "-c", _SCRIPT, str(REPO / "src"), str(REPO / "tests"), *argv],
                            capture_output=True, text=True, env=env, check=False, timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr
    return json.loads(result.stdout.splitlines()[-1]), result.stderr


@pytest.mark.parametrize("argv", [(), ("--physics-device", "gpu")])
def test_gpu_runs_as_before_and_announces_the_default_change(argv: tuple[str, ...]) -> None:
    seen, stderr = _run_app(*argv)
    assert seen["physics_device"] == "gpu"
    assert stderr.count("FutureWarning: engine.physics_device") == 1
    assert "runs the dynamics on the CPU" in stderr
    assert 'default changes to "cpu" in rby1-sim 2.0.0' in stderr


def test_cpu_warns_about_nothing() -> None:
    seen, stderr = _run_app("--physics-device", "cpu")
    assert seen["physics_device"] == "cpu" and "FutureWarning" not in stderr


def test_the_dynamics_device_comes_from_the_scene() -> None:
    seen, _ = _run_app("--physics-device", "cpu")
    # GPU dynamics needs the GPU solver and broadphase; a world that cannot be asked is unknown, not an error.
    assert seen["devices"] == ["cpu", "gpu", "cpu", None]


def test_the_default_does_not_change_before_the_announced_release() -> None:
    assert schema.KEY_BY_NAME["engine.physics_device"].default == "gpu"


@pytest.mark.parametrize("device", ["cpu", "gpu"])
def test_the_cli_reads_the_plants_line(device: str) -> None:
    assert physics_dynamics.dynamics_of_line(physics_dynamics.dynamics_line(device, "gpu") + "\n") == device


def test_other_lines_name_no_device() -> None:
    assert physics_dynamics.dynamics_of_line(physics_dynamics.dynamics_line(None, "gpu")) is None
    assert physics_dynamics.dynamics_of_line("[Simulation] Starting...") is None


def test_docs_name_the_release_of_the_default_change() -> None:
    for document in ("CHANGELOG.md", "docs/deprecations.md", "docs/profile-schema.md", "README.md"):
        text = (REPO / document).read_text(encoding="utf-8")
        assert any("physics" in part.lower() and physics_dynamics.DEFAULT_CHANGES_IN in " ".join(part.split())
                   for part in text.replace("\n- ", "\n\n- ").replace("\n|", "\n\n|").split("\n\n")), document
