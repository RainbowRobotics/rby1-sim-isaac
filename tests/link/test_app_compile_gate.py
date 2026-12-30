# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The plant waits for Isaac Sim's background GPU compile after the world is set up and before it links.

The gate (rby1_sim.isaac.compile_settle) must take its JIT cache baseline before SimulationApp starts, wait after
``initial_reset`` (physics initialisation is part of the startup it watches) and before the ``Starting...`` line,
which launch tools read as "ready to link". Runs in a subprocess because importing the app needs
``tests/isaac_stubs.py``.
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import textwrap
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

_SCRIPT = textwrap.dedent(
    """
    import contextlib, io, json, sys

    sys.path[:0] = [sys.argv[1], sys.argv[2]]
    import isaac_stubs
    isaac_stubs.install()
    import isaacsim
    from rby1_sim.isaac import app

    events = []

    class FakeSimulationApp:
        def __init__(self, config, *args, **kwargs):
            events.append("SimulationApp")

    class FakeGate:
        def wait(self, report, idle=None):
            events.append("gate.wait")
            report("compiling")
            report("WARNING: still compiling")

    def from_environ(environ):
        events.append("gate baseline")
        return FakeGate()

    class FakeSimulation:
        wait_for_background_compile = staticmethod(app.Simulation.wait_for_background_compile)

        def __init__(self, *args, **kwargs):
            events.append("Simulation")

        def initial_reset(self):
            events.append("initial_reset")

        def simulation_loop(self):
            events.append("simulation_loop")

    isaacsim.SimulationApp = FakeSimulationApp
    app.GpuCompileSettleGate.from_environ = staticmethod(from_environ)
    app.Simulation = FakeSimulation
    app.load_torque_plant_control = lambda *args, **kwargs: None
    app.describe_torque_plant_control = lambda *args, **kwargs: "control JSON (none)"

    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        app._run(["--udp", "--headless"])
    for line in out.getvalue().splitlines():
        if line.startswith("[Simulation] Starting"):
            events.append("Starting line")
    print(json.dumps({"events": events, "stdout": out.getvalue().splitlines(), "stderr": err.getvalue().splitlines()}))
    """
)


def _run_app() -> dict:
    env = {key: value for key, value in os.environ.items() if not key.startswith(("RBY1_", "ROBOT_MODEL_"))}
    result = subprocess.run([sys.executable, "-c", _SCRIPT, str(REPO / "src"), str(REPO / "tests")],
                            capture_output=True, text=True, env=env, check=False, timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr
    return json.loads(result.stdout.splitlines()[-1])


def test_gate_baseline_before_isaac_and_wait_between_world_setup_and_link() -> None:
    run = _run_app()
    assert run["events"] == ["gate baseline", "SimulationApp", "Simulation", "initial_reset", "gate.wait",
                             "simulation_loop", "Starting line"]
    starting = next(i for i, line in enumerate(run["stdout"]) if line.startswith("[Simulation] Starting"))
    assert run["stdout"].index("[Simulation] compiling") < starting


def test_gate_warnings_go_to_stderr() -> None:
    run = _run_app()
    assert "[Simulation] WARNING: still compiling" in run["stderr"]
    assert "[Simulation] WARNING: still compiling" not in run["stdout"]
