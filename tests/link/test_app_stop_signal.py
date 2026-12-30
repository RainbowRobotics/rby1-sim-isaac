# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""INT/TERM end the Isaac plant through its own close path (wave 8, P5.01 F9d): the loop stops, the physics
thread is closed (total line, final physics.json), the link and Kit are closed, and the code is 128 + signal.

Runs in a subprocess because importing the app needs ``tests/isaac_stubs.py``.
"""
from __future__ import annotations

import subprocess
import sys
import textwrap
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

_SCRIPT = textwrap.dedent(
    """
    import contextlib, io, os, signal, sys
    from types import SimpleNamespace

    sys.path[:0] = [sys.argv[1], sys.argv[2]]
    import isaac_stubs
    isaac_stubs.install()
    from rby1_sim.common.stop_request import StopRequest
    from rby1_sim.isaac import app, physics_process


    class Link:
        closed = False

        def describe_drops(self):
            return None

        def close(self):
            self.closed = True


    class App62:
        def __init__(self):
            self.closed_with = None

        def is_running(self):
            return True

        def close(self, wait_for_replicator=True, skip_cleanup=False, exit_code=0):
            self.closed_with = exit_code


    class OldApp(App62):
        def close(self):
            self.closed_with = "no exit_code parameter"


    def simulation(sim_app, stop, step=lambda: None, physics_thread=None):
        sim = object.__new__(app.Simulation)
        sim.world = SimpleNamespace(play=lambda: None)
        sim.simulator = sim_app
        sim.reset_needed = False
        sim.reset_marker = None
        sim._pending_core_reset = None
        sim.simulation_step = step
        sim._cleanup_keyboard_callbacks = lambda: None
        sim.core_link = Link()
        sim.gripper_server = None
        sim.stop_request = stop
        sim.physics_thread = physics_thread
        return sim


    def run(sim):
        out = io.StringIO()
        code = None
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            try:
                sim.simulation_loop()
            except SystemExit as stop:
                code = stop.code
        return code, out.getvalue()


    # Default loop: a real TERM to this process after three steps.
    stop = StopRequest(60.0, log=lambda _: None)
    previous = stop.install()
    steps = []

    def step():
        steps.append(1)
        if len(steps) == 3:
            os.kill(os.getpid(), signal.SIGTERM)

    sim = simulation(App62(), stop, step)
    code, out = run(sim)
    stop.cancel()
    StopRequest.restore(previous)
    assert len(steps) == 3, steps
    assert sim.simulator.closed_with == 143 and code == 143, (sim.simulator.closed_with, code)
    assert sim.core_link.closed and "closed after SIGTERM; exit 143" in out, out

    # An application whose close() returns still ends with the signal's code.
    stop = StopRequest(60.0, log=lambda _: None)
    sim = simulation(OldApp(), stop, lambda: stop.handle(signal.SIGINT))
    code, _ = run(sim)
    stop.cancel()
    assert code == 130 and sim.simulator.closed_with == "no exit_code parameter"

    # Physics thread: run() ends on the request and close() runs before the link closes.
    events = []

    class FakeThreaded:
        def __init__(self, sim, options):
            self.sim = sim

        def run(self, until=None):
            for _ in range(1000):
                if until():
                    events.append("run ended")
                    return
                if len(events) == 0:
                    events.append("running")
                    self.sim.stop_request.handle(signal.SIGTERM)
            events.append("never asked to stop")

        def close(self):
            events.append("close (total line, final physics.json)" if not self.sim.core_link.closed else "late")
            return None

    physics_process.ThreadedPhysicsLoop = FakeThreaded
    stop = StopRequest(60.0, log=lambda _: None)
    sim = simulation(App62(), stop, physics_thread=object())
    code, _ = run(sim)
    stop.cancel()
    assert events == ["running", "run ended", "close (total line, final physics.json)"], events
    assert code == 143 and sim.simulator.closed_with == 143 and sim.core_link.closed

    # Without a request the loop and its codes are unchanged.
    stopping = App62()
    stopping.is_running = lambda: False
    sim = simulation(stopping, StopRequest(60.0, log=lambda _: None))
    code, _ = run(sim)
    assert code is None and stopping.closed_with == 0
    print("ok")
    """
)


def test_int_and_term_end_through_the_close_path_with_128_plus_signal() -> None:
    result = subprocess.run([sys.executable, "-c", _SCRIPT, str(REPO / "src"), str(REPO / "tests")],
                            capture_output=True, text=True, check=False, timeout=60)
    assert result.returncode == 0 and result.stdout.strip().endswith("ok"), result.stderr[-4000:] + result.stdout
