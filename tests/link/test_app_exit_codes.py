# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The Isaac app exits with the DEC-08 code of an error raised in its loop (P1.07).

Isaac Sim 6.2's ``SimulationApp.close()`` ends the process itself under fast shutdown, with status 0
unless it is given another; the app passes the code of the error (5 when Core is lost) and reports the
error before closing. Runs in a subprocess because importing the app needs ``tests/isaac_stubs.py``.
"""
from __future__ import annotations

import subprocess
import sys
import textwrap
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

_SCRIPT = textwrap.dedent(
    """
    import contextlib, io, sys
    from types import SimpleNamespace

    sys.path[:0] = [sys.argv[1], sys.argv[2]]
    import isaac_stubs
    isaac_stubs.install()
    from rby1_sim.common.errors import PeerLostError
    from rby1_sim.isaac import app


    class Link:
        def __init__(self):
            self.closed = False

        def describe_drops(self):
            return "CoreLink dropped datagrams: stale tick_echo 2 (7 state resend(s), 0 relink(s))"

        def close(self):
            self.closed = True


    class App62:
        # SimulationApp.close of Isaac Sim 6.2 (the exit status is a keyword argument).
        def __init__(self):
            self.closed_with = None

        def is_running(self):
            return True

        def close(self, wait_for_replicator=True, skip_cleanup=False, exit_code=0):
            self.closed_with = exit_code


    class OldApp(App62):
        def close(self):
            self.closed_with = "no exit_code parameter"


    def simulation(step, sim_app):
        sim = object.__new__(app.Simulation)
        sim.world = SimpleNamespace(play=lambda: None)
        sim.simulator = sim_app
        sim.reset_needed = False
        sim.reset_marker = None  # no headless reset trigger (P1.08) in these loops
        sim._pending_core_reset = None
        sim.simulation_step = step
        sim._cleanup_keyboard_callbacks = lambda: None
        sim.core_link = Link()
        sim.gripper_server = None
        return sim


    def core_lost():
        raise PeerLostError("rby1 core lost: no command for 10 s (core exited or DoF mismatch)")


    def run(sim):
        out, err = io.StringIO(), io.StringIO()
        code = None
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            try:
                sim.simulation_loop()
            except SystemExit as stop:
                code = stop.code
            except RuntimeError as error:
                code = f"raised {error}"
        return code, out.getvalue(), err.getvalue()


    sim = simulation(core_lost, App62())
    code, out, err = run(sim)
    assert code == 5 and sim.simulator.closed_with == 5, (code, sim.simulator.closed_with)
    assert "[Simulation] ERROR: rby1 core lost: no command for 10 s (core exited or DoF mismatch)" in err, err
    assert "[Simulation] CoreLink dropped datagrams: stale tick_echo 2 (7 state resend(s), 0 relink(s))" in out, out
    assert sim.core_link.closed

    sim = simulation(core_lost, OldApp())
    code, _, _ = run(sim)
    assert code == 5 and sim.simulator.closed_with == "no exit_code parameter"

    def bug():
        raise RuntimeError("bug")

    # A bug exits 70 (DEC-08) also when close() returns (OldApp), with its traceback printed once.
    for sim_app, closed_with in ((App62(), 70), (OldApp(), "no exit_code parameter")):
        sim = simulation(bug, sim_app)
        code, _, err = run(sim)
        assert code == 70 and sim_app.closed_with == closed_with, (code, sim_app.closed_with)
        assert err.count("Traceback") == 1 and "RuntimeError: bug" in err, err

    stopping = App62()
    stopping.is_running = lambda: False
    sim = simulation(core_lost, stopping)
    code, _, _ = run(sim)
    assert code is None and stopping.closed_with == 0

    # An error before the loop closes Kit with its code too: SimulationApp's exit hook would end with 0.
    def fails_to_start(error, sim_app):
        with contextlib.redirect_stderr(io.StringIO()) as err:
            try:
                with app._kit_closed_on_error(sim_app):
                    raise error
            except SystemExit as stop:
                return stop.code, err.getvalue()

    for error, expected, text in ((PeerLostError("gone"), 5, "[Simulation] ERROR: gone"),
                                  (RuntimeError("no assets"), 70, "RuntimeError: no assets")):
        sim_app = App62()
        code, err = fails_to_start(error, sim_app)
        assert code == expected and sim_app.closed_with == expected and text in err, (code, sim_app.closed_with, err)
    started = App62()
    with app._kit_closed_on_error(started):
        pass
    assert started.closed_with is None
    print("ok")
    """
)


def test_the_app_exits_with_the_code_of_the_error_that_ended_its_loop() -> None:
    result = subprocess.run(
        [sys.executable, "-c", _SCRIPT, str(REPO / "src"), str(REPO / "tests")],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0 and result.stdout.strip().endswith("ok"), result.stderr[-4000:] + result.stdout
