# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The Isaac app's reset: Core in the background while physics steps, settle only after a power-off, then the
world; headless resumes (P1.08).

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
    import sys
    import threading
    from pathlib import Path
    from types import SimpleNamespace

    sys.path[:0] = [sys.argv[1], sys.argv[2]]
    marker_dir = Path(sys.argv[3])
    import isaac_stubs
    isaac_stubs.install()
    from rby1_sim.common.reset_marker import ResetMarker
    from rby1_sim.core.reset import CoreResetReport, ResetOutcome
    from rby1_sim.isaac import app

    log = []


    class World:
        scene = SimpleNamespace(get_object=lambda name: "robot")

        def __getattr__(self, name):
            return lambda *args: log.append((name,))


    class Resetter:
        \"\"\"Ends its reset only after the loop has stepped twice: a lockstep Core winds a command down only then.\"\"\"
        address = "127.0.0.1:50051"

        def __init__(self, outcome):
            self.outcome = outcome
            self.stepped = threading.Event()

        def reset(self, abandoned):
            log.append(("core_reset",))
            assert self.stepped.wait(10), "the loop did not step during the Core reset"
            return CoreResetReport(self.outcome, f"core {self.outcome.value}")


    def simulation(outcome, headless, settle=0.5):
        sim = object.__new__(app.Simulation)
        sim.force_ui = None
        sim.core_resetter = None if outcome is None else Resetter(outcome)
        sim._pending_core_reset = None
        sim._grpc_reset_settle_seconds = settle
        sim._headless = headless
        sim.world = World()
        # wait_paused is the settle: it keeps the PAUSE of link_reset alive (CoreLink.wait_paused).
        sim.core_link = SimpleNamespace(reset=lambda: log.append(("link_reset",)),
                                        wait_paused=lambda seconds: log.append(("settle", seconds)))
        sim.reset_needed = True
        sim.reset_marker = None
        return sim


    def run_loop(sim, passes=2000):
        \"\"\"The simulation loop: advance the reset, then step. Returns the steps taken while the Core reset ran.\"\"\"
        steps_during_core_reset = 0
        for _ in range(passes):
            sim.advance_reset()
            if ("reset",) in log:
                return steps_during_core_reset
            if sim._pending_core_reset is not None:
                steps_during_core_reset += 1  # simulation_step() runs here
                if steps_during_core_reset == 2:
                    sim.core_resetter.stepped.set()
            app.time.sleep(0.001)
        raise AssertionError(f"no world reset: {log}")


    # Core reset in the background while the loop steps, then settle, then the world; headless resumes at once.
    # Core's link is paused (link_reset sends PAUSE) before physics stops stepping for the settle and the world
    # reset, so a world reset that takes longer than Core's plant-lost limit does not end Core (P3.10 F3); the
    # settle keeps that PAUSE alive however long it is.
    log.clear()
    sim = simulation(ResetOutcome.RESET, headless=True)
    assert run_loop(sim) >= 2
    assert log == [("core_reset",), ("link_reset",), ("settle", 0.5), ("link_reset",), ("reset",),
                   ("initialize_physics",), ("play",)], log
    assert sim._pending_core_reset is None and sim.reset_needed is False

    # A settle longer than Core's T_PLANT_LOST (10 s) is one paused wait as well, not a bare sleep.
    log.clear()
    run_loop(simulation(ResetOutcome.RESET, headless=True, settle=30.0))
    assert log[:3] == [("core_reset",), ("link_reset",), ("settle", 30.0)], log

    # Powered off with a control manager fault: still settles (Core took power_off), and warns.
    log.clear()
    run_loop(simulation(ResetOutcome.RESET_WITH_FAULT, headless=True))
    assert ("settle", 0.5) in log and log[-3:] == [("reset",), ("initialize_physics",), ("play",)], log

    # A Core left as it is (not ours): no settle; with a window the world pauses as before.
    log.clear()
    sim = simulation(ResetOutcome.NOT_OWNED, headless=False)
    run_loop(sim)
    assert ("settle", 0.5) not in log and log[-3:] == [("reset",), ("initialize_physics",), ("pause",)], log
    assert sim.reset_needed is False

    # No Core resetter (a Core that is not ours to reset): the world resets in the same pass, link paused first.
    log.clear()
    simulation(None, headless=True).advance_reset()
    assert log == [("link_reset",), ("reset",), ("initialize_physics",), ("play",)], log

    # No request, no reset.
    log.clear()
    sim = simulation(None, headless=True)
    sim.reset_needed = False
    sim.advance_reset()
    assert log == [], log

    # The marker requests a reset once; Backspace (reset_needed) still does.
    sim = simulation(None, headless=True)
    sim.reset_needed = False
    sim.reset_marker = ResetMarker(marker_dir / "reset", log=lambda line: None)
    sim.reset_marker.prepare()
    assert not sim.reset_requested()
    sim.reset_marker.path.touch()
    sim.reset_marker._next_poll = 0.0
    assert sim.reset_requested()
    sim.reset_marker._next_poll = 0.0
    assert not sim.reset_requested()
    sim.reset_needed = True
    assert sim.reset_requested()
    print("ok")
    """
)


def test_reset_order_and_resume(tmp_path: Path) -> None:
    result = subprocess.run(
        [sys.executable, "-c", _SCRIPT, str(REPO / "src"), str(REPO / "tests"), str(tmp_path)],
        capture_output=True, text=True, check=False, timeout=120,
    )
    assert result.returncode == 0 and result.stdout.strip().endswith("ok"), result.stderr[-4000:] + result.stdout
