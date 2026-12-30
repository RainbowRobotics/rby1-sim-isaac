# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The Isaac app as the torque plant (P3.01, P3.02, the only plant since P3.03): the link it builds, its exit codes,
GUI pause, the control JSON in HELLO and the friction check of the ACK, and no physics step in FAULT.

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
    import contextlib, io, json, sys
    from types import SimpleNamespace

    sys.path[:0] = [sys.argv[1], sys.argv[2], sys.argv[3]]
    import conftest
    import socket
    original_bind = socket.socket.bind
    socket.socket.bind = lambda self, address: conftest.bind_avoiding_reserved(self, address, original_bind)
    import isaac_stubs
    isaac_stubs.install()
    from rby1_sim.common.errors import MismatchError
    from rby1_sim.isaac import app
    from rby1_sim.vendor.plant_protocol import plant_protocol as pp

    report = {}
    for model in ("a", "m", "m_v1.3"):
        link = app.build_core_link(model, "127.0.0.1", 9, 0, core_restart_ok=False)
        i = link.identity
        report[model] = [i.robot, list(i.model_version), i.dof, i.dt_ns, i.engine_friction, i.plant_kind,
                         link.command_recv_address[0], link._core_restart_ok]
        link.close()
    remote = app.build_core_link("m_v1.3", "10.9.8.7", 9, 0, core_restart_ok=True)
    report["remote_bind"] = remote.command_recv_address[0]
    remote.close()

    # The torque plant: HELLO carries the effective sha256; engine friction is claimed only with friction "engine";
    # an ACK with another friction model than the plant applied is exit 4.
    from pathlib import Path
    from rby1_sim.models import control, registry
    fixture = Path(sys.argv[2]) / "control" / "fixtures" / "valid" / "full_m_1.3.json"
    for model in ("torque", "engine"):
        effective = control.load_control(registry.M_1_3, control_json=fixture, overrides=[
            control.ControlOverride("test", patch={"friction": {"model": model}})])
        link = app.build_core_link("m_v1.3", "127.0.0.1", 9, 0, core_restart_ok=True, control=effective)
        outcome = {}
        for ack_model in (pp.FrictionModel.ENGINE, pp.FrictionModel.TORQUE, pp.FrictionModel.NONE):
            try:
                link._apply_friction(ack_model)
                outcome[ack_model.name.lower()] = "ok"
            except MismatchError as error:
                outcome[ack_model.name.lower()] = str(error)
        report["control_" + model] = [link.identity.engine_friction,
                                      link.identity.control_json_sha256.hex() == effective.sha256, outcome]
        link.close()
    report["describe_plain"] = app.describe_torque_plant_control(control.load_control(
        registry.M_1_3, control_json=fixture), "/nonexistent")


    class FakeLink:
        def __init__(self):
            self.calls = []

        def pause(self):
            self.calls.append("pause")

        def resume(self):
            self.calls.append("resume")

        def hold_fault(self):
            self.calls.append("hold_fault")

        def describe_drops(self):
            return "CoreLink dropped datagrams: CRC 2 (3 state resend(s), 0 relink(s))"

        def close(self):
            self.calls.append("close")


    class App62:
        closed_with = None

        def is_running(self):
            return True

        def close(self, wait_for_replicator=True, skip_cleanup=False, exit_code=0):
            self.closed_with = exit_code


    sim = object.__new__(app.Simulation)
    playing = [False, True, True]
    steps = []
    sim.world = SimpleNamespace(play=lambda: None, is_playing=lambda: playing.pop(0),
                                step=lambda render: steps.append("step"), current_time=0.25)
    prepared = [True, False]  # the second command breaks the safety bound
    prepare_times = []

    def prepare_torque_step(t):
        prepare_times.append(t)
        return prepared.pop(0)

    sim.task = SimpleNamespace(post_physics_step=lambda dt: steps.append("post"),
                               prepare_torque_step=prepare_torque_step)
    sim._physics_dt, sim._timing_log, sim._realtime, sim._rendering_dt = 0.002, False, False, None
    sim._render_if_due = lambda: None
    sim._next_step_wall_time = None
    sim.core_link = FakeLink()
    sim.simulation_step()  # paused (GUI)
    sim.simulation_step()  # playing again
    report["pause_calls"] = list(sim.core_link.calls)
    sim.simulation_step()  # FAULT: no World.step, the fault state is held
    report["fault_calls"] = list(sim.core_link.calls)
    report["steps"], report["prepare_times"] = steps, prepare_times

    def rejected():
        raise MismatchError("rby1 core rejected this plant (MODEL: robot model mismatch)")

    sim.simulator = App62()
    sim.reset_needed, sim.reset_marker, sim._pending_core_reset = False, None, None
    sim.simulation_step = rejected
    sim._cleanup_keyboard_callbacks = lambda: None
    sim.gripper_server = None
    sim.core_link = FakeLink()
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        try:
            sim.simulation_loop()
        except SystemExit as stop:
            report["exit"] = stop.code
    report["closed_with"] = sim.simulator.closed_with
    report["link_calls"] = sim.core_link.calls
    report["out"], report["err"] = out.getvalue(), err.getvalue()
    print("RESULT " + json.dumps(report))
    """
)


def test_the_app_builds_the_torque_link_and_reports_its_exits() -> None:
    result = subprocess.run(
        [sys.executable, "-c", _SCRIPT, str(REPO / "src"), str(REPO / "tests"), str(REPO / "tests" / "link")],
        capture_output=True, text=True, check=False, timeout=60)
    assert result.returncode == 0, result.stderr[-4000:] + result.stdout[-2000:]
    import json

    report = json.loads(next(line for line in result.stdout.splitlines() if line.startswith("RESULT "))[7:])
    assert report["a"] == ["A", [1, 2], 24, 2_000_000, True, "isaac", "127.0.0.1", False]
    assert report["m"][:3] == ["M", [1, 2], 26] and report["m_v1.3"][:3] == ["M", [1, 3], 26]
    assert report["remote_bind"] == "0.0.0.0"  # Core on another host: the command port listens everywhere
    assert report["pause_calls"] == ["pause", "resume"]
    assert report["fault_calls"] == ["pause", "resume", "resume", "hold_fault"]
    assert report["steps"] == ["step", "post"]  # one step for the good command, none in FAULT
    assert report["prepare_times"] == [0.25, 0.25]  # World.current_time, the time pre_step gets
    torque_claim, torque_digest, torque_acks = report["control_torque"]
    assert torque_claim is False and torque_digest
    assert torque_acks["torque"] == "ok"
    assert "runs friction model 'engine', but this plant applied 'torque'" in torque_acks["engine"]
    assert "applied 'torque'" in torque_acks["none"]
    engine_claim, engine_digest, engine_acks = report["control_engine"]
    assert engine_claim is True and engine_digest and engine_acks["engine"] == "ok"
    assert "runs friction model 'torque'" in engine_acks["torque"]
    assert "full_m_1.3.json (effective sha256 " in report["describe_plain"]
    assert "overrides" not in report["describe_plain"]
    assert report["exit"] == 4 and report["closed_with"] == 4
    assert report["link_calls"] == ["close"]
    assert "CoreLink dropped datagrams: CRC 2" in report["out"]
    assert "rby1 core rejected this plant (MODEL" in report["err"]
