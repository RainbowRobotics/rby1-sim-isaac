# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""measure_effort_clamp.py (wave 9): the trial order, which trials a Ctrl-C keeps, the P3.02 acceptance (DEC-70),
and the DEC-08 code and report of every way a run ends, setup included. Isaac-free stand-ins for Kit and the rig (plant + scripted Core)."""
from __future__ import annotations

import json
import math
import signal
import sys
import types
from pathlib import Path

import pytest

from rby1_sim.common.errors import ConfigError, MismatchError

# Here, not in a conftest.py: the golden harness tests import their helpers with `from conftest import ...`, which
# a later conftest module of the same name would shadow when both directories are given on the command line.
_TOOLS = Path(__file__).resolve().parents[2] / "tools"
for _path in (_TOOLS / "torque_plant", _TOOLS / "golden"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import measure_effort_clamp as clamp  # noqa: E402

TORQUE_LIMIT, BOUND = 10.0, 12.3456
NAMES = ["production"] * 4 + ["clamp_probe"] * 3 + ["bypass"] * 2 + ["fault", "determinism"]


def trial(name: str, torque: float, **_options) -> dict:
    faulted = name == "fault"
    return {"trial": name, "torque": torque, "engine_limit": BOUND, "bound": BOUND,
            "q": [0.0] if faulted else [0.0, 1e-3 * torque, 2e-3 * torque],
            "status": [0x81, 0x83] if faulted else [0x81], "fault": faulted}


def whole_run() -> list[dict]:
    trials: list[dict] = []
    clamp.run_kept_trials(trial, TORQUE_LIMIT, lambda: False, trials)
    return trials


class Recorder:
    """run_trial stand-in: records each call and runs ``on_call(index)`` inside the trial."""

    def __init__(self, on_call=lambda index: None) -> None:
        self.calls: list[tuple[str, float, dict]] = []
        self._on_call = on_call

    def __call__(self, name: str, torque: float, **options) -> dict:
        self.calls.append((name, torque, options))
        self._on_call(len(self.calls) - 1)
        return trial(name, torque)


# --- the plan and which trials are kept ---

def test_the_plan_runs_production_then_the_probes_then_fault_and_determinism() -> None:
    plan = clamp.trial_plan(TORQUE_LIMIT, BOUND)
    assert [name for name, _, _ in plan] == NAMES[1:]
    just_below = plan[2][1]
    assert just_below < 12.345 and just_below == math.nextafter(12.345, 0.0)
    assert plan[3] == ("clamp_probe", TORQUE_LIMIT, {"max_force": TORQUE_LIMIT})
    assert plan[6] == ("bypass", 15.0, {"bound_scale": 10.0})
    assert plan[8] == ("fault", 15.0, {}) and plan[9] == ("determinism", 0.0, {})


def test_every_trial_is_kept_in_order_when_nothing_stops_them() -> None:
    trials: list[dict] = []
    run = Recorder()
    clamp.run_kept_trials(run, TORQUE_LIMIT, lambda: False, trials)
    assert [t["trial"] for t in trials] == NAMES
    assert run.calls[0] == ("production", 0.0, {})


def test_a_trial_cut_short_by_ctrl_c_is_not_kept_and_no_other_runs() -> None:
    stop = {"requested": False}

    def ctrl_c_in_the_fifth(index: int) -> None:
        if index == 4:
            stop["requested"] = True

    trials: list[dict] = []
    run = Recorder(ctrl_c_in_the_fifth)
    clamp.run_kept_trials(run, TORQUE_LIMIT, lambda: stop["requested"], trials)
    assert len(run.calls) == 5
    assert [t["trial"] for t in trials] == NAMES[:4]  # the clamp_probe it interrupted would read as a clamp


def test_ctrl_c_between_trials_keeps_the_whole_ones_and_runs_no_more() -> None:
    trials: list[dict] = []
    run = Recorder()
    clamp.run_kept_trials(run, TORQUE_LIMIT, lambda: len(trials) >= 3, trials)
    assert len(run.calls) == 3 and len(trials) == 3


def test_ctrl_c_before_the_first_trial_runs_none() -> None:
    trials: list[dict] = []
    run = Recorder()
    clamp.run_kept_trials(run, TORQUE_LIMIT, lambda: True, trials)
    assert run.calls == [] and trials == []


def test_an_error_in_a_trial_leaves_the_trials_before_it() -> None:
    def fail_in_the_third(index: int) -> None:
        if index == 2:
            raise RuntimeError("PhysX")

    trials: list[dict] = []
    with pytest.raises(RuntimeError):
        clamp.run_kept_trials(Recorder(fail_in_the_third), TORQUE_LIMIT, lambda: False, trials)
    assert len(trials) == 2


# --- P3.02 acceptance (DEC-70): unclamped up to the bound, 1.5 x limit unclamped with the bound raised, and FAULT
# --- BOUND for 1.5 x limit in production ---

def parts_that_fail(trials: list[dict], friction: str = "none") -> list[str]:
    acceptance = clamp.judge_acceptance(trials, TORQUE_LIMIT, friction)
    assert acceptance["passed"] is not None
    return [name[0] for name, part in acceptance.items() if isinstance(part, dict) and not part["passed"]]


def test_the_acceptance_passes_an_unclamped_plant_that_faults_over_its_bound() -> None:
    acceptance = clamp.judge_acceptance(whole_run(), TORQUE_LIMIT, "none")
    assert acceptance["passed"] is True and acceptance["decision"] == "DEC-70"


def test_a_clamp_at_the_torque_limit_fails_the_parts_above_it() -> None:
    trials = whole_run()
    for t in trials:
        if not t["fault"]:
            moved = 1e-3 * min(t["torque"], TORQUE_LIMIT)
            t["q"] = [0.0, moved, 2 * moved]
    assert parts_that_fail(trials) == ["a", "b"]


@pytest.mark.parametrize("name, index, part", [
    ("production", 0, "a"),   # zero torque, the reference of the others
    ("production", 1, "a"),
    ("production", 2, "a"),   # the torque limit, the reference response
    ("production", 3, "a"),   # just below the bound: what part (a) is there for
    ("bypass", 0, "b"),
    ("bypass", 1, "b"),
])
@pytest.mark.parametrize("q", [[0.0], [0.0, 1e-2, 2e-2]])
def test_a_trial_that_faults_below_its_bound_fails_its_part(name, index, part, q) -> None:
    trials = whole_run()
    faulted = [t for t in trials if t["trial"] == name][index]
    faulted.update(fault=True, status=[0x81, 0x83], q=q)
    acceptance = clamp.judge_acceptance(trials, TORQUE_LIMIT, "none")
    assert acceptance["passed"] is False and part in parts_that_fail(trials)
    judged = next(value for key, value in acceptance.items() if key.startswith(f"{part}_"))
    assert judged["faulted_nm"] == [faulted["torque"]]
    if faulted["torque"]:
        assert judged["response_vs_limit"][f"{faulted['torque']:g}"] is None  # named, not left out


def test_a_trial_without_a_response_fails_its_part_without_a_fault() -> None:
    trials = whole_run()
    trials[3]["q"] = [0.0]
    assert parts_that_fail(trials) == ["a"]


@pytest.mark.parametrize("change", [
    {"fault": False, "status": [0x81], "q": [0.0, 1.5e-2]},  # applied over the bound
    {"status": [0x81, 0x85]},                                # a FAULT for another reason (NONFINITE)
    {"q": [0.0, 1.5e-2]},                                    # stepped before the FAULT
])
def test_production_must_fault_bound_without_a_step(change) -> None:
    trials = whole_run()
    next(t for t in trials if t["trial"] == "fault").update(change)
    assert parts_that_fail(trials) == ["c"]


def test_a_bound_above_the_torque_expects_no_fault() -> None:
    wide = 2.0 * TORQUE_LIMIT
    plan = [("production", 0.0, {}), *clamp.trial_plan(TORQUE_LIMIT, wide)]
    trials = [dict(trial(name if name != "fault" else "applied", torque), trial=name, bound=wide)
              for name, torque, _ in plan]
    assert parts_that_fail(trials) == []


def test_the_acceptance_is_not_judged_on_part_of_the_trials_or_with_engine_friction() -> None:
    assert clamp.judge_acceptance(whole_run()[:5], TORQUE_LIMIT, "none")["passed"] is None
    assert clamp.judge_acceptance([], None, "none")["passed"] is None
    assert clamp.judge_acceptance(whole_run(), TORQUE_LIMIT, "engine")["passed"] is None


def test_the_bound_bit_is_the_protocol_s() -> None:
    from rby1_sim.vendor.plant_protocol import plant_protocol as pp

    assert clamp.BOUND_BIT == pp.STATUS_BOUND


def test_a_saved_report_can_be_judged_again_without_kit(tmp_path, capsys) -> None:
    report = {"torque_limit": TORQUE_LIMIT, "friction_model": "none", "trials": whole_run()}
    path = tmp_path / "clamp.json"
    path.write_text(json.dumps(report))
    assert clamp.main(["--judge", str(path)]) == 0
    assert json.loads(capsys.readouterr().out)["passed"] is True
    path.write_text(json.dumps(dict(report, trials=whole_run()[:3])))
    assert clamp.main(["--judge", str(path)]) == 4
    path.write_text(json.dumps(dict(report, friction_model="engine")))
    assert clamp.main(["--judge", str(path)]) == 0  # does not apply, as for a live run


@pytest.mark.parametrize("text", [
    "", "{}", "[]", "null", '{"torque_limit": 10.0, "friction_model": "none", "trials": [1]}',
    '{"torque_limit": 10.0, "friction_model": "rubber", "trials": []}',
])
def test_a_report_that_cannot_be_judged_exits_3(tmp_path, capsys, text) -> None:
    path = tmp_path / "clamp.json"
    path.write_text(text)
    assert clamp.main(["--judge", str(path)]) == 3
    assert "cannot judge" in capsys.readouterr().err


# --- main: exit code, report, Kit closed with the code ---

class FakeApp:
    instances: list[FakeApp] = []

    def __init__(self, config=None) -> None:
        self.closed_with: int | None = None
        FakeApp.instances.append(self)

    def close(self, exit_code: int = 0) -> None:  # Kit's fast shutdown would end the process here
        self.closed_with = exit_code


def fake_rig(on_call=lambda index: None, setup_error: BaseException | None = None, ctrl_c_in_setup: bool = False):
    class Rig:
        closed = 0

        def __init__(self, args, simulation_app, stop_requested) -> None:
            if ctrl_c_in_setup:
                signal.raise_signal(signal.SIGINT)  # the setup cannot poll; it finishes, then nothing runs
            if setup_error is not None:
                raise setup_error
            self.torque_limit = TORQUE_LIMIT
            self.control = types.SimpleNamespace(sha256="c0ffee")
            self.run_trial = Recorder(on_call)
            Rig.instance = self

        def close(self) -> None:
            Rig.closed += 1

    return Rig


@pytest.fixture
def run_main(tmp_path, monkeypatch):
    saved = signal.getsignal(signal.SIGINT)
    isaacsim = types.ModuleType("isaacsim")
    isaacsim.SimulationApp = FakeApp
    monkeypatch.setitem(sys.modules, "isaacsim", isaacsim)
    monkeypatch.setattr(sys, "path", list(sys.path))
    FakeApp.instances.clear()
    out = tmp_path / "clamp.json"

    def run(rig) -> tuple[int, dict]:
        monkeypatch.setattr(clamp, "EffortClampRig", rig)
        code = clamp.main(["--app-dir", str(tmp_path), "--out", str(out)])
        assert FakeApp.instances[-1].closed_with == code
        return code, json.loads(out.read_text())

    yield run
    signal.signal(signal.SIGINT, saved)


def test_a_full_run_exits_0_with_every_trial(run_main) -> None:
    rig = fake_rig()
    code, report = run_main(rig)
    assert code == 0 and report["error"] is None
    assert [t["trial"] for t in report["trials"]] == NAMES
    assert report["bound"] == BOUND and report["torque_limit"] == TORQUE_LIMIT and report["control_sha256"] == "c0ffee"
    assert report["analysis"]["fault"]["fault"] is True and report["analysis"]["determinism_identical"] is True
    assert report["acceptance"]["passed"] is True
    assert rig.closed == 1


def test_a_run_that_fails_the_acceptance_exits_4_with_its_report(run_main, monkeypatch) -> None:
    monkeypatch.setattr(clamp, "judge_acceptance", lambda *_: {"passed": False})
    code, report = run_main(fake_rig())
    assert code == 4 and report["acceptance"] == {"passed": False} and report["error"] is None


def test_ctrl_c_in_a_trial_exits_130_with_the_whole_trials_before_it(run_main) -> None:
    def ctrl_c_in_the_sixth(index: int) -> None:
        if index == 5:
            signal.raise_signal(signal.SIGINT)  # CtrlC's handler sets the flag the trial loop polls

    rig = fake_rig(ctrl_c_in_the_sixth)
    code, report = run_main(rig)
    assert code == 130
    assert len(report["trials"]) == 5
    assert report["error"].startswith("SIGINT (Ctrl-C) during the trials")
    assert rig.closed == 1


def test_an_error_in_a_trial_exits_70_with_the_trials_before_it(run_main) -> None:
    def fail_in_the_eighth(index: int) -> None:
        if index == 7:
            raise RuntimeError("PhysX")

    code, report = run_main(fake_rig(fail_in_the_eighth))
    assert code == 70
    assert len(report["trials"]) == 7
    assert report["error"] == "RuntimeError while running the trials (traceback above)"


@pytest.mark.parametrize("error, code", [
    (RuntimeError("no stage"), 70),
    (ConfigError("bad control JSON"), 3),
    (MismatchError("image has no control files"), 4),
])
def test_a_setup_that_fails_still_writes_the_report_and_closes_kit_with_its_code(run_main, error, code) -> None:
    rig = fake_rig(setup_error=error)
    exit_code, report = run_main(rig)
    assert exit_code == code
    assert report["trials"] == [] and report["torque_limit"] is None and report["control_sha256"] is None
    assert "while setting up" in report["error"]
    assert rig.closed == 0  # the rig closes what it opened itself before it raises


def test_ctrl_c_during_the_setup_exits_130_and_runs_no_trial(run_main) -> None:
    rig = fake_rig(ctrl_c_in_setup=True)
    code, report = run_main(rig)
    assert code == 130
    assert report["trials"] == [] and report["error"] == "SIGINT (Ctrl-C) during the setup; no trial ran"
    assert rig.instance.run_trial.calls == [] and rig.closed == 1


def test_the_scripted_core_closes_without_having_started() -> None:
    """A plant that fails to build leaves the scripted Core unstarted; closing it must not raise."""
    from rby1_sim.vendor.plant_protocol import plant_protocol as pp

    core = clamp.ScriptedCore(pp, ["right_arm_5", "right_arm_6"], pp.FrictionModel.NONE)  # ephemeral loopback port
    core.stop()
    assert core.sock.fileno() == -1
