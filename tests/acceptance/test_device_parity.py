# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Offline checks of the P5.09 CPU/GPU parity tables (device_parity.py)."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

import closed_loop
import device_parity
from test_acceptance_tools import _run

GPU_READBACK = {"uses_gpu_dynamics": True, "sim_device": "cpu", "scene": {"enableGPUDynamics": True,
                                                                         "broadphaseType": "GPU"}}


# --- L4 divergence -------------------------------------------------------------------------------------------------


def test_divergence_reports_growth_per_joint() -> None:
    ticks = 1200
    a = np.zeros((ticks, 2))
    b = np.zeros((ticks, 2))
    b[:, 1] = 1e-12 * np.exp(np.arange(ticks) / 50.0)  # an open-loop drift that grows from a tiny difference
    grow = device_parity.divergence(a, b)
    assert grow["max_abs"][0] == 0.0
    assert grow["first_over_1e-09"][0] == -1  # never
    first = grow["first_over_1e-09"][1]
    assert 1e-12 * np.exp((first - 1) / 50.0) <= 1e-9 < 1e-12 * np.exp(first / 50.0)
    assert grow["at_10"][1] == pytest.approx(1e-12 * np.exp(10 / 50.0))
    assert grow["first_over_1e-06"][1] > first


def test_divergence_check_tick_beyond_the_horizon_is_nan() -> None:
    grow = device_parity.divergence(np.zeros((50, 1)), np.ones((50, 1)))
    assert np.isnan(grow["at_100"][0])
    assert grow["first_over_0.001"][0] == 0


@pytest.mark.parametrize(("readback", "dynamics"), [(None, "unknown"), ({"uses_gpu_dynamics": False}, "cpu"),
                                                    (GPU_READBACK, "gpu")])
def test_dynamics_come_from_the_readback_not_the_label(readback, dynamics) -> None:
    assert device_parity.dynamics_of(readback) == dynamics


class _States:
    def __init__(self, q: np.ndarray, header: dict):
        self.header = header
        self.payloads = [b""] * len(q)
        self._q = q

    def field(self, name: str, horizon: int) -> np.ndarray:
        assert name == "position"
        return self._q[:horizon]


def test_l4_pair_aligns_replay_state_k_plus_1_with_reference_state_k(tmp_path, monkeypatch) -> None:
    dof = 26  # m_v1.3: four wheels first
    ref_q = np.zeros((300, dof))
    replay_q = np.zeros((301, dof))
    replay_q[0] = 5.0  # the reset pose, never compared
    replay_q[1 + 100:, 10] = 2e-6  # a body joint departs at reference tick 100
    replay_q[1:, 0] = 1e-12  # a wheel differs a little everywhere
    replay = tmp_path / "x.out.npz"
    meta = {"physics_device": "gpu", "physx_profile": "master", "physics_readback": GPU_READBACK, "wall_s": 1.5}
    np.savez(replay, q=replay_q, meta=np.array(json.dumps(meta)))
    monkeypatch.setattr(device_parity.replay_compare, "read_states",
                        lambda path: _States(ref_q, {"model": "m_v1.3", "physics_device": "cpu"}))
    row = device_parity.l4_pair(replay, Path("ref.rbylog"))
    assert row["ticks"] == 300
    assert row["replay_dynamics"] == "gpu"
    assert row["reference_kind"] == "master"
    assert row["body"]["first_over_1e-06"] == 100
    assert row["body"]["first_over_1e-09"] == 100  # the wheel's 1e-12 is not a body difference
    assert row["body"]["at_10"] == 0.0
    names = list(device_parity.registry.model_config(device_parity.registry.parse_model("m_v1.3")).cpp_joint_names)
    assert row["worst_body_joint"] == names[10]
    assert row["joints"][names[10]]["first_over_1e-06"] == 100
    table = device_parity.l4_table({"pairs": [row]})
    assert "| gpu (gpu label) |" in table and "| 100 / 100 / never |" in table


# --- closed loop ---------------------------------------------------------------------------------------------------


def test_closed_loop_sets_compare_medians_against_the_base(monkeypatch) -> None:
    # One onset for all: _run's ramp slope depends on it, which would swamp the trajectory comparison.
    runs = {"c1": _run("c1", 20, 1.00e-3), "c2": _run("c2", 20, 1.01e-3), "c3": _run("c3", 20, 0.99e-3),
            "g1": _run("g1", 20, 1.30e-3), "g2": _run("g2", 20, 1.31e-3)}
    monkeypatch.setattr(closed_loop, "read_run", lambda path: runs[str(path)])
    result = device_parity.closed_loop_sets({"cpu": [Path("c1"), Path("c2"), Path("c3")],
                                             "gpu": [Path("g1"), Path("g2")]}, "cpu")
    assert result["moving_joints"] == ["right_arm_3"]
    rows = {row["metric"]: row for row in result["comparisons"]["gpu"]["rows"]}
    rms = rows["track_rms"]
    assert rms["relative"] == pytest.approx(0.305, abs=0.01)
    assert not rms["within_2x_spread"] and not rms["within_proposed_floor"]
    assert result["comparisons"]["gpu"]["joints_over_2x_base_spread"] == ["right_arm_3"]
    assert "cpu" not in result["comparisons"]
    text = device_parity.closed_loop_table(result, "m_v1.3_G2")
    assert "| right_arm_3 | +30." in text


def test_closed_loop_spread_rule_uses_the_base_spread_only(monkeypatch) -> None:
    # A tight base and a loose set: the difference lies inside 2x the set's spread but outside 2x the base's.
    runs = {"c1": _run("c1", 20, 1.000e-3), "c2": _run("c2", 20, 1.001e-3),
            "g1": _run("g1", 20, 1.00e-3), "g2": _run("g2", 20, 1.02e-3), "g3": _run("g3", 20, 1.04e-3)}
    monkeypatch.setattr(closed_loop, "read_run", lambda path: runs[str(path)])
    result = device_parity.closed_loop_sets({"cpu": [Path("c1"), Path("c2")],
                                             "gpu": [Path("g1"), Path("g2"), Path("g3")]}, "cpu")
    assert result["schema_version"] == "1.1"
    rms = {row["metric"]: row for row in result["comparisons"]["gpu"]["rows"]}["track_rms"]
    assert rms["base_spread"] == pytest.approx(1e-6, rel=1e-3)
    assert not rms["within_2x_spread"]
    assert rms["within_2x_larger_spread"]
    assert result["leave_one_out"] == {}  # two base runs leave no spread to judge one against
    counts = device_parity.comparison_counts(result["comparisons"]["gpu"])
    assert counts["tracking"]["rows"] == 3 and counts["tracking"]["within_2x_spread"] < 3
    assert counts["tracking"]["within_2x_larger_spread"] >= counts["tracking"]["within_2x_spread"]


def test_closed_loop_leave_one_out_judges_each_base_run_against_the_others(monkeypatch) -> None:
    runs = {"c1": _run("c1", 20, 1.00e-3), "c2": _run("c2", 20, 1.01e-3), "c3": _run("c3", 20, 1.05e-3),
            "g1": _run("g1", 20, 1.01e-3)}
    monkeypatch.setattr(closed_loop, "read_run", lambda path: runs[str(path)])
    result = device_parity.closed_loop_sets({"cpu": [Path("c1"), Path("c2"), Path("c3")], "gpu": [Path("g1")]},
                                            "cpu")
    loo = result["leave_one_out"]
    assert sorted(loo) == ["c1", "c2", "c3"]
    rms = {label: {row["metric"]: row for row in comparison["rows"]}["track_rms"] for label, comparison in loo.items()}
    # c3 against c1/c2 (spread 1e-5): 4.5e-5 away, outside; c1 against c2/c3 (spread 4e-5): 3e-5 away, inside.
    assert not rms["c3"]["within_2x_spread"]
    assert rms["c1"]["within_2x_spread"]
    assert rms["c3"]["base_median"] == pytest.approx(1.005e-3, rel=1e-3)
    text = device_parity.closed_loop_table(result, "m_v1.3_G2")
    assert "| cpu leave-one-out: c3 | 1 (2) |" in text
    assert "| gpu | 1 (3) |" in text


def test_closed_loop_sets_need_the_base_set(monkeypatch) -> None:
    monkeypatch.setattr(closed_loop, "read_run", lambda path: _run(str(path), 20, 1e-3))
    with pytest.raises(device_parity.InputError, match="--base"):
        device_parity.closed_loop_sets({"cpu": [Path("a")]}, "gpu")


def test_closed_loop_command_writes_json(tmp_path, monkeypatch) -> None:
    runs = {"c1": _run("c1", 20, 1e-3), "c2": _run("c2", 20, 1e-3), "g1": _run("g1", 20, 1e-3)}
    monkeypatch.setattr(closed_loop, "read_run", lambda path: runs[str(path)])
    out = tmp_path / "cl.json"
    assert device_parity.main(["closed-loop", "--set", "cpu=c1", "--set", "cpu=c2", "--set", "gpu=g1",
                               "--base", "cpu", "--json", str(out)]) == 0
    result = json.loads(out.read_text())
    assert result["sets"] == {"cpu": ["c1", "c2"], "gpu": ["g1"]}
    assert all(row["within_2x_spread"] for row in result["comparisons"]["gpu"]["rows"])
    assert device_parity.main(["table", str(out)]) == 0


def test_bad_set_argument_is_a_usage_error() -> None:
    with pytest.raises(SystemExit) as raised:
        device_parity.main(["closed-loop", "--set", "nolabel", "--base", "cpu"])
    assert raised.value.code == 2


# --- step responses ------------------------------------------------------------------------------------------------


def _ramp_ff(ticks: int, onsets: list[int], size: float, ramp: int = 9) -> np.ndarray:
    ff = np.zeros(ticks)
    for n, onset in enumerate(onsets):
        sign = 1.0 if n % 2 == 0 else -1.0
        ff[onset:onset + ramp] += sign * size * np.arange(1, ramp + 1) / ramp
        ff[onset + ramp:] += sign * size
    return ff


def test_step_onsets_find_ramps_and_skip_blips_and_gains() -> None:
    ff = _ramp_ff(2000, [500, 1300], 17.5)
    ff[200] += 2.0  # a mode-switch blip far smaller than the steps
    assert device_parity.step_onsets(ff) == [499, 1299]  # the first tick of each ramp (diff index)
    gain = np.zeros(2000)
    gain[:1000] = 10  # the first ramp happens under feedback gain: not an impedance step
    assert device_parity.step_onsets(ff, gain) == [1299]
    assert device_parity.step_onsets(np.zeros(10)) == []


def test_step_response_rise_and_overshoot() -> None:
    t = np.arange(300)
    q = np.zeros(600)
    q[100:400] = 0.04 * (1.0 - np.exp(-t / 10.0)) * (1.0 + 0.05 * np.exp(-t / 40.0) * np.sin(t / 8.0))
    out = device_parity.step_response(q, np.ones(600), 100, 300)
    assert out["final"] == pytest.approx(0.04, rel=1e-3)
    assert out["rise_ms"] == pytest.approx(2.0 * 10.0 * np.log(9.0), abs=6.0)  # 10-90 % of a first-order rise
    assert 0.0 <= out["overshoot_pct"] < 5.0


def test_step_sets_time_steps_by_the_clock_joint(monkeypatch) -> None:
    def trace(onsets: list[int], gain_rad: float) -> tuple[list[str], dict]:
        ticks = 1600
        ff = _ramp_ff(ticks, onsets, 17.5)
        q = np.zeros((ticks, 2))
        for n, onset in enumerate(onsets):
            sign = 1.0 if n % 2 == 0 else -1.0
            t = np.arange(ticks - onset)
            q[onset:, 0] += sign * 0.04 * (1.0 - np.exp(-t / 10.0))
            q[onset:, 1] += sign * gain_rad * (1.0 - np.exp(-t / 10.0))
        data = {"q": q, "tau_out": np.ones((ticks, 2)), "cmd_ff": np.stack([ff, np.zeros(ticks)], axis=1),
                "cmd_fbg_u32": np.zeros((ticks, 2))}
        return ["right_arm_3", "right_arm_6"], data

    traces = {"c1": trace([400, 1200], 4e-3), "c2": trace([450, 1250], 4e-3), "g1": trace([300, 700], 4.4e-3)}
    monkeypatch.setattr(device_parity, "read_trace_arrays", lambda path: traces[str(path)])
    result = device_parity.step_sets({"cpu": [Path("c1"), Path("c2")], "gpu": [Path("g1")]}, "cpu",
                                     ["right_arm_3", "right_arm_6"], window=300)
    assert result["clock_joint"] == "right_arm_3"
    assert result["onsets"]["gpu"]["right_arm_6"] == [[299, 699]]  # right_arm_6 has no ramp of its own
    rows = {(r["joint"], r["step"]): r for r in result["rows"]}
    assert rows[("right_arm_3", 0)]["curve_max_diff_rel"] == pytest.approx(0.0, abs=1e-12)
    assert rows[("right_arm_6", 1)]["final"]["delta"] == pytest.approx(-0.4e-3, rel=1e-2)
    assert rows[("right_arm_6", 0)]["curve_max_diff_rel"] == pytest.approx(0.1, rel=2e-2)
    assert "| right_arm_6 | 2 | gpu |" in device_parity.steps_table(result, "x")


def test_step_sets_refuse_runs_with_different_step_counts(monkeypatch) -> None:
    def trace(onsets):
        ff = _ramp_ff(1600, onsets, 17.5)
        return ["right_arm_3"], {"q": np.zeros((1600, 1)), "tau_out": np.zeros((1600, 1)), "cmd_ff": ff[:, None],
                                 "cmd_fbg_u32": np.zeros((1600, 1))}

    traces = {"a": trace([400, 1200]), "b": trace([400])}
    monkeypatch.setattr(device_parity, "read_trace_arrays", lambda path: traces[str(path)])
    with pytest.raises(device_parity.InputError, match="numbers of steps"):
        device_parity.step_sets({"cpu": [Path("a")], "gpu": [Path("b")]}, "cpu", ["right_arm_3"], window=300)
    result = device_parity.step_sets({"cpu": [Path("a")], "gpu": [Path("b")]}, "cpu", ["right_arm_3"], window=300,
                                     max_steps=1)
    assert len(result["rows"]) == 1


# --- held torque ---------------------------------------------------------------------------------------------------


def test_hold_window_is_the_end_of_the_last_long_whole_body_rest() -> None:
    cmd = np.zeros((2000, 2))
    cmd[300:, 0] = 0.1  # joint 0 steps at 300
    cmd[1500:, 1] = 0.2  # joint 1 steps at 1500: the rest 300..1500 ends there
    assert device_parity.hold_window(cmd, window=500, settle=200) == (1000, 1500)
    assert device_parity.hold_window(cmd[:1400], window=500, settle=200) == (900, 1400)
    assert device_parity.hold_window(cmd[:900], window=500, settle=200) is None  # 600 ticks are too short


def test_hold_sets_compare_the_median_held_torque(monkeypatch) -> None:
    def trace(hold_tau: float, step: int) -> tuple[list[str], dict]:
        ticks = step + 300  # too short a rest after the step: the window ends at the step
        cmd = np.zeros((ticks, 2))
        cmd[step:, 1] = 0.1  # the neighbour moves at `step`: the rest ends there for both joints
        tau = np.full((ticks, 2), 50.0)
        tau[step - 500:step, 0] = hold_tau
        tau[step - 2, 0] = 1e3  # one spike: the median ignores it, the mean does not
        return ["torso_0", "torso_1"], {"cmd_target": cmd, "tau_out": tau, "q": np.zeros((ticks, 2))}

    traces = {"c1": trace(-13.0, 1000), "c2": trace(-13.2, 1100), "g1": trace(-1.0, 900)}
    monkeypatch.setattr(device_parity, "read_trace_arrays", lambda path: traces[str(path)])
    result = device_parity.hold_sets({"cpu": [Path("c1"), Path("c2")], "gpu": [Path("g1")]}, "cpu", ["torso_0"])
    rows = {row["set"]: row for row in result["rows"]}
    assert rows["cpu"]["tau_median"] == pytest.approx(-13.1)
    assert rows["cpu"]["tau_median_spread"] == pytest.approx(0.2)
    assert rows["cpu"]["tau_mean"] > rows["cpu"]["tau_median"] + 1.0
    assert rows["gpu"]["delta"] == pytest.approx(12.1)
    assert not rows["gpu"]["within_2x_base_spread"]
    assert rows["gpu"]["windows"] == [[400, 900]]
    assert "| torso_0 | gpu | 1 | -1.0 (0.00) |" in device_parity.hold_table(result, "x")


def test_hold_refuses_runs_without_a_rest(monkeypatch) -> None:
    cmd = np.linspace(0.0, 1.0, 1600)[:, None]
    monkeypatch.setattr(device_parity, "read_trace_arrays",
                        lambda path: (["torso_0"], {"cmd_target": cmd, "tau_out": np.zeros((1600, 1)),
                                                    "q": np.zeros((1600, 1))}))
    assert device_parity.main(["hold", "--set", "cpu=a", "--base", "cpu", "--joint", "torso_0"]) == 3
