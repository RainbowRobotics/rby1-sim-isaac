# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""replay_compare.py (L2 gate) and replay_determinism.py analyze/run on synthetic replay logs (P0.07)."""
from __future__ import annotations

import hashlib
import json
import math

import pytest

import rbylog
import replay_compare
import replay_determinism
from conftest import state_packet
from rbylog import Direction

DOF = 24
TICKS = 6
L2 = {"enhanced_determinism": True, "num_threads": 4}


def _write_master(tmp_path, device="cpu", name="a_cpu_strict_G2.rbylog"):
    header = rbylog.base_header(
        "record", model="a", physics_device=device, strict_start=True, complete=True, dt=0.002,
        scenario={"name": "G2", "sha256": "0" * 64}, env={"ROBOT_MODEL_NAME": "A"},
    )
    writer = rbylog.RbylogWriter(header)
    for tick in range(TICKS):
        writer.append(Direction.STATE, tick, tick, state_packet(DOF, 0.002 * (tick + 1), 0.1 * tick))
    path = writer.write(tmp_path / name, compression="none")
    return path, hashlib.sha256(path.read_bytes()).hexdigest()


_APPLIED_AS_REQUESTED = object()


def _write_replay(path, master_sha, device="cpu", offset=0.0, from_tick=TICKS, ticks=TICKS, physx=None,
                  applied=_APPLIED_AS_REQUESTED, **header_keys):
    physx = physx or L2
    header = rbylog.base_header(
        "replay-plant", model="a", physics_device=device, replay_of=master_sha, dt=0.002,
        env={"ROBOT_MODEL_NAME": "A", "RBY1_REALTIME": "0"}, physx=physx,
        physx_applied=physx if applied is _APPLIED_AS_REQUESTED else applied,
        source_commit="4bb8828", sources={"src/simulation.py": "a" * 40}, codec={"file": "udp_protocol.py",
                                                                                 "sha256": "c" * 64},
    )
    header.update(header_keys)
    writer = rbylog.RbylogWriter(header)
    for tick in range(ticks):
        value = 0.1 * tick + (offset if tick >= from_tick else 0.0)
        writer.append(Direction.STATE, tick, tick, state_packet(DOF, 0.002 * (tick + 1), value))
    path.parent.mkdir(parents=True, exist_ok=True)
    return writer.write(path, compression="none")


def _runs(tmp_path, master, sha, offsets, device="cpu", **kwargs):
    out_dir = tmp_path / "out"
    for k, offset in enumerate(offsets, start=1):
        _, plant, _ = replay_determinism.run_paths(out_dir, master, k)
        _write_replay(plant, sha, device=device, offset=offset, **kwargs)
    return out_dir


def _analyze(tmp_path, out_dir, master):
    gates, table = tmp_path / "gates.json", tmp_path / "table.md"
    rc = replay_determinism.main(["analyze", "--out-dir", str(out_dir), "--masters", str(master),
                                  "--gates", str(gates), "--table", str(table)])
    return rc, json.loads(gates.read_text()) if gates.exists() else None, table


def test_identical_cpu_runs_give_a_bitwise_gate(tmp_path):
    master, sha = _write_master(tmp_path)
    out_dir = _runs(tmp_path, master, sha, [0.0] * 5)
    rc, gates, table = _analyze(tmp_path, out_dir, master)
    assert rc == 0
    gate = gates["masters"][sha]
    assert gate == {"cell": "a/G2/cpu", "gate": "bitwise", "tolerance": None, "horizon_ticks": TICKS, "runs": 5,
                    "physx": L2, "provisional": False}
    result = json.loads((out_dir / replay_determinism.RESULT_NAME).read_text())["masters"][0]
    assert result["identical_runs"] == 5 and result["first_difference_tick"] is None
    assert result["vs_master"]["bitwise"] is True
    # The public files carry no paths and no state values (DEC-28).
    for text in (table.read_text(), json.dumps(gates)):
        assert str(tmp_path) not in text
    assert "| a/G2/cpu | 6 | 5 | 5 | 0 | 0 | 0 | 0 | - | yes | 0 | bitwise |" in table.read_text()


def test_cpu_spread_is_the_max_over_all_pairs_and_sets_the_tolerance(tmp_path):
    master, sha = _write_master(tmp_path)
    # Pairwise largest gap is between +2e-6 and -1e-6, i.e. 3e-6, which no single run shows against run 1.
    out_dir = _runs(tmp_path, master, sha, [0.0, 2e-6, -1e-6, 0.0, 0.0], from_tick=3)
    rc, gates, _ = _analyze(tmp_path, out_dir, master)
    assert rc == 0
    gate = gates["masters"][sha]
    assert gate["gate"] == "tolerance"
    assert gate["tolerance"]["position"] == pytest.approx(10 * 3e-6, rel=1e-9)
    assert gate["tolerance"]["current"] == replay_compare.TOLERANCE_FLOOR  # current = 0 * q in the fake packets
    result = json.loads((out_dir / replay_determinism.RESULT_NAME).read_text())["masters"][0]
    assert result["first_difference_tick"] == 3
    assert result["identical_runs"] == 3


def test_gpu_is_metric_only_even_when_identical(tmp_path):
    master, sha = _write_master(tmp_path, device="gpu", name="a_gpu_strict_G2.rbylog")
    out_dir = _runs(tmp_path, master, sha, [0.0] * 5, device="gpu")
    rc, gates, _ = _analyze(tmp_path, out_dir, master)
    assert rc == 0 and gates["masters"][sha]["gate"] == "metric_only"


def test_analyze_refuses_runs_of_different_profiles_or_short_runs(tmp_path):
    master, sha = _write_master(tmp_path)
    out_dir = _runs(tmp_path, master, sha, [0.0] * 4)
    _, plant, _ = replay_determinism.run_paths(out_dir, master, 5)
    _write_replay(plant, sha, physx={"enhanced_determinism": None, "num_threads": None})
    assert _analyze(tmp_path, out_dir, master)[0] == 4
    _write_replay(plant, sha, ticks=TICKS - 1)
    assert _analyze(tmp_path, out_dir, master)[0] == 4


@pytest.mark.parametrize("count", [1, 4])
def test_analyze_refuses_fewer_runs_than_the_plan_minimum(tmp_path, count):
    # One run has no pair: its spread would default to 0 and yield a bitwise gate that was never measured.
    master, sha = _write_master(tmp_path)
    out_dir = _runs(tmp_path, master, sha, [0.0] * count)
    rc, gates, _ = _analyze(tmp_path, out_dir, master)
    assert rc == 4 and gates is None


def test_analyze_min_runs_option(tmp_path):
    master, sha = _write_master(tmp_path)
    out_dir = _runs(tmp_path, master, sha, [0.0] * 3)
    gates = tmp_path / "gates.json"
    argv = ["analyze", "--out-dir", str(out_dir), "--masters", str(master), "--gates", str(gates)]
    assert replay_determinism.main([*argv, "--min-runs", "3"]) == 0
    assert json.loads(gates.read_text())["masters"][sha]["runs"] == 3
    with pytest.raises(SystemExit) as exc:
        replay_determinism.main([*argv, "--min-runs", "1"])
    assert exc.value.code == 2


def test_analyze_refuses_a_run_that_diverged_to_nan(tmp_path):
    master, sha = _write_master(tmp_path)
    out_dir = _runs(tmp_path, master, sha, [0.0, 0.0, math.nan, 0.0, 0.0], from_tick=4)
    assert _analyze(tmp_path, out_dir, master)[0] == 4
    with pytest.raises(ValueError, match="non-finite"):
        replay_compare.tolerance_from_spread({"position": math.nan})


def test_analyze_default_master_glob_skips_g8(tmp_path):
    masters_dir = tmp_path / "masters"
    masters_dir.mkdir()
    for name in ("a_cpu_strict_G1.rbylog", "a_cpu_strict_G7.rbylog", "a_cpu_strict_G8.rbylog", "a_cpu_G1.rbylog"):
        (masters_dir / name).touch()
    assert sorted(p.name for p in masters_dir.glob(replay_determinism.DEFAULT_MASTER_GLOB)) == [
        "a_cpu_strict_G1.rbylog", "a_cpu_strict_G7.rbylog"]


def _gates_file(tmp_path, sha, gate, tolerance=None, horizon=TICKS, physx=L2, runs=5, cell="a/G2/cpu"):
    path = tmp_path / "l2_gates.json"
    path.write_text(json.dumps({"schema": replay_compare.GATES_SCHEMA, "masters": {sha: {
        "cell": cell, "gate": gate, "tolerance": tolerance, "horizon_ticks": horizon, "physx": physx,
        "runs": runs}}}))
    return path


def test_compare_bitwise_gate(tmp_path):
    master, sha = _write_master(tmp_path)
    ref = _write_replay(tmp_path / "ref.plant.rbylog", sha)
    same = _write_replay(tmp_path / "same.plant.rbylog", sha)
    off = _write_replay(tmp_path / "off.plant.rbylog", sha, offset=1e-15, from_tick=5)
    gates = _gates_file(tmp_path, sha, "bitwise")
    assert replay_compare.main([str(ref), str(same), "--gates", str(gates)]) == 0
    assert replay_compare.main([str(ref), str(off), "--gates", str(gates)]) == 4


def test_compare_tolerance_gate_and_horizon(tmp_path):
    master, sha = _write_master(tmp_path)
    ref = _write_replay(tmp_path / "ref.plant.rbylog", sha)
    near = _write_replay(tmp_path / "near.plant.rbylog", sha, offset=1e-7, from_tick=2)
    far = _write_replay(tmp_path / "far.plant.rbylog", sha, offset=1e-3, from_tick=4)
    short = _write_replay(tmp_path / "short.plant.rbylog", sha, ticks=TICKS - 1)
    tol = {"position": 1e-6, "velocity": 1e-6, "current": 1e-9, "torque": 1e-5}
    gates = _gates_file(tmp_path, sha, "tolerance", tol)
    assert replay_compare.main([str(ref), str(near), "--gates", str(gates)]) == 0
    assert replay_compare.main([str(ref), str(far), "--gates", str(gates)]) == 4
    assert replay_compare.main([str(ref), str(short), "--gates", str(gates)]) == 4
    # A horizon that ends before the divergence passes.
    assert replay_compare.main([str(ref), str(far), "--gates", str(_gates_file(tmp_path, sha, "tolerance", tol, 4))]) == 0


def test_compare_tolerance_gate_fails_a_nan_rerun(tmp_path, capsys):
    # NaN > tol is False; the gate must not read a diverged run as a pass.
    master, sha = _write_master(tmp_path)
    ref = _write_replay(tmp_path / "ref.plant.rbylog", sha)
    nan = _write_replay(tmp_path / "nan.plant.rbylog", sha, offset=math.nan, from_tick=3)
    tol = {"position": 1.0, "velocity": 1.0, "current": 1.0, "torque": 1.0}
    assert replay_compare.main([str(ref), str(nan), "--gates", str(_gates_file(tmp_path, sha, "tolerance", tol))]) == 4
    assert "nan is not <= tol" in capsys.readouterr().out


def test_compare_refuses_what_is_not_comparable(tmp_path):
    master, sha = _write_master(tmp_path)
    ref = _write_replay(tmp_path / "ref.plant.rbylog", sha)
    other_master = _write_replay(tmp_path / "x.plant.rbylog", "ff" * 32)
    other_profile = _write_replay(tmp_path / "y.plant.rbylog", sha, physx={"enhanced_determinism": None,
                                                                          "num_threads": None})
    gates = _gates_file(tmp_path, sha, "bitwise")
    assert replay_compare.main([str(ref), str(other_master), "--gates", str(gates)]) == 4
    assert replay_compare.main([str(ref), str(other_profile), "--gates", str(gates)]) == 4
    # No gate for the master, or a gate measured with another PhysX profile.
    assert replay_compare.main([str(ref), str(ref), "--gates", str(_gates_file(tmp_path, "00" * 32, "bitwise"))]) == 4
    assert replay_compare.main([str(ref), str(ref), "--gates", str(
        _gates_file(tmp_path, sha, "bitwise", physx={"enhanced_determinism": None, "num_threads": None}))]) == 4
    assert replay_compare.main([str(ref), str(tmp_path / "missing"), "--gates", str(gates)]) == 3


@pytest.mark.parametrize("applied", [{}, None, {"enhanced_determinism": False, "num_threads": 4},
                                     {"enhanced_determinism": True, "num_threads": 8}])
def test_compare_refuses_a_profile_the_engine_did_not_apply(tmp_path, applied):
    master, sha = _write_master(tmp_path)
    ref = _write_replay(tmp_path / "ref.plant.rbylog", sha)
    unapplied = _write_replay(tmp_path / "u.plant.rbylog", sha, applied=applied)
    gates = _gates_file(tmp_path, sha, "bitwise")
    assert replay_compare.main([str(ref), str(unapplied), "--gates", str(gates)]) == 4
    assert replay_compare.main([str(unapplied), str(ref), "--gates", str(gates)]) == 4


def test_compare_refuses_a_gate_of_too_few_runs_or_another_device(tmp_path):
    master, sha = _write_master(tmp_path)
    ref = _write_replay(tmp_path / "ref.plant.rbylog", sha)
    assert replay_compare.main([str(ref), str(ref), "--gates", str(_gates_file(tmp_path, sha, "bitwise", runs=1))]) == 4
    no_runs = tmp_path / "no_runs.json"
    gates = json.loads(_gates_file(tmp_path, sha, "bitwise").read_text())
    del gates["masters"][sha]["runs"]
    no_runs.write_text(json.dumps(gates))
    assert replay_compare.main([str(ref), str(ref), "--gates", str(no_runs)]) == 4
    # A CPU master replayed on GPU (declared cross-device) must not get the CPU bitwise gate, nor the reverse.
    gpu_a = _write_replay(tmp_path / "g1.plant.rbylog", sha, device="gpu")
    gpu_b = _write_replay(tmp_path / "g2.plant.rbylog", sha, device="gpu", offset=1.0, from_tick=1)
    assert replay_compare.main([str(gpu_a), str(gpu_b), "--gates", str(_gates_file(tmp_path, sha, "bitwise"))]) == 4
    cpu_far = _write_replay(tmp_path / "far.plant.rbylog", sha, offset=1.0, from_tick=1)
    gpu_gate = _gates_file(tmp_path, sha, "metric_only", cell="a/G2/gpu")
    assert replay_compare.main([str(ref), str(cpu_far), "--gates", str(gpu_gate)]) == 4


def test_compare_gpu_master_without_a_gate_is_metric_only(tmp_path, capsys):
    master, sha = _write_master(tmp_path, device="gpu", name="a_gpu_strict_G3.rbylog")
    ref = _write_replay(tmp_path / "ref.plant.rbylog", sha, device="gpu")
    far = _write_replay(tmp_path / "far.plant.rbylog", sha, device="gpu", offset=1.0, from_tick=1)
    empty = _gates_file(tmp_path, "00" * 32, "bitwise")
    assert replay_compare.main([str(ref), str(far), "--gates", str(empty), "--json"]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["gate"] == "metric_only" and result["difference"]["max_abs"]["position"] == pytest.approx(1.0)
    assert any("no measured gate" in r for r in result["reasons"])
    # A CPU master without a gate still fails.
    cpu = _write_replay(tmp_path / "cpu.plant.rbylog", sha)
    assert replay_compare.main([str(cpu), str(cpu), "--gates", str(empty)]) == 4


@pytest.mark.parametrize(("key", "value"), [
    ("sources", {"src/simulation.py": "b" * 40, "src/rby1_sim/link.py": "d" * 40}),
    ("codec", {"file": "rt_protocol.py", "sha256": "e" * 64}),
    ("source_commit", "e908d13"),
    ("image", {"ref": "x", "digest": "sha256:" + "1" * 64}),
])
def test_compare_plant_change_needs_the_flag_and_is_reported(tmp_path, capsys, key, value):
    master, sha = _write_master(tmp_path)
    ref = _write_replay(tmp_path / "ref.plant.rbylog", sha)
    changed = _write_replay(tmp_path / "p1.plant.rbylog", sha, **{key: value})
    gates = str(_gates_file(tmp_path, sha, "bitwise"))
    assert replay_compare.main([str(ref), str(changed), "--gates", gates]) == 4
    assert "--allow-plant-change" in capsys.readouterr().err
    assert replay_compare.main([str(ref), str(changed), "--gates", gates, "--allow-plant-change", "--json"]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["passed"] and result["plant_changes"]
    assert all(line.startswith(key) for line in result["plant_changes"])


@pytest.mark.parametrize(("key", "value"), [
    ("model", "m"), ("dt", 0.001), ("gripper", {"enabled": True, "name": "rb_gripper"}),
    ("env", {"ROBOT_MODEL_NAME": "A", "RBY1_REALTIME": "0", "RBY1_SERVO_PROFILE": "delayed"}),
])
def test_compare_plant_change_flag_does_not_cover_the_experiment(tmp_path, key, value):
    master, sha = _write_master(tmp_path)
    ref = _write_replay(tmp_path / "ref.plant.rbylog", sha)
    other = _write_replay(tmp_path / "o.plant.rbylog", sha, **{key: value})
    gates = str(_gates_file(tmp_path, sha, "bitwise"))
    assert replay_compare.main([str(ref), str(other), "--gates", gates, "--allow-plant-change"]) == 4


def test_compare_metric_only_reports_and_passes(tmp_path, capsys):
    master, sha = _write_master(tmp_path)
    ref = _write_replay(tmp_path / "ref.plant.rbylog", sha)
    far = _write_replay(tmp_path / "far.plant.rbylog", sha, offset=1.0, from_tick=1)
    assert replay_compare.main([str(ref), str(far), "--gates", str(_gates_file(tmp_path, sha, "metric_only"))]) == 0
    assert "metric only" in capsys.readouterr().out


def test_run_refuses_an_out_dir_in_the_repository_and_missing_consent(tmp_path):
    master, _ = _write_master(tmp_path)
    inside = replay_determinism.REPO / "tests" / "golden" / "never_written"
    assert replay_determinism.main(["run", str(master), "--out-dir", str(inside), "--accept-nvidia-eula"]) == 3
    assert not inside.exists()
    assert replay_determinism.main(["run", str(master), "--out-dir", str(tmp_path / "o")]) == 3


def test_run_hands_the_profile_to_the_harness_and_resumes(tmp_path, monkeypatch):
    master, _ = _write_master(tmp_path)
    calls = []

    class FakePopen:
        def __init__(self, command, stdout, stderr):
            calls.append(command)
            out = command[command.index("--out") + 1]
            open(out.removesuffix(".rbylog") + ".plant.rbylog", "wb").close()

        def wait(self):
            return 0

    monkeypatch.setattr(replay_determinism.subprocess, "Popen", FakePopen)
    out_dir = tmp_path / "o"
    argv = ["run", str(master), "--out-dir", str(out_dir), "--runs", "3", "--parallel", "2", "--accept-nvidia-eula",
            "--lock", str(tmp_path / "gpu.lock"), "--physx-threads", "1", "--skip-existing"]
    assert replay_determinism.main(argv) == 0
    assert len(calls) == 3
    assert calls[0][1:3] == ["replay", str(master)]
    assert calls[0][calls[0].index("--physx-profile") + 1] == "l2"
    assert calls[0][calls[0].index("--physx-threads") + 1] == "1"
    assert replay_determinism.main(argv) == 0 and len(calls) == 3  # every plant log exists: nothing reruns
    assert len((out_dir / "runs.jsonl").read_text().splitlines()) == 3
