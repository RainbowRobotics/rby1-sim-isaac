# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Offline checks of the P3.16 acceptance tools: input alignment, comparison verdicts, band rule, session wrapper,
result tables."""
from __future__ import annotations

import fcntl
import json
import types
from pathlib import Path

import numpy as np
import pytest

import acceptance
import closed_loop
import golden_format
import mujoco_reset
import sdk_smoke
import summarize
import traced_session
from cli_host import RELEASE_TEXT
from rby1_sim import release
from rby1_sim.cli import isolation, session
from rby1_sim.cli.main import build_parser
from rby1_sim.common.compile_wait import launcher_hang_limit_s

DOF = 26


def _write(stem: Path, schema: str, columns: dict[str, np.ndarray], extra: dict | None = None) -> None:
    ticks = len(next(iter(columns.values())))
    specs = [golden_format.Column(name, values.reshape(ticks, -1).shape[1], "-") for name, values in columns.items()]
    header = {"schema": schema, "schema_version": "1.0", **(extra or {})}
    golden_format.write_vector(stem, header, specs, columns, ticks, {})


def _torque_stream(tmp_path: Path, rows: int) -> Path:
    tau = np.arange(rows * DOF, dtype=np.float64).reshape(rows, DOF)
    stem = tmp_path / "x.torque"
    _write(stem, acceptance.TORQUE_SCHEMA, {"tick": np.arange(rows, dtype=np.float64), "tau_drive": tau,
                                             "tau_out": tau},
           {"master": {"file": "x.rbylog", "sha256": "0" * 64}, "friction_model": "engine", "provisional": True})
    return stem


def test_torque_input_is_the_torque_stream_as_is(tmp_path) -> None:
    stem = _torque_stream(tmp_path, 5)
    tau, meta = acceptance.torque_sequence(Path(f"{stem}.json"), None)
    _, data = golden_format.read_vector(stem, schema=acceptance.TORQUE_SCHEMA)
    assert np.array_equal(tau, data["tau_out"])
    assert meta["source"] == "torque_stream"


def test_core_trace_rows_follow_torque_row_zero(tmp_path) -> None:
    # Core tick k is T row k + 1 (p0_replay_table.py); T row 0, the step before state 0, has no Core tick.
    stem = _torque_stream(tmp_path, 5)
    core = -np.ones((4, DOF))
    trace = tmp_path / "x.trace"
    _write(trace, acceptance.TRACE_SCHEMA, {"tick": np.arange(4, dtype=np.float64), "tau_out": core},
           {"variant": "replay-table"})
    tau, meta = acceptance.torque_sequence(Path(f"{stem}.json"), Path(f"{trace}.json"))
    _, data = golden_format.read_vector(stem, schema=acceptance.TORQUE_SCHEMA)
    assert tau.shape == (5, DOF)
    assert np.array_equal(tau[0], data["tau_out"][0])
    assert np.array_equal(tau[1:], core)
    assert meta["source"] == "core_replay_table"


class _FakeStates:
    """The part of replay_compare.States that compare_states reads."""

    def __init__(self, q: np.ndarray, tau: np.ndarray, header: dict):
        self.header = header
        self.payloads = [b""] * len(q)
        self._fields = {"position": q, "torque": tau, "velocity": np.zeros_like(q), "current": np.zeros_like(q)}

    def field(self, name: str, horizon: int) -> np.ndarray:
        return self._fields[name][:horizon]


# What torque_replay_plant.py reads back from the engine for the default profile (values of this host's runs).
ENGINE_PHYSX = {"enhanced_determinism": False, "num_threads": 8}
MASTER_META = {"physics_device": "cpu", "physx": {"enhanced_determinism": None, "num_threads": None},
               "physx_applied": ENGINE_PHYSX}
L2_PHYSX = {"enhanced_determinism": True, "num_threads": 4}
L2_META = {"physics_device": "cpu", "physx": L2_PHYSX, "physx_applied": L2_PHYSX}


def _replay(tmp_path: Path, q: np.ndarray, tau: np.ndarray, fault: bool = False, meta: dict | None = None) -> Path:
    path = tmp_path / "r.npz"
    # state 0 of the replay is the reset pose before the step of T row 0
    np.savez(path, q=np.vstack([np.zeros(DOF), q]), dq=np.zeros((len(q) + 1, DOF)),
             tau=np.vstack([np.zeros(DOF), tau]), meta=np.array(json.dumps({**(meta or MASTER_META), "fault": fault})))
    return path


def _master(tmp_path: Path) -> Path:
    master = tmp_path / "m.rbylog"
    master.write_bytes(b"master")
    return master


def _l2_gate(cell: str) -> tuple[str, dict]:
    gates = acceptance.replay_compare.load_gates(acceptance.replay_compare.DEFAULT_GATES)["masters"]
    return next((sha, gate) for sha, gate in gates.items() if gate["cell"] == cell)


def _s_ref_header(cell: str, model: str) -> dict:
    sha, gate = _l2_gate(cell)
    return {"kind": "replay-plant", "model": model, "replay_of": sha, "physics_device": cell.rsplit("/", 1)[-1],
            "physx": gate["physx"], "physx_applied": gate["physx"]}


@pytest.mark.parametrize("wheel_delta, body_delta, body_ok, strict_ok", [
    (0.0, 0.0, True, True),
    (4.4e-17, 0.0, True, False),    # wheel multi-turn bookkeeping: body verdict passes, strict does not
    (2e-9, 0.0, False, False),      # beyond the 1e-9 rad floor
    (0.0, 1e-15, False, False),     # any body difference fails the bitwise gate
])
def test_compare_states_verdicts(tmp_path, monkeypatch, wheel_delta, body_delta, body_ok, strict_ok) -> None:
    rng = np.random.default_rng(1)
    q_ref, tau_ref = rng.normal(size=(10, DOF)), rng.normal(size=(10, DOF))
    q_run = q_ref.copy()
    q_run[:, 0] += wheel_delta
    q_run[:, 10] += body_delta
    reference = _FakeStates(q_ref, tau_ref, {"kind": None, "model": "m_v1.3", "physics_device": "cpu"})
    monkeypatch.setattr(acceptance.replay_compare, "read_states", lambda path: reference)
    result = acceptance.compare_states(_replay(tmp_path, q_run, tau_ref), _master(tmp_path),
                                       acceptance.replay_compare.DEFAULT_GATES)
    assert result["gate"] == "bitwise"
    assert result["body"]["passed"] is body_ok
    assert result["strict"]["passed"] is strict_ok


def test_compare_states_fails_a_faulted_or_short_replay(tmp_path, monkeypatch) -> None:
    q, tau = np.ones((10, DOF)), np.ones((10, DOF))
    monkeypatch.setattr(acceptance.replay_compare, "read_states",
                        lambda path: _FakeStates(q, tau, {"kind": None, "model": "a", "physics_device": "cpu"}))
    faulted = acceptance.compare_states(_replay(tmp_path, q[:6], tau[:6], True), _master(tmp_path),
                                        acceptance.replay_compare.DEFAULT_GATES)
    assert not faulted["passed"]
    assert any("FAULT" in reason for reason in faulted["body"]["reasons"])
    assert any("only 6 of 10" in reason for reason in faulted["body"]["reasons"])


def test_metric_only_gate_still_fails_a_faulted_short_replay(tmp_path, monkeypatch) -> None:
    # A GPU S_ref: the field differences are reported only, but a FAULT or a short replay is no experiment at all.
    q, tau = np.ones((10, DOF)), np.ones((10, DOF))
    header = _s_ref_header("a/G2/gpu", "a")
    monkeypatch.setattr(acceptance.replay_compare, "read_states", lambda path: _FakeStates(q, tau, header))
    meta = {**L2_META, "physics_device": "gpu"}
    result = acceptance.compare_states(_replay(tmp_path, q[:3] + 1.0, tau[:3], True, meta), _master(tmp_path),
                                       acceptance.replay_compare.DEFAULT_GATES)
    assert result["metric_only"]
    assert not result["passed"] and not result["strict"]["passed"]
    assert any("FAULT" in reason for reason in result["body"]["reasons"])
    assert any("only 3 of 10" in reason for reason in result["body"]["reasons"])


def test_metric_only_gate_reports_field_differences_without_failing(tmp_path, monkeypatch) -> None:
    q, tau = np.ones((10, DOF)), np.ones((10, DOF))
    header = _s_ref_header("a/G2/gpu", "a")
    monkeypatch.setattr(acceptance.replay_compare, "read_states", lambda path: _FakeStates(q, tau, header))
    result = acceptance.compare_states(_replay(tmp_path, q + 1e-3, tau, meta={**L2_META, "physics_device": "gpu"}),
                                       _master(tmp_path), acceptance.replay_compare.DEFAULT_GATES)
    assert result["passed"] and result["strict"]["passed"]
    assert result["fields"]["position"]["max_abs"] > 0.0


@pytest.mark.parametrize("meta, reason", [
    ({**L2_META, "physics_device": "gpu"}, "physics"),
    (MASTER_META, "PhysX"),
    ({**L2_META, "physx_applied": None}, "not applied"),
])
def test_s_ref_gate_needs_the_gate_plant_configuration(tmp_path, monkeypatch, meta, reason) -> None:
    rng = np.random.default_rng(2)
    q, tau = rng.normal(size=(10, DOF)), rng.normal(size=(10, DOF))
    header = _s_ref_header("a/G2/cpu", "a")
    monkeypatch.setattr(acceptance.replay_compare, "read_states", lambda path: _FakeStates(q, tau, header))
    result = acceptance.compare_states(_replay(tmp_path, q, tau, meta=meta), _master(tmp_path),
                                       acceptance.replay_compare.DEFAULT_GATES)
    assert result["gate"] == "bitwise"
    assert not result["passed"]
    assert any(reason in r for r in result["body"]["reasons"])


@pytest.mark.parametrize("applied, reason", [
    (None, "not read back from the engine"),
    ({}, "not read back from the engine"),
    ({"enhanced_determinism": None, "num_threads": 8}, "no value for enhanced_determinism"),
])
def test_a_default_profile_replay_needs_the_engine_confirmation(tmp_path, monkeypatch, applied, reason) -> None:
    """The L4 replays before wave 8 wrote physx_applied = null for the master profile and still passed."""
    rng = np.random.default_rng(4)
    q, tau = rng.normal(size=(10, DOF)), rng.normal(size=(10, DOF))
    monkeypatch.setattr(acceptance.replay_compare, "read_states",
                        lambda path: _FakeStates(q, tau, {"kind": None, "model": "m_v1.3", "physics_device": "cpu"}))
    meta = {**MASTER_META, "physx_applied": applied}
    result = acceptance.compare_states(_replay(tmp_path, q, tau, meta=meta), _master(tmp_path),
                                       acceptance.replay_compare.DEFAULT_GATES)
    assert result["gate"] == "bitwise" and not result["passed"] and not result["strict"]["passed"]
    assert any(reason in r for r in result["body"]["reasons"])
    confirmed = acceptance.compare_states(_replay(tmp_path, q, tau), _master(tmp_path),
                                          acceptance.replay_compare.DEFAULT_GATES)
    assert confirmed["passed"], confirmed["body"]["reasons"]


def test_s_ref_gate_passes_an_identical_replay_with_the_gate_configuration(tmp_path, monkeypatch) -> None:
    rng = np.random.default_rng(3)
    q, tau = rng.normal(size=(10, DOF)), rng.normal(size=(10, DOF))
    header = _s_ref_header("a/G2/cpu", "a")
    monkeypatch.setattr(acceptance.replay_compare, "read_states", lambda path: _FakeStates(q, tau, header))
    result = acceptance.compare_states(_replay(tmp_path, q, tau, meta=L2_META), _master(tmp_path),
                                       acceptance.replay_compare.DEFAULT_GATES)
    assert result["passed"] and result["strict"]["passed"], result["body"]["reasons"]


def test_an_empty_replay_is_an_input_error(tmp_path, monkeypatch, capsys) -> None:
    # A refused HELLO leaves the plant with no states; that must be exit 3, not a NumPy traceback.
    q = np.ones((10, DOF))
    monkeypatch.setattr(acceptance.replay_compare, "read_states",
                        lambda path: _FakeStates(q, q, {"kind": None, "model": "a", "physics_device": "cpu"}))
    replay = tmp_path / "empty.npz"
    np.savez(replay, q=np.array([]), dq=np.array([]), tau=np.array([]),
             meta=np.array(json.dumps({"fault": False, "hello_refused": "HELLO not accepted"})))
    with pytest.raises(acceptance.InputError, match="no states"):
        acceptance.compare_states(replay, _master(tmp_path), acceptance.replay_compare.DEFAULT_GATES)
    assert acceptance.main(["compare-states", str(replay), str(_master(tmp_path))]) == 3


def _run(label: str, onset: int, error: float, ticks: int = 400) -> closed_loop.Run:
    names = ("right_arm_3", "right_arm_6", "torso_1")
    q_cmd = np.zeros((ticks, 3))
    q_cmd[onset:, 0] = -0.5 - np.linspace(0.0, 0.5, ticks - onset)  # a step, then a ramp
    q = q_cmd.copy()
    q[onset:, 0] -= error
    tau = np.zeros((ticks, 3))
    tau[onset:, 0] = 10.0 + 1e3 * error  # the torque follows the tracking error
    return closed_loop.Run(label, q, q_cmd, names, tau)


def test_band_aligns_on_the_command_onset(monkeypatch) -> None:
    runs = {"p0a": _run("p0a", 20, 1e-3), "p0b": _run("p0b", 35, 1.02e-3), "p0c": _run("p0c", 50, 0.99e-3),
            "p3": _run("p3", 27, 1.01e-3)}
    monkeypatch.setattr(closed_loop, "read_run", lambda path: runs[str(path)])
    result = closed_loop.band([Path("p0a"), Path("p0b"), Path("p0c")], [Path("p3")])
    assert result["onsets"] == {"p0a": 20, "p0b": 35, "p0c": 50, "p3": 27}
    assert result["moving_joints"] == ["right_arm_3"]
    assert result["passed"]
    torque = result["torque"]
    assert not torque["gated"]
    assert {(row["joint"], row["metric"]) for row in torque["rows"]} == {("right_arm_3", "tau_rms"),
                                                                       ("right_arm_3", "tau_max")}
    assert all(row["inside_min_max"] for row in torque["rows"])


def test_torque_outside_the_spread_is_reported_not_gated(monkeypatch) -> None:
    runs = {"p0a": _run("p0a", 20, 1e-8), "p0b": _run("p0b", 20, 1e-8), "p3": _run("p3", 20, 3e-8)}
    runs["p3"].tau[20:, 0] += 1.0
    monkeypatch.setattr(closed_loop, "read_run", lambda path: runs[str(path)])
    result = closed_loop.band([Path("p0a"), Path("p0b")], [Path("p3")])
    assert result["passed"]  # the tracking verdict alone
    assert not result["torque"]["strict"]["passed"]


def test_band_fails_a_run_outside_the_floor(monkeypatch) -> None:
    runs = {"p0a": _run("p0a", 20, 1e-3), "p0b": _run("p0b", 20, 1e-3), "p3": _run("p3", 20, 2e-3)}
    monkeypatch.setattr(closed_loop, "read_run", lambda path: runs[str(path)])
    result = closed_loop.band([Path("p0a"), Path("p0b")], [Path("p3")])
    assert not result["passed"]
    assert not result["strict"]["passed"]


def test_band_floor_ignores_numerical_noise(monkeypatch) -> None:
    runs = {"p0a": _run("p0a", 20, 1e-8), "p0b": _run("p0b", 20, 1e-8), "p3": _run("p3", 20, 3e-8)}
    monkeypatch.setattr(closed_loop, "read_run", lambda path: runs[str(path)])
    result = closed_loop.band([Path("p0a"), Path("p0b")], [Path("p3")])
    assert result["passed"]
    assert not result["strict"]["passed"]


def test_band_refuses_repeated_run_labels(monkeypatch) -> None:
    runs = {"p0a": _run("p0a", 20, 1e-3), "r1": _run("trace", 20, 1e-3), "r2": _run("trace", 40, 1e-3)}
    monkeypatch.setattr(closed_loop, "read_run", lambda path: runs[str(path)])
    with pytest.raises(ValueError, match="unique"):
        closed_loop.band([Path("p0a")], [Path("r1"), Path("r2")])


def test_trace_label_names_the_run_directory(tmp_path, monkeypatch) -> None:
    header = {"ext": {"joint_names": ["right_arm_3"]}}
    data = {"q": np.zeros((3, 1)), "cmd_present": np.ones((3, 1)), "cmd_target": np.zeros((3, 1)),
            "tau_out": np.zeros((3, 1))}
    monkeypatch.setattr(closed_loop.golden_format, "read_vector", lambda stem, schema: (header, data))
    assert closed_loop.read_trace(tmp_path / "m_v1.3_G2_cmp_r2" / "trace.json").label == "m_v1.3_G2_cmp_r2/trace"


def test_trace_torque_is_shifted_to_the_state_it_produced(tmp_path, monkeypatch) -> None:
    # Core's tau_out of tick k drives the step to state k + 1, which is where a plant reports it (P0's torque).
    header = {"ext": {"joint_names": ["right_arm_3"]}}
    data = {"q": np.zeros((3, 1)), "cmd_present": np.ones((3, 1)), "cmd_target": np.zeros((3, 1)),
            "tau_out": np.array([[1.0], [2.0], [3.0]])}
    monkeypatch.setattr(closed_loop.golden_format, "read_vector", lambda stem, schema: (header, data))
    tau = closed_loop.read_trace(tmp_path / "r" / "trace.json").tau
    assert np.isnan(tau[0, 0])
    assert tau[1:, 0].tolist() == [1.0, 2.0]


def _launch(tmp_path: Path) -> isolation.SessionLaunch:
    args = build_parser().parse_args(["run", "--headless", "--model", "m_v1.3", "--session", "s1",
                                      "--sdk-port", "50651"])
    env = {"HOME": str(tmp_path)}
    plan = session.plan_session("run", args, env, release.parse(RELEASE_TEXT, "release.toml"), "linux")
    return isolation.plan_launch(plan, env, "engine:local")


def test_traced_launch_mounts_the_trace_and_traces_core(tmp_path) -> None:
    plain = _launch(tmp_path)
    plan = traced_session.traced(lambda *a, **k: plain, tmp_path / "out", "run1", ('{"protection":{"enabled":false}}',))
    launch = plan()
    args = launch.run_args()
    image_at = args.index("engine:local")
    assert args[image_at + 1:] == plain.plant_args()  # the plant is unchanged
    assert args[image_at - 2:image_at] == ["--mount", f"type=bind,src={tmp_path / 'out'},dst=/run/rby1-sim/trace"]
    assert launch.core_exec_args() == [*plain.core_exec_args(), "--control-override",
                                       '{"protection":{"enabled":false}}', "--servo-trace",
                                       "/run/rby1-sim/trace/run1"]


def test_untraced_launch_changes_only_the_core_overrides(tmp_path) -> None:
    plain = _launch(tmp_path)
    launch = traced_session.traced(lambda *a, **k: plain, None, "trace")()
    assert launch.run_args() == plain.run_args()
    assert launch.core_exec_args() == plain.core_exec_args()


@pytest.mark.parametrize("address", ["127.0.0.1:50051", "0.0.0.0:50681", "127.0.0.1:50660", "127.0.0.1:50669",
                                     "127.0.0.1:50670", "127.0.0.1:50691", "localhost:50651"])
def test_sdk_smoke_refuses_other_addresses(address) -> None:
    with pytest.raises(ValueError):
        sdk_smoke.check_address(address)


@pytest.mark.parametrize("address", ["127.0.0.1:50651", "127.0.0.1:50659", "127.0.0.1:50681", "127.0.0.1:50690"])
def test_sdk_smoke_accepts_harness_and_session_ports(address) -> None:
    sdk_smoke.check_address(address)


def test_sdk_smoke_session_ports_are_the_cli_ones() -> None:
    assert sdk_smoke.SESSION_PORTS == isolation.SESSION_SDK_PORTS


@pytest.mark.parametrize("address", ["127.0.0.1:50051", "127.0.0.1:50651", "127.0.0.1:50691", "0.0.0.0:50685"])
def test_mujoco_reset_refuses_all_but_session_ports(address) -> None:
    with pytest.raises(ValueError):
        mujoco_reset.check_address(address)


def test_mujoco_reset_names_the_cli_s_ports_and_the_plant_s_marker() -> None:
    from rby1_sim.common.reset_marker import DEBUG_FAULT_MARKER

    mujoco_reset.check_address("127.0.0.1:50685")
    assert mujoco_reset.SESSION_PORTS == isolation.SESSION_SDK_PORTS
    assert mujoco_reset.DEBUG_FAULT_MARKER == str(DEBUG_FAULT_MARKER)


def test_record_keeps_the_sub_command_apart_from_its_command_option(monkeypatch) -> None:
    seen = {}
    monkeypatch.setattr(closed_loop, "record", lambda args: seen.setdefault("args", args) and 0)
    base = ["record", "--model", "m_v1.3", "--image", "i", "--session", "s", "--sdk-port", "50651",
            "--out-dir", "o", "--sdk-python", "py"]
    closed_loop.main([*base, "--command", "echo hi"])
    assert seen["args"].action == "record"
    assert seen["args"].command == "echo hi"
    seen.clear()
    closed_loop.main([*base, "--scenario", "G2"])
    assert seen["args"].command is None and seen["args"].scenario == "G2"


def test_record_leaves_the_ready_timeout_to_rby1_sim_run(monkeypatch, tmp_path) -> None:
    # rby1-sim run extends it while Isaac Sim compiles; the tool must not give up on a session the run waits for.
    commands, waits = [], []
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setattr(closed_loop.subprocess, "Popen", lambda argv, **k: commands.append(argv))
    monkeypatch.setattr(closed_loop, "_wait_for", lambda path, timeout, process: waits.append(timeout))
    monkeypatch.setattr(closed_loop, "_end", lambda *args: args[-1])
    assert closed_loop.main(["record", "--model", "m_v1.3", "--image", "i", "--session", "s", "--sdk-port", "50651",
                             "--out-dir", str(tmp_path), "--sdk-python", "py", "--command", "true",
                             "--ready-timeout", "60"]) == 5
    assert commands[0][commands[0].index("--ready-timeout") + 1] == "60"
    assert waits == [launcher_hang_limit_s(60.0)]


def test_replay_table_summary_pairs_the_v1_check(tmp_path) -> None:
    check = {"rows_compared": 9, "entries": 216, "bitwise_entries": 130, "reset_rule_entries": 86,
             "reset_rule_entries_differing": 86, "mismatches_outside_reset_rows": 0}
    (tmp_path / "a_cpu_strict_G1.check.json").write_text(json.dumps(check))
    (tmp_path / "a_cpu_strict_G1.checkv1.json").write_text(json.dumps({"all_rows_bitwise": True, "mismatches": 0}))
    (tmp_path / "a_cpu_strict_G2.check.json").write_text(json.dumps(check))
    table = summarize.replay_table_table(summarize._replay_table_inputs(sorted(tmp_path.glob("*.check.json"))))
    assert "| a/G1 | 9 | 216 | 130 | 86 (86) | 0 | bitwise |" in table
    assert "| a/G2 | 9 | 216 | 130 | 86 (86) | 0 | n/a |" in table


def test_record_holds_the_gpu_lock_in_its_own_process(tmp_path) -> None:
    lock = tmp_path / "gpu.lock"
    with closed_loop._held(lock), lock.open("a") as other:
        with pytest.raises(BlockingIOError):
            fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)
    with lock.open("a") as other:
        fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)  # released once the run has ended


def test_traced_launch_forwards_the_cli_arguments(tmp_path) -> None:
    # Since wave 7 the CLI calls run_args(launcher=...) and core_exec_args(control_json_path); the decorator passes them on.
    plain = _launch(tmp_path)
    launch = traced_session.traced(lambda *a, **k: plain, tmp_path, "trace")()
    record = types.SimpleNamespace(pid=4242, started="2026-12-21T00:00:00Z")
    assert f"{isolation.LAUNCHER_PID_LABEL}=4242" in launch.run_args(launcher=record)
    assert launch.core_exec_args("/x.json")[:len(plain.core_exec_args("/x.json"))] == plain.core_exec_args("/x.json")


def test_the_report_carries_the_replay_s_whole_meta(tmp_path, monkeypatch) -> None:
    """Wave 9: physics_readback and gpu_dynamics_requested (P5.09) were dropped from the report and read as null."""
    rng = np.random.default_rng(4)
    q, tau = rng.normal(size=(6, DOF)), rng.normal(size=(6, DOF))
    monkeypatch.setattr(acceptance.replay_compare, "read_states",
                        lambda path: _FakeStates(q, tau, {"kind": None, "model": "m_v1.3", "physics_device": "cpu"}))
    readback = {"gpu_dynamics": False, "broadphase": "MBP"}
    meta = {**MASTER_META, "gpu_dynamics_requested": True, "physics_readback": readback, "error": None,
            "loop": "split", "owner": {"stats": {}}, "wall_s": 1.5, "added_by_a_newer_tool": 1}
    report = acceptance.compare_states(_replay(tmp_path, q, tau, meta=meta), _master(tmp_path),
                                       acceptance.replay_compare.DEFAULT_GATES)["replay_meta"]
    assert report["physics_readback"] == readback and report["gpu_dynamics_requested"] is True
    assert report["loop"] == "split" and report["wall_s"] == 1.5 and report["added_by_a_newer_tool"] == 1
    assert report["physx_applied"] == MASTER_META["physx_applied"] and report["fault"] is False
    # a key the replay predates stays in the report as null
    assert set(acceptance.REPLAY_META_KEYS) <= report.keys() and report["pose_stream"] is None


def test_the_report_names_every_key_the_replay_tools_write() -> None:
    import ast

    for tool in ("torque_replay_plant.py", "split_torque_replay.py"):
        tree = ast.parse((Path(acceptance.__file__).parent / tool).read_text(encoding="utf-8"))
        written = {key.value for node in ast.walk(tree) if isinstance(node, ast.Assign)
                   and any(isinstance(t, ast.Name) and t.id == "meta" for t in node.targets)
                   and isinstance(node.value, ast.Dict) for key in node.value.keys if isinstance(key, ast.Constant)}
        assert written and written <= set(acceptance.REPLAY_META_KEYS), (tool, written - set(acceptance.REPLAY_META_KEYS))
