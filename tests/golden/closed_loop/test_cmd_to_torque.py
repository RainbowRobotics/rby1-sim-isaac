# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Torque-stream export (P0.10) on synthetic strict-start masters.

The servo runs from the frozen 4bb8828 src/ out of git (the rby1_sim package has had
no Python servo since P3.03); the bit-for-bit match against Isaac recordings is a
simulation check, outside these tests.
"""
from __future__ import annotations

import json
from pathlib import Path
from types import SimpleNamespace

import cmd_to_torque
import golden_provenance as prov
import numpy as np
import pytest
import rbylog
from rbylog import NO_TICK, Direction

from rby1_sim.common import rt_protocol

DOF_A = 24
TICKS = 40
TORSO_0 = 2  # SDK index on model A (two wheels first); target and feedforward delay 0 ticks in every profile


def write_master(path: Path, tau: np.ndarray | None = None, *, strict: bool = True,
                 sources: dict | None = None, gripper: bool = False, feedback_gain: int = 10,
                 feedforward: np.ndarray | None = None, env: dict | None = None,
                 late_every: int = 0) -> Path:
    """A lockstep master of model A whose states hold q (float32 values) and the given torque.

    ``late_every`` makes every n-th state interval 5 ms (late) instead of 2 ms.
    """
    rng = np.random.default_rng(7)
    q = rng.uniform(-0.3, 0.3, size=(TICKS, DOF_A)).astype(np.float32).astype(np.float64)
    q[:, :2] = np.cumsum(np.full((TICKS, 2), 0.01), axis=0)  # wheels: a multi-turn sum, raw only at state 0
    tau = np.zeros((TICKS, DOF_A)) if tau is None else tau
    feedforward = np.zeros((TICKS, DOF_A)) if feedforward is None else feedforward
    header = rbylog.base_header("record", model="a", dof=DOF_A, dt=0.002, strict_start=strict, complete=True,
                                env={"RBY1_HEADLESS": "1", **(env or {})}, physics_device="cpu",
                                scenario={"name": "G1", "sha256": "0" * 64},
                                sources=prov.SOURCE_BLOB_SHAS if sources is None else sources)
    writer = rbylog.RbylogWriter(header)
    states = rt_protocol.StatePacketEncoder(DOF_A)
    commands = rt_protocol.CommandPacketEncoder(DOF_A)
    ready = np.ones(DOF_A, dtype=bool)
    ns = 1_000
    writer.append(Direction.GRIPPER_TARGET, NO_TICK, ns, np.array([0.02, -0.02]).tobytes() if gripper else b"")
    for tick in range(TICKS):
        writer.append(Direction.STATE, tick, ns, bytes(states.encode(0.002 * (tick + 1), ready, q[tick],
                                                                     np.zeros(DOF_A), np.zeros(DOF_A), tau[tick])))
        writer.append(Direction.COMMAND, tick, ns + 2, bytes(commands.encode(  # lockstep: one command per state
            np.zeros(DOF_A, dtype=bool), q[tick] + 0.01, np.full(DOF_A, feedback_gain, dtype=np.uint32),
            feedforward[tick], False)))
        if gripper and tick == 3:
            writer.append(Direction.GRIPPER_TARGET, tick, ns + 3, np.array([0.01, -0.01]).tobytes())
        ns += 5_000_000 if late_every and tick % late_every == late_every - 1 else 2_000_000
    return writer.write(path, compression="none")


def check(master: Path, tmp_path: Path, src: Path) -> tuple[int, dict]:
    summary = tmp_path / f"{master.stem}.summary.json"
    rc = cmd_to_torque.main([str(master), "--src", str(src), "--check-only",
                             "--summary", str(summary)])
    return rc, json.loads(summary.read_text())["results"][0]


@pytest.fixture(scope="module")
def exported(tmp_path_factory, frozen_servo_src):
    """Export once from a master with zero torque, then rebuild the master from T's tau_drive."""
    root = tmp_path_factory.mktemp("t")
    zero = write_master(root / "zero.rbylog", gripper=True)
    out = root / "out"
    rc = cmd_to_torque.main([str(zero), "--src", str(frozen_servo_src), "--out-dir", str(out),
                             "--summary", str(root / "summary.json")])
    header, data = cmd_to_torque.read_stream(out / "zero.torque")
    matched = write_master(root / "matched.rbylog", data["tau_drive"].copy(), gripper=True)
    return SimpleNamespace(root=root, rc=rc, header=header, data=data, matched=matched,
                           summary=json.loads((root / "summary.json").read_text()))


def test_wrong_torque_is_a_mismatch_but_the_positions_round_trip(exported):
    assert exported.rc == 4
    checks = exported.summary["results"][0]["checks"]
    assert checks["body_q_observed_vs_state_q"]["bitwise"]
    assert not checks["tau_drive_vs_state_torque"]["bitwise"]


def test_a_master_holding_the_servo_torque_matches_bit_for_bit(exported, tmp_path, frozen_servo_src):
    rc, result = check(exported.matched, tmp_path, frozen_servo_src)
    assert rc == 0
    assert all(c["bitwise"] for c in result["checks"].values())


FEEDFORWARD = 1.0 + np.arange(TICKS) * 0.25  # distinct per tick, far below the torso_0 torque limit


@pytest.fixture(scope="module")
def feedforward_export(tmp_path_factory, frozen_servo_src):
    """Feedforward only (feedback gain 0) on torso_0, so its torque needs no servo model to predict."""
    root = tmp_path_factory.mktemp("ff")
    feedforward = np.zeros((TICKS, DOF_A))
    feedforward[:, TORSO_0] = FEEDFORWARD
    master = write_master(root / "ff.rbylog", feedback_gain=0, feedforward=feedforward)
    cmd_to_torque.main([str(master), "--src", str(frozen_servo_src), "--out-dir", str(root / "out")])
    _, data = cmd_to_torque.read_stream(root / "out" / "ff.torque")
    return SimpleNamespace(root=root, feedforward=feedforward, tau_drive=data["tau_drive"])


def test_hand_computed_feedforward_torque_fixes_the_row_alignment(feedforward_export):
    names = [j["name"] for j in json.loads((cmd_to_torque.DEFAULT_PARAMS / "a_1.2__equal.json").read_text())["joints"]]
    assert names[TORSO_0] == "torso_0"
    # The command answering state k is applied in the step that produces state k+1: row k+1 = ff_k, bit for bit.
    expected = FEEDFORWARD[:-1]
    assert feedforward_export.tau_drive[1:, TORSO_0].view(np.uint64).tolist() == expected.view(np.uint64).tolist()


@pytest.mark.parametrize("shift", [1, -1])
def test_an_off_by_one_row_alignment_fails_offline(feedforward_export, tmp_path, shift, frozen_servo_src):
    """A master whose torso_0 torque sits one row late or early must not match."""
    tau = feedforward_export.tau_drive.copy()
    tau[:, TORSO_0] = np.roll(tau[:, TORSO_0], shift)
    master = write_master(tmp_path / "shifted.rbylog", tau, feedback_gain=0, feedforward=feedforward_export.feedforward)
    rc, result = check(master, tmp_path, frozen_servo_src)
    assert rc == 4
    tau_check = result["checks"]["tau_drive_vs_state_torque"]
    assert not tau_check["bitwise"] and tau_check["first_joint"] == TORSO_0


def test_the_unshifted_feedforward_master_matches(feedforward_export, tmp_path, frozen_servo_src):
    master = write_master(tmp_path / "same.rbylog", feedforward_export.tau_drive.copy(), feedback_gain=0,
                          feedforward=feedforward_export.feedforward)
    rc, _ = check(master, tmp_path, frozen_servo_src)
    assert rc == 0


def test_stream_header_and_columns(exported):
    header, data = exported.header, exported.data
    assert (header["schema"], header["schema_version"]) == (cmd_to_torque.SCHEMA, cmd_to_torque.SCHEMA_VERSION)
    assert (header["robot"], header["model_version"], header["ticks"]) == ("a", "1.2", TICKS)
    assert [c["name"] for c in header["columns"]] == ["tick", "tau_drive", "tau_out", "gripper_target"]
    np.testing.assert_array_equal(data["tick"][:, 0], np.arange(TICKS))
    assert data["tau_drive"].shape == data["tau_out"].shape == (TICKS, DOF_A)
    assert header["master"]["file"] == "zero.rbylog" and len(header["master"]["sha256"]) == 64
    # The header names files, not where they lie on the exporting machine (DEC-28): neither the master's
    # directory nor the checkout.
    text = json.dumps(header)
    assert str(exported.root) not in text and str(cmd_to_torque.REPO) not in text


def test_stream_header_has_the_dec19_keys(exported):
    header = exported.header
    assert (header["scenario"], header["variant"], header["servo_model"]) == ("G1", "cpu", "v1")
    assert set(header["generator"]) == {"commit", "source_blob_shas", "numpy_version", "cpu_flags"}
    for key in ("dt", "ticks", "columns", "byte_order", "dtype", "layout", "payload_sha256"):
        assert key in header


def test_default_friction_is_the_engine_and_leaves_tau_out_equal_to_tau_drive(exported):
    assert exported.header["friction_model"] == "engine"  # RBY1_FRICTION_MODEL unset = legacy physx
    assert exported.header["tau_out_equals_tau_drive"]
    np.testing.assert_array_equal(exported.data["tau_out"], exported.data["tau_drive"])


def test_torque_mode_friction_is_named_and_moves_tau_out(tmp_path, frozen_servo_src):
    master = write_master(tmp_path / "fr.rbylog", env={"RBY1_FRICTION_MODEL": "torque"})
    out = tmp_path / "out"
    cmd_to_torque.main([str(master), "--src", str(frozen_servo_src), "--out-dir", str(out)])
    header, data = cmd_to_torque.read_stream(out / "fr.torque")
    assert header["friction_model"] == "torque" and not header["tau_out_equals_tau_drive"]
    assert not np.array_equal(data["tau_out"], data["tau_drive"])


def test_a_master_failing_the_timing_gate_gives_a_provisional_stream(exported, tmp_path, frozen_servo_src):
    assert exported.header["provisional"] is False and exported.header["provisional_reasons"] == []
    late = write_master(tmp_path / "late.rbylog", late_every=10)  # 10 % of the intervals are 5 ms
    out = tmp_path / "out"
    summary = tmp_path / "s.json"
    cmd_to_torque.main([str(late), "--src", str(frozen_servo_src), "--out-dir", str(out),
                        "--summary", str(summary)])
    header, _ = cmd_to_torque.read_stream(out / "late.torque")
    assert header["provisional"] is True and "late intervals" in header["provisional_reasons"][0]
    assert json.loads(summary.read_text())["provisional"] is True


def test_check_only_writes_nothing_next_to_the_masters(tmp_path, frozen_servo_src):
    masters = tmp_path / "masters"
    masters.mkdir()
    master = write_master(masters / "m.rbylog")
    stale = masters / ".m.rbylog.cmd_to_torque.json"  # what an older version left behind
    stale.write_text(json.dumps({"checks": {"x": {"bitwise": True}}}))
    before = sorted(masters.iterdir())
    masters.chmod(0o555)
    try:
        rc, result = check(master, tmp_path, frozen_servo_src)
    finally:
        masters.chmod(0o755)
    assert rc == 4 and "x" not in result["checks"]  # zero torque in the master; the stale file was not read
    assert sorted(masters.iterdir()) == before


def test_gripper_target_rows_follow_the_step_that_applied_them(exported):
    gripper = exported.data["gripper_target"]
    np.testing.assert_array_equal(gripper[0], [0.02, -0.02])  # the window-start target, before state 0
    np.testing.assert_array_equal(gripper[4], [0.01, -0.01])  # recorded at tick 3, applied in the step to state 4
    assert np.isnan(gripper[np.r_[1:4, 5:TICKS]]).all()


def test_this_checkout_without_a_servo_is_refused(tmp_path, capsys):
    master = write_master(tmp_path / "m.rbylog")
    rc = cmd_to_torque.main([str(master), "--src", str(cmd_to_torque.REPO / "src"), "--check-only"])
    assert rc == 3 and "no simulator servo sources" in capsys.readouterr().err


def test_output_inside_the_repository_is_refused(tmp_path, capsys, frozen_servo_src):
    master = write_master(tmp_path / "m.rbylog")
    rc = cmd_to_torque.main([str(master), "--src", str(frozen_servo_src),
                             "--out-dir", str(cmd_to_torque.REPO / "build" / "t")])
    assert rc == 3 and "DEC-28" in capsys.readouterr().err


@pytest.mark.parametrize("kind", ["free_running", "foreign_sources"])
def test_unusable_masters_are_refused(tmp_path, kind, frozen_servo_src):
    master = write_master(tmp_path / "m.rbylog", strict=kind != "free_running",
                          sources={key: "0" * 40 for key in prov.SOURCE_BLOB_SHAS} if kind == "foreign_sources"
                          else None)
    summary = tmp_path / "summary.json"
    rc = cmd_to_torque.main([str(master), "--src", str(frozen_servo_src), "--check-only",
                             "--summary", str(summary)])
    assert rc == 3
    assert "error" in json.loads(summary.read_text())["results"][0]


def test_applied_commands_keep_the_last_accepted_command_of_a_tick():
    arrays = {"cmd_tick": np.array([0, 0, 1, NO_TICK, 3]), "cmd_applied": np.array([False, True, True, True, False])}
    assert cmd_to_torque.applied_commands(arrays) == {0: 1, 1: 2}


def test_worker_env_carries_exactly_the_masters_servo_settings(monkeypatch):
    monkeypatch.setenv("RBY1_FRICTION_MODEL", "host")
    monkeypatch.setenv("PATH_FOR_TEST", "kept")
    env = cmd_to_torque.worker_env({"env": {"RBY1_DELAY_MODE": "fitted", "ROBOT_MODEL_NAME": "A"}})
    assert env["RBY1_DELAY_MODE"] == "fitted" and env["PATH_FOR_TEST"] == "kept"
    assert "RBY1_FRICTION_MODEL" not in env and "ROBOT_MODEL_NAME" not in env


class FakeWheelTask:
    """Just the wheel bookkeeping of RBY1Task that the feed touches."""

    def __init__(self) -> None:
        self.model_config = SimpleNamespace(mobility_dof=2)
        self._wheel_multiturn_position = None
        self._wheel_raw_position_prev = None
        self.synced = 0

    def _update_wheel_multiturn_position(self, raw_q):
        self._wheel_multiturn_position = np.array(raw_q[:2], dtype=float)
        self._wheel_raw_position_prev = np.array(raw_q[:2], dtype=float)
        self.synced += 1
        return np.array(raw_q, dtype=float)


def test_recorded_wheel_positions_pass_through_after_the_first_observation():
    task = FakeWheelTask()
    cmd_to_torque.feed_recorded_wheel_positions(task)
    task._update_wheel_multiturn_position(np.array([3.0, -3.0, 0.5]))
    assert task.synced == 1  # the task's own first observation, which aligns the wheel targets
    multiturn = np.array([12.5, -40.25, 0.5])
    np.testing.assert_array_equal(task._update_wheel_multiturn_position(multiturn), multiturn)
    np.testing.assert_array_equal(task._wheel_multiturn_position, multiturn[:2])
    assert task.synced == 1


def test_a_multi_turn_first_wheel_position_is_refused():
    task = FakeWheelTask()
    cmd_to_torque.feed_recorded_wheel_positions(task)
    with pytest.raises(cmd_to_torque.StreamError):
        task._update_wheel_multiturn_position(np.array([4.0, 0.0, 0.0]))
