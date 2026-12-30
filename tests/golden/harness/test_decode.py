# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
from __future__ import annotations

import numpy as np

import decode
import rbylog
from rbylog import NO_TICK, Direction


def _lockstep_log(
    tmp_path, make_state, make_command, model="a", dof=24, ticks=5, corrupt=None, name="x.rbylog", strict=True,
    start_hold_ns=2_000_000, resend=True,
):
    writer = rbylog.RbylogWriter(rbylog.base_header("record", model=model, strict_start=strict, complete=True))
    ns = 1_000
    writer.append(Direction.GRIPPER_TARGET, NO_TICK, ns, b"")
    for tick in range(ticks):
        state = make_state(dof, t=0.002 * (tick + 1), value=0.1 * tick)
        if corrupt == "crc" and tick == 2:
            state = state[:-3] + bytes([state[-3] ^ 0xFF]) + state[-2:]
        writer.append(Direction.STATE, tick, ns, state)
        if tick == 0 and resend:
            writer.append(Direction.STATE_RESEND, 0, ns + 1, state)
        writer.append(Direction.COMMAND, tick, ns + 2, make_command(dof, target=0.1 * tick))
        writer.append(Direction.GRIPPER_TARGET, tick, ns + 3, np.array([0.01, -0.01]).tobytes())
        ns += start_hold_ns if tick == 0 else 2_000_000
    return writer.write(tmp_path / name, compression="none")


def test_clean_lockstep_log_decodes_without_errors(tmp_path, make_state, make_command):
    path = _lockstep_log(tmp_path, make_state, make_command)
    report, arrays = decode.decode(path)
    assert report.error_count == 0, decode.summary(report)
    assert report.lockstep
    assert report.states == report.applied_commands == 5
    assert report.late_fraction == 0.0
    assert arrays["q"].shape == (5, 24)
    np.testing.assert_allclose(arrays["cmd_target"][:, 0], 0.1 * np.arange(5))
    assert arrays["cmd_applied"].all()
    assert arrays["gripper_target"].shape == (6, 2)
    assert np.isnan(arrays["gripper_target"][0]).all()


def test_strict_start_hold_is_reported_apart_from_the_late_intervals(tmp_path, make_state, make_command):
    path = _lockstep_log(tmp_path, make_state, make_command, start_hold_ns=1_500_000_000)
    report, _ = decode.decode(path)
    assert report.start_hold_ms == 1500.0
    assert report.late_fraction == 0.0
    assert report.max_interval_ms == 2.0


def test_free_running_log_counts_every_interval(tmp_path, make_state, make_command):
    path = _lockstep_log(tmp_path, make_state, make_command, strict=False, resend=False, start_hold_ns=5_000_000)
    report, _ = decode.decode(path)
    assert report.start_hold_ms is None
    assert report.late_fraction == 0.25
    assert report.max_interval_ms == 5.0


def test_crc_error_is_counted_and_fails_the_exit_code(tmp_path, make_state, make_command):
    path = _lockstep_log(tmp_path, make_state, make_command, corrupt="crc")
    report, _ = decode.decode(path)
    assert report.packet_errors == {"state:CRC": 1}
    assert decode.main([str(path), "--no-npz"]) == 4


def test_dof_must_match_the_model(tmp_path, make_state, make_command):
    path = _lockstep_log(tmp_path, make_state, make_command, model="m", dof=24)
    report, _ = decode.decode(path)
    assert report.packet_errors["state:DOF"] == 5
    assert report.packet_errors["command:DOF"] == 5


def test_stream_order_errors(tmp_path, make_state, make_command):
    writer = rbylog.RbylogWriter(rbylog.base_header("record", model="a"))
    writer.append(Direction.STATE, 0, 10, make_state(24, t=0.004))
    writer.append(Direction.STATE, 2, 5, make_state(24, t=0.002))  # tick jump, time back, t back
    path = writer.write(tmp_path / "bad.rbylog", compression="none")
    report, _ = decode.decode(path)
    joined = " | ".join(report.stream_errors)
    assert "state ticks jump 0 -> 2" in joined
    assert "time goes back" in joined
    assert "state t not increasing" in joined
    assert not report.lockstep


def test_superseded_command_is_not_applied(tmp_path, make_state, make_command):
    writer = rbylog.RbylogWriter(rbylog.base_header("record", model="a"))
    writer.append(Direction.STATE, 0, 1, make_state(24, t=0.002))
    writer.append(Direction.COMMAND, 0, 2, make_command(24, target=1.0))
    writer.append(Direction.COMMAND, 0, 3, make_command(24, target=2.0))
    path = writer.write(tmp_path / "x.rbylog", compression="none")
    report, arrays = decode.decode(path)
    assert report.superseded_commands == 1 and report.applied_commands == 1
    assert arrays["cmd_applied"].tolist() == [False, True]


def test_main_writes_npz(tmp_path, make_state, make_command):
    path = _lockstep_log(tmp_path, make_state, make_command)
    assert decode.main([str(path), "--out-dir", str(tmp_path / "npz"), "--json"]) == 0
    with np.load(tmp_path / "npz" / "x.npz") as npz:
        assert npz["state_tick"].tolist() == [0, 1, 2, 3, 4]


def _reset_log(tmp_path, make_state, make_command, resets):
    """Five lockstep ticks; the simulator resets before tick 3, so state time restarts there after a 4 s hold."""
    header = rbylog.base_header("record", model="a", strict_start=True, complete=True)
    header["resets"] = resets
    writer = rbylog.RbylogWriter(header)
    ns = 1_000
    for tick, t in enumerate((0.002, 0.004, 0.006, 0.002, 0.004)):
        ns += 4_000_000_000 if tick == 3 else 2_000_000
        writer.append(Direction.STATE, tick, ns, make_state(24, t=t))
        writer.append(Direction.COMMAND, tick, ns + 1, make_command(24, target=0.0))
    return writer.write(tmp_path / "reset.rbylog", compression="none")


def test_state_time_may_restart_at_a_listed_reset(tmp_path, make_state, make_command):
    path = _reset_log(tmp_path, make_state, make_command, [{"tick": 3, "ns": 0}])
    report, _ = decode.decode(path)
    assert report.error_count == 0, decode.summary(report)
    assert report.reset_hold_ms == [4000.0]
    assert report.max_interval_ms == 2.0 and report.late_fraction == 0.0


def test_state_time_restart_without_a_listed_reset_is_an_error(tmp_path, make_state, make_command):
    for resets in ([], [{"tick": 2, "ns": 0}]):
        report, _ = decode.decode(_reset_log(tmp_path, make_state, make_command, resets))
        assert "state t not increasing at state 3" in report.stream_errors
        assert report.max_interval_ms == 4000.0
