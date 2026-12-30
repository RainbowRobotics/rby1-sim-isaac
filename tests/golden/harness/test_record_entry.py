# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""record_entry.py against an Isaac-free stand-in of the 4bb8828 bridge and simulation loop."""
from __future__ import annotations

import hashlib
import signal
import sys

import pytest

import decode
import rbylog
import record_entry
import replay_config
from conftest import FAKE_APP
from rbylog import NO_TICK, Direction

_FAKE_MODULES = ("rby1_udp_bridge", "udp_protocol", "gripper_servers", "simulation")


@pytest.fixture
def isolated_entry():
    saved_path, saved_argv = list(sys.path), list(sys.argv)
    saved_sigterm = signal.getsignal(signal.SIGTERM)
    for name in _FAKE_MODULES:
        sys.modules.pop(name, None)
    yield
    for name in _FAKE_MODULES:
        sys.modules.pop(name, None)
    sys.path[:], sys.argv[:] = saved_path, saved_argv
    signal.signal(signal.SIGTERM, saved_sigterm)


def _run(tmp_path, *own_args, steps=6, expected_exit=0):
    out = tmp_path / "rec.rbylog"
    argv = ["--app-dir", str(FAKE_APP), "--out", str(out), *own_args, "--", "--udp", "--model", "a", "--steps", str(steps)]
    assert record_entry.main(argv) == expected_exit
    return out


def test_strict_start_window_is_lockstep_from_tick_zero(tmp_path, isolated_entry):
    out = _run(tmp_path, "--record-ticks", "3", "--strict-start")
    log = rbylog.read(out)
    assert log.header["complete"] is True
    assert log.header["window_start_tick"] == 0
    assert log.header["dof"] == 24
    records = list(log.records())
    states = [r.tick for r in records if r.direction == Direction.STATE]
    commands = [r.tick for r in records if r.direction == Direction.COMMAND]
    grippers = [r.tick for r in records if r.direction == Direction.GRIPPER_TARGET]
    assert states == [0, 1, 2]
    assert commands == [0, 1, 2]
    assert grippers == [NO_TICK, 0, 1, 2]  # every tick's applied target, including the step before tick 0
    assert [r.tick for r in records if r.direction == Direction.STATE_RESEND] == [0]
    assert sum(r.direction == Direction.COMMAND_REJECTED for r in records) == 3

    report, _ = decode.decode(out)
    assert report.lockstep
    # The fake Core's malformed datagrams are the only packet errors.
    assert report.packet_errors == {"command_rejected:LEN": 3}


def test_free_running_start_opens_the_window_at_the_first_answer(tmp_path, isolated_entry):
    out = _run(tmp_path, "--record-ticks", "3")
    log = rbylog.read(out)
    assert log.header["prestart_ticks"] == 1  # state 0 was lost, Core answered state 1 first
    records = list(log.records())
    assert [r.tick for r in records if r.direction == Direction.STATE] == [1, 2, 3]
    assert [r.tick for r in records if r.direction == Direction.COMMAND] == [1, 2, 3]
    assert not any(r.direction == Direction.STATE_RESEND for r in records)


def test_one_tick_dry_window(tmp_path, isolated_entry):
    out = _run(tmp_path, "--record-ticks", "1", "--strict-start", steps=3)
    report, _ = decode.decode(out)
    assert report.states == report.applied_commands == 1
    assert report.lockstep


def test_short_run_leaves_an_incomplete_log_and_exits_5(tmp_path, isolated_entry):
    out = _run(tmp_path, "--record-ticks", "50", "--strict-start", steps=4, expected_exit=5)
    assert rbylog.read(out).header["complete"] is False


def test_replayed_gripper_targets_replace_the_server(tmp_path, isolated_entry):
    master = _run(tmp_path, "--record-ticks", "3", "--strict-start")
    master_copy = tmp_path / "master.rbylog"
    master.rename(master_copy)
    out = _run(tmp_path, "--record-ticks", "3", "--strict-start", "--replay-gripper", str(master_copy))
    payloads = [r.payload for r in rbylog.read(out).records() if r.direction == Direction.GRIPPER_TARGET]
    master_payloads = [r.payload for r in rbylog.read(master_copy).records() if r.direction == Direction.GRIPPER_TARGET]
    assert payloads == master_payloads


def test_header_env_is_allowlisted(monkeypatch, tmp_path, isolated_entry):
    monkeypatch.setenv("RBY1_SERVO_PROFILE", "delayed")
    monkeypatch.setenv("SECRET_TOKEN", "x")
    monkeypatch.setenv("HOME", "/somewhere")
    out = _run(tmp_path, "--record-ticks", "1", "--strict-start", steps=3)
    env = rbylog.read(out).header["env"]
    assert env.get("RBY1_SERVO_PROFILE") == "delayed"
    assert set(env) <= set(record_entry.ENV_ALLOWLIST)


def test_usage_errors(tmp_path, isolated_entry):
    assert record_entry.main(["--out", str(tmp_path / "x"), "--record-ticks", "0", "--", "--udp"]) == 2
    assert record_entry.main(["--out", str(tmp_path / "x"), "--record-ticks", "1", "--", "--headless"]) == 2


def test_replay_plant_header_matches_its_master(monkeypatch, tmp_path, isolated_entry):
    monkeypatch.setenv("RBY1_SERVO_PROFILE", "no_delay")
    monkeypatch.setenv("RBY1_PHYSICS_DEVICE", "cpu")
    master = _run(tmp_path, "--record-ticks", "3", "--strict-start").rename(tmp_path / "master.rbylog")
    master_header = rbylog.read(master).header
    sha = hashlib.sha256(master.read_bytes()).hexdigest()

    # What harness.sh replay does: the master's settings, REALTIME=0, the master's device.
    for name, value in replay_config.replay_env(master_header).items():
        monkeypatch.setenv(name, value)
    monkeypatch.setenv("RBY1_REALTIME", "0")
    replay = _run(tmp_path, "--record-ticks", "3", "--strict-start", "--replay-of", sha, "--replay-master-device", "cpu")
    assert replay_config.config_differences(master_header, sha, rbylog.read(replay).header) == []

    monkeypatch.setenv("RBY1_SERVO_PROFILE", "delayed")
    replay = _run(tmp_path, "--record-ticks", "3", "--strict-start", "--replay-of", sha, "--replay-master-device", "cpu")
    assert replay_config.config_differences(master_header, sha, rbylog.read(replay).header) == [
        "env.RBY1_SERVO_PROFILE: master 'no_delay' != replay 'delayed'"
    ]


def test_cross_device_replay_is_recorded(monkeypatch, tmp_path, isolated_entry):
    monkeypatch.setenv("RBY1_PHYSICS_DEVICE", "cpu")
    out = _run(tmp_path, "--record-ticks", "1", "--strict-start", "--replay-of", "x", "--replay-master-device", "gpu", steps=3)
    assert rbylog.read(out).header["cross_device_replay"] == {"master": "gpu", "replay": "cpu"}
    out = _run(tmp_path, "--record-ticks", "1", "--strict-start", "--replay-of", "x", "--replay-master-device", "cpu", steps=3)
    assert rbylog.read(out).header["cross_device_replay"] is None


def test_command_parser_wrapper_passes_extra_arguments_through(tmp_path):
    # The P1.03 link calls parse_robot_command_packet(datagram, expected_dof=N); 4bb8828 passes the datagram only.
    recorder = record_entry.TickRecorder(rbylog.RbylogWriter(rbylog.base_header("record")), tmp_path / "r", 2, True)
    wrapped = record_entry.wrap_command_parser(lambda datagram, expected_dof=None: expected_dof, recorder)
    assert wrapped(b"\x24\x24", expected_dof=26) == 26
    assert wrapped(b"\x24\x24") is None
    assert recorder.writer.counts[Direction.COMMAND] == 1
    assert recorder.writer.counts[Direction.COMMAND_REJECTED] == 1


def test_codec_header_names_the_module_that_defines_the_bridge_parser(isolated_entry):
    import types

    from rby1_sim.common import rt_protocol

    package_link = types.SimpleNamespace(parse_robot_command_packet=rt_protocol.parse_robot_command_packet)
    assert record_entry.codec_module_file(package_link) == rt_protocol.__file__

    # A parser that names no module (a C extension may not): fall back to the images' udp_protocol.
    sys.path.insert(0, str(FAKE_APP))
    anonymous = types.SimpleNamespace(parse_robot_command_packet=types.SimpleNamespace(__module__=None))
    assert record_entry.codec_module_file(anonymous) == str(FAKE_APP / "udp_protocol.py")


def test_codec_header_looks_through_the_recorder_wrapper(tmp_path):
    import types

    from rby1_sim.common import rt_protocol

    recorder = record_entry.TickRecorder(rbylog.RbylogWriter(rbylog.base_header("record")), tmp_path / "r", 2, True)
    wrapped = record_entry.wrap_command_parser(rt_protocol.parse_robot_command_packet, recorder)
    link = types.SimpleNamespace(parse_robot_command_packet=wrapped)
    assert record_entry.codec_module_file(link) == rt_protocol.__file__


class _ListWriter:
    """Collects appended records; enough of RbylogWriter for TickRecorder."""

    def __init__(self):
        self.header: dict = {}
        self.records: list = []

    def append(self, direction, tick, ns, payload):
        self.records.append((direction, tick))

    def write(self, path):
        return path

    @property
    def counts(self):
        return {d: sum(r[0] == d for r in self.records) for d in Direction}


def test_stop_request_ends_the_window_at_the_next_state(tmp_path):
    writer = _ListWriter()
    recorder = record_entry.TickRecorder(writer, tmp_path / "x", ticks=100, strict_start=True, clock=lambda: 0)
    recorder.on_state(b"s0")
    recorder.on_command(b"c0", accepted=True)
    recorder.request_stop()
    recorder.on_state(b"s1")
    assert recorder.complete and recorder.window_end == "signal"
    assert writer.header["window_end"] == "signal"
    assert [t for d, t in writer.records if d == Direction.STATE] == [0]


def test_stop_request_keeps_at_least_one_tick(tmp_path):
    writer = _ListWriter()
    recorder = record_entry.TickRecorder(writer, tmp_path / "x", ticks=100, strict_start=True, clock=lambda: 0)
    recorder.request_stop()
    recorder.on_state(b"s0")
    assert not recorder.done
    recorder.on_state(b"s1")
    assert recorder.complete and [t for d, t in writer.records if d == Direction.STATE] == [0]


def test_tick_cap_still_ends_a_signal_window(tmp_path, isolated_entry):
    saved_usr1 = signal.getsignal(signal.SIGUSR1)
    try:
        out = _run(tmp_path, "--record-ticks", "3", "--strict-start", "--stop-on-signal", "--pid-file",
                   str(tmp_path / "pid"), "--scenario", "G1", "--scenario-sha256", "ab")
        header = rbylog.read(out).header
        assert header["complete"] is True and header["window_end"] == "ticks"
        assert header["stop_on_signal"] is True
        assert header["scenario"] == {"name": "G1", "sha256": "ab"}
        assert (tmp_path / "pid").read_text().strip().isdigit()
        assert callable(signal.getsignal(signal.SIGUSR1))
    finally:
        signal.signal(signal.SIGUSR1, saved_usr1)


def test_a_reset_is_noted_at_the_tick_of_the_first_new_state(tmp_path):
    writer = _ListWriter()
    clock = iter(range(100, 200))
    recorder = record_entry.TickRecorder(writer, tmp_path / "x", ticks=100, strict_start=True,
                                         clock=lambda: next(clock))
    assert writer.header["resets"] == []
    recorder.on_state(b"s0")
    recorder.on_command(b"c0", accepted=True)
    recorder.on_reset()
    recorder.on_state(b"s1")
    assert writer.header["resets"] == [{"tick": 1, "ns": 102}]
    recorder.finish(complete=True)
    recorder.on_reset()  # after the window: not part of the log
    assert len(writer.header["resets"]) == 1
