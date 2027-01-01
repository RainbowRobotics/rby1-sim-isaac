# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""tools/acceptance/base_motion.py and base_drive.py: a run whose ripple, slip, drift and torque are known, and the
recording of one with Docker and the robot's SDK faked."""
from __future__ import annotations

import argparse
import json
import types
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
import pytest

import base_drive
import base_motion
import closed_loop
import golden_format
import pose_recorder
from rby1_sim.common import session_files

DT = 0.002
WHEELS = ("wheel_fr", "wheel_fl", "wheel_rr", "wheel_rl")
JOINTS = (*WHEELS, "torso_0", "right_arm_3")
MECANUM = {"forward": (1, 1, 1, 1), "turn": (1, -1, 1, -1), "sideways": (1, -1, -1, 1)}
TARGET = {"forward": ((0.2, 0.0), 0.0), "turn": ((0.0, 0.0), 0.5), "sideways": ((0.0, 0.2), 0.0)}
T0_NS = 7_000_000_000_000
RIPPLE_MM, RIPPLE_HZ, TONE_NM, TONE_HZ = 0.15, 6.0, 80.0, 11.0
SLIP, DRIFT = 0.01, 0.02  # travel 1 % long; to the left 2 % of what is driven forward
PERIOD_NS = 2_010_000  # a plant slightly slower than real time


def write_run(tmp_path: Path, name: str = "run", *, ripple_mm: float = RIPPLE_MM, pause_s: float = 1.5,
              kinds: tuple[str, ...] = ("forward", "turn", "sideways"), lost: tuple[int, ...] = (), epoch_2_at: int = 0,
              trace_offset: int = 0, trace_end: int = 0, dropped: int = 0, relink_at: int = 0,
              mounts: list[dict] | None = None) -> Path:
    """A run's directory as ``base_motion.py record`` leaves it. The first 20 ticks were not recorded."""
    profile, driven = [np.zeros(round(2.0 / DT))], [np.zeros(round(2.0 / DT), dtype=int)]
    events = [(1.0, "enable_control_manager", {"ok": True})]
    now = 2.0
    for index, kind in enumerate(kinds, start=1):
        move = np.concatenate([np.arange(1, 501) / 500, np.ones(1000), np.arange(149, -1, -1) / 150])
        linear, angular = TARGET[kind]
        events += [(now, "se2_velocity", {"linear": list(linear), "angular": angular}),
                   (now + len(move) * DT, "se2_velocity_done", {"ok": True})]
        rest = np.zeros(max(round(pause_s / DT), 600 if index == len(kinds) else 0))
        profile += [move, rest]
        driven += [np.full(len(move), index), np.zeros(len(rest), dtype=int)]
        now += (len(move) + len(rest)) * DT
    profile, driven = np.concatenate(profile), np.concatenate(driven)
    ticks = len(profile)
    seconds = np.arange(ticks) * DT

    command = np.zeros((ticks, len(JOINTS)))
    position, yaw = np.zeros((ticks, 2)), np.zeros(ticks)
    for index, kind in enumerate(kinds, start=1):
        scale = np.where(driven == index, profile, 0.0)
        command[:, :len(WHEELS)] += 2.6 * np.outer(scale, MECANUM[kind])
        (forward, lateral), angular = TARGET[kind]
        moved = np.concatenate([[0.0], np.cumsum(scale[:-1]) * DT]) * (1.0 + SLIP)
        heading = yaw[-1]
        body = np.column_stack([forward * moved, lateral * moved + DRIFT * forward * moved])
        position += body @ np.array([[np.cos(heading), np.sin(heading)], [-np.sin(heading), np.cos(heading)]])
        yaw = yaw + angular * moved
    moving = driven > 0
    height = 0.05 + 1e-3 * ripple_mm * np.sin(2 * np.pi * RIPPLE_HZ * seconds) * moving
    base = np.column_stack([position, height, np.zeros((ticks, 2)), np.sin(yaw / 2), np.cos(yaw / 2)])
    torso = base + np.array([0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0])

    tau = np.zeros((ticks, len(JOINTS)))
    tau[:, 4] = 12.0 + TONE_NM * np.sin(2 * np.pi * TONE_HZ * seconds) * moving
    q = np.zeros((ticks, len(JOINTS)))
    q[:, 5] = np.where(moving, -3e-4, 1e-5)
    enabled = np.arange(ticks) >= 500
    command[~enabled] = 9.0  # what the trace holds before the first command means nothing
    columns = {"reset": np.eye(ticks, 1), "q": q, "cmd_present": enabled.astype(float)[:, None], "cmd_target": command,
               "tau_out": np.vstack([tau[1:], tau[-1:]])}  # tick k drives the step to state k + 1
    if trace_offset:
        columns = {name: np.roll(values, trace_offset, axis=0) for name, values in columns.items()}
        columns["reset"] = np.eye(ticks, 1)
    columns["reset"][relink_at] = 1.0
    run = tmp_path / name
    run.mkdir(parents=True)
    stop = trace_end or ticks
    golden_format.write_vector(run / "trace", {"schema": golden_format.SCHEMA, "schema_version": "1.0", "ext": {
        "joint_names": list(JOINTS), "trace": {"dropped_ticks": dropped}}}, [
        golden_format.Column(column, values.shape[1], "-") for column, values in columns.items()],
        {column: values[:stop] for column, values in columns.items()}, stop, {})

    kept = np.array([k for k in range(20, ticks) if k not in lost])
    stamps = T0_NS + np.arange(ticks) * PERIOD_NS
    np.savez(run / "poses.npz", epoch=np.where(epoch_2_at and kept >= epoch_2_at, 2, 1).astype(np.uint64),
             sequence=kept.astype(np.uint64), monotonic_ns=stamps[kept].astype(np.uint64), sim_time=seconds[kept],
             poses=np.stack([base, torso], axis=1)[kept].astype(np.float32),
             meta=np.array(json.dumps({"format": pose_recorder.FORMAT, "bodies": list(base_motion.BODIES)})))
    (run / "scenario.json").write_text(json.dumps({"events": [
        {"t_ns": int(stamps[min(round(t / DT), ticks - 1)]) - 1000, "event": event, **detail}
        for t, event, detail in events]}))
    (run / "summary.json").write_text(json.dumps({"name": name, "model": "m_v1.3", "scenario": None, "image": "image",
                                                  "mounts": mounts or [], "plant_rtf": None}))
    return run


def test_report_finds_the_known_motion(tmp_path) -> None:
    document = base_motion.report(write_run(tmp_path))
    segments = document["segments"]
    assert list(segments) == ["standstill_before", "forward", "turn", "sideways", "standstill_after"]
    assert document["recording"] == {"steps": 8180, "missing_frames": 0}
    assert document["commands"][1] == {"linear": [0.0, 0.0], "angular": 0.5}
    assert document["steps_per_s"] == pytest.approx(1e9 / PERIOD_NS, rel=1e-4)
    for name in ("forward", "turn", "sideways"):
        base, torque = segments[name]["bodies"]["base"], segments[name]["torque"]["torso_0"]
        assert base["height_mean_mm"] == pytest.approx(50.0, abs=0.01)
        assert base["height_p2p_mm"] == pytest.approx(2 * RIPPLE_MM, rel=0.01)
        assert base["height_p2p_above_1hz_mm"] == pytest.approx(2 * RIPPLE_MM, rel=0.07)
        assert segments[name]["bodies"]["link_torso_5"]["height_mean_mm"] == pytest.approx(1050.0, abs=0.01)
        assert torque["mean_nm"] == pytest.approx(12.0, abs=2.0)
        assert torque["max_abs_nm"] == pytest.approx(12.0 + TONE_NM, rel=0.01)
        assert torque["p2p_above_1hz_nm"] == pytest.approx(2 * TONE_NM, rel=0.05)
        assert torque["dominant_hz"] == pytest.approx(TONE_HZ, abs=0.1)
        assert segments[name]["position_error"] == {"max_abs_rad": pytest.approx(3e-4), "joint": "right_arm_3"}
        assert segments[name]["relative_error_pct"] == pytest.approx(100 * SLIP, abs=0.02)
        assert segments[name]["command_delay_ms"] == pytest.approx(0.0, abs=2.1)
    forward, turn, sideways = (segments[name] for name in ("forward", "turn", "sideways"))
    assert forward["command"]["forward_mm"] == pytest.approx(200 * 2.65, rel=1e-3)
    assert forward["error"]["lateral_mm"] == pytest.approx(DRIFT * 200 * 2.65 * (1 + SLIP), rel=1e-2)
    assert turn["command"]["yaw_mrad"] == pytest.approx(500 * 2.65, rel=1e-3)
    assert turn["error"]["forward_mm"] == pytest.approx(0.0, abs=1e-3)
    # The robot drives to its own left after the turn, whatever that is in the world.
    assert sideways["travel"]["lateral_mm"] == pytest.approx(200 * 2.65 * (1 + SLIP), rel=1e-3)
    assert sideways["error"]["forward_mm"] == pytest.approx(0.0, abs=0.01)
    for name in ("standstill_before", "standstill_after"):
        assert segments[name]["bodies"]["base"]["height_p2p_mm"] < 1e-3
        assert segments[name]["torque"]["torso_0"]["dominant_hz"] is None
        assert segments[name]["travel"] == pytest.approx({"forward_mm": 0.0, "lateral_mm": 0.0, "yaw_mrad": 0.0},
                                                         abs=1e-3)
        assert "command" not in segments[name]


def test_segments_without_a_pause_end_at_the_next_command(tmp_path) -> None:
    # Scenario G5: the next movement starts as the last one ends, so the tail must not reach into it.
    segments = base_motion.report(write_run(tmp_path, pause_s=0.0))["segments"]
    assert segments["forward"]["error"]["yaw_mrad"] == pytest.approx(0.0, abs=1e-3)
    assert segments["turn"]["relative_error_pct"] == pytest.approx(100 * SLIP, abs=0.02)


def test_a_repeated_movement_keeps_its_own_name(tmp_path) -> None:
    document = base_motion.report(write_run(tmp_path, kinds=("forward", "turn", "forward")))
    assert list(document["segments"])[1:4] == ["forward", "turn", "forward_2"]


def test_lost_frames_are_counted_and_interpolated(tmp_path) -> None:
    document = base_motion.report(write_run(tmp_path, lost=(1400, 1401, 3000)))
    assert document["recording"]["missing_frames"] == 3
    assert document["segments"]["forward"]["bodies"]["base"]["height_p2p_mm"] == pytest.approx(0.3, rel=0.01)


@pytest.mark.parametrize("fault, reason", [
    ({"epoch_2_at": 2500}, "reset or linked"),
    ({"trace_end": 3000}, "ends at tick 2999"), ({"dropped": 2}, "dropped 2 ticks"),
    ({"relink_at": 100}, "linked to the plant again at tick 100"),
    ({"trace_offset": 300}, "not aligned"),   # the command seems to come 0.6 s late
    ({"trace_offset": -60}, "not aligned"),   # or before it was asked for
])
def test_a_run_that_cannot_be_aligned_is_refused(tmp_path, capsys, fault, reason) -> None:
    run = write_run(tmp_path, **fault)
    assert base_motion.main(["report", str(run)]) == 3
    assert reason in capsys.readouterr().err
    assert not (run / base_motion.REPORT_FILE).exists()


def test_report_and_compare_write_json_and_tables(tmp_path, capsys) -> None:
    old = [write_run(tmp_path, f"old_{k}", ripple_mm=1.1 + 0.02 * k) for k in range(2)]
    mounts = [{"source": "/a", "target": "/t", "files": {"collision.usda": "00"}}]
    new = [write_run(tmp_path, f"new_{k}", ripple_mm=0.1 + 0.02 * k, mounts=mounts) for k in range(2)]
    assert base_motion.main(["report", *map(str, old + new)]) == 0
    table = capsys.readouterr().out
    assert all(f"| {segment} | " in table for segment in ("forward", "turn", "sideways", "standstill_after"))
    assert " | 2.200 | " in table and "assets of the image" in table and "+1.00 %" in table
    sets = [text for label, runs in (("before", old), ("after", new)) for run in runs
            for text in ("--set", f"{label}={run}")]
    assert base_motion.main(["compare", *sets, "--base", "before", "--json", str(tmp_path / "cmp.json")]) == 0
    result = json.loads((tmp_path / "cmp.json").read_text())
    [row] = [row for row in result["rows"]
             if (row["segment"], row["metric"]) == ("forward", "bodies.base.height_p2p_mm")]
    assert row["sets"]["before"] == pytest.approx({"mean": 2.22, "min": 2.2, "max": 2.24}, rel=1e-3)
    assert row["difference"]["after"]["mean"] == pytest.approx(-2.0, rel=1e-3)
    assert not row["difference"]["after"]["ranges_overlap"]
    [same] = [row for row in result["rows"] if (row["segment"], row["metric"]) == ("drive", "steps_per_s")]
    assert same["difference"]["after"] == {"mean": 0.0, "ranges_overlap": True}
    assert result["sets"]["before"]["assets_sha256"] is None and result["sets"]["after"]["assets_sha256"]
    [line] = [line for line in capsys.readouterr().out.splitlines() if "| forward | bodies.base.height_p2p_mm" in line]
    assert line.startswith("| forward | bodies.base.height_p2p_mm | 2.2") and line.endswith("| -2 * |")


@pytest.mark.parametrize("change, reason", [
    ({"assets_sha256": "other"}, "mixes images or assets"), ({"model": "a_v1.2"}, "one model and one drive"),
    ({"commands": [{"angular": 0.3}]}, "one model and one drive"),
])
def test_compare_refuses_runs_that_do_not_belong_together(change, reason) -> None:
    def document(k: int) -> dict:
        return {"run": f"run_{k}", "model": "m_v1.3", "scenario": "drive", "commands": [{"angular": 0.5}], "image": "i",
                "assets_sha256": None, "steps_per_s": 500.0, "segments": {}}

    with pytest.raises(ValueError, match=reason):
        base_motion.compare({"before": [document(0), document(1) | change], "after": [document(2)]}, "before")
    with pytest.raises(ValueError, match="--base"):
        base_motion.compare({"before": [document(0)], "after": [document(1)]}, "old")


def test_compare_tells_runs_apart_by_their_directory(tmp_path, capsys) -> None:
    # Two --out-dir with the default --tag: the runs have the same name and are still two runs.
    before, after = (write_run(tmp_path / side, "r1", kinds=("forward",)) for side in ("before", "after"))
    assert base_motion.main(["report", str(before), str(after)]) == 0
    compare = ["compare", "--base", "before", "--set", f"before={before}", "--set"]
    assert base_motion.main([*compare, f"after={after}"]) == 0
    capsys.readouterr()
    same = before.parent / "link"
    same.symlink_to(before)
    assert base_motion.main([*compare, f"after={same}"]) == 3
    assert "given twice" in capsys.readouterr().err


def test_the_digest_of_mounts_is_their_content() -> None:
    mount = {"source": "/a", "target": "/t", "files": {"x": "1", "y": "2"}}
    moved = {"source": "/b", "target": "/t", "files": {"y": "2", "x": "1"}}
    assert base_motion.mounts_digest([mount]) == base_motion.mounts_digest([moved])
    assert base_motion.mounts_digest([mount]) != base_motion.mounts_digest([mount | {"files": {"x": "1", "y": "3"}}])
    assert base_motion.mounts_digest([]) is None


# --- record ---------------------------------------------------------------------------------------------------------


class FakeHost:
    """Docker, the session and the driver of ``record``, as the order in which they act."""

    def __init__(self, tmp_path: Path, monkeypatch, recorder_code: int = 0, driver_code: int = 0,
                 gets_ready: bool = True, writes_trace: bool = True):
        self.log: list[str] = []
        self.commands: dict[str, list[str]] = {}
        self._codes = recorder_code, driver_code
        self._gets_ready, self._writes_trace = gets_ready, writes_trace
        self._state = tmp_path / "state" / "rby1-sim" / "s"
        self._out = tmp_path / "out"
        monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
        monkeypatch.setattr(closed_loop.subprocess, "Popen", self._popen)
        monkeypatch.setattr(closed_loop.subprocess, "run", self._run)
        monkeypatch.setattr(base_motion.time, "sleep", lambda seconds: self.log.append(f"sleep {seconds:g}"))

    @property
    def out(self) -> Path:
        [run] = self._out.iterdir()
        return run

    def _popen(self, argv, **_):
        if argv[0] != "docker":
            self.log.append("session")
            self.commands["session"] = argv
            self._state.mkdir(parents=True)
            if self._gets_ready:
                (self._state / session_files.READY_FILE_NAME).write_text("{}")
            return types.SimpleNamespace(poll=lambda: None, wait=lambda timeout=None: 5)
        self.log.append("recorder")
        self.commands["recorder"] = argv
        (self.out / base_motion.READY_FILE).touch()
        return types.SimpleNamespace(poll=lambda: None, wait=lambda timeout=None: self._codes[0],
                                     stdin=types.SimpleNamespace(close=self._stop_recorder))

    def _stop_recorder(self) -> None:
        self.log.append("recorder stops")
        (self.out / base_motion.POSES_FILE).touch()

    def _run(self, argv, **_):
        if "--finish" in argv:
            self.log.append("core ends")
            if self._writes_trace:
                (self.out / "trace.json").write_text('{"ticks": 1, "ext": {"trace": {}}}')
        elif argv[0] != "docker":
            self.log.append("driver")
            self.commands["driver"] = argv
        return types.SimpleNamespace(returncode=self._codes[1] if argv[0] != "docker" else 0)

    def record(self, *flags: str, port: int = 50651, model: str = "m_v1.3") -> int:
        return base_motion.main(["record", "--model", model, "--image", "i", "--session", "s", "--sdk-port", str(port),
                                 "--out-dir", str(self._out), "--sdk-python", "py", *flags])


def test_record_watches_the_whole_drive(tmp_path, monkeypatch) -> None:
    host = FakeHost(tmp_path, monkeypatch)
    assert host.record() == 0
    assert host.log == ["session", "recorder", "sleep 2", "driver", "sleep 2", "recorder stops", "core ends"]
    session, recorder, driver = (host.commands[name] for name in ("session", "recorder", "driver"))
    assert "--physics-thread" in session and "--trace-dir" in session  # the pose stream and the torques
    assert recorder[:5] == ["docker", "exec", "--interactive", "rby1-sim-s", base_motion.IMAGE_PYTHON]
    assert recorder[6] == Path(pose_recorder.__file__).read_text()
    arguments = recorder[7:]
    assert arguments[arguments.index("--out") + 1] == "/run/rby1-sim/trace/poses.npz"
    assert [arguments[at + 1] for at, text in enumerate(arguments) if text == "--body"] == ["base", "link_torso_5"]
    assert driver[1].endswith("run_scenario.py") and driver[2] == "G5"
    summary = json.loads((host.out / "summary.json").read_text())
    assert summary["poses"] == "poses.npz" and summary["scenario"] == "G5" and summary["physics_thread"]


def test_record_can_drive_at_constant_speed(tmp_path, monkeypatch) -> None:
    host = FakeHost(tmp_path, monkeypatch)
    assert host.record("--drive", "forward:0.2:5,sideways:-0.1:3", "--pause-s", "1.5", port=50685) == 0
    shell, flag, command = host.commands["driver"]
    assert (shell, flag) == ("bash", "-c")
    assert command.startswith("py ") and "base_drive.py --address \"$RBY1_SIM_ADDRESS\"" in command
    assert command.endswith("--model m_v1.3 --drive=forward:0.2:5,sideways:-0.1:3 --ramp-s 1 --pause-s 1.5")


@pytest.mark.parametrize("fault, code", [({"writes_trace": False}, 3), ({"gets_ready": False}, 5)])
def test_recording_again_keeps_nothing_of_the_earlier_run(tmp_path, monkeypatch, fault, code) -> None:
    # A complete run is there already, and what the new one does not write must not be taken from it.
    run = write_run(tmp_path / "out", "m_v1.3_G5_default_r1", kinds=("forward",))
    (run / "notes.md").write_text("mine")
    assert base_motion.main(["report", str(run)]) == 0
    host = FakeHost(tmp_path, monkeypatch, **fault)
    monkeypatch.setattr(closed_loop, "_wait_for", lambda path, *_: path.exists())
    assert host.record() == code
    assert json.loads((run / "summary.json").read_text())["trace_complete"] is (code == 5)
    earlier = {"trace.f64", "scenario.json", base_motion.REPORT_FILE}
    assert not earlier & {path.name for path in run.iterdir()}
    assert base_motion.main(["report", str(run)]) == 3
    assert (run / "notes.md").exists()


@pytest.mark.parametrize("flags, port, model, reason", [
    ((), 50051, "m_v1.3", "50051"), (("--drive", "turn:0.5:2"), 50051, "m_v1.3", "50051"),
    (("--drive", "sideways:0.2:2"), 50651, "a_v1.2", "cannot move sideways"),
    # What `report` would refuse after the whole recording:
    (("--drive", "turn:0.5:2", "--ramp-s", "0.1"), 50651, "m_v1.3", "--ramp-s 0.1 is below 0.2 s"),
    (("--drive", "turn:0.5:2,forward:0.2:0.3", "--ramp-s", "0.5"), 50651, "m_v1.3", "forward:0.2:0.3 takes less"),
    (("--drive", "turn:0.5:2", "--pause-s", "0", "--standstill-s", "0.5"), 50651, "m_v1.3", "of standstill after"),
])
def test_record_refuses_before_it_starts_a_session(tmp_path, monkeypatch, capsys, flags, port, model, reason) -> None:
    host = FakeHost(tmp_path, monkeypatch)
    assert host.record(*flags, port=port, model=model) == 3
    assert host.log == [] and reason in capsys.readouterr().err


def test_a_failed_recorder_fails_the_run_and_ends_the_session(tmp_path, monkeypatch, capsys) -> None:
    host = FakeHost(tmp_path, monkeypatch, recorder_code=3)
    assert host.record() == 3
    assert host.log[-1] == "core ends" and "pose_recorder.log" in capsys.readouterr().err


def test_a_failed_drive_is_the_run_s_result(tmp_path, monkeypatch) -> None:
    assert FakeHost(tmp_path, monkeypatch, driver_code=5).record() == 5


def test_the_shortest_accepted_drive_can_be_evaluated(tmp_path) -> None:
    # The worst case of the alignment check: Core's first step up the ramp is already in the event's row.
    steps = round(base_motion.MIN_RAMP_S / DT)
    profile = np.concatenate([np.arange(1, steps + 1) / steps, np.ones(450 - steps), np.zeros(450)])
    run = write_run(tmp_path, kinds=("forward",))
    poses = base_motion.read_poses(run / base_motion.POSES_FILE)
    servo = base_motion.ServoTrack(("wheel_fr",), None, None, 2.6 * profile[:, None])
    segment = base_motion.Segment("forward", 0, 450, base_motion.metrics.Twist(0.2, 0.0, 0.0), rest=700)
    assert segment.inner() == slice(150, 300)
    assert base_motion.travel_metrics(segment, poses, servo)["command_delay_ms"] == pytest.approx(0.0)


@pytest.mark.parametrize("option", ["--ramp-s", "--pause-s", "--standstill-s"])
@pytest.mark.parametrize("value", ["-1", "nan", "inf", "soon"])
def test_a_time_that_is_none_is_a_usage_error(tmp_path, monkeypatch, option, value) -> None:
    host = FakeHost(tmp_path, monkeypatch)
    with pytest.raises(SystemExit) as error:
        host.record("--drive", "turn:0.5:2", f"{option}={value}")
    assert error.value.code == 2 and host.log == []


# --- base_drive.py --------------------------------------------------------------------------------------------------


def test_drive_segments() -> None:
    forward, turn, sideways = base_drive.parse_drive("forward:0.2:5,turn:-0.5:2.5,sideways:0.1:3")
    assert (forward.linear, forward.angular, forward.seconds) == ((0.2, 0.0), 0.0, 5.0)
    assert (turn.linear, turn.angular) == ((0.0, 0.0), -0.5) and sideways.linear == (0.0, 0.1)
    base_drive.check_drive((forward, turn), "a_v1.2")


@pytest.mark.parametrize("text", ["forward", "forward:0.2", "up:0.1:1", "forward:0:1", "forward:20:1", "turn:0.5:0",
                                  "turn:nan:1", "turn:0.5:inf", "forward:0.2:5,"])
def test_a_wrong_drive_is_refused(text) -> None:
    with pytest.raises(argparse.ArgumentTypeError):
        base_drive.parse_drive(text)


def test_a_movement_ramps_then_holds_its_speed() -> None:
    sdk = MagicMock()
    builder = sdk.SE2VelocityCommandBuilder.return_value
    builder.set_command_header.return_value = builder.set_minimum_time.return_value = builder
    robot = sdk.create_robot.return_value
    robot.model.return_value.robot_joint_names = list(JOINTS)
    robot.send_command.return_value.get.return_value.finish_code = sdk.RobotCommandFeedback.FinishCode.Ok
    session = base_drive.DriveSession("127.0.0.1:50651", "m_v1.3", sdk=sdk, clock=lambda: 42)
    session.sleep = lambda seconds: session.event("sleep", seconds=seconds)
    base_drive.run_drive(session, base_drive.parse_drive("turn:0.5:4"), ramp_s=1.0, pause_s=2.0)
    sdk.CommandHeaderBuilder.return_value.set_control_hold_time.assert_called_once_with(4.0)
    builder.set_minimum_time.assert_called_once_with(1.0)
    builder.set_velocity.assert_called_once_with([0.0, 0.0], 0.5)
    names = [event["event"] for event in session.events]
    assert names[-4:] == ["sleep", "se2_velocity", "se2_velocity_done", "sleep"]
    assert session.events[-3] == {"t_ns": 42, "event": "se2_velocity", "linear": [0.0, 0.0], "angular": 0.5,
                                  "seconds": 4.0, "ramp_seconds": 1.0}


def test_drive_accepts_only_a_simulator_session(capsys) -> None:
    with pytest.raises(SystemExit) as error:
        base_drive.main(["--address", "192.0.2.1:50651", "--model", "m_v1.3", "--drive", "forward:0.2:1",
                         "--events", "x"])
    assert error.value.code == 2 and "refusing" in capsys.readouterr().err
