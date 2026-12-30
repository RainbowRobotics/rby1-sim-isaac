# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Offline checks of the P3.18 consumer smoke: trip counting, the address and port rules, the judges and the
results table."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import pytest

import consumer_smoke
import trip_monitor
from rby1_sim.common.compile_wait import launcher_hang_limit_s

NAMES = ["torso_0", "right_arm_6", "wheel_fl"]


def _word(*bits: int) -> int:
    return sum(1 << bit for bit in bits) | 0b111  # FET, RUN and INIT on, as a healthy board reports


def test_trip_bits_only_on_protected_joints() -> None:
    assert trip_monitor.trip_bits(1, _word(10)) == {"JAM": False, "CUR": False, "BIG": True, "INP": False}
    assert not any(trip_monitor.trip_bits(0, _word(8, 9, 10, 11)).values())


def test_trip_counter_counts_rising_edges_per_joint_and_bit() -> None:
    counter = trip_monitor.TripCounter(NAMES)
    healthy = [(1, _word()), (1, _word()), (0, 0)]
    counter.update(0.0, healthy)
    counter.update(0.02, [(1, _word()), (1, _word(10)), (0, 0)])
    counter.update(0.04, [(1, _word()), (1, _word(10)), (0, 0)])  # latched: no new trip
    counter.update(0.06, healthy)  # a power cycle clears it
    counter.update(0.08, [(1, _word(8, 9)), (1, _word(10)), (0, 0)])
    assert counter.samples == 5
    assert counter.counts() == {"JAM": 1, "CUR": 1, "BIG": 2, "INP": 0}
    assert [e["joint"] for e in counter.events] == ["right_arm_6", "torso_0", "torso_0", "right_arm_6"]
    assert {(e["joint"], e["trip"]) for e in counter.latched()} == {("torso_0", "JAM"), ("torso_0", "CUR"),
                                                                     ("right_arm_6", "BIG")}
    assert counter.latched_at_start == [] and counter.protected_joints == 2


def test_trip_counter_reports_a_trip_latched_before_it_started_apart() -> None:
    counter = trip_monitor.TripCounter(NAMES)
    counter.update(0.0, [(1, _word(10)), (1, _word()), (0, 0)])
    counter.update(0.02, [(1, _word(10)), (1, _word()), (0, 0)])
    assert counter.events == [] and counter.latched_at_start == [{"joint": "torso_0", "trip": "BIG"}]


def test_trip_counter_counts_no_protected_joint_without_motor_type_1() -> None:
    counter = trip_monitor.TripCounter(NAMES)
    counter.update(0.0, [(0, _word(10)), (0, 0), (0, 0)])
    assert counter.protected_joints == 0 and counter.latched_at_start == []


@pytest.mark.parametrize("address", ["127.0.0.1:50051", "192.0.2.1:50681", "127.0.0.1:5005"])
def test_trip_monitor_refuses_other_addresses(address: str) -> None:
    with pytest.raises(SystemExit) as raised:
        trip_monitor.main(["--address", address, "--out", "x.json"])
    assert raised.value.code == 2


def test_smoke_refuses_core_port() -> None:
    with pytest.raises(SystemExit) as raised:
        consumer_smoke.main(["run", "--image", "i", "--model", "m_v1.3", "--sdk-port", "50051", "--out-dir", "o",
                             "--sdk-python", "python3"])
    assert raised.value.code == 2
    with pytest.raises(SystemExit):
        consumer_smoke.main(["run", "--image", "i", "--model", "m_v1.3", "--out-dir", "o", "--sdk-python", "py",
                             "--items", "rt34_py,unknown"])


def _ctx(tmp_path: Path, **overrides) -> consumer_smoke.Context:
    defaults = dict(model="m_v1.3", sdk_port=50681, session="p3cons", ros_tests=["state", "jtc"], item_timeout=900.0,
                    rt_seconds=25.0, sdk_python=Path("py"), sdk_examples=None, rt34_cpp_build=None, ros_image=None,
                    ros_main_image=None, lerobot_python=None, lerobot_src=None)
    defaults.update(overrides)
    return consumer_smoke.Context(argparse.Namespace(**defaults), tmp_path, tmp_path, "rby1-sim-p3cons", {})


def test_rt34_target_follows_the_example() -> None:
    target = consumer_smoke.rt34_target_deg("m")
    assert len(target) == 20
    assert (target["torso_1"], target["torso_2"], target["right_arm_1"], target["left_arm_1"]) == (45, -90, -5, 5)
    assert target["right_arm_5"] == 50 and consumer_smoke.rt34_target_deg("a")["right_arm_5"] == 70


def test_rt34_judge(tmp_path: Path) -> None:
    ctx = _ctx(tmp_path)
    final = {name: math.radians(deg) for name, deg in consumer_smoke.rt34_target_deg("m").items()}
    assert consumer_smoke._rt34_judge(ctx, tmp_path, 0, {"final_position": final}).passed
    assert not consumer_smoke._rt34_judge(ctx, tmp_path, 1, {"final_position": final}).passed
    final["torso_1"] += math.radians(1.5)
    outcome = consumer_smoke._rt34_judge(ctx, tmp_path, 0, {"final_position": final})
    assert not outcome.passed and outcome.data["worst_joint"] == "torso_1"
    assert not consumer_smoke._rt34_judge(ctx, tmp_path, 0, {"final_position": {}}).passed


TRAJECTORY_OK = {"accepted": True, "status": 4, "error_code": 0}


def test_ros2_judge(tmp_path: Path) -> None:
    ctx = _ctx(tmp_path)
    (tmp_path / "driver.log").write_text("[rby1_system_interface] RB-Y1 hardware active\n")
    jtc = {"test": "jtc", "right_arm_controller": {**TRAJECTORY_OK, "final_error_max_rad": 0.2}}
    (tmp_path / "validate.log").write_text('noise\nRESULT {"test": "state", "rate_hz": 100, "finite": true}\n'
                                           f"RESULT {json.dumps(jtc)}\n")
    outcome = consumer_smoke._ros2_judge(ctx, tmp_path, 0, {})
    assert outcome.passed and "not judged" in outcome.detail  # a tracking error alone has no bound
    for failure in ({"status": 6}, {"accepted": False}, {"error_code": -4}, {"status": None}):
        bad = {"test": "jtc", "right_arm_controller": {**TRAJECTORY_OK, **failure}}
        (tmp_path / "validate.log").write_text('RESULT {"test": "state"}\n' f"RESULT {json.dumps(bad)}\n")
        outcome = consumer_smoke._ros2_judge(ctx, tmp_path, 0, {})
        assert not outcome.passed and list(outcome.data["failed_fields"]) == ["jtc"], failure
    (tmp_path / "validate.log").write_text('RESULT {"test": "state", "rate_hz": 100}\n')
    outcome = consumer_smoke._ros2_judge(ctx, tmp_path, 0, {})
    assert not outcome.passed and outcome.data["tests_without_result"] == ["jtc"]
    (tmp_path / "validate.log").write_text('RESULT {"test": "state", "rate_hz": 100}\n'
                                           'RESULT {"test": "jtc", "error": "timeout"}\n')
    outcome = consumer_smoke._ros2_judge(ctx, tmp_path, 0, {})
    assert not outcome.passed and outcome.data["errors"] == {"jtc": "timeout"}
    (tmp_path / "driver.log").write_text("process has died\n")
    assert "did not report" in consumer_smoke._ros2_judge(ctx, tmp_path, 4, {}).detail


@pytest.mark.parametrize(("result", "failures"), [
    ({"test": "stop", "stop_success": False, "message": "x"}, ["stop_success=False"]),
    ({"test": "switch", "a->b": {"ok": True}, "b->a": {"ok": False}}, ["b->a.ok=False"]),
    ({"test": "state", "finite": False}, ["finite=False"]),
    ({"test": "group", "accepted": 1, "status": 4, "error_code": 0}, ["accepted=1"]),
    ({"test": "cartesian_impedance_right_arm", "final_position_error_m": 0.033}, []),
])
def test_validate_failures(result: dict, failures: list[str]) -> None:
    assert consumer_smoke.validate_failures(result) == failures


def test_guard_limits_are_told_apart_per_test() -> None:
    driver = "\n".join(f"[WARN] [{t}] [rby1_system_interface.RBY1System]: Commands were limited by the driver guards "
                       f"{n} times (limits, tracking error, step)" for t, n in ((10.5, 3), (12.0, 100), (19.0, 7),
                                                                              (30.0, 1)))
    times = '11.0 RESULT {"test": "ready"}\n20.0 RESULT {"test": "jtc", "x": 1}\n'
    guard = consumer_smoke.guard_limits_by_test(driver, times)
    assert guard == {"warnings": 4, "limited_commands": 111,
                     "by_test": {"ready": 3, "jtc": 107, "after the last test": 1}}


def _main_logs(out: Path, devices: tuple[str, str] = (".*", ".*"), steps: dict[str, str] | None = None) -> None:
    (out / "steps").mkdir(exist_ok=True)
    # The examples' own "all" requests come later and log ".*" whatever is_simulator() says.
    (out / "driver.log").write_text("[rby1_ros2_driver]: Robot Info: Model=M, Version=1.3\n"
                                    f"Power OFF [{devices[0]}]...\nPower ON [{devices[1]}]...\n"
                                    "Power ON [.*]...\nServo ON [.*]...\nPower OFF [.*]...\n")
    texts = {"power_off_48v": "response:\nStateOnOff_Response(success=True, message='ok')",
             "power_on_48v": "response:\nStateOnOff_Response(success=True, message='ok')",
             "zero_pose": "[INFO] Result: True, Code: 1", "joint_command": "[INFO] Result: True, Code: 1",
             "power_control": "[INFO] Power OFF Result: True, msg: Power control success", **(steps or {})}
    for name, text in texts.items():
        (out / "steps" / f"{name}.log").write_text(text + "\n")
    spans = {"power_off_48v": (1, 2), "power_on_48v": (2, 3), "zero_pose": (3, 5), "joint_command": (5, 5),
             "power_control": (5, 6)}
    (out / "steps.txt").write_text("".join(f"{name} 0 {spans[name][0]} {spans[name][1]}\n" for name in texts))


def test_ros2_main_judge(tmp_path: Path) -> None:
    ctx = _ctx(tmp_path)
    _main_logs(tmp_path)
    outcome = consumer_smoke._ros2_main_judge(ctx, tmp_path, 0, {})
    assert outcome.passed and outcome.data["is_simulator_mapping"]
    _main_logs(tmp_path, devices=("48v", "48v"))  # is_simulator() false: the robot's device name went through
    outcome = consumer_smoke._ros2_main_judge(ctx, tmp_path, 0, {})
    assert not outcome.passed and not outcome.data["is_simulator_mapping"]
    _main_logs(tmp_path, steps={"joint_command": "[ERROR] Ready pose failed with code: 3"})
    outcome = consumer_smoke._ros2_main_judge(ctx, tmp_path, 0, {})
    assert not outcome.passed and "joint_command" in outcome.detail
    (tmp_path / "driver.log").write_text("[CONNECTION ERROR]\n")
    assert "did not connect" in consumer_smoke._ros2_main_judge(ctx, tmp_path, 4, {}).detail


GRIPPER_LOG = """INFO   Dynamixel ID 0 \u2014 OK (model 1020)
INFO   Dynamixel ID 1 \u2014 OK (model 1020)
INFO   Homing complete \u2014 min=[-0.785398 -0.785398], max=[0.785398 0.785398]
INFO === Demo complete ===
"""


def test_gripper_judge(tmp_path: Path) -> None:
    ctx = _ctx(tmp_path)
    (tmp_path / "consumer.log").write_text(GRIPPER_LOG)
    outcome = consumer_smoke._gripper_judge(ctx, tmp_path, 0, {})
    assert outcome.passed and outcome.data["homing_range"] == [1.5708, 1.5708]
    assert not consumer_smoke._gripper_judge(ctx, tmp_path, 1, {}).passed
    (tmp_path / "consumer.log").write_text(GRIPPER_LOG.replace("min=[-0.785398 -0.785398]", "min=[0.785398 0.785398]"))
    assert not consumer_smoke._gripper_judge(ctx, tmp_path, 0, {}).passed  # no travel: no end stop found
    (tmp_path / "consumer.log").write_text(GRIPPER_LOG.replace("=== Demo complete ===", ""))
    assert not consumer_smoke._gripper_judge(ctx, tmp_path, 0, {}).passed


@pytest.mark.parametrize(("trips", "problem"), [
    ({}, "no trips.json"), ({"samples": 0, "protected_joints": 24}, "no state"),
    ({"samples": 10, "protected_joints": 0}, "no joint reported protection"),
    ({"samples": 10, "protected_joints": 24}, None),
])
def test_trip_count_problem(trips: dict, problem: str | None) -> None:
    found = consumer_smoke.trip_count_problem(trips)
    assert found is None if problem is None else problem in found


def test_ready_document_only_of_this_runner(tmp_path: Path) -> None:
    ready = tmp_path / "ready.json"
    assert consumer_smoke.ready_document(ready, 42) is None
    ready.write_text(json.dumps({"pid": 41, "epoch": 1}))  # left by an earlier, killed run
    assert consumer_smoke.ready_document(ready, 42) is None
    ready.write_text(json.dumps({"pid": 42, "epoch": 1}))
    assert consumer_smoke.ready_document(ready, 42) == {"pid": 42, "epoch": 1}
    ready.write_text("{")
    assert consumer_smoke.ready_document(ready, 42) is None


@pytest.mark.parametrize(("passed", "code"), [([True, True], 0), ([True, None], 3), ([None, False], 4), ([], 0)])
def test_items_exit_code(passed: list, code: int) -> None:
    assert consumer_smoke.items_exit_code([{"passed": p} for p in passed]) == code


def test_plant_protection() -> None:
    on = "[CoreLink] linked with rby1 core 0.12.0 (epoch 1, friction engine, servo model 0, protection on)\n"
    off = on.replace("protection on", "protection off")
    assert consumer_smoke.plant_protection(on * 2) == {"links": 2, "protection": ["on", "on"], "on_every_link": True}
    assert not consumer_smoke.plant_protection(on + off)["on_every_link"]
    assert not consumer_smoke.plant_protection("")["on_every_link"]


class _FakeSession:
    pid = 4242

    def __init__(self, code: int | None) -> None:
        self.code = code

    def poll(self) -> int | None:
        return self.code

    def wait(self, timeout: float | None = None) -> int:
        return self.code or 0

    def kill(self) -> None:
        pass


def _run_args(tmp_path: Path, **overrides) -> argparse.Namespace:
    args = dict(image="i", model="m_v1.3", session="p3cons", sdk_port=50681, out_dir=tmp_path / "out", items=["gripper"],
                lock=None, accept_nvidia_eula=False, ready_timeout=5.0, item_timeout=900.0, sdk_python=Path("py"),
                sdk_examples=None, rt_seconds=25.0, rt34_cpp_build=None, ros_image=None, ros_main_image=None,
                ros_tests=[], lerobot_python=None, lerobot_src=None)
    args.update(overrides)
    return argparse.Namespace(**args)


def _no_session(monkeypatch: pytest.MonkeyPatch, tmp_path: Path, code: int | None) -> None:
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setattr(consumer_smoke.subprocess, "Popen", lambda *a, **k: _FakeSession(code))
    monkeypatch.setattr(consumer_smoke, "_cli", lambda *a, **k: None)


def test_run_passes_the_code_of_a_session_that_ended_before_ready(monkeypatch, tmp_path: Path) -> None:
    _no_session(monkeypatch, tmp_path, 3)  # rby1-sim run: port taken
    assert consumer_smoke.run(_run_args(tmp_path)) == 3
    results = json.loads((tmp_path / "out" / "results.json").read_text())
    assert results["rc"] == 3 and "exited 3" in results["error"]


def test_run_leaves_the_ready_timeout_to_rby1_sim_run(monkeypatch, tmp_path: Path) -> None:
    # rby1-sim run extends it while Isaac Sim compiles; the tool must not give up on a session the run waits for.
    _no_session(monkeypatch, tmp_path, 5)
    commands, waits = [], []
    monkeypatch.setattr(consumer_smoke.subprocess, "Popen", lambda argv, **k: commands.append(argv) or _FakeSession(5))
    monkeypatch.setattr(consumer_smoke, "_wait_for", lambda ready, timeout, process: waits.append(timeout))
    assert consumer_smoke.run(_run_args(tmp_path, ready_timeout=60.0)) == 5
    assert commands[0][commands[0].index("--ready-timeout") + 1] == "60"
    assert waits == [launcher_hang_limit_s(60.0)]


def test_run_returns_70_on_an_internal_error(monkeypatch, tmp_path: Path) -> None:
    _no_session(monkeypatch, tmp_path, None)
    monkeypatch.setattr(consumer_smoke, "ready_document", lambda path, pid: {"pid": pid})

    def broken(*args, **kwargs):
        raise RuntimeError("bug")
    monkeypatch.setattr(consumer_smoke, "_run_item", broken)
    assert consumer_smoke.run(_run_args(tmp_path)) == 70
    assert "RuntimeError" in json.loads((tmp_path / "out" / "results.json").read_text())["error"]


def test_lerobot_judge_needs_all_13_checks(tmp_path: Path) -> None:
    ctx = _ctx(tmp_path)
    (tmp_path / "e2e").mkdir()
    checks = [{"check": f"c{i}", "ok": True, "detail": ""} for i in range(13)]
    (tmp_path / "e2e" / "report.json").write_text(json.dumps({"results": checks}))
    assert consumer_smoke._lerobot_judge(ctx, tmp_path, 0, {}).passed
    (tmp_path / "e2e" / "report.json").write_text(json.dumps({"results": checks[:12]}))
    assert not consumer_smoke._lerobot_judge(ctx, tmp_path, 0, {}).passed
    assert consumer_smoke._lerobot_judge(_ctx(tmp_path, model="a_v1.2"), tmp_path, 0, {}).passed


def test_missing_inputs_make_an_item_not_run(tmp_path: Path) -> None:
    ctx = _ctx(tmp_path)
    table = consumer_smoke.consumers()
    assert "--sdk-examples" in table["rt34_py"].missing(ctx)
    assert "--lerobot-python" in table["lerobot"].missing(ctx)
    assert "--ros-main-image" in table["ros2_main"].missing(ctx)
    result = consumer_smoke._run_item(ctx, table["lerobot"], first=True)
    assert result["status"] == "미실행" and result["passed"] is None


def test_core_log_counts() -> None:
    text = ("[Hardware::ServoOn] Joint right_arm_6 is in big error state.\n"
            "[IsaacSimulation] MajorFault: plant fault (plant protocol 10.3); power off\n"
            "[App] App main\n")
    assert consumer_smoke.core_log_counts(text) == {"servo_on_trip_refusals": 1, "minor_faults": 0, "major_faults": 1}
    minor = "[ControlManager] Control Manager state changed to 'MinorFault'.\n"
    assert consumer_smoke.core_log_counts(minor * 2)["minor_faults"] == 2


def test_table() -> None:
    results = {"items": [
        {"item": "rt34_py", "status": "PASS", "detail": "ok", "trips": 0, "trip_counts": {"JAM": 0},
         "trip_events": [], "protected_joints": 24, "control_manager_faults": 0,
         "core_log": {"servo_on_trip_refusals": 0, "minor_faults": 0, "major_faults": 0}, "seconds": 31.2},
        {"item": "lerobot", "status": "FAIL", "detail": "12/13", "trips": 1, "trip_counts": {"BIG": 1},
         "trip_events": [{"joint": "right_arm_6", "trip": "BIG", "t": 1.0}], "protected_joints": 24,
         "control_manager_faults": 1, "core_log": {"servo_on_trip_refusals": 1, "major_faults": 0}, "seconds": 120.0},
        {"item": "ros2", "status": "미실행", "detail": "image missing", "passed": None},
    ]}
    lines = consumer_smoke.table(results).splitlines()
    assert len(lines) == 5
    assert "| rt34_py | PASS | ok | 0 | 24 | 0 | 0 / 0 / 0 | 31.2 |" == lines[2]
    assert "1 (BIG 1; right_arm_6)" in lines[3] and "| 1 / — / 0 |" in lines[3]  # an older results.json: no minor
    assert lines[4] == "| ros2 | 미실행 | image missing | — | — | — | — | — |"


def test_ros2_tests_leave_model_a_only_tests_out_on_model_m(tmp_path: Path) -> None:
    tests = ["state", "impedance", "base"]
    run, skipped = consumer_smoke.ros2_tests(_ctx(tmp_path, ros_tests=tests))
    assert run == ["state", "impedance"] and list(skipped) == ["base"]
    assert consumer_smoke.ros2_tests(_ctx(tmp_path, ros_tests=tests, model="a_v1.2")) == (tests, {})
    ctx = _ctx(tmp_path, ros_tests=tests)
    (tmp_path / "driver.log").write_text("RB-Y1 hardware active\n")
    (tmp_path / "validate.log").write_text('RESULT {"test": "state"}\nRESULT {"test": "impedance_right_arm"}\n')
    assert not consumer_smoke._ros2_judge(ctx, tmp_path, 0, {}).passed  # impedance_torso is missing
    (tmp_path / "validate.log").write_text('RESULT {"test": "state"}\nRESULT {"test": "impedance_right_arm"}\n'
                                           'RESULT {"test": "impedance_torso"}\n')
    outcome = consumer_smoke._ros2_judge(ctx, tmp_path, 0, {})
    assert outcome.passed and "not run: base" in outcome.detail
