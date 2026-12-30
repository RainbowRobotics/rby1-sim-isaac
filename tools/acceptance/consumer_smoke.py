# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Consumer smoke of one simulator session with the default configuration (P3.18).

    consumer_smoke.py run --image IMG --model m_v1.3 --session p3cons --sdk-port 50681 --out-dir DIR \\
        --sdk-python PY [--items ros2,rt34_py,rt34_cpp,gripper,lerobot] [--lock FILE] [item options]
    consumer_smoke.py table RESULTS.json

``run`` starts one ``rby1-sim run`` session (default configuration: protection on, ``observation.current`` as the
image ships it; with the gripper bridge) and drives it with the programs users point at a robot, one after the other:

- ``ros2``: the rby1-ros2 ros2_control driver (``rby1_sim.launch.py``) and its ``tools/sim_validation/validate.py``
  tests, in an rby1-ros2 container that joins the session container's network namespace. There the driver's own
  default ``127.0.0.1:50051`` is the session's Core, as on a robot PC, and nothing binds or reaches the host's 50051.
  It passes when every success field validate.py reports holds (goal accepted and succeeded, switch ok, stop
  succeeded, finite state); the tracking errors it reports are recorded, not judged, as are the driver guard's
  limited commands, per test.
- ``ros2_main``: rby1-ros2 ``main``'s ``rby1_driver`` node with its default parameters (``robot_ip``
  ``127.0.0.1:50051``, so its ``is_simulator()`` holds) in the same network namespace: power off and on by the robot's
  device name ``48v``, which the driver must turn into the simulator's ``.*``, then the ``rby1_examples``
  06_zero_pose, 07_joint_command and 01_power_control.
- ``rt34_py``: rby1-sdk's Python example 34 (real-time control) against the session's published port.
- ``rt34_cpp``: the same example in C++, built against the rby1-sdk of the rby1-ros2 image and run in the session's
  network namespace like ``ros2``.
- ``gripper``: ``examples/gripper_example.py --sim --session NAME`` of this repository.
- ``lerobot``: rby1-lerobot's ``isaac_sim_e2e.py`` (13 checks on Model M) against the session's published port.

Before every item but the first, ``rby1-sim reset`` power-cycles the session's Core and resets the world, so an item
starts from the state a fresh session has and a latched trip never carries over. During every item
``trip_monitor.py`` counts the board protection trips the session reports (motor_state bits 8..11 per joint) and the
control manager's faults; Core's ServoOn refusals and its MinorFault and MajorFault lines in ``core.log`` are counted
as well. Trips are recorded, not gated: P3.18 asks for the counts with protection on. A count that is not there is a
failure, though: an item fails when the monitor wrote none, saw no state, or saw no joint that reports protection
(then 0 trips would mean nothing). The plant's link lines must say ``protection on`` for every link of the session.

The example 34 programs wait for Ctrl-C by design. They get SIGINT ``--rt-seconds`` after they started; they pass
when they then exit 0 and the robot stands at the example's target. Every other item passes on its own result.

``run`` takes the GPU lock (``--lock``) before the session starts and holds it until the session has ended. It
accepts only the session ports 50681-50690 (DEC-18), never Core's 50051.

``table`` prints the Markdown results table of a ``run``.

Exit codes (DEC-08): 0 every requested item ran and passed, 2 usage, 3 no item failed but a requested item could not
run (an input or an image is missing; the item is 미실행), 4 an item failed or the plant did not report protection on,
5 the session did not come up, 70 an internal error. When ``rby1-sim run`` itself ends before the session is ready, its
exit code is passed through.
"""
from __future__ import annotations

import argparse
import fcntl
import json
import math
import os
import re
import shlex
import signal
import subprocess
import sys
import time
import traceback
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(REPO / "src"))

from rby1_sim.common import session_files  # noqa: E402
from rby1_sim.common.compile_wait import launcher_hang_limit_s  # noqa: E402

SESSION_PORTS = range(50681, 50691)  # rby1_sim.cli.isolation.SESSION_SDK_PORTS (DEC-18)
ITEMS = ("ros2", "ros2_main", "rt34_py", "rt34_cpp", "gripper", "lerobot")
SDK_MODEL = {"a_v1.2": "a", "m_v1.2": "m", "m_v1.3": "m"}
ROS_MODEL = {"a_v1.2": ("a", "1.2"), "m_v1.2": ("m", "1.2"), "m_v1.3": ("m", "1.3")}
ROS_TESTS = ("state", "ready", "jtc", "stream", "impedance", "gravity", "base", "group", "cartesian",
             "cartesian_impedance", "impedance_pose", "optimal", "switch", "stop")
# validate.py tests that only fit Model A, with the reason they are not run on another model.
ROS_TESTS_MODEL_A_ONLY = {"base": "validate.py's base test drives the Model A wheels by name (right_wheel, left_wheel)"}
# The RESULT names a validate.py test reports when it runs to its end; a test not listed reports its own name, and a
# test that raised reports its own name with an "error" field.
ROS_RESULT_NAMES = {"stream": ("stream_position",), "impedance": ("impedance_right_arm", "impedance_torso"),
                    "gravity": ("gravity_compensation",), "group": ("joint_group_position",),
                    "cartesian": ("cartesian_right_arm",), "cartesian_impedance": ("cartesian_impedance_right_arm",),
                    "impedance_pose": ("impedance_pose_right_arm",), "optimal": ("optimal_control_body",),
                    "realtime": ("realtime_body",)}
# The success fields validate.py reports and the value each must have: a trajectory goal accepted and finished with
# GoalStatus SUCCEEDED (4) and FollowJointTrajectory SUCCESSFUL (0), a controller switch ok, a stop that succeeded,
# a finite state. Anything else it reports (tracking errors, rates) is a number without a bound of its own.
ROS_SUCCESS_FIELDS = {"accepted": True, "status": 4, "error_code": 0, "ok": True, "stop_success": True, "finite": True}
# rby1_hardware's periodic warning: how many commands its guards (limits, tracking error, step) changed since the last.
ROS_GUARD_LINE = re.compile(r"\[(?P<t>\d+\.\d+)\].*Commands were limited by the driver guards (?P<n>\d+) times")
# ros2_main: the steps of consumers/ros2_main_smoke.sh and the line of its log that says the step succeeded.
ROS_MAIN_STEPS = {
    "power_off_48v": re.compile(r"success=True"),
    "power_on_48v": re.compile(r"success=True"),
    "zero_pose": re.compile(r"Result: True"),
    "joint_command": re.compile(r"Result: True"),
    "power_control": re.compile(r"Power OFF Result: True"),
}
# The power device names the main driver used for the "48v" requests (power.cpp logs them): ".*" only when
# is_simulator() held.
ROS_MAIN_POWER_LINES = {"power_off_48v": re.compile(r"Power OFF \[(?P<device>[^\]]*)\]"),
                        "power_on_48v": re.compile(r"Power (?:is already )?ON \[(?P<device>[^\]]*)\]")}
SIMULATOR_POWER_DEVICE = ".*"
# isaac_sim_e2e.py checks: hold 1, arms 3, loss 2, drive 4 (3 on Model A: no sideways step), stop 1, return 2.
LEROBOT_CHECKS = {"m": 13, "a": 12}
CORE_CONTAINER_ADDRESS = "127.0.0.1:50051"  # Core inside the session's network namespace (docs/cli.md, Sessions)

# Example 34's target, in degrees, per rby1-sdk model (examples/{python,cpp}/34_real_time_control.*).
_RT34_TORSO = {"torso_0": 0.0, "torso_1": 45.0, "torso_2": -90.0, "torso_3": 45.0, "torso_4": 0.0, "torso_5": 0.0}
_RT34_ARM_5 = {"a": 70.0, "m": 50.0}


def rt34_target_deg(sdk_model: str) -> dict[str, float]:
    target = dict(_RT34_TORSO)
    for side, sign in (("right", -1.0), ("left", 1.0)):
        target.update({f"{side}_arm_0": 0.0, f"{side}_arm_1": sign * 5.0, f"{side}_arm_2": 0.0,
                       f"{side}_arm_3": -120.0, f"{side}_arm_4": 0.0, f"{side}_arm_5": _RT34_ARM_5[sdk_model],
                       f"{side}_arm_6": 0.0})
    return target


RT34_TOLERANCE_DEG = 1.0  # the trapezoid ends on the target and Core's servo holds it; 1 deg is a stall, not noise

# Core lines that report a refused ServoOn because of a board trip (sim_rb_motor_status.h), a control manager fault
# (ControlManager::SetState logs every change to a fault state, so none is missed between monitor polls) or any
# other MajorFault (HAL, plant).
CORE_LOG_PATTERNS = {
    "servo_on_trip_refusals": re.compile(r"\[Hardware::ServoOn\] Joint \S+ is in .* error state"),
    "minor_faults": re.compile(r"state changed to 'MinorFault'"),
    "major_faults": re.compile(r"MajorFault"),
}
# The plant's line for every link with Core (tools/isaac_plant CoreLink); it names the protection setting.
PLANT_LINK_LINE = re.compile(r"\[CoreLink\] linked with rby1 core .*protection (?P<protection>on|off)")


def check_port(port: int) -> None:
    if port not in SESSION_PORTS:
        raise ValueError(f"refusing SDK port {port}: only the session ports 50681-50690 (DEC-18)")


@dataclass
class Context:
    args: argparse.Namespace
    out: Path
    state_dir: Path
    container: str
    env: dict[str, str]

    @property
    def address(self) -> str:
        return f"127.0.0.1:{self.args.sdk_port}"

    @property
    def sdk_model(self) -> str:
        return SDK_MODEL[self.args.model]


@dataclass
class Outcome:
    passed: bool
    detail: str
    data: dict = field(default_factory=dict)


@dataclass(frozen=True)
class Consumer:
    """One consumer program: its command, whether it waits for Ctrl-C, and how its result is judged.

    Strategy pattern: ``run`` drives every consumer the same way (reset, monitor, run, judge) and only these parts
    differ, so a new consumer is one more entry in ``consumers()``.
    """

    name: str
    command: Callable[[Context, Path], list[str]]
    judge: Callable[[Context, Path, int, dict], Outcome]
    interrupt_after: Callable[[Context], float | None] = lambda ctx: None
    container: Callable[[Context], str] | None = None  # the container a containerised consumer runs in
    extra_env: Callable[[Context, Path], dict[str, str]] = lambda ctx, out: {}
    timeout: Callable[[Context], float] = lambda ctx: ctx.args.item_timeout
    missing: Callable[[Context], str | None] = lambda ctx: None


# ---------------------------------------------------------------------------------------------------- consumers
def _docker_in_session(ctx: Context, name: str, image: str, mounts: list[str], argv: list[str]) -> list[str]:
    # The session container's network namespace: 127.0.0.1:50051 there is the session's own Core (docs/cli.md).
    # Host uid so the files it writes into the run directory stay removable without sudo.
    # --init: the container's PID 1 forwards Ctrl-C (docker kill --signal INT) to the consumer.
    return ["docker", "run", "--rm", "--init", "--name", name, "--network", f"container:{ctx.container}",
            "--user", f"{os.getuid()}:{os.getgid()}", "-e", "HOME=/tmp", *mounts, image, *argv]


def _ros2_container(ctx: Context) -> str:
    return f"{ctx.container}-ros2"


def ros2_tests(ctx: Context) -> tuple[list[str], dict[str, str]]:
    """The validate.py tests to run on the session's model, and those left out with the reason."""
    if ROS_MODEL[ctx.args.model][0] == "a":
        return list(ctx.args.ros_tests), {}
    skipped = {t: ROS_TESTS_MODEL_A_ONLY[t] for t in ctx.args.ros_tests if t in ROS_TESTS_MODEL_A_ONLY}
    return [t for t in ctx.args.ros_tests if t not in skipped], skipped


def _ros2_command(ctx: Context, out: Path) -> list[str]:
    model, version = ROS_MODEL[ctx.args.model]
    tests, _ = ros2_tests(ctx)
    mounts = ["-v", f"{HERE / 'consumers' / 'ros2_smoke.sh'}:/smoke/ros2_smoke.sh:ro", "-v", f"{out}:/out",
              "-e", "ROS_LOG_DIR=/tmp/ros-log", "-e", "ROS_LOCALHOST_ONLY=1", "-e", "ROS_DOMAIN_ID=90",
              "-e", f"VALIDATE_TIMEOUT_S={int(ctx.args.item_timeout)}"]
    return _docker_in_session(ctx, _ros2_container(ctx), ctx.args.ros_image, mounts,
                              ["bash", "/smoke/ros2_smoke.sh", model, version, "/out", *tests])


def validate_failures(result: dict, path: str = "") -> list[str]:
    """The success fields of one validate.py RESULT that do not hold, as ``where=value``."""
    failures = []
    for key, value in result.items():
        where = f"{path}.{key}" if path else key
        if isinstance(value, dict):
            failures += validate_failures(value, where)
        # The type too: True == 1, and a missing result (None) is no success.
        elif key in ROS_SUCCESS_FIELDS and (type(value) is not type(ROS_SUCCESS_FIELDS[key])
                                            or value != ROS_SUCCESS_FIELDS[key]):
            failures.append(f"{where}={value}")
    return failures


def guard_limits_by_test(driver_log: str, times: str) -> dict:
    """The driver guard's limited commands, in total and per validate.py test.

    A test's RESULT line is printed when it ends, so a warning stamped after the previous RESULT and up to this one
    belongs to this test; one after the last RESULT to the driver's shutdown.
    """
    ends = []
    for line in times.splitlines():
        stamp, _, rest = line.partition(" ")
        if name := re.search(r'"test": "([^"]+)"', rest):
            ends.append((float(stamp), name.group(1)))
    by_test: dict[str, int] = {}
    warnings = limited = 0
    for match in ROS_GUARD_LINE.finditer(driver_log):
        stamp, count = float(match["t"]), int(match["n"])
        warnings += 1
        limited += count
        test = next((name for end, name in ends if stamp <= end), "after the last test")
        by_test[test] = by_test.get(test, 0) + count
    return {"warnings": warnings, "limited_commands": limited, "by_test": by_test}


def _read(path: Path) -> str:
    return path.read_text(errors="replace") if path.exists() else ""


def _ros2_judge(ctx: Context, out: Path, rc: int, trips: dict) -> Outcome:
    driver = _read(out / "driver.log")
    results = [json.loads(line[len("RESULT "):]) for line in _read(out / "validate.log").splitlines()
               if line.startswith("RESULT ")]
    active = "RB-Y1 hardware active" in driver
    tests, skipped = ros2_tests(ctx)
    errors = {r["test"]: r["error"] for r in results if "error" in r}
    failed = {r["test"]: f for r in results if (f := validate_failures(r))}
    reported = [r["test"] for r in results]
    guard = guard_limits_by_test(driver, _read(out / "validate.times"))
    data = {"driver_active": active, "tests_requested": tests, "tests_not_run": skipped, "tests_reported": reported,
            "errors": errors, "failed_fields": failed, "driver_guard": guard, "results": results}
    not_run = f"; not run: {', '.join(skipped)} (Model A only)" if skipped else ""
    guarded = (f"; driver guard limited {guard['limited_commands']} commands in {len(guard['by_test'])} tests"
               if guard["limited_commands"] else "")
    if not active:
        return Outcome(False, "the driver did not report 'RB-Y1 hardware active'", data)
    if rc != 0:
        return Outcome(False, f"validate.py exited {rc}", data)
    missing = [t for t in tests if t not in errors and not set(ROS_RESULT_NAMES.get(t, (t,))) <= set(reported)]
    data["tests_without_result"] = missing
    if errors or missing or failed:
        return Outcome(False, f"errors: {errors}, no result: {missing}, failed success fields: {failed}"
                              f"{not_run}{guarded}", data)
    return Outcome(True, f"driver active; {len(tests)} validate.py tests ran, every success field held (tracking "
                         f"errors recorded, not judged){not_run}{guarded}", data)


def _ros2_main_container(ctx: Context) -> str:
    return f"{ctx.container}-ros2-main"


def _ros2_main_command(ctx: Context, out: Path) -> list[str]:
    model, _ = ROS_MODEL[ctx.args.model]
    mounts = ["-v", f"{HERE / 'consumers' / 'ros2_main_smoke.sh'}:/smoke/ros2_main_smoke.sh:ro", "-v", f"{out}:/out",
              "-e", "ROS_LOG_DIR=/tmp/ros-log", "-e", "ROS_LOCALHOST_ONLY=1", "-e", "ROS_DOMAIN_ID=91"]
    return _docker_in_session(ctx, _ros2_main_container(ctx), ctx.args.ros_main_image, mounts,
                              ["bash", "/smoke/ros2_main_smoke.sh", model, "/out"])


def _ros2_main_judge(ctx: Context, out: Path, rc: int, trips: dict) -> Outcome:
    driver = _read(out / "driver.log")
    driver_lines = driver.splitlines()
    # steps.txt: NAME RC DRIVER_LINES_BEFORE DRIVER_LINES_AFTER (consumers/ros2_main_smoke.sh)
    ran = {fields[0]: [int(v) for v in fields[1:]] for line in _read(out / "steps.txt").splitlines()
           if len(fields := line.split()) == 4}
    steps = {}
    for name, success in ROS_MAIN_STEPS.items():
        log = _read(out / "steps" / f"{name}.log")
        steps[name] = {"rc": ran[name][0] if name in ran else None, "succeeded": bool(success.search(log))}
    # Only what the driver logged during the step itself: the examples' own "all" requests also log ".*".
    devices = {name: [m["device"] for text in driver_lines[ran[name][1]:ran[name][2]] if (m := line.search(text))]
               if name in ran else [] for name, line in ROS_MAIN_POWER_LINES.items()}
    simulator = all(devices[name] and set(devices[name]) == {SIMULATOR_POWER_DEVICE} for name in devices)
    up = "Robot Info: Model=" in driver
    data = {"driver_up": up, "steps": steps, "power_devices": devices, "is_simulator_mapping": simulator}
    if not up:
        return Outcome(False, "the driver did not connect ('Robot Info' missing)", data)
    bad = [name for name, step in steps.items() if step["rc"] != 0 or not step["succeeded"]]
    if not simulator:
        bad.append(f"power device for '48v' was {devices}, not '{SIMULATOR_POWER_DEVICE}'")
    if rc != 0 or bad:
        return Outcome(False, f"exit {rc}; failed: {bad}", data)
    return Outcome(True, "driver connected; '48v' power off/on mapped to '.*' (is_simulator()); 06_zero_pose, "
                         "07_joint_command and 01_power_control succeeded", data)


def _rt34_py_command(ctx: Context, out: Path) -> list[str]:
    example = ctx.args.sdk_examples / "python" / "34_real_time_control.py"
    return [str(ctx.args.sdk_python), str(example), "--address", ctx.address, "--model", ctx.sdk_model]


def _rt34_cpp_container(ctx: Context) -> str:
    return f"{ctx.container}-rt34"


def _rt34_cpp_command(ctx: Context, out: Path) -> list[str]:
    binary = ctx.args.rt34_cpp_build / "example_34_real_time_control"
    return _docker_in_session(ctx, _rt34_cpp_container(ctx), ctx.args.ros_image,
                              ["-v", f"{ctx.args.rt34_cpp_build}:/rt34:ro"],
                              ["/rt34/" + binary.name, "--address", CORE_CONTAINER_ADDRESS, "--model", ctx.sdk_model])


def _rt34_judge(ctx: Context, out: Path, rc: int, trips: dict) -> Outcome:
    target = rt34_target_deg(ctx.sdk_model)
    final = trips.get("final_position", {})
    errors = {name: abs(math.degrees(final[name]) - deg) for name, deg in target.items() if name in final}
    worst = max(errors, key=errors.get) if errors else None
    data = {"final_error_deg": {k: round(v, 4) for k, v in errors.items()}, "worst_joint": worst,
            "worst_error_deg": round(errors[worst], 4) if worst else None}
    if rc != 0:
        return Outcome(False, f"exited {rc} after SIGINT", data)
    if len(errors) != len(target):
        return Outcome(False, "the monitor has no final position of every target joint", data)
    if errors[worst] > RT34_TOLERANCE_DEG:
        return Outcome(False, f"{worst} {errors[worst]:.3f} deg from the example's target", data)
    return Outcome(True, f"exit 0 after SIGINT; at the target (worst {worst} {errors[worst]:.3f} deg)", data)


def _gripper_command(ctx: Context, out: Path) -> list[str]:
    return [str(ctx.args.sdk_python), str(REPO / "examples" / "gripper_example.py"), "--sim", "--session",
            ctx.args.session]


# What gripper_example.py logs on its way: both Dynamixel IDs, the homing range and the end of the demo.
GRIPPER_MARKS = {"dynamixel_0": re.compile(r"Dynamixel ID 0 . OK"), "dynamixel_1": re.compile(r"Dynamixel ID 1 . OK"),
                 "homing": re.compile(r"Homing complete . min=\[(?P<min>[^\]]*)\], max=\[(?P<max>[^\]]*)\]"),
                 "demo": re.compile(r"=== Demo complete ===")}


def _gripper_judge(ctx: Context, out: Path, rc: int, trips: dict) -> Outcome:
    log = _read(out / "consumer.log")
    marks = {name: pattern.search(log) for name, pattern in GRIPPER_MARKS.items()}
    data = {name: bool(match) for name, match in marks.items()}
    if homing := marks["homing"]:
        lower = [float(v) for v in homing["min"].split()]
        upper = [float(v) for v in homing["max"].split()]
        data["homing_range"] = [round(b - a, 4) for a, b in zip(lower, upper)]
    # A homing whose range is zero found no end stop: the fingers did not move.
    homed = len(data.get("homing_range", [])) == 2 and all(r > 0 for r in data["homing_range"])
    missing = [name for name, found in data.items() if found is False]
    if rc != 0 or missing or not homed:
        return Outcome(False, f"exit {rc}; missing: {missing}; homing range {data.get('homing_range')}", data)
    return Outcome(True, f"exit 0; IDs 0 and 1 OK, homing range {data['homing_range']} rad, demo complete", data)


def _lerobot_script(ctx: Context) -> Path:
    return ctx.args.lerobot_src / "lerobot-teleoperator-rby1" / "scripts" / "isaac_sim_e2e.py"


def _lerobot_command(ctx: Context, out: Path) -> list[str]:
    return [str(ctx.args.lerobot_python), "-X", "faulthandler", str(_lerobot_script(ctx)), "--address", ctx.address,
            "--out", str(out / "e2e")]


def _lerobot_judge(ctx: Context, out: Path, rc: int, trips: dict) -> Outcome:
    report = out / "e2e" / "report.json"
    if not report.exists():
        return Outcome(False, f"exit {rc}, no report.json")
    results = json.loads(report.read_text())["results"]
    passed = [r["check"] for r in results if r["ok"]]
    failed = [r["check"] for r in results if not r["ok"]]
    data = {"checks": len(results), "passed": len(passed), "failed": failed, "results": results}
    expected = LEROBOT_CHECKS[ctx.sdk_model]
    ok = rc == 0 and not failed and len(results) == expected
    return Outcome(ok, f"{len(passed)}/{len(results)} checks passed (expected {expected}), exit {rc}", data)


def _missing_file(path_of: Callable[[Context], Path | None], what: str) -> Callable[[Context], str | None]:
    def missing(ctx: Context) -> str | None:
        path = path_of(ctx)
        return None if path is not None and path.exists() else f"{what} not given or missing ({path})"
    return missing


def _missing_image(attribute: str, option: str) -> Callable[[Context], str | None]:
    def missing(ctx: Context) -> str | None:
        image = getattr(ctx.args, attribute)
        if not image:
            return f"{option} not given"
        found = subprocess.run(["docker", "image", "inspect", image], capture_output=True, check=False)
        return None if found.returncode == 0 else f"image {image} not found"
    return missing


def _all_missing(*checks: Callable[[Context], str | None]) -> Callable[[Context], str | None]:
    def missing(ctx: Context) -> str | None:
        return next((reason for check in checks if (reason := check(ctx))), None)
    return missing


def consumers() -> dict[str, Consumer]:
    rt_seconds = lambda ctx: ctx.args.rt_seconds  # noqa: E731
    return {
        "ros2": Consumer("ros2", _ros2_command, _ros2_judge, container=_ros2_container,
                         timeout=lambda ctx: ctx.args.item_timeout + 180,
                         missing=_missing_image("ros_image", "--ros-image")),
        "ros2_main": Consumer("ros2_main", _ros2_main_command, _ros2_main_judge, container=_ros2_main_container,
                              timeout=lambda ctx: 900.0, missing=_missing_image("ros_main_image", "--ros-main-image")),
        "rt34_py": Consumer("rt34_py", _rt34_py_command, _rt34_judge, interrupt_after=rt_seconds,
                            missing=_missing_file(lambda ctx: ctx.args.sdk_examples and
                                                  ctx.args.sdk_examples / "python" / "34_real_time_control.py",
                                                  "--sdk-examples")),
        "rt34_cpp": Consumer("rt34_cpp", _rt34_cpp_command, _rt34_judge, interrupt_after=rt_seconds,
                             container=_rt34_cpp_container,
                             missing=_all_missing(_missing_image("ros_image", "--ros-image"), _missing_file(
                                 lambda ctx: ctx.args.rt34_cpp_build and
                                 ctx.args.rt34_cpp_build / "example_34_real_time_control", "--rt34-cpp-build"))),
        "gripper": Consumer("gripper", _gripper_command, _gripper_judge),
        # The plugin writes a robot profile per connect; keep it in the run directory, not in ~/.cache.
        "lerobot": Consumer("lerobot", _lerobot_command, _lerobot_judge,
                            extra_env=lambda ctx, out: {"RBY1_PROFILE_DIR": str(out / "profiles")},
                            missing=_all_missing(_missing_file(lambda ctx: ctx.args.lerobot_python, "--lerobot-python"),
                                                 _missing_file(lambda ctx: ctx.args.lerobot_src and
                                                               _lerobot_script(ctx), "--lerobot-src"))),
    }


# ---------------------------------------------------------------------------------------------------- session
def _cli(ctx: Context, *argv: str, timeout: float = 300) -> subprocess.CompletedProcess:
    return subprocess.run([sys.executable, "-m", "rby1_sim.cli", *argv], env=ctx.env, capture_output=True, text=True,
                          timeout=timeout, check=False)


def _wait_for(ready: Callable[[], bool], timeout: float, process: subprocess.Popen | None = None) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if ready():
            return True
        if process is not None and process.poll() is not None:
            return False
        time.sleep(0.5)
    return False


def ready_document(path: Path, runner_pid: int) -> dict | None:
    """The session's ready.json if this run's runner wrote it.

    A ready.json left by an earlier run that was killed stays until the new runner prepares the session directory,
    which happens after it started; only the runner's own pid in the document tells the two apart.
    """
    try:
        document = json.loads(path.read_text())
    except (OSError, ValueError):
        return None
    return document if document.get("pid") == runner_pid else None


@contextmanager
def _held(lock: Path | None) -> Iterator[None]:
    # In this process, not as a flock(1) child, so no lock waiter outlives a timeout (closed_loop.py does the same).
    if lock is None:
        yield
        return
    with lock.open("a") as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        yield


def _size(path: Path) -> int:
    return path.stat().st_size if path.exists() else 0


def core_log_counts(text: str) -> dict[str, int]:
    return {key: sum(1 for line in text.splitlines() if pattern.search(line))
            for key, pattern in CORE_LOG_PATTERNS.items()}


def trip_count_problem(trips: dict) -> str | None:
    """Why a monitor result is no trip count, or None when it is one."""
    if not trips:
        return "the trip monitor wrote no trips.json"
    if not trips.get("samples"):
        return "the trip monitor saw no state"
    if not trips.get("protected_joints"):
        return "no joint reported protection (motor_type 1), so 0 trips would mean nothing"
    return None


def _run_item(ctx: Context, consumer: Consumer, first: bool) -> dict:
    out = ctx.out / consumer.name
    out.mkdir(parents=True, exist_ok=True)
    os.chmod(out, 0o777)  # containers of the item write here
    result: dict = {"item": consumer.name, "load_before": os.getloadavg()}
    if reason := consumer.missing(ctx):
        result.update(status="미실행", passed=None, detail=reason)
        return result
    if not first:
        reset = _cli(ctx, "reset", "--session", ctx.args.session, timeout=300)
        result["reset_rc"] = reset.returncode
        if reset.returncode != 0:
            result.update(status="FAIL", passed=False, detail=f"rby1-sim reset exited {reset.returncode}: "
                                                              f"{reset.stderr.strip()[-300:]}")
            return result
    core_log = ctx.state_dir / "core.log"
    core_offset = _size(core_log)
    ready_file = out / "monitor.ready"
    ready_file.unlink(missing_ok=True)
    monitor = subprocess.Popen([str(ctx.args.sdk_python), str(HERE / "trip_monitor.py"), "--address", ctx.address,
                                "--model", ctx.sdk_model, "--out", str(out / "trips.json"),
                                "--ready-file", str(ready_file)],
                               stdout=(out / "monitor.log").open("w"), stderr=subprocess.STDOUT)
    if not _wait_for(ready_file.exists, 30, monitor):
        monitor.kill()
        result.update(status="FAIL", passed=False, detail="the trip monitor did not see the session")
        return result
    command = consumer.command(ctx, out)
    result["command"] = shlex.join(command)
    started = time.monotonic()
    with (out / "consumer.log").open("w") as log:
        # No stdin: the gripper example asks for input after its demo and ends at end of file.
        process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                   env={**ctx.env, **consumer.extra_env(ctx, out)}, cwd=out)
        rc = _wait_consumer(ctx, consumer, process)
    result["seconds"] = round(time.monotonic() - started, 1)
    result["rc"] = rc
    monitor.send_signal(signal.SIGINT)
    try:
        monitor.wait(timeout=30)
    except subprocess.TimeoutExpired:
        monitor.kill()
    trips = json.loads((out / "trips.json").read_text()) if (out / "trips.json").exists() else {}
    with core_log.open("rb") as source:
        source.seek(core_offset)
        core_text = source.read().decode(errors="replace")
    (out / "core.log").write_text(core_text)
    outcome = consumer.judge(ctx, out, rc, trips)
    passed, detail = outcome.passed, outcome.detail
    if problem := trip_count_problem(trips):
        # The count is what P3.18 records; an item without one has not been checked, whatever the consumer did.
        passed, detail = False, f"no valid trip count ({problem}); consumer: {detail}"
    result.update(status="PASS" if passed else "FAIL", passed=passed, detail=detail, consumer_passed=outcome.passed,
                  data=outcome.data, trips=trips.get("trips"), trip_samples=trips.get("samples"),
                  protected_joints=trips.get("protected_joints"), latched_at_start=trips.get("latched_at_start"), trip_counts=trips.get("trip_counts"),
                  trip_events=trips.get("trip_events"), latched_at_end=trips.get("latched_at_end"),
                  control_manager_faults=trips.get("control_manager_faults"),
                  control_manager=trips.get("control_manager"), core_log=core_log_counts(core_text),
                  load_after=os.getloadavg())
    return result


def _wait_consumer(ctx: Context, consumer: Consumer, process: subprocess.Popen) -> int:
    interrupt = consumer.interrupt_after(ctx)
    deadline = time.monotonic() + consumer.timeout(ctx)
    if interrupt is not None:
        try:
            return process.wait(timeout=interrupt)  # exited early: the example failed to start
        except subprocess.TimeoutExpired:
            _interrupt(ctx, consumer, process)  # Ctrl-C, as the example asks
    try:
        return process.wait(timeout=max(1.0, deadline - time.monotonic()))
    except subprocess.TimeoutExpired:
        _interrupt(ctx, consumer, process)
        try:
            process.wait(timeout=30)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        if consumer.container is not None:
            subprocess.run(["docker", "rm", "-f", consumer.container(ctx)], capture_output=True, check=False)
        return 124


def _interrupt(ctx: Context, consumer: Consumer, process: subprocess.Popen) -> None:
    # A containerised consumer gets SIGINT through docker, not through the docker client's signal proxy.
    if consumer.container is not None:
        subprocess.run(["docker", "kill", "--signal", "INT", consumer.container(ctx)], capture_output=True,
                       check=False)
    else:
        process.send_signal(signal.SIGINT)


def run(args: argparse.Namespace) -> int:
    out = args.out_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    env = {**os.environ, "PYTHONPATH": os.pathsep.join([str(REPO / "src"), os.environ.get("PYTHONPATH", "")])}
    ctx = Context(args, out, session_files.state_dir(env, args.session), f"rby1-sim-{args.session}", env)
    table = consumers()
    summary: dict = {"format": "rby1.sim.consumer_smoke", "format_version": "1.0", "session": args.session,
                     "model": args.model, "image": args.image, "sdk_port": args.sdk_port, "items": [],
                     "configuration": "default (protection on, no override)"}
    run_args = ["run", "--session", args.session, "--sdk-port", str(args.sdk_port), "--model", args.model,
                "--headless", "--gripper", "--image", args.image, "--ready-timeout", f"{args.ready_timeout:g}"]
    if args.accept_nvidia_eula:
        run_args.append("--accept-nvidia-eula")
    ready = ctx.state_dir / "ready.json"
    with _held(args.lock), (out / "session.log").open("w") as log:
        summary["load_before"] = os.getloadavg()
        logs = {name: _size(ctx.state_dir / name) for name in ("core.log", "plant.log")}
        session = subprocess.Popen([sys.executable, "-m", "rby1_sim.cli", *run_args], stdout=log,
                                   stderr=subprocess.STDOUT, env=env)
        started = time.monotonic()
        try:
            if not _wait_for(lambda: ready_document(ready, session.pid) is not None,
                             launcher_hang_limit_s(args.ready_timeout), session):
                ended = session.poll()
                summary["error"] = ("the session did not get ready" if ended is None
                                    else f"rby1-sim run exited {ended} before the session was ready")
                # DEC-08: a wrapper passes its child's code through; only a session that hangs is ours to call 5.
                return _finish(ctx, session, summary, logs, ended or 5)
            summary["ready_s"] = round(time.monotonic() - started, 1)
            summary["ready"] = ready_document(ready, session.pid)
            for index, name in enumerate(args.items):
                item = _run_item(ctx, table[name], first=index == 0)
                summary["items"].append(item)
                print(json.dumps({k: item.get(k) for k in ("item", "status", "detail", "trips")}), flush=True)
                (out / "results.json").write_text(json.dumps(summary, indent=1, sort_keys=True) + "\n")
            return _finish(ctx, session, summary, logs, items_exit_code(summary["items"]))
        except KeyboardInterrupt:
            summary["error"] = "interrupted"
            _finish(ctx, session, summary, logs, 130)
            raise
        except Exception as error:  # noqa: BLE001  the session must be stopped whatever went wrong
            traceback.print_exc()
            summary["error"] = f"internal error: {error!r}"
            return _finish(ctx, session, summary, logs, 70)


def items_exit_code(items: list[dict]) -> int:
    if any(item["passed"] is False for item in items):
        return 4
    return 3 if any(item["passed"] is None for item in items) else 0


def plant_protection(plant_log: str) -> dict:
    """The protection setting of every link the plant made with Core, from its log."""
    links = [m["protection"] for m in PLANT_LINK_LINE.finditer(plant_log)]
    return {"links": len(links), "protection": links, "on_every_link": bool(links) and set(links) == {"on"}}


def _finish(ctx: Context, session: subprocess.Popen, summary: dict, offsets: dict[str, int], code: int) -> int:
    _cli(ctx, "stop", "--session", ctx.args.session, timeout=180)
    try:
        summary["session_rc"] = session.wait(timeout=120)
    except subprocess.TimeoutExpired:
        session.kill()
        summary["session_rc"] = session.wait()
    for name, offset in offsets.items():
        path = ctx.state_dir / name
        if path.exists():
            with path.open("rb") as source:
                source.seek(offset if _size(path) >= offset else 0)
                (ctx.out / name).write_bytes(source.read())
    summary["plant_links"] = plant_protection(_read(ctx.out / "plant.log"))
    if code in (0, 3) and summary["items"] and not summary["plant_links"]["on_every_link"]:
        # The smoke is of the default configuration, protection on; without it the trip counts are of another one.
        summary["error"] = f"the plant did not report protection on for every link: {summary['plant_links']}"
        code = 4
    summary["load_after"] = os.getloadavg()
    summary["rc"] = code
    (ctx.out / "results.json").write_text(json.dumps(summary, indent=1, sort_keys=True) + "\n")
    return code


# ---------------------------------------------------------------------------------------------------- table
def _trip_cell(item: dict) -> str:
    if item.get("trips") is None:
        return "—"
    counts = {k: v for k, v in (item.get("trip_counts") or {}).items() if v}
    joints = sorted({e["joint"] for e in item.get("trip_events") or []})
    text = str(item["trips"])
    if counts:
        text += " (" + ", ".join(f"{k} {v}" for k, v in counts.items()) + "; " + ", ".join(joints) + ")"
    return text


def _cell(item: dict, key: str) -> str:
    value = item.get(key)
    return "—" if value is None else str(value)


def table(results: dict) -> str:
    rows = ["| Item | Result | Detail | Board trips | Protected joints | Control manager faults (polled) "
            "| Core: ServoOn trip refusals / MinorFault / MajorFault lines | Seconds |",
            "|---|---|---|---|---|---|---|---:|"]
    for item in results["items"]:
        core = item.get("core_log") or {}
        core_cell = (" / ".join(str(core.get(key, "—")) for key in ("servo_on_trip_refusals", "minor_faults",
                                                                     "major_faults")) if core else "—")
        rows.append(f"| {item['item']} | {item['status']} | {item['detail']} | {_trip_cell(item)} | "
                    f"{_cell(item, 'protected_joints')} | {_cell(item, 'control_manager_faults')} | {core_cell} | "
                    f"{_cell(item, 'seconds')} |")
    return "\n".join(rows)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    sub = parser.add_subparsers(dest="action", required=True)
    p = sub.add_parser("run")
    p.add_argument("--image", required=True)
    p.add_argument("--model", required=True, choices=sorted(SDK_MODEL))
    p.add_argument("--session", default="p3cons")
    p.add_argument("--sdk-port", type=int, default=50681)
    p.add_argument("--out-dir", type=Path, required=True)
    p.add_argument("--items", default=",".join(ITEMS), type=lambda s: [i for i in s.split(",") if i])
    p.add_argument("--lock", type=Path)
    p.add_argument("--accept-nvidia-eula", action="store_true")
    p.add_argument("--ready-timeout", type=float, default=900.0,
                   help="as rby1-sim run, which waits longer while Isaac Sim compiles GPU code")
    p.add_argument("--item-timeout", type=float, default=900.0)
    p.add_argument("--sdk-python", type=Path, required=True,
                   help="Python with rby1-sdk (the monitor, rt34_py, gripper)")
    p.add_argument("--sdk-examples", type=Path, help="examples/ of the rby1-sdk release that --sdk-python has")
    p.add_argument("--rt-seconds", type=float, default=25.0, help="Ctrl-C to example 34 after this many seconds")
    p.add_argument("--rt34-cpp-build", type=Path, help="build directory of consumers/rt34_cpp")
    p.add_argument("--ros-image", help="an image with the rby1-ros2 workspace built in /ws")
    p.add_argument("--ros-main-image", help="an image with rby1-ros2 main's rby1_driver and rby1_examples in /ws")
    p.add_argument("--ros-tests", default=",".join(ROS_TESTS), type=lambda s: [t for t in s.split(",") if t])
    p.add_argument("--lerobot-python", type=Path, help="Python with lerobot and the rby1-lerobot plugins")
    p.add_argument("--lerobot-src", type=Path, help="rby1-lerobot checkout that has isaac_sim_e2e.py")
    t = sub.add_parser("table")
    t.add_argument("results", type=Path)
    args = parser.parse_args(argv)
    if args.action == "table":
        print(table(json.loads(args.results.read_text())))
        return 0
    unknown = sorted(set(args.items) - set(ITEMS))
    if unknown:
        parser.error(f"unknown items {unknown}; choose from {', '.join(ITEMS)}")
    try:
        check_port(args.sdk_port)
    except ValueError as error:
        parser.error(str(error))
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
