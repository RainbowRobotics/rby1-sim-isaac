# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""examples/demo_trajectory.py, the replacement of standalone mode (DEC-22), against a fake rby1-sdk.

The fake keeps a virtual clock and plays rby1 core's rules that the demo depends on: a control is refused unless
its priority is higher than every active control on the same joints (higher ones preempt), a joint position
command ends after minimum time + hold time, and the joint velocity control ramps over max(minimum time,
|change| / limit), holds for the hold time and decelerates over |target| / limit. Its state stream reports that
profile, so the wheel timing, the stop and the ``--check`` gate are checked offline. The real run against rby1
core is a simulation check ([시뮬]).
"""
from __future__ import annotations

import importlib.util
import sys
import types
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("demo_trajectory", REPO / "examples" / "demo_trajectory.py")
demo = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = demo  # dataclasses look their module up while the module runs
spec.loader.exec_module(demo)

STATE_PERIOD = 0.01  # the demo asks for 100 Hz
WHEELS, BODY, HEAD = list(range(4)), list(range(4, 24)), [24, 25]  # Model M: 26 joints


class Builder:
    """Any rby1-sdk builder: every setter is recorded and returns the builder."""

    def __init__(self, kind: str):
        self.kind, self.calls = kind, {}

    def __getattr__(self, name: str):
        if not name.startswith("set_"):
            raise AttributeError(name)

        def setter(value):
            self.calls[name] = value
            return self

        return setter


class FakeClock:
    """Stands in for the demo's ``time`` module: sleeping advances the fake robot."""

    def __init__(self):
        self.now, self.robot = 0.0, None

    def monotonic(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.robot.advance_to(self.now + seconds)


@dataclass
class Control:
    joints: set[int]
    priority: int
    start: float
    end: float
    wheel_profile: tuple | None  # (v0, target, accelerating, hold, decelerating)
    finish_code: str | None = None

    def wheel_velocity(self, t: float) -> np.ndarray | None:
        if self.wheel_profile is None:
            return None
        v0, target, accelerating, hold, decelerating = self.wheel_profile
        local = t - self.start
        if local < accelerating:
            return v0 + (target - v0) * local / accelerating
        if local < accelerating + hold:
            return target
        if decelerating > 0.0 and local < accelerating + hold + decelerating:
            return target * (accelerating + hold + decelerating - local) / decelerating
        return np.zeros_like(target)


class Handler:
    def __init__(self, robot, control: Control):
        self.robot, self.control = robot, control

    def is_done(self) -> bool:
        return self.control.finish_code is not None

    def wait_for(self, timeout_ms: int) -> bool:
        self.robot.advance_to(min(self.robot.clock.now + timeout_ms / 1000.0, self.control.end))
        if self.robot.interrupt_at is not None and self.robot.clock.now >= self.robot.interrupt_at:
            self.robot.interrupt_at = None
            raise KeyboardInterrupt
        return self.is_done()

    def cancel(self) -> None:
        self.robot.cancelled += 1
        self.robot.finish(self.control, "Canceled")

    def get(self):
        return SimpleNamespace(finish_code=self.control.finish_code)


class FakeRobot:
    """Model M with an rby1 core control manager reduced to priorities, command lengths and the wheel profile."""

    def __init__(self, clock: FakeClock, pose_error=0.0, reference_offset=0.0, wheel_speed_gain=1.0,
                 wheel_velocity_offset=0.0):
        self.clock, clock.robot = clock, self
        self.pose_error, self.reference_offset = pose_error, reference_offset
        self.wheel_speed_gain, self.wheel_velocity_offset = wheel_speed_gain, wheel_velocity_offset
        self.commands, self.controls, self.callback, self.dof = [], [], None, 26
        self.wheel_velocity, self.wheel_position = np.zeros(4), np.zeros(4)
        self.history: list[tuple[float, np.ndarray]] = []
        self.cancelled, self.disabled, self.interrupt_at = 0, False, None
        self.model_value = SimpleNamespace(mobility_idx=WHEELS, body_idx=BODY, head_idx=HEAD)

    # rby1-sdk Robot
    def connected_as(self, address, model):
        self.address, self.sdk_model = address, model
        return self

    def connect(self):
        return True

    def model(self):
        return self.model_value

    def get_robot_info(self):
        return SimpleNamespace(joint_infos=[SimpleNamespace(name=f"joint_{i}") for i in range(self.dof)])

    def power_on(self, _pattern):
        return True

    servo_on = power_on

    def get_control_manager_state(self):
        return SimpleNamespace(state="Idle")

    def enable_control_manager(self):
        return True

    def disable_control_manager(self):
        self.disabled = True
        return True

    def start_state_update(self, callback, rate):
        assert rate == 100
        self.callback = callback

    def stop_state_update(self):
        self.callback = None

    def send_command(self, builder, priority):
        self.commands.append((builder, priority))
        command = builder.calls["set_command"].calls
        joints, end, wheel_profile = set(), 0.0, None
        for part, indices in (("set_body_command", BODY), ("set_head_command", HEAD)):
            if part in command:
                position = command[part].calls["set_command"].calls
                joints |= set(indices)
                end = max(end, position["set_minimum_time"] + self.hold(position))
        if "set_mobility_command" in command:
            velocity = command["set_mobility_command"].calls["set_command"].calls
            target, limit = np.asarray(velocity["set_velocity"]), np.asarray(velocity["set_acceleration_limit"])
            accelerating = max(velocity["set_minimum_time"], float(np.max(np.abs(target - self.wheel_velocity) / limit)))
            decelerating = float(np.max(np.abs(target) / limit))
            wheel_profile = (self.wheel_velocity.copy(), target, accelerating, self.hold(velocity), decelerating)
            joints |= set(WHEELS)
            end = max(end, accelerating + self.hold(velocity) + decelerating)
        control = Control(joints, priority, self.clock.now, self.clock.now + end, wheel_profile)
        for active in self.active():
            if active.joints & joints:
                if active.priority >= priority:  # rby1 core: "is not higher than the currently active control's"
                    control.finish_code = "Preempted"
                    return Handler(self, control)
                self.finish(active, "Preempted")
        self.controls.append(control)
        return Handler(self, control)

    # fake rby1 core
    @staticmethod
    def hold(command: dict) -> float:
        return command["set_command_header"].calls["set_control_hold_time"]

    def active(self) -> list[Control]:
        return [control for control in self.controls if control.finish_code is None]

    def finish(self, control: Control, code: str) -> None:
        control.finish_code, control.end = code, min(control.end, self.clock.now)

    def advance_to(self, until: float) -> None:
        while self.clock.now < until - 1e-12:
            self.clock.now = min(until, self.clock.now + STATE_PERIOD)
            for control in self.active():
                if self.clock.now >= control.end - 1e-9:
                    control.finish_code = "Ok"
            wheels = next((c for c in self.controls if c.wheel_profile and c.finish_code in (None, "Ok")
                           and c.start <= self.clock.now <= c.end + STATE_PERIOD), None)
            self.wheel_velocity = (np.zeros(4) if wheels is None or self.clock.now > wheels.end
                                   else wheels.wheel_velocity(self.clock.now))
            self.wheel_position += self.wheel_velocity * STATE_PERIOD
            self.history.append((self.clock.now, self.wheel_velocity.copy()))
            if self.callback:
                # As rby1 core reports a velocity-controlled joint: target velocity set, target position 0.
                target_position, target_velocity = np.zeros(self.dof), np.zeros(self.dof)
                target_position[10] = self.reference_offset
                target_velocity[WHEELS] = self.wheel_velocity
                position = np.zeros(self.dof)
                position[WHEELS] = self.wheel_position
                position[25] += self.pose_error  # head_1
                velocity = np.zeros(self.dof)
                velocity[WHEELS] = self.wheel_velocity * self.wheel_speed_gain + self.wheel_velocity_offset
                self.callback(SimpleNamespace(position=position, velocity=velocity, target_position=target_position,
                                              target_velocity=target_velocity))

    def last_wheel_motion(self) -> float:
        return max((t for t, v in self.history if np.any(np.abs(v) > 1e-9)), default=0.0)


def fake_sdk(robot: FakeRobot) -> types.ModuleType:
    module = types.ModuleType("rby1_sdk")
    for kind in ("CommandHeaderBuilder", "JointPositionCommandBuilder", "JointVelocityCommandBuilder",
                 "BodyCommandBuilder", "HeadCommandBuilder", "MobilityCommandBuilder",
                 "ComponentBasedCommandBuilder", "RobotCommandBuilder"):
        setattr(module, kind, lambda kind=kind: Builder(kind))
    module.ControlManagerState = SimpleNamespace(State=SimpleNamespace(MajorFault="MajorFault"))
    module.RobotCommandFeedback = SimpleNamespace(FinishCode=SimpleNamespace(Ok="Ok"))
    module.create_robot = lambda address, model: robot.connected_as(address, model)
    return module


def run_demo(monkeypatch, *argv: str, before=None, **robot_options) -> tuple[int, FakeRobot]:
    clock = FakeClock()
    robot = FakeRobot(clock, **robot_options)
    if before:
        before(robot)
    monkeypatch.setitem(sys.modules, "rby1_sdk", fake_sdk(robot))
    monkeypatch.setattr(demo, "time", clock)
    return demo.main(["--model", "m_1.3", *argv]), robot


def motion_command(robot: FakeRobot) -> dict:
    return robot.commands[1][0].calls["set_command"].calls


def test_the_old_trajectory_reaches_rby1_core(monkeypatch, capsys) -> None:
    code, robot = run_demo(monkeypatch, "--check")
    assert code == 0 and robot.address == "127.0.0.1:50051" and robot.sdk_model == "m"
    assert len(robot.commands) == 2 and all(c.finish_code == "Ok" for c in robot.controls)
    zero_pose = robot.commands[0][0].calls["set_command"].calls
    np.testing.assert_array_equal(zero_pose["set_body_command"].calls["set_command"].calls["set_position"],
                                  np.zeros(20))
    motion = motion_command(robot)
    wheels = motion["set_mobility_command"].calls["set_command"].calls
    np.testing.assert_array_equal(wheels["set_velocity"], [0.5, -0.5, -0.5, 0.5])  # the M reference speed
    assert wheels["set_minimum_time"] == 20.0  # the old 20 s ramp
    assert wheels["set_command_header"].calls["set_control_hold_time"] == 10.0  # ramp + hold = --duration 30
    np.testing.assert_allclose(wheels["set_acceleration_limit"], np.full(4, 0.5 / 2.0))  # a 2 s stop
    assert motion["set_head_command"].calls["set_command"].calls["set_position"].tolist() == [0.0, 0.0]
    report = capsys.readouterr().out
    assert '"wheel_velocity_steady_mean_rad_s": [\n  0.5,\n  -0.5,\n  -0.5,\n  0.5\n ]' in report


@pytest.mark.parametrize(("duration", "peak", "stop"), [(30.0, 0.5, 2.0), (5.0, 0.125, 2.0), (1.0, 0.025, 1.0)])
def test_the_wheels_stop_within_duration_plus_the_stop_time(monkeypatch, duration, peak, stop) -> None:
    code, robot = run_demo(monkeypatch, "--duration", str(duration), "--check")
    assert code == 0
    motion = robot.controls[1]
    # The old ramp is cut at --duration: the wheels reach the speed the old ramp had then, and are still by
    # --duration + the stop time (not after the 20 s deceleration tail of the old acceleration limit).
    assert np.max(np.abs(motion.wheel_profile[1])) == pytest.approx(peak)
    assert robot.last_wheel_motion() - motion.start <= duration + stop + 1e-6
    assert robot.last_wheel_motion() - motion.start > duration
    _, _, accelerating, hold, decelerating = motion.wheel_profile
    assert (accelerating, hold, decelerating) == pytest.approx((min(duration, 20.0), duration - min(duration, 20.0),
                                                                stop))


def test_an_equal_priority_control_is_refused_and_reported(monkeypatch, capsys) -> None:
    def another_client_holds_the_body(robot: FakeRobot) -> None:
        robot.controls.append(Control(set(BODY), 1, 0.0, 1e9, None))

    code, robot = run_demo(monkeypatch, "--check", before=another_client_holds_the_body)
    assert code == demo.EXIT_PEER_LOST
    assert len(robot.commands) == 1 and "zero pose: rby1 core finished it with Preempted" in capsys.readouterr().err
    assert robot.disabled and robot.last_wheel_motion() == 0.0


def test_ctrl_c_cancels_the_motion_before_disabling(monkeypatch) -> None:
    with pytest.raises(KeyboardInterrupt):
        run_demo(monkeypatch, before=lambda robot: setattr(robot, "interrupt_at", 15.0))
    robot = demo.time.robot
    assert robot.cancelled == 1 and robot.controls[1].finish_code == "Canceled" and robot.disabled


@pytest.mark.parametrize(("options", "message"), [
    ({"pose_error": 0.0501}, "joint_25 left its pose by 0.0501 rad"),
    ({"reference_offset": 0.0501}, "joint_10 left rby1 core's reference by 0.0501 rad"),
    ({"wheel_speed_gain": 0.9}, "the wheels ran at [0.45, -0.45, -0.45, 0.45] rad/s in 21.0-30.0 s"),
    # 10 % slow over the 32 s profile: about 1 rad behind the reference by the end
    ({"wheel_speed_gain": 0.9}, "joint_0 left rby1 core's reference by 1.0"),
])
def test_check_fails_beyond_the_tolerance(monkeypatch, capsys, options, message) -> None:
    code, _ = run_demo(monkeypatch, "--check", **options)
    assert code == demo.EXIT_TRACKING_FAILED and message in capsys.readouterr().err
    code, _ = run_demo(monkeypatch, **options)
    assert code == 0  # without --check the demo only reports


def test_a_short_wheel_lag_within_the_tolerance_passes(monkeypatch) -> None:
    code, _ = run_demo(monkeypatch, "--check", "--duration", "1", wheel_speed_gain=0.9)
    assert code == 0  # 10 % of a ramp to 0.025 rad/s is far below 0.05 rad


def test_check_fails_when_the_wheels_do_not_stop(monkeypatch, capsys) -> None:
    code, _ = run_demo(monkeypatch, "--check", wheel_velocity_offset=0.06)  # e.g. a robot pushed downhill
    assert code == demo.EXIT_TRACKING_FAILED and "the wheels had not stopped 32.0 s after the start" in (
        capsys.readouterr().err)


def test_a_remote_address_needs_allow_remote(capsys) -> None:
    with pytest.raises(SystemExit) as stop:
        demo.parse_args(["--address", "10.0.0.5:50051"])
    assert stop.value.code == 2 and "--allow-remote" in capsys.readouterr().err
    assert demo.parse_args(["--address", "10.0.0.5:50051", "--allow-remote"]).allow_remote


@pytest.mark.parametrize("address", ["127.0.0.2:50684", "[::1]:50684", "localhost:50051"])
def test_every_loopback_endpoint_of_a_session_is_local(address) -> None:
    assert demo.parse_args(["--address", address]).address == address


@pytest.mark.parametrize("address", ["[2001:db8::1]:50684", "::1", "sim-pc"])
def test_other_ipv6_addresses_and_malformed_ones_are_refused(address) -> None:
    with pytest.raises(SystemExit) as stop:
        demo.parse_args(["--address", address])
    assert stop.value.code == 2
