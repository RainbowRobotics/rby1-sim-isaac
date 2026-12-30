# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The power-on half of ``rby1-sim reset`` (P3.10): rby1_sim.isaac.session_power against a fake rby1_sdk robot."""
from __future__ import annotations

import json
import os
import subprocess
import sys
import textwrap
from pathlib import Path
from types import SimpleNamespace

import pytest

from rby1_sim.isaac import session_power

JOINTS = ("torso_1", "right_arm_6", "head_0")


class FakeRobot:
    """The rby1_sdk calls the power step makes; motor_state words per joint, power and control manager state."""

    def __init__(self, *, connects: bool = True, manager: str = "Idle", trips_after_power_on: dict | None = None,
                 model: str = "M", version: str = "v1.3", powers_on: bool = True, reset_fault_ok: bool = True):
        self.connects, self.manager, self.powered = connects, manager, False
        self.trips_after_power_on = trips_after_power_on or {}
        self.model_name, self.version = model, version
        self.powers_on, self.reset_fault_ok = powers_on, reset_fault_ok
        # A latch from before the power cycle: cleared by power on, as the simulated boards do.
        self.latched = {"right_arm_6": 1 << 10}
        self.calls: list[str] = []

    def connect(self, max_retries: int, timeout_ms: int) -> bool:
        self.calls.append("connect")
        return self.connects

    def get_robot_info(self):
        return SimpleNamespace(robot_model_name=self.model_name, robot_model_version=self.version,
                               degree_of_freedom=len(JOINTS))

    def get_control_manager_state(self):
        return SimpleNamespace(state=SimpleNamespace(name=self.manager))

    def get_state(self):
        joints = []
        for name in JOINTS:
            word = 0x7 | self.latched.get(name, 0) | self.trips_after_power_on.get(name, 0) if self.powered else 0
            joints.append(SimpleNamespace(motor_type=0 if name == "head_0" else 1, motor_state=word))
        return SimpleNamespace(joint_states=joints)

    def model(self):
        return SimpleNamespace(robot_joint_names=list(JOINTS))

    def is_power_on(self, devices: str) -> bool:
        return self.powered

    def power_on(self, devices: str) -> bool:
        self.calls.append(f"power_on {devices}")
        if self.powers_on:
            self.powered = True
            self.latched = {}
        return self.powers_on

    def reset_fault_control_manager(self) -> bool:
        self.calls.append("reset_fault")
        if self.reset_fault_ok:
            self.manager = "Idle"
        return self.reset_fault_ok

    def disconnect(self) -> None:
        self.calls.append("disconnect")


def _finish(robot: FakeRobot, **kwargs) -> dict:
    return session_power.finish_reset(robot, model="m", version="1.3", clock=lambda: 0.0, sleep=lambda s: None,
                                      **kwargs)


def test_power_on_clears_the_latches_and_reports_no_fault() -> None:
    robot = FakeRobot()
    result = _finish(robot)
    assert result["fault"] is False and result["error"] is None and result["powered_on"] is True
    assert result["before"] == {"control_manager": "Idle", "powered": False, "trips": {}}
    assert result["after"] == {"control_manager": "Idle", "powered": True, "trips": {}}
    assert robot.calls == ["connect", "power_on .*", "disconnect"]


def test_a_control_manager_fault_is_reset_after_power_on() -> None:
    robot = FakeRobot(manager="MajorFault")
    result = _finish(robot)
    assert result["fault_reset"] is True and result["fault"] is False
    assert robot.calls.index("power_on .*") < robot.calls.index("reset_fault")


@pytest.mark.parametrize("robot, error, fault", [
    (FakeRobot(connects=False), "no Core answered", True),
    (FakeRobot(model="A", version="v1.2"), "left as it is", True),
    (FakeRobot(powers_on=False), "refused power_on", True),
    (FakeRobot(manager="MajorFault", reset_fault_ok=False), None, True),
    (FakeRobot(trips_after_power_on={"torso_1": 1 << 8}), None, True),
])
def test_what_is_left_wrong_is_reported(robot, error, fault) -> None:
    result = _finish(robot)
    assert result["fault"] is fault
    assert (error is None and result["error"] is None) or error in result["error"]
    if robot.connects:
        assert robot.calls[-1] == "disconnect"


def test_trip_bits_name_the_joint_and_the_check() -> None:
    robot = FakeRobot(trips_after_power_on={"torso_1": (1 << 8) | (1 << 9)})
    assert _finish(robot)["after"]["trips"] == {"torso_1": ["JAM", "CUR"]}


def test_no_power_on_only_reports() -> None:
    robot = FakeRobot()
    result = _finish(robot, power_on=False)
    assert "power_on .*" not in robot.calls and result["after"]["powered"] is False and result["fault"] is False


def test_no_power_on_leaves_a_control_manager_fault_and_reports_it() -> None:
    robot = FakeRobot(manager="MajorFault")
    result = _finish(robot, power_on=False)
    assert "reset_fault" not in robot.calls and "power_on .*" not in robot.calls
    assert result["fault_reset"] is False and result["fault"] is True
    assert result["after"]["control_manager"] == "MajorFault"


def test_the_source_runs_with_python_c_as_reset_sends_it(tmp_path: Path) -> None:
    """``python -c <source> --model m --version 1.3``, as ``docker exec ... python.sh -c`` runs it, with rby1_sdk."""
    fake_sdk = tmp_path / "rby1_sdk"
    fake_sdk.mkdir()
    (fake_sdk / "__init__.py").write_text(textwrap.dedent(f"""
        import sys
        sys.path.insert(0, {str(Path(__file__).parent)!r})
        from test_session_power import FakeRobot

        def create_robot(address, model):
            assert (address, model) == ("127.0.0.1:50051", "m")
            return FakeRobot()
    """))
    source = Path(session_power.__file__).read_text()
    env = {**os.environ, "PYTHONPATH": os.pathsep.join([str(tmp_path), *sys.path])}
    done = subprocess.run([sys.executable, "-c", source, "--model", "m", "--version", "1.3"], capture_output=True,
                          text=True, env=env, check=True, cwd=tmp_path)
    line = done.stdout.strip().splitlines()[-1]
    assert line.startswith(session_power.RESULT_PREFIX)
    result = json.loads(line.removeprefix(session_power.RESULT_PREFIX))
    assert result["fault"] is False and result["after"]["powered"] is True


def test_without_rby1_sdk_it_says_so(tmp_path: Path) -> None:
    source = Path(session_power.__file__).read_text()
    blocker = tmp_path / "rby1_sdk.py"
    blocker.write_text("raise ImportError('not here')\n")
    env = {**os.environ, "PYTHONPATH": str(tmp_path)}
    done = subprocess.run([sys.executable, "-c", source, "--model", "m", "--version", "1.3"], capture_output=True,
                          text=True, env=env, check=True, cwd=tmp_path)
    result = json.loads(done.stdout.strip().splitlines()[-1].removeprefix(session_power.RESULT_PREFIX))
    assert "rby1_sdk is not importable" in result["error"] and result["fault"] is True
