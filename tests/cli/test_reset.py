# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``rby1-sim reset`` (P3.10) on a scripted host: the marker, the new epoch, the power-on step and its report."""
from __future__ import annotations

import json
import subprocess
from pathlib import Path

import pytest
from cli_host import Host
from ops_host import OpsWorld

from rby1_sim.cli import isolation, reset
from rby1_sim.common.errors import ExitCode
from rby1_sim.common.reset_marker import DEFAULT_RESET_MARKER

# The image Python the power-on step runs with in an Isaac session.
ISAAC_PYTHON = isolation.ENGINE_RUNTIMES["isaac"].image_python
CLEAN_AFTER = {"control_manager": "Idle", "powered": True, "trips": {}}


def _power_result(**changes) -> str:
    result = {"connected": True, "powered_on": True, "fault_reset": False, "error": None, "fault": False,
              "before": {"control_manager": "Idle", "powered": False, "trips": {}}, "after": CLEAN_AFTER, **changes}
    return f"some python.sh noise\n{reset.RESULT_PREFIX}{json.dumps(result)}\n"


class Plant:
    """The plant's side of a reset: on the marker it resets, logs, and its run writes the new epoch to ready.json."""

    def __init__(self, world: OpsWorld, name: str = "a", *, relink_after_s: float = 1.0, power_stdout: str = "",
                 log_lines: tuple[str, ...] = (), python: str = ISAAC_PYTHON):
        self.world, self.name = world, name
        self.python = python
        self.relink_after_s = relink_after_s
        self.power_stdout = power_stdout or _power_result()
        self.log_lines = log_lines
        self.marker_at: float | None = None
        self.exec_calls: list[list[str]] = []
        world.docker.on_exec = self.on_exec
        world.clock.on_sleep = self.on_sleep

    @property
    def log(self) -> Path:
        return self.world.state_dir(self.name) / "plant.log"

    def on_exec(self, rest: list[str]) -> subprocess.CompletedProcess:
        self.exec_calls.append(rest)
        if rest == ["touch", DEFAULT_RESET_MARKER.as_posix()]:
            self.marker_at = self.world.clock.now
            return subprocess.CompletedProcess(rest, 0, "", "")
        if rest[:1] == [self.python] and rest[1:2] == ["-c"]:
            return subprocess.CompletedProcess(rest, 0, self.power_stdout, "")
        return subprocess.CompletedProcess(rest, 1, "", "unexpected exec")

    def on_sleep(self, now: float) -> None:
        if self.marker_at is None or now < self.marker_at + self.relink_after_s:
            return
        if self.relink_after_s >= 0:
            with self.log.open("a") as log:
                for line in self.log_lines:
                    log.write(line + "\n")
            self.world.set_epoch(self.name, 2)
            self.relink_after_s = -1.0  # once


@pytest.fixture
def world(tmp_path) -> OpsWorld:
    world = OpsWorld(tmp_path)
    world.docker.add_session("a")
    directory = world.write_session("a", pid=101)
    (directory / "plant.log").write_text("[Simulation] Starting...\n[CoreLink] linked (epoch 1)\n")
    return world


def _cli(world: OpsWorld) -> Host:
    return Host(world.tmp_path, world.environ, ops=world.ops())


def test_reset_touches_the_marker_waits_for_the_new_epoch_and_powers_on(world) -> None:
    plant = Plant(world, log_lines=(
        "[Simulation] Reset requested; resetting Core first, physics steps until it is done",
        "[Simulation] Core at 127.0.0.1:50051 (Model M v1.3, 24 DoF): control manager disabled, power off",
        "[CoreLink] world reset: HELLO epoch 2, physics holds until rby1 core acknowledges it",
    ))
    result = _cli(world).run("reset", "--session", "a")
    assert result.code == 0, result.stderr
    touch, power = plant.exec_calls
    assert touch == ["touch", "/tmp/rby1-sim/reset"]
    # the power-on step is the session_power source, run by the image's Python in the session container
    assert power[:2] == ["/isaac-sim/python.sh", "-c"] and power[3:] == ["--model", "m", "--version", "1.3"]
    assert power[2] == (Path(reset.__file__).parents[1] / "isaac" / "session_power.py").read_text()
    # the exec targets the session's container only
    assert all(call[1] == "rby1-sim-a" for call in world.docker.calls if call[0] == "exec")
    err = result.stderr
    assert "reset requested (epoch 1)" in err and "linked again at epoch 2" in err
    assert "[Simulation] Core at 127.0.0.1:50051" in err and "[CoreLink]" not in err.split("reset requested")[1]
    assert "reset done: epoch 1 -> 2, power cycled, no fault" in err
    assert "Starting..." not in err  # only lines written after the reset started


def test_no_power_on_is_passed_to_the_power_step(world) -> None:
    plant = Plant(world, power_stdout=_power_result(powered_on=False, after={**CLEAN_AFTER, "powered": False}))
    result = _cli(world).run("reset", "--session", "a", "--no-power-on")
    assert result.code == 0
    assert plant.exec_calls[1][-1] == "--no-power-on"
    assert "powered off (--no-power-on)" in result.stderr
    assert "power on, servo on and enable" in result.stderr


def test_no_power_on_with_a_control_manager_fault_exits_5_and_says_how_to_clear_it(world) -> None:
    after = {"control_manager": "MajorFault", "powered": False, "trips": {}}
    Plant(world, power_stdout=_power_result(powered_on=False, fault=True, after=after))
    result = _cli(world).run("reset", "--session", "a", "--no-power-on")
    assert result.code == ExitCode.PEER_LOST
    assert "control manager MajorFault, powered off" in result.stderr
    assert "--no-power-on leaves a fault as it is" in result.stderr and "reset done" not in result.stderr


def test_a_fault_left_after_the_reset_exits_5_and_names_the_joints(world) -> None:
    after = {"control_manager": "MajorFault", "powered": True, "trips": {"right_arm_6": ["BIG"]}}
    Plant(world, power_stdout=_power_result(fault=True, fault_reset=True, after=after))
    result = _cli(world).run("reset", "--session", "a")
    assert result.code == ExitCode.PEER_LOST
    assert "control manager MajorFault, powered on, fault reset" in result.stderr
    assert "right_arm_6: protection latch BIG still set" in result.stderr
    assert "reset done" not in result.stderr


def test_a_power_step_without_a_result_line_exits_5(world) -> None:
    Plant(world, power_stdout="Traceback (most recent call last):\n  ImportError: rby1_sdk\n")
    result = _cli(world).run("reset", "--session", "a")
    assert result.code == ExitCode.PEER_LOST
    assert "the power-on step printed no result" in result.stderr


def test_a_plant_that_does_not_link_again_exits_5(world) -> None:
    Plant(world, relink_after_s=1e9)
    result = _cli(world).run("reset", "--session", "a", "--timeout", "3")
    assert result.code == ExitCode.PEER_LOST
    assert "did not link again within 3 s" in result.stderr


def test_a_session_that_ends_during_the_reset_exits_5(world) -> None:
    plant = Plant(world, relink_after_s=1e9)
    world.clock.on_sleep = lambda now: world.live.discard(101) if plant.marker_at is not None else None
    result = _cli(world).run("reset", "--session", "a")
    assert result.code == ExitCode.PEER_LOST
    assert "during the reset" in result.stderr


@pytest.mark.parametrize("prepare, state", [
    (lambda world: (world.state_dir("a") / "ready.json").unlink(), "starting"),
    (lambda world: world.live.discard(101), "orphaned"),
    (lambda world: world.docker.containers.clear() or world.docker.networks.clear() or
     (world.state_dir("a") / "runner.pid").unlink() or (world.state_dir("a") / "ready.json").unlink(), "stopped"),
])
def test_only_a_ready_session_is_reset(world, prepare, state) -> None:
    prepare(world)
    result = _cli(world).run("reset", "--session", "a")
    assert result.code == ExitCode.CONFIG
    assert f"session 'a' is {state}, not ready" in result.stderr
    assert not any(call[0] == "exec" for call in world.docker.calls)


def test_a_gui_session_says_to_press_play(world) -> None:
    world.write_session("a", pid=101, headless=False)
    Plant(world)
    result = _cli(world).run("reset", "--session", "a")
    assert result.code == 0
    assert "press Play in the Isaac Sim window" in result.stderr


def test_the_result_prefix_is_the_power_step_s_own() -> None:
    from rby1_sim.isaac import session_power

    assert reset.RESULT_PREFIX == session_power.RESULT_PREFIX
    assert reset.DEFAULT_TIMEOUT_S > 0
