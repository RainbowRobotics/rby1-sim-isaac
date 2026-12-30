# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``python -m rby1_sim.mujoco`` as a process (P4.03), against the mock Core on ephemeral loopback ports.

Ported from the release's ``tests/test_mujoco_cli.py`` (P4.10): the release ran a standalone simulator for N steps;
the torque plant has no standalone mode (DEC-22), so the same checks run with a Core to link to. The Core install
is a temporary tree (plant_rig.core_install) with the checkout's MJCF.
"""
from __future__ import annotations

import json
import os
import signal
import socket
import subprocess
import sys
import time

import pytest
from mock_core_v1 import MockCoreV1, core_identity
from plant_rig import core_install

from rby1_sim.common.errors import ConfigError
from rby1_sim.models import registry
from rby1_sim.mujoco import runner

M13 = registry.M_1_3
COMMAND = [sys.executable, "-B", "-m", "rby1_sim.mujoco"]


def free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))  # the guard moves it off the host session's ports
        return sock.getsockname()[1]


def run_plant(*args: str, timeout: float = 60.0) -> subprocess.CompletedProcess:
    return subprocess.run([*COMMAND, *args], capture_output=True, text=True, timeout=timeout)


def own_reset_marker(tmp_path) -> list[str]:
    """A plant that links arms its reset marker, and removes one it finds: the default /tmp/rby1-sim/reset may be
    another plant's on a host run, so every plant here takes one of its own."""
    return ["--reset-marker", str(tmp_path / "reset")]


def test_the_process_runs_the_requested_physics_steps_with_core(mujoco, sdk_root, tmp_path) -> None:
    """Release ``test_standalone_process_runs_the_requested_physics_steps``, with a Core."""
    core_dir = core_install(tmp_path, sdk_root, M13)
    cmd_port = free_udp_port()
    output = tmp_path / "result.json"
    joints = registry.model_config(M13).cpp_joint_names
    with MockCoreV1(("127.0.0.1", cmd_port), identity=core_identity("M", (1, 3), joints),
                    ff_rule=lambda epoch, k, joint: 0.0) as core:
        process = run_plant("--model", "m_1.3", "--core-dir", str(core_dir), "--state-port", str(core.address[1]),
                            "--cmd-port", str(cmd_port), "--no-realtime", "--steps", "30", "--output", str(output),
                            *own_reset_marker(tmp_path))
    assert process.returncode == 0, process.stderr
    result = json.loads(output.read_text())
    assert (result["steps"], result["status"], result["stop_reason"]) == (30, "ok", "step_limit")
    assert result["simulation_time_s"] == pytest.approx(0.06)
    assert result["isaac_modules_loaded"] is False
    assert len(result["joint_positions"]) == len(joints) == 26
    assert result["model"] == "m_1.3" and result["epoch"] == 1
    assert core.ticks >= 30 and not core.faults
    assert "Model M v1.3, MuJoCo 3.2.0" in process.stdout


def test_sigterm_while_waiting_for_core_ends_the_process_normally(mujoco, sdk_root, tmp_path) -> None:
    core_dir = core_install(tmp_path, sdk_root, M13)
    output = tmp_path / "result.json"
    process = subprocess.Popen([*COMMAND, "--model", "m_1.3", "--core-dir", str(core_dir), "--state-port",
                                str(free_udp_port()), "--cmd-port", str(free_udp_port()), "--output", str(output),
                                *own_reset_marker(tmp_path)],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        deadline = time.monotonic() + 30.0
        line = ""
        while "waiting for rby1 core" not in line:
            assert time.monotonic() < deadline and process.poll() is None, process.stderr.read()
            line = process.stdout.readline()
        process.send_signal(signal.SIGTERM)
        process.wait(timeout=10.0)
    finally:
        if process.poll() is None:
            process.kill()
    assert process.returncode == 0, process.stderr.read()
    result = json.loads(output.read_text())
    assert (result["steps"], result["stop_reason"]) == (0, "signal")


def test_a_plant_mujoco_other_than_cores_exits_4(mujoco, sdk_root, tmp_path) -> None:
    core_dir = core_install(tmp_path, sdk_root, M13, mujoco_library="libmujoco.so.3.3.0")
    process = run_plant("--model", "m_1.3", "--core-dir", str(core_dir), "--steps", "1")
    assert process.returncode == 4, process.stderr
    assert "DEC-11" in process.stderr and "Traceback" not in process.stderr


def test_a_directory_without_core_exits_4(mujoco, tmp_path) -> None:
    process = run_plant("--model", "m_1.3", "--core-dir", str(tmp_path), "--steps", "1")
    assert process.returncode == 4, process.stderr
    assert "no rby1 Core with build info" in process.stderr


def test_a_model_other_than_the_images_exits_4(mujoco, sdk_root, tmp_path) -> None:
    core_dir = core_install(tmp_path, sdk_root, M13)
    process = subprocess.run([*COMMAND, "--model", "a_1.2", "--core-dir", str(core_dir), "--steps", "1"],
                             capture_output=True, text=True, timeout=60.0,
                             env={**_environment(), "ROBOT_MODEL_NAME": "m", "ROBOT_MODEL_VERSION": "1.3"})
    assert process.returncode == 4, process.stderr
    assert "does not match this image" in process.stderr


def test_a_fault_ends_a_step_limited_run_with_exit_5(mujoco, sdk_root, tmp_path) -> None:
    """DEC-08: an unrecoverable fault is 5; the plant cannot reset, so --steps would never be reached."""
    core_dir = core_install(tmp_path, sdk_root, M13)
    cmd_port = free_udp_port()
    output = tmp_path / "result.json"
    joints = registry.model_config(M13).cpp_joint_names
    huge = 1.0e6  # finite, beyond every joint's safety bound
    with MockCoreV1(("127.0.0.1", cmd_port), identity=core_identity("M", (1, 3), joints),
                    ff_rule=lambda epoch, k, joint: huge if (k == 3 and joint == 0) else 0.0) as core:
        process = run_plant("--model", "m_1.3", "--core-dir", str(core_dir), "--state-port", str(core.address[1]),
                            "--cmd-port", str(cmd_port), "--no-realtime", "--steps", "1000", "--fault-hold-s", "0.2",
                            "--output", str(output), *own_reset_marker(tmp_path), timeout=30.0)
    assert process.returncode == 5, process.stderr
    assert "ended in FAULT" in process.stderr and "Traceback" not in process.stderr
    result = json.loads(output.read_text())
    assert (result["steps"], result["status"], result["stop_reason"]) == (3, "fault", "fault")
    assert joints[0] in result["fault"] and core.faults


def test_a_command_port_in_use_exits_3(mujoco, sdk_root, tmp_path) -> None:
    core_dir = core_install(tmp_path, sdk_root, M13)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as holder:
        holder.bind(("127.0.0.1", 0))
        taken = holder.getsockname()[1]
        process = run_plant("--model", "m_1.3", "--core-dir", str(core_dir), "--state-port", str(free_udp_port()),
                            "--cmd-port", str(taken), "--steps", "1")
    assert process.returncode == 3, process.stderr
    assert f"cannot bind the command port 127.0.0.1:{taken}" in process.stderr
    assert "Traceback" not in process.stderr


@pytest.mark.parametrize("flag", ["--cmd-bind", "--state-host"])
def test_an_address_that_does_not_resolve_exits_3(mujoco, sdk_root, tmp_path, flag) -> None:
    core_dir = core_install(tmp_path, sdk_root, M13)
    process = run_plant("--model", "m_1.3", "--core-dir", str(core_dir), "--state-port", str(free_udp_port()),
                        "--cmd-port", str(free_udp_port()), flag, "999.0.0.1", "--steps", "1")
    assert process.returncode == 3, process.stderr
    assert "999.0.0.1" in process.stderr and "Traceback" not in process.stderr


def test_an_unexpected_exception_exits_70_with_its_traceback(monkeypatch, capsys) -> None:
    def broken(_argv):
        raise RuntimeError("a bug")

    monkeypatch.setattr(runner, "_run", broken)
    with pytest.raises(SystemExit) as exited:
        runner.main([])
    assert exited.value.code == 70
    assert "Traceback" in capsys.readouterr().err


@pytest.mark.parametrize(("error", "code"), [(KeyboardInterrupt(), 130), (ConfigError("bad"), 3)])
def test_ctrl_c_before_the_loop_exits_130_and_a_sim_error_its_own_code(monkeypatch, capsys, error, code) -> None:
    def interrupted(_argv):
        raise error

    monkeypatch.setattr(runner, "_run", interrupted)
    with pytest.raises(SystemExit) as exited:
        runner.main([])
    assert exited.value.code == code
    assert "Traceback" not in capsys.readouterr().err


def test_an_unknown_flag_is_a_usage_error() -> None:
    process = run_plant("--plant-protocol", "legacy")
    assert process.returncode == 2
    assert "unrecognized arguments" in process.stderr


@pytest.mark.parametrize("value", ["-0.1", "60.5", "nan", "inf"])
def test_a_reset_settle_outside_the_profile_s_range_is_a_usage_error(value) -> None:
    with pytest.raises(SystemExit) as exited:
        runner.build_parser().parse_args(["--core-reset-settle-s", value])
    assert exited.value.code == 2


def _environment() -> dict[str, str]:
    return {key: value for key, value in os.environ.items() if not key.startswith("ROBOT_MODEL_")}
