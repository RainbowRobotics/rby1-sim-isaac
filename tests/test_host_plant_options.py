# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The plant entry point's host options (P5.07): ``--cmd-bind``, ``--core-dir``, ``--run-dir``. Without them the
plant in an image is built exactly as before."""
from __future__ import annotations

import argparse
import shutil
from pathlib import Path

import pytest

from rby1_sim.config import profile as run_profile
from rby1_sim.isaac import app
from rby1_sim.isaac.physics_process import DEFAULT_POSE_LAYOUT, DEFAULT_STATUS_FILE, physics_thread_options

FIXTURE = Path(__file__).resolve().parent / "control" / "fixtures" / "valid" / "full_m_1.3.json"


def resolve(*argv: str):
    return run_profile.resolve_config(run_profile.build_entry_parser("t").parse_args(list(argv)), {}, warn=print)


def test_the_options_default_to_the_image_behaviour():
    config = resolve("--udp")
    run = config.run
    assert (run.cmd_bind, run.core_dir, run.run_dir) == (None, None, None)
    assert app.host_plant_options(run) == {}
    assert "cmd_bind" not in run_profile.describe_run_options(config)
    assert config.sources["run.cmd_bind"].label == "default"


def test_the_options_resolve_and_are_reported(tmp_path):
    config = resolve("--udp", "--state-ip", "172.30.0.2", "--cmd-bind", "172.30.0.1", "--core-dir", str(tmp_path),
                     "--run-dir", str(tmp_path / "run"))
    run = config.run
    assert (run.cmd_bind, run.core_dir, run.run_dir) == ("172.30.0.1", tmp_path, tmp_path / "run")
    assert app.host_plant_options(run) == {"udp_cmd_bind": "172.30.0.1", "core_dir": tmp_path,
                                           "reset_marker_path": tmp_path / "run" / "reset"}
    described = run_profile.describe_run_options(config)
    assert "cmd_bind = 172.30.0.1" in described and f"core_dir = {tmp_path}" in described
    assert config.sources["run.core_dir"].label == "cli --core-dir"


@pytest.mark.parametrize("argv", [("--cmd-bind", "host"), ("--cmd-bind", "fd00::1"), ("--core-dir", "/nonexistent")])
def test_invalid_values_are_usage_errors(argv):
    with pytest.raises(SystemExit) as caught:
        run_profile.build_entry_parser("t").parse_args(list(argv))
    assert caught.value.code == 2


def test_a_namespace_without_the_options_resolves_them_to_none():
    # The rby1-sim command's parsers have no host options: its plants run in the image.
    namespace = run_profile.build_entry_parser("t").parse_args(["--udp"])
    for option in ("cmd_bind", "core_dir", "run_dir"):
        delattr(namespace, option)
    assert run_profile.resolve_config(namespace, {}, warn=print).run.cmd_bind is None
    assert isinstance(namespace, argparse.Namespace)


def test_physics_thread_files_move_to_the_run_dir(tmp_path):
    default = physics_thread_options(True, 0, None)
    assert (default.status_file, default.pose_layout) == (DEFAULT_STATUS_FILE, DEFAULT_POSE_LAYOUT)
    moved = physics_thread_options(True, 0, "off", tmp_path)
    assert (moved.status_file, moved.pose_layout, moved.pose_target) == (tmp_path / "physics.json",
                                                                       tmp_path / "pose_layout.json", None)
    assert physics_thread_options(False, 0, None, tmp_path) is None


def test_the_command_port_binds_the_given_address():
    link = app.build_core_link("m_v1.3", "10.9.8.7", 9, 0, core_restart_ok=True, cmd_bind="127.0.0.1")
    try:
        assert link.command_recv_address[0] == "127.0.0.1"
    finally:
        link.close()
    default = app.build_core_link("m_v1.3", "10.9.8.7", 9, 0, core_restart_ok=True)
    try:
        assert default.command_recv_address[0] == "0.0.0.0"
    finally:
        default.close()


def test_control_json_comes_from_the_core_dir(tmp_path):
    (tmp_path / "sim" / "control").mkdir(parents=True)
    shutil.copy(FIXTURE, tmp_path / "sim" / "control" / "m_1.3.json")
    control = app.load_torque_plant_control("m_v1.3", core_dir=tmp_path)
    assert control.source == tmp_path / "sim" / "control" / "m_1.3.json"
