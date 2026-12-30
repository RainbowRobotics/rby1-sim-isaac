# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The pip path's session plan (P5.07): names, ports, the Core container's and the host plant's command lines."""
from __future__ import annotations

import json
from pathlib import Path, PurePosixPath

import pytest

from rby1_sim.common.errors import MismatchError, UsageError
from rby1_sim.config import profile as run_profile
from rby1_sim.isaac_pip.plan import (
    DEFAULT_CMD_PORT,
    DEFAULT_SDK_PORT,
    DEFAULT_STATE_PORT,
    PIP_SESSION_LABEL,
    CoreImage,
    PipSession,
    pip_state_dir,
    split_plant_args,
)
from rby1_sim.models import registry

REPO = Path(__file__).resolve().parents[2]
CORE_INSTALL = PurePosixPath("/root/exe/app")


def inspect(robot="m", version="1.3", working_dir=str(CORE_INSTALL)) -> dict:
    labels = {"com.rainbow-robotics.rby1.core.version": "0.12.0"}
    if robot is not None:
        labels["com.rainbow-robotics.rby1.robot"] = robot
    if version is not None:
        labels["com.rainbow-robotics.rby1.model_version"] = version
    return {"Config": {"Labels": labels, "WorkingDir": working_dir}}


def session(tmp_path: Path, model="m_1.3", **options) -> PipSession:
    image = CoreImage("rby1-sim-core:local-m_v1.3", registry.parse_model(model), CORE_INSTALL, "0.12.0")
    return PipSession("pip", image, tmp_path / "pip", **options)


def test_the_default_ports_are_the_dec18_row_of_the_pip_path():
    row = next(line for line in (REPO / "docs" / "decisions.md").read_text().splitlines()
               if line.startswith("| P5 pip path |"))
    assert str(DEFAULT_SDK_PORT) in row and f"{DEFAULT_STATE_PORT}/{DEFAULT_CMD_PORT}" in row


def test_core_image_robot_comes_from_its_labels():
    image = CoreImage.from_inspect("ref", inspect("a", "1.2"))
    assert (image.model, image.install_dir, image.core_version) == (registry.parse_model("a_1.2"), CORE_INSTALL,
                                                                    "0.12.0")


@pytest.mark.parametrize("document, reason", [
    (inspect(robot=None), "no com.rainbow-robotics.rby1.robot label"),
    (inspect("m", "9.9"), "ref:"),
    (inspect(working_dir="app"), "no absolute WorkingDir"),
    ({}, "no com.rainbow-robotics.rby1.robot label"),
])
def test_an_image_that_is_not_a_labelled_core_image_is_a_mismatch(document, reason):
    with pytest.raises(MismatchError, match=reason):
        CoreImage.from_inspect("ref", document)


@pytest.mark.parametrize("options, reason", [
    ({"state_port": 56005, "cmd_port": 56005}, "must differ"),
    ({"sdk_port": 0}, "from 1 to 65535"),
])
def test_invalid_ports_are_usage_errors(tmp_path, options, reason):
    with pytest.raises(UsageError, match=reason):
        session(tmp_path, **options)


@pytest.mark.parametrize("name", ["", "-x", "a b", "x" * 49])
def test_invalid_session_names_are_usage_errors(tmp_path, name):
    image = CoreImage("ref", registry.parse_model("m_1.3"), CORE_INSTALL)
    with pytest.raises(UsageError, match="session name"):
        PipSession(name, image, tmp_path)


def test_state_dir_is_under_a_name_that_rby1_sim_status_skips(tmp_path):
    path = pip_state_dir({"XDG_STATE_HOME": str(tmp_path)}, "pip")
    assert path == tmp_path / "rby1-sim" / "_pip" / "pip"


def test_core_publishes_only_its_grpc_port_on_loopback_and_binds_its_own_namespace(tmp_path):
    args = session(tmp_path).core_run_args("172.30.0.1")
    assert "--network" in args and args[args.index("--network") + 1] == "rby1-sim-pip-pip"
    assert "host" not in args
    published = [args[i + 1] for i, arg in enumerate(args) if arg == "--publish"]
    assert published == ["127.0.0.1:50691:50051"]
    assert f"{PIP_SESSION_LABEL}=pip" in args
    core = args[args.index("rby1-sim-core:local-m_v1.3") + 1:]
    assert core[:3] == ["/root/exe/app/app_main", "isaac", "--headless"]
    pairs = dict(zip(core[3::2], core[4::2]))
    assert pairs == {"--grpc-address": "0.0.0.0:50051", "--plant-protocol": "torque", "--plant-host": "172.30.0.1",
                     "--plant-bind": "0.0.0.0", "--state-port": "56005", "--cmd-port": "56006"}


def test_the_network_is_a_bridge_that_can_publish(tmp_path):
    args = session(tmp_path).network_create_args()
    assert args[:4] == ["network", "create", "--driver", "bridge"] and "--internal" not in args


def test_plant_sends_state_to_core_and_binds_only_the_gateway(tmp_path):
    plan = session(tmp_path)
    argv = plan.plant_argv("/venv/bin/python", "172.30.0.2", "172.30.0.1")
    assert argv[:3] == ["/venv/bin/python", "-m", "rby1_sim.isaac"]
    pairs = dict(zip(argv[3::1], argv[4::1]))
    assert pairs["--state-ip"] == "172.30.0.2" and pairs["--cmd-bind"] == "172.30.0.1"
    assert pairs["--core-dir"] == str(plan.core_dir) and pairs["--run-dir"] == str(plan.run_dir)
    assert pairs["--profile"] == str(plan.profile_file) and "--udp" in argv
    assert "--physics-thread" not in argv


def test_physics_thread_turns_the_pose_stream_off_and_extra_arguments_come_last(tmp_path):
    argv = session(tmp_path, physics_thread=True, plant_extra_args=("--physics-device", "cpu")).plant_argv(
        "python", "172.30.0.2", "172.30.0.1")
    assert argv[-5:] == ["--physics-thread", "--pose-stream", "off", "--physics-device", "cpu"]


@pytest.mark.parametrize("core, gateway", [("core", "172.30.0.1"), ("172.30.0.2", "fd00::1")])
def test_plant_addresses_must_be_ipv4(tmp_path, core, gateway):
    with pytest.raises(MismatchError, match="IPv4"):
        session(tmp_path).plant_argv("python", core, gateway)


def test_the_plant_profile_resolves_to_the_session_settings(tmp_path):
    plan = session(tmp_path, headless=False)
    plan.state_dir.mkdir(parents=True)
    plan.profile_file.write_text(plan.profile_text())
    (plan.core_dir).mkdir()
    argv = plan.plant_argv("python", "172.30.0.2", "172.30.0.1")[3:]
    config = run_profile.resolve_config(run_profile.build_entry_parser("t").parse_args(argv), {}, warn=print)
    profile, run = config.profile, config.run
    assert (profile.robot.model, profile.engine.headless) == (registry.parse_model("m_1.3"), False)
    assert (profile.link.state_port, profile.link.cmd_port, profile.link.plant_protocol) == (56005, 56006, "torque")
    assert (profile.core.grpc_address, profile.core.allow_shared_host) == ("127.0.0.1:50691", True)
    assert (run.state_ip, run.cmd_bind, run.core_dir, run.run_dir) == ("172.30.0.2", "172.30.0.1", plan.core_dir,
                                                                       plan.run_dir)
    assert (profile.gripper.enabled, profile.gripper.bridge) == (False, False)


@pytest.mark.parametrize("extra", [("--gripper",), ("--sim-gripper",), ("--gripper-name", "rb_gripper"),
                                   ("--gripper-cmd-port=57007",), ("--physics-device", "cpu", "--gripper-dir", "d")])
def test_plant_arguments_that_would_start_a_gripper_bridge_are_usage_errors(tmp_path, extra):
    with pytest.raises(UsageError, match="no gripper bridge"):
        session(tmp_path, plant_extra_args=extra)


def test_plant_arguments_that_turn_the_gripper_off_are_allowed(tmp_path):
    plan = session(tmp_path, plant_extra_args=("--no-gripper", "--no-sim-gripper"))
    assert plan.plant_argv("python", "172.30.0.2", "172.30.0.1")[-2:] == ["--no-gripper", "--no-sim-gripper"]


@pytest.mark.parametrize("model, urdf", [("m_1.3", "models/rby1m/urdf/model_v1.3.urdf"),
                                         ("a_1.2", "models/rby1a/urdf/model_v1.2.urdf")])
def test_only_the_control_files_and_one_urdf_are_copied_out(tmp_path, model, urdf):
    plan = session(tmp_path, model=model)
    assert plan.core_file_sources() == ((CORE_INSTALL / "sim", plan.core_dir / "sim"),
                                        (CORE_INSTALL / urdf, plan.core_dir / urdf))


def test_locks_cover_the_row_and_only_bound_ports_are_checked(tmp_path):
    plan = session(tmp_path)
    assert [str(port) for port in plan.locked_ports] == ["tcp:50691", "udp:56005", "udp:56006"]
    assert [str(port) for port in plan.bound_ports] == ["tcp:50691", "udp:56006"]


def test_plan_document_before_run_has_no_addresses(tmp_path):
    document = session(tmp_path).document("python")
    json.dumps(document)
    assert document["experimental"] is True and document["format"] == "rby1.sim.pip-plan"
    assert document["core"]["gateway"] is None and document["core"]["address"] is None
    assert "GATEWAY" in document["core"]["argv"] and document["endpoint"] == "127.0.0.1:50691"


def test_arguments_after_a_double_dash_go_to_the_plant():
    assert split_plant_args(["run", "--headless", "--", "--physics-device", "cpu"]) == (
        ["run", "--headless"], ("--physics-device", "cpu"))
    assert split_plant_args(["plan"]) == (["plan"], ())
