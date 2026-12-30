# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The release's ``tests/test_device_endpoints.py`` (P4.10) on this design's session gripper bridge (P3.09/P3.12).

The release declared devices in a registry (``DeviceSpec``: slots, exposure, channels) that its launchers turned
into Docker flags and a ``ready.json`` devices record. Here the one host-exposed device is the gripper bridge, and
:mod:`rby1_sim.cli.isolation` plans it: its command port published on 127.0.0.1 onto the plant's fixed 5007/udp,
its state sent to the host gateway, the ``gripper`` entry of ``ready.json`` (rby1.sim.ready 1.1). Host ports
follow the DEC-18 allocation instead of Docker's ephemeral ones, so the release's ``docker port`` parsing has no
counterpart. A MuJoCo session does not start yet (exit 4): its cases run as probes that P4.05 + P3.09 turn green.
"""
from __future__ import annotations

import datetime
import sys

import pytest
from release_port import launch, parse_run, published_flags

from rby1_sim.cli import host, isolation

if sys.version_info >= (3, 11):
    import tomllib
else:  # Python 3.10
    import tomli as tomllib

GATEWAY = f"{isolation.HOST_GATEWAY}:host-gateway"
STARTED = datetime.datetime(2026, 12, 20, tzinfo=datetime.timezone.utc)
ENGINES = ["isaac", "mujoco"]


def _ready(session: isolation.SessionLaunch) -> dict:
    return session.ready_document(pid=1, image={}, epoch=1, core_version="0.12.0", started_at=STARTED)


@pytest.mark.parametrize("engine", ENGINES)
def test_rb_is_the_host_exposed_reference_device_in_both_engines(tmp_path, engine) -> None:
    session = launch(tmp_path, "--engine", engine, "--headless", "--gripper")
    assert session.plan.config.profile.gripper.name == "rb_gripper"
    # One inbound channel: the host command port onto the plant's 5007/udp; state returns to the host port 5008.
    assert [port for port in session.published if port.purpose == "gripper_cmd"] == [
        isolation.PublishedPort("gripper_cmd", 5007, isolation.CONTAINER_GRIPPER_CMD_PORT, "udp")]
    assert (session.gripper.cmd, session.gripper.state) == (5007, 5008)
    without = launch(tmp_path, "--engine", engine, "--headless", "--no-gripper")
    assert without.gripper is None and [port.purpose for port in without.published] == ["sdk"]


def test_unknown_device_or_engine_is_named(capsys) -> None:
    """The unknown gripper half is tests/devices/test_gripper_catalog.py (every place searched is named). The
    release's DeviceSpec checks (exposure, container-only ports) have no counterpart: there is no registry."""
    with pytest.raises(SystemExit) as error:
        parse_run("--engine", "gazebo")
    assert error.value.code == 2 and "gazebo" in capsys.readouterr().err


def test_publish_flags_open_host_channels_and_the_return_gateway(tmp_path, capsys) -> None:
    args = launch(tmp_path, "--headless", "--gripper").run_args()
    assert published_flags(args) == ["127.0.0.1:50051:50051/tcp", "127.0.0.1:5007:5007/udp"]
    assert args[args.index("--add-host") + 1] == GATEWAY
    plain = launch(tmp_path, "--headless").run_args()
    assert published_flags(plain) == ["127.0.0.1:50051:50051/tcp"] and "--add-host" not in plain
    # The release took 0 for an ephemeral port; DEC-18 gives every session fixed ports, so 0 is refused like 70000.
    for port in ("0", "70000"):
        with pytest.raises(SystemExit) as error:
            parse_run("--gripper", "--gripper-cmd-port", port)
        assert error.value.code == 2 and "is not a port number" in capsys.readouterr().err


def test_container_only_devices_publish_nothing_and_say_so(tmp_path) -> None:
    """The counterpart of a container-only device: a gripper loaded without its bridge (``--no-sim-gripper``)."""
    session = launch(tmp_path, "--headless", "--gripper", "--no-sim-gripper")
    assert session.plan.config.profile.gripper.enabled is True
    assert published_flags(session.run_args()) == ["127.0.0.1:50051:50051/tcp"]
    assert "--add-host" not in session.run_args() and "--gripper-state-ip" not in session.plant_args()
    assert session.locked_ports == (host.Port(50051, "tcp"),)
    assert _ready(session)["gripper"] is None and session.plan_fields()["gripper"] is None


@pytest.mark.parametrize("engine", ENGINES)
def test_ready_devices_record_has_the_same_shape_in_both_engines(tmp_path, engine) -> None:
    session = launch(tmp_path, "--engine", engine, "--headless", "--gripper", "--session", "g", "--sdk-port", "50681")
    assert _ready(session)["gripper"] == {"cmd": "127.0.0.1:55007", "state_port": 55008,
                                          "state_host": isolation.HOST_GATEWAY}
    assert _ready(launch(tmp_path, "--engine", engine, "--headless"))["gripper"] is None


def test_isaac_state_destination_and_docker_port_parsing(tmp_path) -> None:
    """The plant sends state to the host gateway at the session's state port; it receives on its fixed port."""
    session = launch(tmp_path, "--headless", "--gripper", "--session", "g", "--sdk-port", "50682")
    plant_args = session.plant_args()
    assert plant_args[plant_args.index("--gripper-state-ip") + 1] == isolation.HOST_GATEWAY
    gripper = tomllib.loads(session.container_profile())["gripper"]
    assert (gripper["cmd_port"], gripper["state_port"]) == (isolation.CONTAINER_GRIPPER_CMD_PORT, 55018)
    assert session.run_args()[session.run_args().index("--add-host") + 1] == GATEWAY


def test_mujoco_launcher_publishes_gripper_through_the_shared_helper(tmp_path) -> None:
    """The release's MuJoCo launcher used the Isaac launcher's port helper; here both engines share one plan."""
    mujoco = launch(tmp_path, "--engine", "mujoco", "--headless", "--gripper", "--session", "m", "--sdk-port", "50683")
    isaac = launch(tmp_path, "--headless", "--gripper", "--session", "m", "--sdk-port", "50683")
    assert published_flags(mujoco.run_args()) == published_flags(isaac.run_args())
    assert mujoco.run_args()[mujoco.run_args().index("--add-host") + 1] == GATEWAY
