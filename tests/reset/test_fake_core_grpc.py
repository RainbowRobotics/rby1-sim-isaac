# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The reset with the real rby1_sdk client against a fake Core gRPC server (P1.08 acceptance, offline).

The plant must never send power_off to a Core that is not its own. The fake server records every call it
gets, so "never" is checked on the wire, not on a mock of the client. Which Core is "foreign" is decided
by the ownership probe: a /proc tree in which the server's listening socket belongs to no visible process
(another session's Core on a shared host network), or the real /proc, in which it belongs to the server, a
child process of the test (Core in the plant's own container).

Needs ``rby1-sdk`` and ``grpcio`` (``pip install -e ".[sdk]"``); skipped without them unless
``RBY1_SIM_REQUIRE_SDK=1`` (the CI job that installs them), so a broken install cannot pass as a skip there.
"""
from __future__ import annotations

import os
import time

import pytest

if os.environ.get("RBY1_SIM_REQUIRE_SDK") != "1":
    pytest.importorskip("rby1_sdk")
    pytest.importorskip("grpc")

from fake_core_grpc import (  # noqa: E402
    CANCEL_CONTROL,
    CM_DISABLE,
    CONTROL_MANAGER_COMMAND,
    GET_CONTROL_MANAGER_STATE,
    GET_ROBOT_INFO,
    MANAGER_IDLE,
    MANAGER_RUNNING,
    MANAGER_STUCK,
    POWER_COMMAND,
    POWER_OFF,
    FakeCore,
    FakeCoreServer,
)
from reset_helpers import closed_loopback_port  # noqa: E402

from rby1_sim.common.grpc_address import GrpcAddress  # noqa: E402
from rby1_sim.core.ownership import CoreIdentity, LocalCoreProbe, listening_socket_inodes  # noqa: E402
from rby1_sim.core.reset import MANAGER_IDLE_TIMEOUT_S, ResetOutcome  # noqa: E402
from rby1_sim.isaac.app import build_core_resetter, sdk_client_factory  # noqa: E402


def resetter(port: int, probe: LocalCoreProbe, model: str = "a", allow_shared_host: bool = False):
    # The Isaac app's own SDK client; only the probe is chosen by the test.
    return build_core_resetter(model, f"127.0.0.1:{port}", allow_shared_host, probe=probe)


def foreign_probe(proc_tree, port: int) -> LocalCoreProbe:
    """Host networking with another session's Core: the listener is listed, its process is not visible."""
    for inode in listening_socket_inodes(port):
        proc_tree.listen(port, inode)
    proc_tree.process(40, "python3")
    return LocalCoreProbe(proc=proc_tree.root, in_container=lambda: True)


OWN_PROBE = LocalCoreProbe(in_container=lambda: True)  # real /proc: the fake server is a visible child process


def test_a_foreign_core_never_gets_power_off_or_any_other_call(proc_tree, tmp_path) -> None:
    server = FakeCoreServer(FakeCore(), tmp_path)
    with server as port:
        report = resetter(port, foreign_probe(proc_tree, port)).reset()
        calls = server.calls()
    assert report.outcome is ResetOutcome.NOT_OWNED
    assert calls == []


def test_own_core_gets_disable_then_power_off_of_every_device(tmp_path) -> None:
    server = FakeCoreServer(FakeCore(), tmp_path)
    with server as port:
        report = resetter(port, OWN_PROBE).reset()
        calls = server.calls()
    assert report.outcome is ResetOutcome.RESET, report.detail
    assert [method for method, _ in calls] == [GET_ROBOT_INFO, GET_CONTROL_MANAGER_STATE, CONTROL_MANAGER_COMMAND,
                                               POWER_COMMAND]
    (_, disable), (_, power) = calls[2], calls[3]
    assert disable[2] == [CM_DISABLE]
    assert power[3] == [POWER_OFF] and power[2] == [b".*"]


def test_own_core_mid_motion_gets_cancel_then_disable_then_power_off(tmp_path) -> None:
    """G8 on the wire: the running command is cancelled and power_off goes out only after the disable took."""
    server = FakeCoreServer(FakeCore(manager=MANAGER_RUNNING), tmp_path)
    with server as port:
        report = resetter(port, OWN_PROBE).reset()
        methods = server.methods()
    assert report.outcome is ResetOutcome.RESET, report.detail
    assert "running command cancelled, control manager disabled, power off" in report.detail
    assert methods == [GET_ROBOT_INFO, GET_CONTROL_MANAGER_STATE, CANCEL_CONTROL, GET_CONTROL_MANAGER_STATE,
                       CONTROL_MANAGER_COMMAND, POWER_COMMAND]


def test_own_core_already_idle_gets_only_power_off(tmp_path) -> None:
    server = FakeCoreServer(FakeCore(manager=MANAGER_IDLE), tmp_path)
    with server as port:
        report = resetter(port, OWN_PROBE).reset()
        methods = server.methods()
    assert report.outcome is ResetOutcome.RESET, report.detail
    assert methods == [GET_ROBOT_INFO, GET_CONTROL_MANAGER_STATE, POWER_COMMAND]


def test_a_command_that_does_not_end_is_powered_off_after_the_bound_and_reported_as_a_fault(tmp_path) -> None:
    server = FakeCoreServer(FakeCore(manager=MANAGER_STUCK), tmp_path)
    with server as port:
        start = time.monotonic()
        report = resetter(port, OWN_PROBE).reset()
        elapsed = time.monotonic() - start
        methods = server.methods()
    assert report.outcome is ResetOutcome.RESET_WITH_FAULT, report.detail
    assert "control manager NOT disabled" in report.detail
    assert methods.count(CANCEL_CONTROL) == 1 and CONTROL_MANAGER_COMMAND not in methods
    assert methods[-1] == POWER_COMMAND
    assert MANAGER_IDLE_TIMEOUT_S <= elapsed < MANAGER_IDLE_TIMEOUT_S + 2.0


@pytest.mark.parametrize("plant_model, name, version, dof", [
    ("a", "M", "v1.2", 26),  # another model
    ("m_v1.3", "M", "v1.2", 26),  # same DoF, other version: only the version tells them apart
    ("a", "A", "v1.2", 26),  # DoF differs
])
def test_own_address_but_another_robot_gets_no_power_off(tmp_path, plant_model, name, version, dof) -> None:
    server = FakeCoreServer(FakeCore(model_name=name, model_version=version, dof=dof), tmp_path)
    with server as port:
        report = resetter(port, OWN_PROBE, model=plant_model).reset()
        methods = server.methods()
    assert report.outcome is ResetOutcome.OTHER_ROBOT
    assert methods == [GET_ROBOT_INFO]


def test_allow_shared_host_resets_a_core_the_plant_cannot_see_if_it_is_the_right_robot(proc_tree, tmp_path) -> None:
    server = FakeCoreServer(FakeCore(model_name="M", model_version="v1.3", dof=26), tmp_path)
    with server as port:
        report = resetter(port, foreign_probe(proc_tree, port), model="m_v1.3", allow_shared_host=True).reset()
        methods = server.methods()
    assert report.outcome is ResetOutcome.RESET
    assert POWER_COMMAND in methods


def test_no_core_is_unreachable_within_the_connect_bound() -> None:
    port = closed_loopback_port()
    core = build_core_resetter("a", f"127.0.0.1:{port}", allow_shared_host=True)
    start = time.monotonic()
    report = core.reset()
    assert report.outcome is ResetOutcome.UNREACHABLE
    assert time.monotonic() - start < 3.5  # one 2 s attempt, plus the SDK's own setup


def test_the_sdk_factory_uses_the_base_model_name() -> None:
    """rby1_sdk rejects "m_v1.3"; the client of a Model M v1.3 plant is created as "m" and still expects v1.3."""
    core = build_core_resetter("m_v1.3", "127.0.0.1:50651", allow_shared_host=False)
    assert core.expected == CoreIdentity("m", "1.3", 26)
    assert core.address == GrpcAddress("127.0.0.1", 50651)
    assert type(sdk_client_factory("m")("127.0.0.1:50651")).__name__ == "Robot_M"
