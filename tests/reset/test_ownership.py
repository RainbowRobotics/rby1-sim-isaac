# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Which Core is ours: the address check on /proc and the identity check (P1.08)."""
from __future__ import annotations

import os
from pathlib import Path
from types import SimpleNamespace

import pytest
from reset_helpers import loopback_listener

from rby1_sim.common.grpc_address import GrpcAddress
from rby1_sim.core.ownership import (
    CoreIdentity,
    LocalCoreProbe,
    listening_socket_inodes,
    running_in_container,
    socket_owners,
)

CORE = GrpcAddress("127.0.0.1", 50051)


def probe(proc_tree, in_container: bool = True) -> LocalCoreProbe:
    return LocalCoreProbe(proc=proc_tree.root, in_container=lambda: in_container)


# -- GrpcAddress -----------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("text, host, port, loopback", [
    ("127.0.0.1:50051", "127.0.0.1", 50051, True),
    ("127.0.0.2:1", "127.0.0.2", 1, True),
    ("localhost:50051", "localhost", 50051, True),
    ("[::1]:50051", "::1", 50051, True),
    ("core:50051", "core", 50051, False),
    ("10.0.0.7:50051", "10.0.0.7", 50051, False),
    ("[fd00::7]:65535", "fd00::7", 65535, False),
])
def test_addresses_parse_and_say_whether_they_stay_on_loopback(text, host, port, loopback) -> None:
    address = GrpcAddress.parse(text)
    assert (address.host, address.port, address.is_loopback) == (host, port, loopback)
    assert str(address) == text


@pytest.mark.parametrize("text", ["127.0.0.1", ":50051", "127.0.0.1:0", "127.0.0.1:65536", "::1:50051",
                                  "[zz::1]:50051", "[:::]:1", "a b:1", "-core:1", "", 50051])
def test_malformed_addresses_are_refused(text) -> None:
    with pytest.raises(ValueError):
        GrpcAddress.parse(text)


# -- /proc readers ---------------------------------------------------------------------------------------------------

def test_listeners_are_found_in_both_tables_and_only_in_listen_state(proc_tree) -> None:
    proc_tree.listen(50051, 11)
    proc_tree.listen(50051, 12, table="tcp6")
    proc_tree.listen(50051, 13, state="01")  # an established connection from that port, not a listener
    proc_tree.listen(50052, 14)
    assert listening_socket_inodes(50051, proc_tree.root) == {11, 12}


def test_socket_owners_map_inodes_to_the_processes_that_hold_them(proc_tree) -> None:
    proc_tree.process(40, "app_main", sockets=(11, 99))
    proc_tree.process(41, "python3", sockets=(12,))
    assert socket_owners({11, 12, 13}, proc_tree.root) == {11: 40, 12: 41}


def test_real_proc_finds_this_process_as_the_owner_of_its_listener() -> None:
    """The parser against the kernel's own format: a socket this test listens on is found and owned by it."""
    with loopback_listener() as port:
        inodes = listening_socket_inodes(port)
        assert len(inodes) == 1
        assert socket_owners(inodes) == {inodes.pop(): os.getpid()}


def test_container_detection_uses_the_runtime_marker_files(tmp_path: Path) -> None:
    marker = tmp_path / ".dockerenv"
    assert not running_in_container((marker,))
    marker.touch()
    assert running_in_container((marker,))


# -- the address check -----------------------------------------------------------------------------------------------

def test_core_of_this_container_passes(proc_tree) -> None:
    proc_tree.listen(50051, 11)
    proc_tree.listen(50051, 12, table="tcp6")
    proc_tree.process(40, "app_main", sockets=(11, 12))
    assert probe(proc_tree).why_not_local(CORE) is None
    assert probe(proc_tree).local_owners(CORE) == ["app_main(40)"]


def test_a_listener_of_an_invisible_process_is_a_foreign_core(proc_tree) -> None:
    """Host networking with another session's Core on 50051: its socket is listed, its process is not visible."""
    proc_tree.listen(50051, 11)
    proc_tree.process(40, "python3", sockets=(77,))
    reason = probe(proc_tree).why_not_local(CORE)
    assert "outside this container" in reason


def test_a_second_listener_on_the_port_spoils_ownership(proc_tree) -> None:
    """gRPC sets SO_REUSEPORT: our Core and a foreign one can share the port and its connections."""
    proc_tree.listen(50051, 11)
    proc_tree.listen(50051, 12)
    proc_tree.process(40, "app_main", sockets=(11,))
    assert "1 of the 2 socket(s)" in probe(proc_tree).why_not_local(CORE)


@pytest.mark.parametrize("address, in_container, text", [
    (GrpcAddress("10.0.0.7", 50051), True, "not a loopback address"),
    (GrpcAddress("core", 50051), True, "not a loopback address"),
    (CORE, False, "does not run in a container"),
    (GrpcAddress("127.0.0.1", 50099), True, "nothing listens on port 50099"),
])
def test_unprovable_addresses_are_refused(proc_tree, address, in_container, text) -> None:
    proc_tree.listen(50051, 11)
    proc_tree.process(40, "app_main", sockets=(11,))
    assert text in probe(proc_tree, in_container).why_not_local(address)


# -- the identity check ----------------------------------------------------------------------------------------------

@pytest.mark.parametrize("name, version, dof, expected", [
    ("A", "v1.2", 24, CoreIdentity("a", "1.2", 24)),  # Core 0.12.0 spelling
    (" m ", "1.3", 26, CoreIdentity("m", "1.3", 26)),
    ("M", "V1.2", 26, CoreIdentity("m", "1.2", 26)),
])
def test_robot_info_is_normalised(name, version, dof, expected) -> None:
    info = SimpleNamespace(robot_model_name=name, robot_model_version=version, degree_of_freedom=dof)
    assert CoreIdentity.from_robot_info(info) == expected


def test_m_v12_and_m_v13_are_different_robots() -> None:
    """Same DoF, so only the version tells a Model M v1.2 Core from a v1.3 one."""
    assert CoreIdentity("m", "1.2", 26) != CoreIdentity("m", "1.3", 26)
    assert str(CoreIdentity("m", "1.3", 26)) == "Model M v1.3, 26 DoF"
