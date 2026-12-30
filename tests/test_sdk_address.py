# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The address a session publishes its SDK port on (``core.sdk_host``, DEC-87)."""
from __future__ import annotations

import socket
import sys

import pytest

from rby1_sim.cli import host
from rby1_sim.common import sdk_address
from rby1_sim.config import schema


@pytest.mark.parametrize("text, canonical, client, this_host_only", [
    ("127.0.0.1", "127.0.0.1", "127.0.0.1", True),
    ("127.0.0.2", "127.0.0.2", "127.0.0.2", True),
    ("0:0:0:0:0:0:0:1", "::1", "::1", True),
    ("192.0.2.10", "192.0.2.10", "192.0.2.10", False),
    ("2001:DB8::1", "2001:db8::1", "2001:db8::1", False),
    ("0.0.0.0", "0.0.0.0", "127.0.0.1", False),
    ("::", "::", "::1", False),
])
def test_an_address_in_its_canonical_form(text, canonical, client, this_host_only) -> None:
    assert sdk_address.parse_sdk_host(text) == canonical
    assert sdk_address.client_host(canonical) == client
    assert sdk_address.reaches_this_host_only(canonical) is this_host_only


@pytest.mark.parametrize("text", [
    "", "localhost", "sim-pc", "[::1]", "192.0.2.10:50051", "192.0.2", "010.0.0.1", "fe80::1", "fe80::1%eth0", "::1%lo",
    "::ffff:192.0.2.10", "224.0.0.1", "ff02::1", "255.255.255.255"])
def test_what_docker_cannot_publish_on_is_refused(text) -> None:
    with pytest.raises(ValueError):
        sdk_address.parse_sdk_host(text)


def test_only_an_address_of_this_host_is_local() -> None:
    assert host.address_is_local("127.0.0.1")
    assert host.address_is_local("0.0.0.0")
    assert not host.address_is_local("192.0.2.10")  # TEST-NET-1 (RFC 5737)


@pytest.mark.skipif(sys.platform != "linux", reason="the broadcast address of the loopback subnet, as Linux has it")
def test_a_subnet_broadcast_address_is_not_local_although_it_can_be_bound() -> None:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.bind(("127.255.255.255", 0))
    assert not host.address_is_local("127.255.255.255")


def test_a_profile_for_another_release_asks_for_no_newer_reader_than_it_needs() -> None:
    assert schema.version_for(["core.sdk_port", "engine.headless"]) == "1.0"
    assert schema.version_for(["core.sdk_port", "core.sdk_host"]) == "1.1" == schema.SCHEMA_VERSION
