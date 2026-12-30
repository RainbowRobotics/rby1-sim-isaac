# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The host address a session publishes its SDK port on (profile key ``core.sdk_host``, ``--sdk-host``).

An IPv4 or IPv6 literal, never a name: Docker publishes on addresses only, and a name could resolve to another
address than the one the user meant to open. One parser for the profile reader, the flag and the session code.
"""
from __future__ import annotations

import ipaddress

DEFAULT_SDK_HOST = "127.0.0.1"
_LOOPBACK_OF_VERSION = {4: DEFAULT_SDK_HOST, 6: "::1"}


def parse_sdk_host(text: str) -> str:
    """The address in its canonical form; ValueError for anything a session cannot publish on."""
    try:
        address = ipaddress.ip_address(text)
    except ValueError:
        raise ValueError(f"must be an IPv4 or IPv6 address without brackets or a port, such as 192.0.2.10 or ::1, "
                         f"not {text!r}") from None
    # A link-local address needs its interface ("%eth0"), which docker --publish does not take.
    if address.version == 6 and (address.scope_id is not None or address.is_link_local):
        raise ValueError(f"{text!r} is a link-local or scoped IPv6 address, which Docker cannot publish on")
    if address.version == 6 and address.ipv4_mapped is not None:
        raise ValueError(f"{text!r} is an IPv4 address in IPv6 form: write {address.ipv4_mapped}")
    if address.is_multicast or address == ipaddress.IPv4Address("255.255.255.255"):
        raise ValueError(f"{text!r} is a multicast or broadcast address, not one of a host")
    return str(address)


def reaches_this_host_only(host: str) -> bool:
    """True for 127.0.0.0/8 and ::1."""
    return ipaddress.ip_address(host).is_loopback


def client_host(host: str) -> str:
    """The address a client on this host connects to: ``0.0.0.0`` and ``::`` publish on every address of the host
    but are none themselves."""
    address = ipaddress.ip_address(host)
    return _LOOPBACK_OF_VERSION[address.version] if address.is_unspecified else host
