# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``host:port`` address of an rby1 Core SDK gRPC server (profile key ``core.grpc_address``).

One parser for the profile reader and the reset client, so a value the profile accepts is exactly
one the reset can use. Host names are not resolved here: resolving at parse time would make a
profile's validity depend on the machine's DNS.
"""
from __future__ import annotations

import ipaddress
import re
from dataclasses import dataclass

# A DNS name or IPv4 literal, or an IPv6 literal in brackets (the gRPC target form), then the port without
# leading zeros. The range is checked apart for a clearer message; the JSON schema spells it out in its pattern.
_ADDRESS = re.compile(r"(?:(?P<name>[A-Za-z0-9](?:[A-Za-z0-9.-]{0,251}[A-Za-z0-9])?)|\[(?P<ipv6>[0-9A-Fa-f:.]+)\])"
                      r":(?P<port>[1-9][0-9]{0,4})")
LOOPBACK_NAMES = frozenset({"localhost"})


@dataclass(frozen=True)
class GrpcAddress:
    host: str
    port: int

    @classmethod
    def parse(cls, text: str) -> GrpcAddress:
        """``127.0.0.1:50051``, ``localhost:50051``, ``[::1]:50051``; raises ValueError for anything else."""
        match = _ADDRESS.fullmatch(text) if isinstance(text, str) else None
        if match is None:
            raise ValueError(f"must be host:port (IPv6 in brackets), not {text!r}")
        port = int(match["port"])
        if not 1 <= port <= 65535:
            raise ValueError(f"port must be from 1 to 65535, not {port}")
        host = match["name"] or match["ipv6"]
        if match["ipv6"] is not None:
            try:
                ipaddress.IPv6Address(host)
            except ValueError:
                raise ValueError(f"{host!r} is not an IPv6 address") from None
        return cls(host, port)

    @property
    def is_loopback(self) -> bool:
        """True for 127.0.0.0/8, ::1 and ``localhost``: addresses that never leave the network namespace."""
        if self.host.lower() in LOOPBACK_NAMES:
            return True
        try:
            return ipaddress.ip_address(self.host).is_loopback
        except ValueError:
            return False  # another host name: where it points is not known without resolving it

    def __str__(self) -> str:
        return f"[{self.host}]:{self.port}" if ":" in self.host else f"{self.host}:{self.port}"
