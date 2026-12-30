# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Loopback tests of the UDP lockstep link (P1.03).

Every socket binds an ephemeral port on 127.0.0.1. The guard below fails a test
that binds or sends to a port the default session of the host owns (gRPC 50051,
UDP 5005-5008), so a forgotten argument can never reach a running Core. The
kernel's ephemeral range contains 50051, so a socket that asked for port 0 and
got a reserved one is moved to another port instead of failing a correct test.
"""
from __future__ import annotations

import os
import socket
import sys
from pathlib import Path

import pytest

_REPO = Path(__file__).resolve().parents[2]
if str(_REPO / "src") not in sys.path:
    sys.path.insert(0, str(_REPO / "src"))

RESERVED_PORTS = frozenset({50051, 5005, 5006, 5007, 5008})
# Taken at import, before the autouse fixture below replaces it.
_ORIGINAL_BIND = socket.socket.bind


def _refuse_reserved(address) -> None:
    if isinstance(address, tuple) and len(address) >= 2 and address[1] in RESERVED_PORTS:
        raise AssertionError(f"a test touched {address}: that port belongs to the default session of the host")


def bind_avoiding_reserved(sock: socket.socket, address, bind, is_reserved=RESERVED_PORTS.__contains__) -> None:
    """Bind ``sock`` with the original ``bind``; if port 0 got a reserved port, move ``sock`` to another one."""
    _refuse_reserved(address)
    bind(sock, address)
    if not (isinstance(address, tuple) and len(address) >= 2 and address[1] == 0):
        return
    held: list[socket.socket] = []  # each keeps its reserved port taken, so the next port-0 bind gets another one
    try:
        while is_reserved(sock.getsockname()[1]):
            replacement = socket.socket(sock.family, sock.type, sock.proto)
            bind(replacement, address)
            # dup2 swaps the descriptor under the same Python object, so callers keep their reference; the old
            # socket (on the reserved port) stays open in ``held`` until the loop is done.
            held.append(socket.socket(fileno=os.dup(sock.fileno())))
            os.dup2(replacement.fileno(), sock.fileno())
            replacement.close()
            sock.settimeout(sock.gettimeout())  # re-applies the object's blocking mode to the new descriptor
    finally:
        for old in held:
            old.close()


@pytest.fixture
def bind_with_extra_reserved():
    """The guard's port-0 bind with the original ``bind`` and more ports counted as reserved, for its own test."""

    def bind(sock: socket.socket, address, extra_reserved) -> None:
        bind_avoiding_reserved(
            sock, address, _ORIGINAL_BIND, lambda port: port in RESERVED_PORTS or extra_reserved(port)
        )

    return bind


@pytest.fixture
def refuse_reserved():
    """The guard's check, for the test that proves the guard works without a real bind."""
    return _refuse_reserved


@pytest.fixture(autouse=True)
def no_reserved_ports(monkeypatch: pytest.MonkeyPatch) -> None:
    bind, sendto, connect = socket.socket.bind, socket.socket.sendto, socket.socket.connect

    def guarded_bind(self, address):
        bind_avoiding_reserved(self, address, bind)

    def guarded_sendto(self, data, *args):
        _refuse_reserved(args[-1])
        return sendto(self, data, *args)

    def guarded_connect(self, address):
        _refuse_reserved(address)
        return connect(self, address)

    monkeypatch.setattr(socket.socket, "bind", guarded_bind)
    monkeypatch.setattr(socket.socket, "sendto", guarded_sendto)
    monkeypatch.setattr(socket.socket, "connect", guarded_connect)
