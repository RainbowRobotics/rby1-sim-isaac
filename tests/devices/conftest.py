# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Loopback tests of the gripper bridge: the same port guard as the link tests (tests/link/conftest.py).

Every socket binds an ephemeral port on 127.0.0.1; a bind or send to a port of the host's default session
(gRPC 50051, UDP 5005-5008) fails the test, so a forgotten argument never reaches a running simulator.
"""
from __future__ import annotations

import importlib.util
import socket
from pathlib import Path

import pytest

_LINK_CONFTEST = Path(__file__).resolve().parents[1] / "link" / "conftest.py"
_spec = importlib.util.spec_from_file_location("_link_port_guard", _LINK_CONFTEST)
_guard = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_guard)


@pytest.fixture(autouse=True)
def no_reserved_ports(monkeypatch: pytest.MonkeyPatch) -> None:
    bind, sendto = socket.socket.bind, socket.socket.sendto

    def guarded_bind(self, address):
        _guard.bind_avoiding_reserved(self, address, bind)

    def guarded_sendto(self, data, *args):
        _guard._refuse_reserved(args[-1])
        return sendto(self, data, *args)

    monkeypatch.setattr(socket.socket, "bind", guarded_bind)
    monkeypatch.setattr(socket.socket, "sendto", guarded_sendto)
