# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Helpers of the reset tests: a fake /proc tree and loopback sockets that avoid the host's reserved ports."""
from __future__ import annotations

import contextlib
import os
import socket
from collections.abc import Iterator
from pathlib import Path

_TCP_HEADER = ("  sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode\n")


class ProcTree:
    """A minimal /proc: ``net/tcp``, ``net/tcp6`` and per-process ``fd`` links and ``comm``."""

    def __init__(self, root: Path) -> None:
        self.root = root
        (root / "net").mkdir(parents=True)
        self._lines = {"tcp": [], "tcp6": []}
        self._write()

    def _write(self) -> None:
        for table, lines in self._lines.items():
            (self.root / "net" / table).write_text(_TCP_HEADER + "".join(lines))

    def listen(self, port: int, inode: int, table: str = "tcp", state: str = "0A") -> None:
        local = f"0100007F:{port:04X}" if table == "tcp" else f"{'0' * 32}:{port:04X}"
        remote = "00000000:0000" if table == "tcp" else f"{'0' * 32}:0000"
        index = len(self._lines[table])
        self._lines[table].append(
            f"   {index}: {local} {remote} {state} 00000000:00000000 00:00000000 00000000  1234        0 {inode} "
            "1 0000000000000000 100 0 0 10 0\n")
        self._write()

    def process(self, pid: int, name: str, sockets: tuple[int, ...] = ()) -> None:
        fd = self.root / str(pid) / "fd"
        fd.mkdir(parents=True)
        (self.root / str(pid) / "comm").write_text(name + "\n")
        os.symlink("/dev/null", fd / "0")
        for number, inode in enumerate(sockets, start=3):
            os.symlink(f"socket:[{inode}]", fd / str(number))


RESERVED_PORTS = frozenset({50051, 5005, 5006, 5007, 5008})  # the host's default session (DEC-18)


@contextlib.contextmanager
def loopback_listener() -> Iterator[int]:
    """A TCP socket listening on an ephemeral 127.0.0.1 port that is not one of the reserved ones."""
    while True:
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.bind(("127.0.0.1", 0))
        if server.getsockname()[1] not in RESERVED_PORTS:
            break
        server.close()  # the ephemeral range contains 50051
    with server:
        server.listen()
        yield server.getsockname()[1]


def closed_loopback_port() -> int:
    """An ephemeral 127.0.0.1 port nothing listens on (just released), not one of the reserved ones."""
    with loopback_listener() as port:
        pass
    return port
