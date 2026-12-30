# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Is the Core behind an SDK gRPC address this simulator's own? (P1.08)

A simulator reset disables Core's control manager and powers the robot off. With host networking, or an
address another session also uses, the Core that answers may belong to someone else, so the reset sends
power_off only to a Core the plant can show is its own. Two checks, both required:

1. **Address.** The address is a loopback address, the plant runs in a container, and every socket that
   listens on the port in the plant's network namespace belongs to a process the plant can see. Core
   started in the plant's container (``docker exec``) is visible; a Core of the host or of another
   container is not, because the container has its own PID namespace, and its socket then has no owner
   here. This holds with host networking as well: there the host's sockets are listed, but their
   processes are not visible. ``core.allow_shared_host = true`` waives this check, for a Core the plant
   cannot see by design (another container, a remote machine).
2. **Identity.** Core reports the robot model, version and DoF of the registry entry the plant
   simulates (:class:`CoreIdentity`).

Outside a container every process of the user is visible, so the address check cannot tell two sessions
apart there and fails; so does a container started with ``--pid host``, which it cannot detect.
"""
from __future__ import annotations

import os
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from pathlib import Path

from rby1_sim.common.grpc_address import GrpcAddress

PROC = Path("/proc")
_TCP_LISTEN = "0A"  # include/net/tcp_states.h TCP_LISTEN, as /proc/net/tcp prints it
_CONTAINER_MARKERS = (Path("/.dockerenv"), Path("/run/.containerenv"))  # Docker, Podman


def running_in_container(markers: Iterable[Path] = _CONTAINER_MARKERS) -> bool:
    return any(marker.exists() for marker in markers)


def listening_socket_inodes(port: int, proc: Path = PROC) -> set[int]:
    """Inodes of the TCP sockets (IPv4 and IPv6) listening on ``port`` in this process's network namespace.

    Every listener on the port counts, whatever address it is bound to: gRPC servers set SO_REUSEPORT,
    so a second Core on the same port takes a share of the connections.
    """
    inodes: set[int] = set()
    for table in ("tcp", "tcp6"):
        try:
            lines = (proc / "net" / table).read_text().splitlines()[1:]
        except FileNotFoundError:  # no IPv6 in this namespace
            continue
        for line in lines:
            fields = line.split()
            # sl local_address rem_address st tx:rx tr:when retrnsmt uid timeout inode
            if len(fields) < 10 or fields[3] != _TCP_LISTEN:
                continue
            if int(fields[1].rpartition(":")[2], 16) == port:
                inodes.add(int(fields[9]))
    return inodes


def socket_owners(inodes: set[int], proc: Path = PROC) -> dict[int, int]:
    """``{inode: pid}`` for the sockets among ``inodes`` that an open descriptor of a visible process holds.

    A process whose descriptors may not be read (another user) is skipped: its sockets stay unowned.
    """
    owners: dict[int, int] = {}
    wanted = {f"socket:[{inode}]": inode for inode in inodes}
    for entry in os.scandir(proc):
        if not entry.name.isdigit():
            continue
        try:
            with os.scandir(os.path.join(entry.path, "fd")) as fds:
                for fd in fds:
                    try:
                        inode = wanted.get(os.readlink(fd.path))
                    except OSError:  # descriptor closed meanwhile
                        continue
                    if inode is not None:
                        owners[inode] = int(entry.name)
        except OSError:  # process ended, or its descriptors are not ours to read
            continue
    return owners


def process_name(pid: int, proc: Path = PROC) -> str:
    try:
        return (proc / str(pid) / "comm").read_text().strip()
    except OSError:
        return "?"


@dataclass(frozen=True)
class LocalCoreProbe:
    """The address check (module docstring, 1). Paths are parameters so tests can give a /proc tree."""

    proc: Path = PROC
    in_container: Callable[[], bool] = running_in_container

    def why_not_local(self, address: GrpcAddress) -> str | None:
        """None when the Core at ``address`` is shown to run in the plant's container, else the reason."""
        if not address.is_loopback:
            return f"{address} is not a loopback address, so its Core may run on another machine"
        if not self.in_container():
            return ("the simulator does not run in a container, where it could tell its own Core from another "
                    "session's")
        inodes = listening_socket_inodes(address.port, self.proc)
        if not inodes:
            return f"nothing listens on port {address.port}"
        owners = socket_owners(inodes, self.proc)
        foreign = len(inodes - owners.keys())
        if foreign:
            return (f"{foreign} of the {len(inodes)} socket(s) listening on port {address.port} belong to a "
                    "process outside this container (another session's Core on a shared host network?)")
        return None

    def local_owners(self, address: GrpcAddress) -> list[str]:
        """``name(pid)`` of the visible processes listening on the address's port, for the log."""
        owners = socket_owners(listening_socket_inodes(address.port, self.proc), self.proc)
        return [f"{process_name(pid, self.proc)}({pid})" for pid in sorted(set(owners.values()))]


@dataclass(frozen=True)
class CoreIdentity:
    """The robot a Core is built for, as ``get_robot_info()`` reports it (the identity check, 2)."""

    model: str  # rby1_sdk model name: "a", "m"
    version: str  # hardware version: "1.2"
    dof: int

    @classmethod
    def from_robot_info(cls, info) -> CoreIdentity:
        """Core 0.12.0 reports ``robot_model_name`` "A" and ``robot_model_version`` "v1.2"; compared without case
        and without the "v"."""
        return cls(
            model=str(info.robot_model_name).strip().lower(),
            version=str(info.robot_model_version).strip().lower().removeprefix("v"),
            dof=int(info.degree_of_freedom),
        )

    def __str__(self) -> str:
        return f"Model {self.model.upper()} v{self.version}, {self.dof} DoF"
