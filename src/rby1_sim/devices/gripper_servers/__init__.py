# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Gripper server adapters used by the Isaac Sim task."""
from __future__ import annotations

from collections.abc import Callable, Mapping
from types import MappingProxyType

from rby1_sim.common.errors import ConfigError
from rby1_sim.devices.gripper_servers.base import BaseGripperServer, GripperJointState
from rby1_sim.devices.gripper_servers.custom_gripper import CustomGripperServer
from rby1_sim.devices.gripper_servers.rb_gripper import RbGripperServer

BUILTIN_SERVERS: Mapping[str, type[BaseGripperServer]] = MappingProxyType({
    RbGripperServer.name: RbGripperServer,
    CustomGripperServer.name: CustomGripperServer,
})


def create_gripper_server(gripper_name: str, *, factory: Callable[..., object] | None = None,
                          **kwargs) -> BaseGripperServer:
    """Create the server adapter for a gripper asset name.

    ``factory`` is a plugin's own server (``GripperDevice.server``, P3.12b). Without it a built-in name gets its
    server, and any other gripper (a user asset without a server of its own) one that applies no commands, so the
    asset still loads.
    """
    if factory is not None:
        server = factory(**kwargs)
        if not isinstance(server, BaseGripperServer):
            raise ConfigError(f"the server factory of gripper '{gripper_name}' returned {type(server).__name__}, "
                              "not a rby1_sim.devices.gripper_servers.BaseGripperServer")
        return server
    return BUILTIN_SERVERS.get(gripper_name, CustomGripperServer)(**kwargs)


__all__ = [
    "BUILTIN_SERVERS",
    "BaseGripperServer",
    "CustomGripperServer",
    "GripperJointState",
    "RbGripperServer",
    "create_gripper_server",
]
