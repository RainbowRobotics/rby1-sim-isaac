# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""What a pip-path session starts, as data: names, ports, the Core container and the plant command line.

The plant runs on the host from an Isaac Sim pip install; rby1 Core runs in a container of a Core image on a bridge
network of its own. Nothing uses host networking, and the host's shared UDP ports 5005-5008 stay untouched::

    host                                             bridge rby1-sim-pip-NAME (gateway G on the host, Core at C)
    plant  python -m rby1_sim.isaac
      state, HELLO  -> C:STATE_PORT ---------------> Core  app_main isaac --plant-bind 0.0.0.0 --state-port
      commands      <- G:CMD_PORT  <---------------- Core  --plant-host G --cmd-port
      reset (gRPC)  -> 127.0.0.1:SDK_PORT --------->  C:50051 (published, 127.0.0.1 only)
    SDK clients     -> 127.0.0.1:SDK_PORT

The host reaches a container of a local bridge by its address without a published port, and the container reaches
the host at the bridge gateway, so the 2 ms link needs neither docker-proxy nor NAT. The plant binds only G, the
host's address on that bridge, and Core binds every address of its own network namespace, which holds only the
bridge and its loopback.

This module only describes; :mod:`rby1_sim.isaac_pip.launcher` runs Docker and the plant.
"""
from __future__ import annotations

import ipaddress
import re
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path, PurePosixPath

from rby1_sim.cli import host
from rby1_sim.common.errors import MismatchError, UsageError
from rby1_sim.common.session_files import state_dir as session_state_dir
from rby1_sim.config import schema
from rby1_sim.models import registry, torque_plant

__all__ = [
    "CONTAINER_SDK_PORT",
    "CoreImage",
    "DEFAULT_CMD_PORT",
    "DEFAULT_SDK_PORT",
    "DEFAULT_SESSION",
    "DEFAULT_STATE_PORT",
    "PIP_SESSION_LABEL",
    "PipSession",
    "container_name",
    "pip_state_dir",
]

# DEC-18 port allocation, row "P5 pip path".
DEFAULT_SDK_PORT = 50691
DEFAULT_STATE_PORT = 56005
DEFAULT_CMD_PORT = 56006
DEFAULT_SESSION = "pip"
# Core's gRPC port inside its container (app_main's default --grpc-address).
CONTAINER_SDK_PORT = 50051
# Not com.rainbow-robotics.rby1.session: rby1-sim status/stop/reset handle sessions of the engine images, whose
# layout (one container with plant and Core, ready.json) a pip session does not have.
PIP_SESSION_LABEL = "com.rainbow-robotics.rby1.pip-session"
# Labels of the Core image (rby1_sim.image.labels, Core's image dockerfile).
_ROBOT_LABEL = "com.rainbow-robotics.rby1.robot"
_VERSION_LABEL = "com.rainbow-robotics.rby1.model_version"
_CORE_VERSION_LABEL = "com.rainbow-robotics.rby1.core.version"
_SESSION_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,47}")
# Plant flags that load a gripper or point its bridge somewhere: on the host, SimDynamixelBus would bind and send on
# the shared gripper ports (5007/5008 by default). Refused until the pip path has a gripper bridge of its own;
# --no-gripper and --no-sim-gripper stay allowed, since they only turn it off.
_GRIPPER_FLAGS = ("--gripper", "--gripper-name", "--sim-gripper", "--gripper-cmd-port", "--gripper-state-port",
                  "--gripper-dir")
PLAN_FORMAT = "rby1.sim.pip-plan"
PLAN_FORMAT_VERSION = "0.1"  # draft, as experimental as the path


def container_name(session: str) -> str:
    """Core's container of pip session ``session``; its network has the same name."""
    return f"rby1-sim-pip-{session}"


def files_container_name(session: str) -> str:
    return f"{container_name(session)}-files"


def pip_state_dir(environ: Mapping[str, str], session: str) -> Path:
    """``<sessions root>/_pip/<session>``: beside the engine sessions, under a name ``rby1-sim status`` skips."""
    return session_state_dir(environ, "_pip") / session


@dataclass(frozen=True)
class CoreImage:
    """A Core image (``rby1-sim:<version>-<model>``): its robot from the labels, ``app_main`` in its WorkingDir."""

    ref: str
    model: registry.ModelId
    install_dir: PurePosixPath
    core_version: str = ""

    @classmethod
    def from_inspect(cls, ref: str, document: Mapping[str, object]) -> CoreImage:
        """From ``docker image inspect`` of ``ref``; exit 4 for an image that is not a labelled Core image."""
        config = document.get("Config") or {}
        labels = config.get("Labels") or {}
        robot, version = labels.get(_ROBOT_LABEL), labels.get(_VERSION_LABEL)
        if not robot:
            raise MismatchError(f"{ref} has no {_ROBOT_LABEL} label: use a Core image built by Core's simulator "
                                "image recipe (rby1-sim:<version>-<model>)")
        try:
            model = registry.parse_model(f"{robot}_{version}" if version else robot)
        except registry.UnsupportedModelError as error:
            raise MismatchError(f"{ref}: {error}") from None
        working_dir = config.get("WorkingDir") or ""
        if not working_dir.startswith("/"):
            raise MismatchError(f"{ref} has no absolute WorkingDir: Core images run app_main from it")
        return cls(ref, model, PurePosixPath(working_dir), str(labels.get(_CORE_VERSION_LABEL) or ""))


@dataclass(frozen=True)
class PipSession:
    """One pip-path session ``name``: a Core container, its network and the host plant, on three host ports."""

    name: str
    image: CoreImage
    state_dir: Path
    sdk_port: int = DEFAULT_SDK_PORT
    state_port: int = DEFAULT_STATE_PORT
    cmd_port: int = DEFAULT_CMD_PORT
    headless: bool = True
    physics_thread: bool = False
    # Passed on to the plant after the session's own arguments (Kit arguments, --physics-device, ...).
    plant_extra_args: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if not _SESSION_NAME.fullmatch(self.name):
            raise UsageError(f"session name {self.name!r}: letters, digits, '_', '.' and '-', starting with a letter "
                             "or digit, at most 48 characters")
        ports = (self.sdk_port, self.state_port, self.cmd_port)
        if not all(1 <= port <= 65535 for port in ports):
            raise UsageError(f"ports {ports}: each must be from 1 to 65535")
        if self.state_port == self.cmd_port:
            raise UsageError(f"the state port and the command port are both {self.state_port}; they must differ")
        gripper_flags = [arg for arg in self.plant_extra_args if arg.partition("=")[0] in _GRIPPER_FLAGS]
        if gripper_flags:
            raise UsageError(f"plant argument {', '.join(gripper_flags)}: the pip path has no gripper bridge yet, and "
                             "a gripper on the host would use the shared gripper ports")

    # --- names and files -----------------------------------------------------------------------------------------

    @property
    def container(self) -> str:
        return container_name(self.name)

    @property
    def network(self) -> str:
        return self.container

    @property
    def files_container(self) -> str:
        """The created, never started, container that Core's install is copied out of."""
        return files_container_name(self.name)

    @property
    def core_dir(self) -> Path:
        """The host copy of Core's install the plant reads (``--core-dir``): the control JSON Core runs and its URDF."""
        return self.state_dir / "core"

    @property
    def run_dir(self) -> Path:
        """The plant's run files (``--run-dir``): reset marker, physics.json, pose layout."""
        return self.state_dir / "run"

    @property
    def physics_status(self) -> Path:
        """What the plant writes with ``--physics-thread``: the plant names the file, this side only finds it."""
        return self.run_dir / "physics.json"

    @property
    def probe_report(self) -> Path:
        """What ``link-check`` writes when it is done."""
        return self.run_dir / "link-probe.json"

    @property
    def profile_file(self) -> Path:
        return self.state_dir / "profile.toml"

    @property
    def core_log(self) -> Path:
        return self.state_dir / "core.log"

    @property
    def reset_marker(self) -> Path:
        return self.run_dir / "reset"

    @property
    def endpoint(self) -> str:
        return f"127.0.0.1:{self.sdk_port}"

    @property
    def bound_ports(self) -> tuple[host.Port, ...]:
        """The host ports something of the session binds: the published gRPC port and the plant's command port.
        The state port is bound by Core inside its container only."""
        return (host.Port(self.sdk_port, "tcp"), host.Port(self.cmd_port, "udp"))

    @property
    def locked_ports(self) -> tuple[host.Port, ...]:
        """The DEC-18 locks of the session: its whole row (gRPC, state, command), so that two pip sessions of one
        host never pick the same ports, even the one that is not bound on the host."""
        return (host.Port(self.sdk_port, "tcp"), host.Port(self.state_port, "udp"), host.Port(self.cmd_port, "udp"))

    def labels(self) -> list[str]:
        return ["--label", f"{PIP_SESSION_LABEL}={self.name}"]

    # --- docker command lines (arguments after ``docker``) ---------------------------------------------------------

    def network_create_args(self) -> list[str]:
        # A plain bridge, not --internal: an internal network has no published ports, and the SDK port is one.
        return ["network", "create", "--driver", "bridge", *self.labels(), self.network]

    def network_gateway_args(self) -> list[str]:
        return ["network", "inspect", "--format", "{{range .IPAM.Config}}{{.Gateway}} {{end}}", self.network]

    def container_address_args(self) -> list[str]:
        return ["container", "inspect", "--format",
                f'{{{{with index .NetworkSettings.Networks "{self.network}"}}}}{{{{.IPAddress}}}}{{{{end}}}}',
                self.container]

    def core_file_sources(self) -> tuple[tuple[PurePosixPath, Path], ...]:
        """(path in the image, host destination) of what the plant reads from Core's install: ``sim/`` (control JSON,
        schema, support matrix) and the URDF Core loads (the safety bound's velocity limits), without its meshes."""
        install, model = self.image.install_dir, self.image.model
        urdf = torque_plant.core_urdf_relative_path(model.robot, model.version)
        return ((install / "sim", self.core_dir / "sim"), (install / urdf, self.core_dir.joinpath(*urdf.parts)))

    def files_create_args(self) -> list[str]:
        return ["container", "create", "--name", self.files_container, "--network", "none", *self.labels(),
                self.image.ref]

    def core_run_args(self, gateway: str) -> list[str]:
        """``docker run`` of Core: detached, on the session network, only gRPC published, on 127.0.0.1.

        ``--plant-bind 0.0.0.0`` binds every address of the container's namespace (DEC-57 names container setups):
        the bridge, where the host plant's state arrives, and the loopback; no other host can reach either.
        """
        _require_ipv4(gateway, "the network gateway")
        return ["run", "--detach", "--name", self.container, "--network", self.network,
                "--publish", f"127.0.0.1:{self.sdk_port}:{CONTAINER_SDK_PORT}", *self.labels(),
                self.image.ref, *self.core_args(gateway)]

    def core_args(self, gateway: str) -> list[str]:
        return [str(self.image.install_dir / "app_main"), "isaac", "--headless",
                "--grpc-address", f"0.0.0.0:{CONTAINER_SDK_PORT}", "--plant-protocol", "torque",
                "--plant-host", gateway, "--plant-bind", "0.0.0.0",
                "--state-port", str(self.state_port), "--cmd-port", str(self.cmd_port)]

    # --- the host plant ------------------------------------------------------------------------------------------

    def plant_argv(self, python: str, core_address: str, gateway: str) -> list[str]:
        """The plant's command line: the session profile, Core at ``core_address``, commands bound to ``gateway``."""
        _require_ipv4(core_address, "Core's container address")
        _require_ipv4(gateway, "the network gateway")
        return self._plant_argv(python, core_address, gateway)

    def _plant_argv(self, python: str, core_address: str, gateway: str) -> list[str]:
        argv = [python, "-m", "rby1_sim.isaac", "--profile", str(self.profile_file), "--udp",
                "--state-ip", core_address, "--cmd-bind", gateway,
                "--core-dir", str(self.core_dir), "--run-dir", str(self.run_dir)]
        if self.physics_thread:
            # The pose stream has no reader on the host; its default target would be the shared 127.0.0.1:5010.
            argv += ["--physics-thread", "--pose-stream", "off"]
        return [*argv, *self.plant_extra_args]

    def profile_text(self) -> str:
        """The plant's profile (contract rby1.sim.profile 1.0): only keys the plant honours, every one explicit."""
        model = self.image.model
        return "\n".join([
            f"# rby1-sim pip session {self.name!r} (experimental, P5.07): written by python -m rby1_sim.isaac_pip.",
            f'schema_version = "{schema.SCHEMA_VERSION}"',
            "",
            "[robot]",
            f'model = "{model.robot}"',
            *([f'version = "{model.version}"'] if model.version else []),
            "",
            "[engine]",
            f"headless = {str(self.headless).lower()}",
            "",
            "[link]",
            f"state_port = {self.state_port}",
            f"cmd_port = {self.cmd_port}",
            'plant_protocol = "torque"',
            "",
            "[core]",
            f'grpc_address = "{self.endpoint}"',
            # Outside a container the plant cannot see whose Core listens on a loopback port (rby1_sim.core.ownership).
            # This one is the session's: its port is locked (DEC-18) and published by the session's container only.
            "allow_shared_host = true",
            "",
            # No gripper bridge in the pip path yet: its defaults are the host's shared ports 5007/5008.
            "[gripper]",
            "enabled = false",
            "bridge = false",
            "",
        ])

    def document(self, python: str, gateway: str | None = None, core_address: str | None = None) -> dict[str, object]:
        """The plan as JSON (``plan``). Docker assigns the gateway and Core's address at run time: before that they
        are null in the document and placeholders in the command lines."""
        shown_gateway, shown_core = gateway or "GATEWAY", core_address or "CORE_ADDRESS"
        return {
            "format": PLAN_FORMAT,
            "format_version": PLAN_FORMAT_VERSION,
            "experimental": True,
            "session": self.name,
            "state_dir": str(self.state_dir),
            "endpoint": self.endpoint,
            "robot": {"model": self.image.model.robot, "version": self.image.model.version},
            "core": {"image": self.image.ref, "container": self.container, "network": self.network,
                     "gateway": gateway, "address": core_address,
                     "published": [{"purpose": "sdk", "host": self.endpoint, "container": CONTAINER_SDK_PORT}],
                     "argv": self.core_args(shown_gateway)},
            "plant": {"argv": self._plant_argv(python, shown_core, shown_gateway),
                      "state_to": f"{shown_core}:{self.state_port}", "commands_on": f"{shown_gateway}:{self.cmd_port}",
                      "profile": str(self.profile_file), "core_dir": str(self.core_dir), "run_dir": str(self.run_dir)},
            "locked_ports": [str(port) for port in self.locked_ports],
        }


def _require_ipv4(text: str, what: str) -> None:
    try:
        ipaddress.IPv4Address(text)
    except ValueError:
        raise MismatchError(f"{what} {text!r} is not an IPv4 address: the pip path needs an IPv4 bridge "
                            "network") from None


def split_plant_args(argv: Sequence[str]) -> tuple[list[str], tuple[str, ...]]:
    """``[own args] -- [plant args]``: everything after the first ``--`` goes to the plant unchanged."""
    if "--" in argv:
        index = list(argv).index("--")
        return list(argv[:index]), tuple(argv[index + 1:])
    return list(argv), ()
