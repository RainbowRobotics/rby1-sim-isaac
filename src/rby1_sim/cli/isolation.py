# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""How one ``rby1-sim run`` session is isolated from the host and from other sessions (P3.09), as data.

A session is one container that holds Core and the plant (one network namespace, so Core's fixed gRPC 50051 and
UDP 5005/5006 never reach the host), on its own bridge network, with named volumes for the Isaac Sim caches, of
which the compile caches are shared by the sessions of a host (:data:`SHARED_CACHES`; a MuJoCo session needs no GPU,
no NVIDIA license and no caches, :data:`ENGINE_RUNTIMES`). Only the SDK endpoint, and the gripper command port when
the gripper bridge runs, are published, on 127.0.0.1; ``core.sdk_host`` moves the SDK endpoint alone to another
address of the host. Host ports follow the DEC-18 allocation, so two sessions never share one. A GUI session gets one
X11 cookie through a read-only mount instead of an open display.

With ``--split-renderer`` (P5.03) a second container draws the scene: it joins the session container's network
namespace (``--network container:<session container>``, no name of its own to configure), where the plant's
physics thread sends the pose stream, and shares the plant's run directory through a memory-backed volume, where
the layout file is. Then the window (or the off-screen renderer of a headless session) belongs to the renderer, the
plant runs headless, and closing the window ends only the renderer.

:func:`plan_launch` is pure apart from locating a user gripper folder: the dry run prints what it returns, and
:mod:`rby1_sim.cli.runner` executes it.
"""
from __future__ import annotations

import datetime
import json
import math
import os
import re
import stat
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

from rby1_sim.cli import host
from rby1_sim.cli.session import ISAAC_ENGINE, MUJOCO_ENGINE, SessionPlan
from rby1_sim.common.compile_wait import MAX_READY_WAIT_S
from rby1_sim.common.errors import ConfigError, MismatchError, UsageError
from rby1_sim.common.grpc_address import GrpcAddress
from rby1_sim.common.reset_marker import DEBUG_FAULT_MARKER
from rby1_sim.common.sdk_address import reaches_this_host_only
from rby1_sim.common.session_files import READY_FILE_NAME, READY_FORMAT, READY_FORMAT_VERSION
from rby1_sim.config import profile as run_profile
from rby1_sim.config import schema
from rby1_sim.config.profile import SourceKind
from rby1_sim.devices import gripper_catalog
from rby1_sim.models import control as control_json
from rby1_sim.models import registry

# Core's gRPC port inside the container (hard-coded in Core).
CONTAINER_SDK_PORT = 50051
# Core's UDP link ports inside the container: its defaults (kDefaultStatePort/kDefaultCmdPort in Core's
# app_options.h), which it keeps because the session starts it without --state-port/--cmd-port.
CONTAINER_STATE_PORT = 5005
CONTAINER_CMD_PORT = 5006
# The plant's gripper command socket inside the container; the session's host port maps onto it (as the release's
# device_publish_flags did), so the plant needs no per-session value.
CONTAINER_GRIPPER_CMD_PORT = 5007
# Settings of the plant that address Core or the plant itself inside the session's private network namespace. The
# container profile pins them to what Core uses there; a user's other value would point the plant past its Core.
PINNED_IN_CONTAINER: dict[str, object] = {
    "link.state_port": CONTAINER_STATE_PORT,
    "link.cmd_port": CONTAINER_CMD_PORT,
    "core.grpc_address": f"127.0.0.1:{CONTAINER_SDK_PORT}",
}

# Where a host port is published unless core.sdk_host says otherwise, which only the SDK port follows.
LOOPBACK_HOST = "127.0.0.1"
# DEC-18 port allocation (docs/decisions.md): SDK ports of P3/P5 sessions, and their gripper port pairs.
SESSION_SDK_PORTS = range(50681, 50691)
SESSION_GRIPPER_FIRST_PORT = 55007
SESSION_GRIPPER_STRIDE = 10
# The default session (SDK 50051) keeps the gripper ports of the default table row.
DEFAULT_SDK_PORT = 50051
DEFAULT_GRIPPER_PORTS = (5007, 5008)
SESSION_LABEL = "com.rainbow-robotics.rby1.session"
SDK_PORT_LABEL = f"{SESSION_LABEL}.sdk_port"
# The rby1-sim run that started the container (pid and process start token, as in runner.pid): status and stop find
# out from the container alone whether its run is gone, also when the session directory is not there.
LAUNCHER_PID_LABEL = f"{SESSION_LABEL}.launcher.pid"
LAUNCHER_STARTED_LABEL = f"{SESSION_LABEL}.launcher.started"
ROLE_LABEL = f"{SESSION_LABEL}.role"
RENDERER_SUFFIX = "-renderer"
# Docker's name for the host as seen from a container (--add-host ...:host-gateway): where gripper state goes.
HOST_GATEWAY = "host.docker.internal"

CONTAINER_RUN_DIR = "/run/rby1-sim"
CONTAINER_PROFILE = f"{CONTAINER_RUN_DIR}/profile.toml"
# A user gripper folder found on the host is mounted here as <name>/, and the plant gets it as its --gripper-dir.
CONTAINER_GRIPPER_DIR = f"{CONTAINER_RUN_DIR}/grippers"
CONTAINER_XAUTHORITY = f"{CONTAINER_RUN_DIR}/display.xauth"
X11_SOCKET_DIR = "/tmp/.X11-unix"
# Room for Isaac Sim's shared memory without the host IPC namespace (Docker's default is 64 MB).
SHM_SIZE = "2g"
# docker stop's grace period: the plant shuts Isaac Sim down on TERM, which takes a few seconds.
STOP_TIMEOUT_S = 30
# The plant's run directory (layout file, status files, reset marker: rby1_sim.isaac.physics_process). A renderer
# session mounts one memory-backed volume there in both containers; uid 1234 is the image's user.
CONTAINER_RUN_STATE_DIR = "/tmp/rby1-sim"
RUN_VOLUME_SUFFIX = "-run"
RUN_VOLUME_OPTIONS = ("type=tmpfs", "device=tmpfs", "o=size=64m,uid=1234,gid=1234,mode=0755")
# Names a renderer session derives from the session container's name. A session named with one of these suffixes
# would take another session's renderer container and cache volumes, so `run` and `doctor` refuse such names.
RESERVED_SESSION_SUFFIXES = (RENDERER_SUFFIX, RUN_VOLUME_SUFFIX)
# How long the session may take to get ready (rby1-sim run --ready-timeout): a first start fills the Isaac Sim caches.
# While the plant reports that this compile progresses, the run waits longer (rby1_sim.common.compile_wait).
DEFAULT_READY_TIMEOUT_S = 900.0
# How long the renderer waits on a pose stream that stopped before it takes the physics process for gone. A reset
# stops the stream for the Core settle (core.reset_settle_s, up to 60 s) and the world reset, so the session adds
# its settle on top of this allowance, which covers the world reset on a loaded host.
RENDERER_STALL_ALLOWANCE_S = 10.0
# Core's T_PLANT_LOST in isaac torque mode (app_main isaac --lockstep-timeout-ms, default 10000). At the default
# core.reset_settle_s it leaves the rest of it to the world reset; a longer settle raises it by as much, so the world
# reset keeps that allowance. The plant keeps Core's link paused through the settle (CoreLink.wait_paused), which
# Core honours however long; the raised limit is the fallback Core documents for a PAUSE that never arrives.
CORE_PLANT_LOST_DEFAULT_MS = 10_000

# The Isaac Sim cache and log directories the engine image creates for uid 1234 (docs/image.md): a new named
# volume takes that owner, so no sudo, chown or ACL is needed (the earlier docker/run.sh used host directories and all three).
# Each is a volume of the session (rby1-sim-NAME-<part>), except the shared ones below.
CACHE_VOLUMES: tuple[tuple[str, str], ...] = (
    ("cache", "/isaac-sim/.cache"),
    ("compute-cache", "/isaac-sim/.nv/ComputeCache"),
    ("kit-cache", "/isaac-sim/kit/cache"),
    ("ov-data", "/isaac-sim/.local/share/ov/data"),
    ("ov-pkg", "/isaac-sim/.local/share/ov/pkg"),
    ("logs", "/isaac-sim/.nvidia-omniverse/logs"),
    ("config", "/isaac-sim/.nvidia-omniverse/config"),
)
# What a first start compiles (minutes, over 1 GB), shared by the sessions of this host: their writers take file
# locks that hold between containers of one host (measured with two and three Kit processes, docs/cli.md "Shared
# compile caches"). The CUDA driver locks the index of its cache; the GPU driver keeps one locked shader file per
# concurrent process; Kit's derived data cache gives a second process a layer of its own and merges it later.
# The others stay per session: ov-data and config are settings that the last writer would win, logs belong to one
# run, ov-pkg takes downloaded extensions, and `cache` holds Warp's kernel cache, whose build directories are told
# apart by PID, which two containers have in common.
SHARED_CACHES = frozenset({"compute-cache", "kit-cache"})
# Not SESSION_PREFIX, so that no session name can produce the name of a shared volume.
SHARED_CACHE_PREFIX = "rby1-isaac-cache-"
SHARED_CACHE_LABEL = "com.rainbow-robotics.rby1.shared_cache"
_ISAAC_VERSION = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,31}")
_CPUSET = re.compile(r"\d+(-\d+)?(,\d+(-\d+)?)*")


def cpuset(text: str) -> str:
    """The CPUs of ``docker run --cpuset-cpus``; ValueError for another form (Docker checks that they exist)."""
    if _CPUSET.fullmatch(text) is None:
        raise ValueError(f"{text!r} is not a list of CPUs such as 0-15 or 0,2,4")
    return text


@dataclass(frozen=True)
class EngineRuntime:
    """What the session container of one engine asks of Docker and of Core (Strategy pattern: the session code is
    one, and each engine states its differences here instead of in branches through every command line)."""

    engine: str
    gpus: bool
    shm_size: str | None
    # DEC-45: the Isaac Sim base reads ACCEPT_EULA, and Kit sends usage data unless told not to
    # (host.usage_data_environment); other engines have neither.
    nvidia_license_env: bool
    cache_volumes: tuple[tuple[str, str], ...]
    # Core's --plant-protocol, None for its default (auto). The MuJoCo plant speaks the torque protocol only.
    core_plant_protocol: str | None
    # The Isaac plant reads the session's profile; the MuJoCo plant takes flags.
    reads_profile: bool
    # The image's Python, with the image's rby1_sim and rby1_sdk: reset and core restart run their helpers with it
    # (rby1_sim.isaac.session_power, rby1_sim.isaac.core_control, sent as source).
    image_python: str
    # The plant waits core.reset_settle_s after a Core reset, with no state to Core: Core's plant-lost limit must
    # outlast it (core_plant_lost_timeout_ms). Both plants settle (the MuJoCo one through --core-reset-settle-s).
    settles_core_resets: bool
    # Environment of Core's process only (`docker exec --env`). The MuJoCo image sets no LD_LIBRARY_PATH, so the
    # plant's Python loads its wheel's libmujoco and Core its own (docker/mujoco.Dockerfile); the Isaac image sets
    # it for the whole image already.
    core_env: tuple[tuple[str, str], ...] = ()


ENGINE_RUNTIMES: Mapping[str, EngineRuntime] = {
    ISAAC_ENGINE: EngineRuntime(ISAAC_ENGINE, gpus=True, shm_size=SHM_SIZE, nvidia_license_env=True,
                                cache_volumes=CACHE_VOLUMES, core_plant_protocol=None, reads_profile=True,
                                image_python="/isaac-sim/python.sh", settles_core_resets=True),
    MUJOCO_ENGINE: EngineRuntime(MUJOCO_ENGINE, gpus=False, shm_size=None, nvidia_license_env=False,
                                 cache_volumes=(), core_plant_protocol="torque", reads_profile=False,
                                 image_python="/opt/rby1/sim/venv/bin/python", settles_core_resets=True,
                                 core_env=(("LD_LIBRARY_PATH", control_json.IMAGE_EXE_DIR.as_posix()),)),
}
# The only gripper the MuJoCo plant drives (rby1_sim.mujoco.gripper), modular or built into the robot.
MUJOCO_GRIPPER = "rb_gripper"
# Settings only the Isaac plant has: a MuJoCo session says once that they do nothing.
_ISAAC_PLANT_SETTINGS = ("engine.physics_device", "engine.kit_args", "link.inline_recv", "debug.timing_log")

RUNNER_FILE = "runner.pid"
# rby1-sim stop writes it; the owning run polls for it and ends as on TERM. A file and not a signal: on Windows a
# signal to another process terminates it without its cleanup.
STOP_FILE = "stop.request"
# rby1-sim core restart writes the request, the owning run (which owns Core's process) answers in the state file.
CORE_RESTART_REQUEST_FILE = "core-restart.request"
CORE_RESTART_STATE_FILE = "core-restart.state"
# Where rby1-sim core restart writes the effective control JSON of a restart in the session container, one file
# per restart: a restart that fails leaves the file of the running Core untouched.
CONTAINER_CORE_RESTART_DIR = f"{control_json.IMAGE_CONTROL_WORK_DIR.as_posix()}/core-restart"

# The session watchdog (docker exec -i, run by rby1-sim run with a stdin only it holds): end-of-file on stdin means
# the run is gone, also after a SIGKILL, so it stops the session's entry point (PID 1 forwards TERM to the plant;
# Core and the watchdog end with the container). The line goes to PID 1's output, which docker logs keeps.
WATCHDOG_SCRIPT = ("cat >/dev/null; "
                   "echo '[rby1-sim] watchdog: rby1-sim run is gone; stopping the session' >/proc/1/fd/1; "
                   "kill -TERM 1")
# Signals Core (app_main, the only one in the session container) and prints how many processes it signalled.
CORE_SIGNAL_SCRIPT = ('pids=(); for d in /proc/[0-9]*; do [[ "$(cat "$d/comm" 2>/dev/null)" == app_main ]] && '
                      'pids+=("${d#/proc/}"); done; '
                      '(( ${#pids[@]} )) && kill -s "$1" "${pids[@]}" 2>/dev/null; echo "${#pids[@]}"')


def _watchdog_exec(container: str) -> list[str]:
    return ["exec", "--interactive", container, "bash", "-c", WATCHDOG_SCRIPT]


def _launcher_labels(launcher: host.RunnerRecord | None) -> list[str]:
    if launcher is None:
        return []
    return ["--label", f"{LAUNCHER_PID_LABEL}={launcher.pid}", "--label", f"{LAUNCHER_STARTED_LABEL}={launcher.started}"]


@dataclass(frozen=True)
class PublishedPort:
    purpose: str
    host_port: int
    container_port: int
    protocol: str
    address: str = LOOPBACK_HOST

    @property
    def host_address(self) -> str:
        """``ADDRESS:PORT``, an IPv6 address in brackets, as Docker and gRPC write it."""
        return str(GrpcAddress(self.address, self.host_port))

    @property
    def publish_flag(self) -> str:
        return f"{self.host_address}:{self.container_port}/{self.protocol}"

    @property
    def host_port_ref(self) -> host.Port:
        return host.Port(self.host_port, self.protocol)

    def document(self) -> dict[str, object]:
        return {"purpose": self.purpose, "host": self.host_address,
                "container": f"{self.container_port}/{self.protocol}"}


@dataclass(frozen=True)
class GripperPorts:
    """The host ports of a session's gripper bridge: commands in (published), state out (sent to the host)."""

    cmd: int
    state: int
    source: str

    def document(self) -> dict[str, object]:
        return {"cmd_port": self.cmd, "state_port": self.state, "source": self.source}


@dataclass(frozen=True)
class GripperAssetMount:
    """A user gripper folder of the host (P3.12b) that the session mounts read-only for the plant."""

    name: str
    host_dir: Path
    origin: str

    @property
    def container_dir(self) -> str:
        return f"{CONTAINER_GRIPPER_DIR}/{self.name}"

    def document(self) -> dict[str, object]:
        return {"name": self.name, "origin": self.origin, "host_dir": str(self.host_dir),
                "container_dir": self.container_dir}


@dataclass(frozen=True)
class Volume:
    name: str
    target: str
    # Used by every session of this host; no session owns or removes it.
    shared: bool = False

    def document(self) -> dict[str, object]:
        return {"name": self.name, "target": self.target, "shared": self.shared}


@dataclass(frozen=True)
class RendererLaunch:
    """The renderer container of a ``--split-renderer`` session (P5.03)."""

    container: str
    session_container: str
    # Off screen (a headless session) or a window on the host's X server.
    offscreen: bool
    render_hz: float
    keep_running: bool
    volumes: tuple[Volume, ...]
    # Silence of a pose stream that flowed, and the startup wait for the first pose, before the renderer exits 5.
    watchdog_s: float = RENDERER_STALL_ALLOWANCE_S
    wait_s: float = MAX_READY_WAIT_S

    @property
    def mode(self) -> str:
        return "offscreen" if self.offscreen else "window"

    @property
    def network(self) -> str:
        # The session container's namespace: the pose stream and Core stay on its loopback, nothing is published.
        return f"container:{self.session_container}"

    def entry_args(self) -> list[str]:
        """Arguments of the image's entry point that start the renderer instead of the plant."""
        return ["renderer", "--run-dir", CONTAINER_RUN_STATE_DIR, "--render-hz", f"{self.render_hz:g}",
                "--watchdog-s", f"{self.watchdog_s:g}", "--wait-s", f"{self.wait_s:g}",
                *(["--headless"] if self.offscreen else [])]

    def document(self) -> dict[str, object]:
        return {"container": self.container, "network": self.network, "mode": self.mode,
                "render_hz": self.render_hz, "keep_running_without_viewer": self.keep_running}


@dataclass(frozen=True)
class SessionLaunch:
    """Everything ``run`` creates on the host for one session, derived from the resolved :class:`SessionPlan`."""

    plan: SessionPlan
    image_ref: str
    state_dir: Path
    published: tuple[PublishedPort, ...]
    volumes: tuple[Volume, ...]
    # The host's DISPLAY for a GUI session (None when unset); headless sessions get no X11 at all.
    display: str | None
    privacy_consent: bool
    gripper: GripperPorts | None = None
    # Settings the session cannot apply as given, said once on stderr and in the dry run.
    notices: tuple[str, ...] = ()
    gripper_asset: GripperAssetMount | None = None
    # The MuJoCo plant's --fault-hold-s (None: its default); the Isaac plant has no such option.
    fault_hold_s: float | None = None
    renderer: RendererLaunch | None = None
    # TEST ONLY: the MuJoCo plant's FAULT trigger (rby1-sim run --debug-fault-trigger, hidden).
    debug_fault_trigger: bool = False
    # The CPUs of the session's containers (docker run --cpuset-cpus); None: every CPU.
    cpuset_cpus: str | None = None

    @property
    def runtime(self) -> EngineRuntime:
        return ENGINE_RUNTIMES[self.plan.engine]

    @property
    def session(self) -> str:
        return self.plan.session

    @property
    def container(self) -> str:
        return self.plan.container_name

    @property
    def network(self) -> str:
        # One bridge per session: sessions reach neither each other nor the containers of the default bridge.
        return self.plan.container_name

    @property
    def gui(self) -> bool:
        return not self.plan.config.profile.engine.headless

    @property
    def plant_gui(self) -> bool:
        """Whether the plant opens the window: not when a renderer container draws instead."""
        return self.gui and self.renderer is None

    @property
    def run_volume(self) -> Volume | None:
        """The run directory both containers of a renderer session share; None without a renderer."""
        if self.renderer is None:
            return None
        return Volume(f"{self.container}{RUN_VOLUME_SUFFIX}", CONTAINER_RUN_STATE_DIR)

    @property
    def gripper_bridge(self) -> bool:
        return self.plan.config.sim_gripper_enabled

    @property
    def sdk_port(self) -> PublishedPort:
        return next(port for port in self.published if port.purpose == "sdk")

    @property
    def exposure_warning(self) -> str | None:
        """See :func:`sdk_exposure_warning`."""
        return sdk_exposure_warning(self.plan)

    @property
    def locked_ports(self) -> tuple[host.Port, ...]:
        """The host ports the session reserves (DEC-18 locks): what it publishes, and the port its gripper state
        goes to, which a host client binds and no other session may send to."""
        ports = [port.host_port_ref for port in self.published]
        if self.gripper is not None:
            ports.append(host.Port(self.gripper.state, "udp"))
        return tuple(ports)

    @property
    def profile_file(self) -> Path:
        return self.state_dir / "profile.toml"

    @property
    def cookie_file(self) -> Path:
        return self.state_dir / "display.xauth"

    @property
    def ready_file(self) -> Path:
        return self.state_dir / READY_FILE_NAME

    @property
    def runner_file(self) -> Path:
        """The ``rby1-sim run`` process that owns the session, while it runs (stop, status, reset)."""
        return self.state_dir / RUNNER_FILE

    @property
    def stop_file(self) -> Path:
        """Where ``rby1-sim stop`` asks the owning run to end the session."""
        return self.state_dir / STOP_FILE

    @property
    def core_restart_request_file(self) -> Path:
        """Where ``rby1-sim core restart`` asks the owning run to restart Core."""
        return self.state_dir / CORE_RESTART_REQUEST_FILE

    @property
    def core_restart_state_file(self) -> Path:
        """Where the owning run says how far a Core restart got."""
        return self.state_dir / CORE_RESTART_STATE_FILE

    @property
    def plant_log(self) -> Path:
        return self.state_dir / "plant.log"

    @property
    def core_log(self) -> Path:
        return self.state_dir / "core.log"

    @property
    def renderer_log(self) -> Path:
        return self.state_dir / "renderer.log"

    def labels(self) -> list[str]:
        return ["--label", f"{SESSION_LABEL}={self.session}"]

    # --- docker command lines (without the executable) -----------------------------------------------------------

    def network_create_args(self) -> list[str]:
        return ["network", "create", "--driver", "bridge", *self.labels(), self.network]

    def volume_create_args(self, volume: Volume) -> list[str]:
        labels = ["--label", f"{SHARED_CACHE_LABEL}=isaac"] if volume.shared else self.labels()
        return ["volume", "create", *labels, volume.name]

    def run_volume_create_args(self) -> list[str]:
        """The shared run directory: tmpfs (a status file rewritten every second never reaches a disk), owned by the
        image's user so both containers may write it, and gone with the volume at the end of the session."""
        assert self.run_volume is not None
        options = [arg for option in RUN_VOLUME_OPTIONS for arg in ("--opt", option)]
        return ["volume", "create", "--driver", "local", *options, *self.labels(), self.run_volume.name]

    def run_args(self, launcher: host.RunnerRecord | None = None) -> list[str]:
        """``docker run`` of the session; ``launcher`` (the run that starts it) is labelled on the container.

        The dry run passes none: the run that would start the session does not exist yet.
        """
        runtime = self.runtime
        args = ["run", "--detach", "--pull", "never", "--name", self.container, "--network", self.network,
                *self.labels(), "--label", f"{SDK_PORT_LABEL}={self.sdk_port.host_port}"]
        args += _launcher_labels(launcher)
        if runtime.gpus:
            args += ["--gpus", "all"]
        if runtime.shm_size is not None:
            args += ["--shm-size", runtime.shm_size]
        args += self._cpuset_args()
        args += ["--stop-timeout", str(STOP_TIMEOUT_S)]
        for port in self.published:
            args += ["--publish", port.publish_flag]
        if self.gripper_bridge:
            args += ["--add-host", f"{HOST_GATEWAY}:host-gateway"]
        if runtime.nvidia_license_env:
            # DEC-45: ACCEPT_EULA only after the stored consent (checked before this runs).
            args += ["--env", "ACCEPT_EULA=Y", *self._usage_data_args()]
        args += ["--env", "PYTHONUNBUFFERED=1"]
        for volume in self.volumes:
            args += ["--mount", _mount("volume", volume.name, volume.target)]
        if runtime.reads_profile:
            args += ["--mount", _mount("bind", str(self.profile_file), CONTAINER_PROFILE, readonly=True)]
        args += self._shared_mounts()
        if self.plant_gui:
            args += self._x11_args()
        fifo_priority = self.plan.config.run.fifo_priority
        if fifo_priority:
            # The opt-in of --fifo-priority (P5.01): the rtprio limit alone lets the plant's user (uid 1234, no
            # capabilities) choose SCHED_FIFO up to it, for this container only; no capability is added. Where the
            # host refuses it anyway (rootless Docker), the plant warns and runs without.
            args += ["--ulimit", f"rtprio={fifo_priority}"]
        return [*args, self.image_ref, *self.plant_args()]

    def _usage_data_args(self) -> list[str]:
        environment = host.usage_data_environment(self.privacy_consent)
        return [arg for name, value in environment.items() for arg in ("--env", f"{name}={value}")]

    def _cpuset_args(self) -> list[str]:
        return [] if self.cpuset_cpus is None else ["--cpuset-cpus", self.cpuset_cpus]

    def _shared_mounts(self) -> list[str]:
        """Mounts the plant and the renderer both need: the user gripper's assets, the shared run directory."""
        args = []
        if self.gripper_asset is not None:
            args += ["--mount", _mount("bind", str(self.gripper_asset.host_dir), self.gripper_asset.container_dir,
                                       readonly=True)]
        if self.run_volume is not None:
            args += ["--mount", _mount("volume", self.run_volume.name, self.run_volume.target)]
        return args

    def renderer_run_args(self, launcher: host.RunnerRecord | None = None) -> list[str]:
        """``docker run`` of the renderer container: the session image, the session container's network.

        ``launcher`` is labelled as on the session container, so status names the run of a renderer left alone.
        """
        renderer = self.renderer
        assert renderer is not None
        args = ["run", "--detach", "--pull", "never", "--name", renderer.container, "--network", renderer.network,
                *self.labels(), "--label", f"{ROLE_LABEL}=renderer", *_launcher_labels(launcher),
                "--gpus", "all", "--shm-size", SHM_SIZE, *self._cpuset_args(), "--stop-timeout", str(STOP_TIMEOUT_S),
                "--env", "ACCEPT_EULA=Y", *self._usage_data_args(), "--env", "PYTHONUNBUFFERED=1"]
        for volume in renderer.volumes:
            args += ["--mount", _mount("volume", volume.name, volume.target)]
        args += self._shared_mounts()
        if not renderer.offscreen:
            args += self._x11_args()
        return [*args, self.image_ref, *renderer.entry_args()]

    def _x11_args(self) -> list[str]:
        number = host.local_display_number(self.display or "")
        container_display = f":{number}" if number is not None else (self.display or "")
        # The host IPC namespace only for the window: X11 clients share memory with the X server (MIT-SHM), as the
        # earlier docker/run.sh and the reference release did. Headless sessions keep a private IPC namespace.
        return ["--ipc", "host", "--env", f"DISPLAY={container_display}", "--env", f"XAUTHORITY={CONTAINER_XAUTHORITY}",
                "--mount", _mount("bind", str(self.cookie_file), CONTAINER_XAUTHORITY, readonly=True),
                "--mount", _mount("bind", X11_SOCKET_DIR, X11_SOCKET_DIR, readonly=True)]

    def plant_args(self) -> list[str]:
        """Arguments of the image entry point (the plant): the session's profile, Core in the same namespace."""
        if self.plan.engine == MUJOCO_ENGINE:
            return self._mujoco_plant_args()
        args = ["--profile", CONTAINER_PROFILE, "--udp"]
        if self.gripper_bridge:
            args += ["--gripper-state-ip", HOST_GATEWAY]
        if self.gripper_asset is not None:
            args += ["--gripper-dir", CONTAINER_GRIPPER_DIR]
        for layer in self.plan.config.control_overrides:
            args += ["--control-override", json.dumps(layer.patch, sort_keys=True, separators=(",", ":"))]
        run = self.plan.config.run
        if run.physics_thread:
            # The pose stream keeps its default, the loopback of this container, where the renderer will join (P5.03).
            args += ["--physics-thread", *(["--fifo-priority", str(run.fifo_priority)] if run.fifo_priority else [])]
        return args

    def _mujoco_plant_args(self) -> list[str]:
        """``python -m rby1_sim.mujoco`` (docs/mujoco.md) with the resolved settings as its flags: it reads no
        profile. Core is in the same namespace on its default ports, and the robot is the image's."""
        profile = self.plan.config.profile
        model = profile.robot.model
        args = ["--model", f"{model.robot}_{model.version}", "--state-host", "127.0.0.1",
                "--state-port", str(CONTAINER_STATE_PORT), "--cmd-port", str(CONTAINER_CMD_PORT),
                "--realtime" if profile.engine.realtime else "--no-realtime",
                "--core-restart-ok" if profile.link.core_restart_ok else "--no-core-restart-ok"]
        if self.fault_hold_s is not None:
            args += ["--fault-hold-s", f"{self.fault_hold_s:g}"]
        if self.debug_fault_trigger:
            args += ["--debug-fault-marker", str(DEBUG_FAULT_MARKER)]
        # The reset's Core settings, only when set: a default run keeps the plant's own defaults, which are the
        # profile's. core.grpc_address is pinned (PINNED_IN_CONTAINER) to the plant's default already.
        if self.plan.config.sources["core.reset_settle_s"].kind is not SourceKind.DEFAULT:
            args += ["--core-reset-settle-s", repr(float(profile.core.reset_settle_s))]
        if profile.core.allow_shared_host:
            args += ["--core-allow-shared-host"]
        for layer in self.plan.config.control_overrides:
            args += ["--control-override", json.dumps(layer.patch, sort_keys=True, separators=(",", ":"))]
        if self.gui:
            args += ["--viewer"]
            if profile.engine.render_hz > 0:
                args += ["--render-hz", f"{profile.engine.render_hz:g}"]
        if profile.gripper.enabled:
            args += ["--gripper"]
            if self.gripper is not None:
                args += ["--gripper-cmd-port", str(CONTAINER_GRIPPER_CMD_PORT), "--gripper-state-ip", HOST_GATEWAY,
                         "--gripper-state-port", str(self.gripper.state)]
            else:
                args += ["--no-gripper-bridge"]
        return args

    def core_exec_args(self, control_json_path: str | None = None) -> list[str]:
        """``docker exec`` of Core in the session container, once the plant waits for it.

        ``control_json_path`` (a file in the container) replaces the control JSON the session started with: the
        effective document ``rby1-sim core restart --control-override`` wrote.
        """
        # as_posix(): paths of the container, also when the host is Windows
        args = ["exec", "--workdir", control_json.IMAGE_EXE_DIR.as_posix()]
        for name, value in self.runtime.core_env:
            args += ["--env", f"{name}={value}"]
        args += [self.container, "./app_main", "isaac", "--headless"]
        if self.runtime.core_plant_protocol is not None:
            args += ["--plant-protocol", self.runtime.core_plant_protocol]
        if self.runtime.settles_core_resets:
            timeout_ms = core_plant_lost_timeout_ms(self.plan.config.profile.core.reset_settle_s)
            if timeout_ms is not None:
                args += ["--lockstep-timeout-ms", str(timeout_ms)]
        if control_json_path is not None:
            args += ["--control-json", control_json_path]
        elif self.plan.config.control_overrides:
            # The plant writes the merged document there (EffectiveControl.core_arguments); Core takes one file.
            model = control_json.ControlModel.of(self.plan.config.profile.robot.model)
            effective = control_json.IMAGE_CONTROL_WORK_DIR / control_json.effective_file_name(model)
            args += ["--control-json", effective.as_posix()]
        return args

    def grpc_probe_args(self) -> list[str]:
        """Whether Core's gRPC port accepts connections, asked inside the container (the host needs no gRPC)."""
        return grpc_probe_args(self.container)

    def watchdog_args(self) -> list[str]:
        """``docker exec -i`` of the watchdog that stops the session once this run is gone (WATCHDOG_SCRIPT)."""
        return _watchdog_exec(self.container)

    def renderer_watchdog_args(self) -> list[str]:
        """The same watchdog in the renderer container: it outlives the session container it shares a network
        namespace with, so it needs its own to leave the GPU once the run is gone."""
        assert self.renderer is not None
        return _watchdog_exec(self.renderer.container)

    def core_signal_args(self, signal_name: str) -> list[str]:
        """``docker exec`` that sends ``signal_name`` (INT, KILL) to Core; prints how many it signalled."""
        return ["exec", self.container, "bash", "-c", CORE_SIGNAL_SCRIPT, "core-signal", signal_name]

    def container_profile(self) -> str:
        """The profile the plant reads: the settings resolved on the host, every one explicit."""
        keys = [spec.key for spec in schema.KEYS if spec.needs is schema.Needs.P1]
        replace = dict(PINNED_IN_CONTAINER)
        if self.renderer is not None:
            # The renderer container draws; a plant that rendered too would compete with it for the GPU.
            replace |= {"engine.headless": True, "engine.render_hz": 0.0}
        if self.gripper is not None:
            replace |= {"gripper.cmd_port": CONTAINER_GRIPPER_CMD_PORT, "gripper.state_port": self.gripper.state}
        return run_profile.render_profile_values(self.plan.config, keys, replace=replace, header=(
            f"rby1-sim session {self.session!r}: the settings rby1-sim run resolved on the host.",
            "The plant in the session container reads them as its profile; edit the profile you ran with instead.",
        ))

    # --- documents ---------------------------------------------------------------------------------------------------

    def plan_fields(self) -> dict[str, object]:
        """The session part of the dry-run document (rby1.sim.session-plan 1.4)."""
        return {
            "network": self.network,
            "image_ref": self.image_ref,
            "state_dir": str(self.state_dir),
            "ready_file": str(self.ready_file),
            "published": [port.document() for port in self.published],
            "gripper": None if self.gripper is None else self.gripper.document(),
            "gripper_asset": None if self.gripper_asset is None else self.gripper_asset.document(),
            "volumes": [volume.document() for volume in self.volumes],
            "x11": ({"display": self.display, "cookie": str(self.cookie_file), "socket_dir": X11_SOCKET_DIR}
                    if self.gui else None),
            "privacy_consent": self.privacy_consent,
            "renderer": None if self.renderer is None else {
                **self.renderer.document(),
                "volumes": [volume.document() for volume in self.renderer.volumes],
                "run_volume": {"name": self.run_volume.name, "target": self.run_volume.target},
            },
            "docker": {
                "network": self.network_create_args(),
                "run": self.run_args(),
                "core": self.core_exec_args(),
                "renderer": None if self.renderer is None else self.renderer_run_args(),
            },
        }

    def ready_document(self, *, pid: int, image: Mapping[str, object], epoch: int | None, core_version: str | None,
                       started_at: datetime.datetime, physics_dynamics: str | None = None) -> dict[str, object]:
        """``ready.json`` (rby1.sim.ready 1.3): what a client or ``rby1-sim status`` needs to use the session."""
        return {
            "format": READY_FORMAT,
            "format_version": READY_FORMAT_VERSION,
            "session": self.session,
            "container": self.container,
            "network": self.network,
            "endpoint": self.plan.sdk_endpoint,
            "published": [port.document() for port in self.published],
            "gripper": (None if self.gripper is None else
                        {"cmd": f"{LOOPBACK_HOST}:{self.gripper.cmd}", "state_port": self.gripper.state,
                         "state_host": HOST_GATEWAY}),
            "robot": {"model": self.plan.config.profile.robot.model.robot,
                      "version": self.plan.config.profile.robot.model.version},
            "image": dict(image),
            "physics_dynamics": physics_dynamics,
            "headless": not self.gui,
            "renderer": None if self.renderer is None else self.renderer.document(),
            "pid": pid,
            "epoch": epoch,
            "core_version": core_version,
            "started_at": started_at.strftime("%Y-%m-%dT%H:%M:%SZ"),
            "logs": {"plant": str(self.plant_log), "core": str(self.core_log)},
        }


def core_plant_lost_timeout_ms(reset_settle_s: float) -> int | None:
    """Core's ``--lockstep-timeout-ms`` for a session that settles ``reset_settle_s`` after a Core reset, None to keep
    Core's default (no longer settle than the default): see CORE_PLANT_LOST_DEFAULT_MS."""
    longer_settle_s = reset_settle_s - schema.KEY_BY_NAME["core.reset_settle_s"].default
    if longer_settle_s <= 0.0:
        return None
    return CORE_PLANT_LOST_DEFAULT_MS + math.ceil(round(longer_settle_s * 1000.0, 3))  # no 1 ms from float error


def grpc_probe_args(container: str) -> list[str]:
    """``docker exec`` that succeeds when Core's gRPC port in ``container`` accepts a connection."""
    return ["exec", container, "bash", "-c", f"exec 3<>/dev/tcp/127.0.0.1/{CONTAINER_SDK_PORT}"]


GripperLocator = Callable[..., gripper_catalog.GripperAsset]


def plan_launch(plan: SessionPlan, environ: Mapping[str, str], image_ref: str, *,
                privacy_consent: bool = False, fault_hold_s: float | None = None,
                ready_timeout: float = DEFAULT_READY_TIMEOUT_S,
                locate_gripper: GripperLocator = gripper_catalog.locate_gripper,
                debug_fault_trigger: bool = False, isaac_version: str | None = None,
                session_caches: bool = False, cpuset_cpus: str | None = None) -> SessionLaunch:
    """The isolated session for ``plan`` on this host. Reads ``environ`` (HOME, XDG dirs, DISPLAY) and, for a
    modular gripper, the gripper folders through ``locate_gripper`` (tests pass their own).

    ``fault_hold_s`` and ``debug_fault_trigger`` (test only) are the MuJoCo plant's; a MuJoCo session refuses
    (exit 4) what its plant cannot do.
    ``ready_timeout`` is the run's ``--ready-timeout``, which also bounds the renderer's wait for the first pose.
    ``isaac_version`` is the started image's Isaac Sim (its label), None for release.toml's; sessions share the
    compile caches of one version, unless ``session_caches`` keeps all of them in the session's own volumes.
    """
    config = plan.config.profile
    runtime = ENGINE_RUNTIMES[plan.engine]
    engine_notices = check_engine_settings(plan, fault_hold_s, debug_fault_trigger)
    published = [PublishedPort("sdk", config.core.sdk_port, CONTAINER_SDK_PORT, "tcp", config.core.sdk_host)]
    gripper = session_gripper_ports(plan) if plan.config.sim_gripper_enabled else None
    if gripper is not None:
        published.append(PublishedPort("gripper_cmd", gripper.cmd, CONTAINER_GRIPPER_CMD_PORT, "udp"))
    shared_prefix = None if session_caches else shared_cache_prefix(isaac_version or plan.release.isaac.version)
    volumes = _cache_volumes(plan.container_name, runtime.cache_volumes, shared_prefix)
    display = None if config.engine.headless else (environ.get("DISPLAY") or None)
    gripper_asset, gripper_notices = ((None, ()) if plan.engine == MUJOCO_ENGINE
                                      else session_gripper_asset(plan, locate_gripper))
    usage_data_notices = ()
    if runtime.nvidia_license_env:
        usage_data_notices = host.usage_data_notices(environ, privacy_consent)
    return SessionLaunch(plan=plan, image_ref=image_ref, state_dir=host.state_dir(environ, plan.session),
                         published=tuple(published), volumes=volumes, display=display,
                         privacy_consent=privacy_consent, gripper=gripper,
                         notices=(*_pinned_notices(plan), *engine_notices, *gripper_notices, *usage_data_notices),
                         gripper_asset=gripper_asset, fault_hold_s=fault_hold_s,
                         renderer=session_renderer(plan, ready_timeout, shared_prefix),
                         debug_fault_trigger=debug_fault_trigger, cpuset_cpus=cpuset_cpus)


def shared_cache_prefix(isaac_version: str) -> str:
    """Name prefix of the compile caches the sessions of one Isaac Sim version share.

    One set per version: Kit's cache formats belong to its version, and an upgrade then leaves a cache that the
    user can remove as a whole.
    """
    if not _ISAAC_VERSION.fullmatch(isaac_version):
        raise ConfigError(f"Isaac Sim version {isaac_version!r} (image label or release.toml) cannot be part of a "
                          "docker volume name; pass --session-caches")
    return f"{SHARED_CACHE_PREFIX}{isaac_version}-"


def _cache_volumes(owner: str, parts: Sequence[tuple[str, str]], shared_prefix: str | None) -> tuple[Volume, ...]:
    """The cache volumes of the container ``owner``: the shared ones by ``shared_prefix``, the others its own."""
    return tuple(Volume(f"{shared_prefix}{part}", target, shared=True)
                 if shared_prefix is not None and part in SHARED_CACHES else Volume(f"{owner}-{part}", target)
                 for part, target in parts)


# rby1-sim run options of the Isaac plant alone (P5.01, P5.03), in the order a refusal names them: --split-renderer
# first, since it implies --physics-thread.
_ISAAC_RUN_FLAGS = (("split_renderer", "--split-renderer"),
                    ("keep_running_without_viewer", "--keep-running-without-viewer"),
                    ("physics_thread", "--physics-thread"), ("fifo_priority", "--fifo-priority"))


def check_engine_settings(plan: SessionPlan, fault_hold_s: float | None = None,
                          debug_fault_trigger: bool = False) -> tuple[str, ...]:
    """Refuse what the session's plant cannot do (exit 2 for a flag of the other plant, 4 for a setting); returns
    what to say about settings it ignores. Pure, so ``run`` asks it before the license question."""
    if plan.engine == MUJOCO_ENGINE:
        flag = next((flag for option, flag in _ISAAC_RUN_FLAGS if getattr(plan.config.run, option)), None)
        if flag is not None:
            raise UsageError(f"{flag} is an option of the Isaac plant (--engine isaac); the MuJoCo plant steps "
                             "physics in its own loop and draws its own viewer")
        return _check_mujoco_session(plan)
    if fault_hold_s is not None:
        raise UsageError("--fault-hold-s is an option of the MuJoCo plant (--engine mujoco); the Isaac plant "
                         "holds a fault until rby1-sim reset")
    if debug_fault_trigger:
        raise UsageError("--debug-fault-trigger is a test option of the MuJoCo plant (--engine mujoco)")
    return ()


def _check_mujoco_session(plan: SessionPlan) -> tuple[str, ...]:
    """What the MuJoCo plant cannot do is refused (exit 4); Isaac-only settings it ignores are said once."""
    profile = plan.config.profile
    if profile.link.plant_protocol == "legacy":
        raise MismatchError("link.plant_protocol = 'legacy': the MuJoCo plant speaks the torque protocol only "
                            "(Core runs with --plant-protocol torque); use 'auto' or 'torque'")
    if profile.gripper.enabled and profile.gripper.name != MUJOCO_GRIPPER:
        raise MismatchError(f"gripper.name = {profile.gripper.name!r}: the MuJoCo plant drives only "
                            f"{MUJOCO_GRIPPER!r}; use --gripper-name {MUJOCO_GRIPPER} or --engine isaac")
    if profile.gripper.dir is not None:
        raise MismatchError("gripper.dir: user gripper folders hold Isaac Sim assets, which the MuJoCo plant does "
                            "not load; leave it unset with --engine mujoco")
    model = registry.model_config(profile.robot.model)
    if profile.gripper.enabled and not (model.integrated_gripper or model.modular_gripper_supported):
        raise MismatchError(f"{profile.robot.model.display_name} has no RB gripper; run without --gripper")
    return tuple(f"{key} has no effect with engine.name = 'mujoco' (an Isaac plant setting)"
                 for key in _ISAAC_PLANT_SETTINGS if plan.config.sources[key].kind is not SourceKind.DEFAULT)


def session_renderer(plan: SessionPlan, ready_timeout: float = DEFAULT_READY_TIMEOUT_S,
                     shared_prefix: str | None = None) -> RendererLaunch | None:
    """The renderer container of a ``--split-renderer`` session, None otherwise.

    Renderers share compile caches among themselves, not with the plants: the GPU driver hands out its shader files
    in the order the processes start, so in one common cache a warm plant would now and then get the renderer's
    file, or the renderer the plant's, and compile its own shaders again. Its timeouts follow the session: a reset
    may silence the pose stream for the Core settle, and the renderer must not give up on a startup the session
    itself still waits for (it starts with the plant, so the longest ready wait from its own start is no earlier
    than the session's deadline).
    """
    if not plan.config.run.split_renderer:
        return None
    engine = plan.config.profile.engine
    container = f"{plan.container_name}{RENDERER_SUFFIX}"
    return RendererLaunch(
        container=container, session_container=plan.container_name, offscreen=engine.headless,
        # A headless session renders nothing on its own (render_hz 0); its off-screen renderer draws at the GUI rate.
        render_hz=engine.render_hz if engine.render_hz > 0 else run_profile.GUI_RENDER_HZ,
        keep_running=plan.config.run.keep_running_without_viewer,
        volumes=_cache_volumes(container, CACHE_VOLUMES,
                               None if shared_prefix is None else f"{shared_prefix}renderer-"),
        watchdog_s=RENDERER_STALL_ALLOWANCE_S + plan.config.profile.core.reset_settle_s,
        wait_s=max(ready_timeout, MAX_READY_WAIT_S))


def session_gripper_asset(plan: SessionPlan, locate_gripper: GripperLocator = gripper_catalog.locate_gripper
                          ) -> tuple[GripperAssetMount | None, tuple[str, ...]]:
    """The user gripper folder the session mounts, and what to say about it (P3.12b).

    The engine image carries the shipped grippers, so a shipped name needs no mount unless ``--gripper-dir`` or a
    plugin replaces it. Any other name is looked up on this host (exit 3 when it is nowhere); a built-in gripper
    (v1.3) is part of the robot and needs no folder.
    """
    profile = plan.config.profile
    model = registry.model_config(profile.robot.model)
    if not profile.gripper.enabled or model.integrated_gripper or not model.modular_gripper_supported:
        return None, ()
    name = profile.gripper.name
    gripper_catalog.check_gripper_dir(profile.gripper.dir)
    try:
        asset = locate_gripper(name, gripper_dir=profile.gripper.dir)
    except ConfigError:
        if name in gripper_catalog.SHIPPED_GRIPPERS:
            return None, ()  # a host install without assets/: the image has it
        raise
    if asset.origin is gripper_catalog.GripperOrigin.SHIPPED:
        return None, ()
    missing = asset.missing_files()
    if missing:
        raise ConfigError(f"gripper '{name}' ({asset.origin.value}, {asset.directory}) lacks "
                          + ", ".join(path.name for path in missing))
    unreadable, dangling = _container_unreadable(asset.directory)
    if unreadable:
        raise ConfigError(f"gripper '{name}': the container user (uid 1234) cannot read "
                          + _first_paths(unreadable)
                          + "; make the folder and its files readable by others (chmod -R o+rX)")
    if dangling:
        raise ConfigError(f"gripper '{name}': these links point outside the folder or to nothing: "
                          f"{_first_paths(dangling)}; only the folder is mounted, so they do not resolve in the "
                          "container (copy the targets in)")
    notices = []
    if asset.deprecation is not None:
        notices.append(asset.deprecation)
    if asset.server_factory is not None:
        notices.append(f"gripper '{name}': the session mounts only the folder of entry point {asset.detail}; its "
                       "command server is not in the engine image, so the gripper is attached but takes no "
                       "commands")
    return GripperAssetMount(name, asset.directory, asset.origin.value), tuple(notices)


def session_gripper_ports(plan: SessionPlan) -> GripperPorts:
    """The gripper host ports of the session: the user's, else the DEC-18 pair of its SDK port.

    The pair follows the SDK port, not the session name, because the SDK port is what a session locks: two
    sessions that run at once never hold the same SDK port, so they never get the same gripper pair.
    """
    config = plan.config
    sdk = config.profile.core.sdk_port
    if sdk in SESSION_SDK_PORTS:
        first = SESSION_GRIPPER_FIRST_PORT + SESSION_GRIPPER_STRIDE * SESSION_SDK_PORTS.index(sdk)
        derived, source = (first, first + 1), f"DEC-18 pair of SDK port {sdk}"
    elif sdk == DEFAULT_SDK_PORT:
        derived, source = DEFAULT_GRIPPER_PORTS, f"DEC-18 pair of SDK port {sdk} (the default session)"
    else:
        derived, source = None, ""
    chosen = {key: getattr(config.profile.gripper, key.split(".")[1]) for key in ("gripper.cmd_port",
                                                                                  "gripper.state_port")
              if config.sources[key].kind is not SourceKind.DEFAULT}
    if len(chosen) == 2:
        return GripperPorts(chosen["gripper.cmd_port"], chosen["gripper.state_port"], "settings")
    if derived is None:
        raise ConfigError(
            f"DEC-18 gives gripper ports only to the SDK ports {DEFAULT_SDK_PORT} and {SESSION_SDK_PORTS.start}-"
            f"{SESSION_SDK_PORTS.stop - 1}; with --sdk-port {sdk}, set both --gripper-cmd-port and "
            "--gripper-state-port, or run without the gripper bridge (--no-sim-gripper)")
    if chosen:
        source = f"settings and {source}"
    return GripperPorts(chosen.get("gripper.cmd_port", derived[0]), chosen.get("gripper.state_port", derived[1]),
                        source)


_REPORTED_PATHS = 5


def _container_unreadable(folder: Path) -> tuple[list[Path], list[Path]]:
    """Paths in ``folder`` the plant cannot read, and links that do not resolve once only the folder is mounted.

    The whole tree, not only the named files: a USD may reference sub-layers, meshes or textures anywhere in it.
    """
    # The plant runs as uid 1234, not the host user: a bind-mounted file it cannot read fails only inside Isaac.
    root = folder.resolve()
    unreadable, dangling = [], []
    for current, directories, files in os.walk(folder, onerror=lambda error: unreadable.append(Path(error.filename))):
        base = Path(current)
        if not _others_may_read(base, directory=True):
            unreadable.append(base)
        # os.walk lists a linked directory but does not enter it; a real one is checked when the walk reaches it.
        links = [base / name for name in (*directories, *files) if (base / name).is_symlink()]
        dangling += [link for link in links if not _resolves_inside(link, root)]
        unreadable += [base / name for name in files
                       if not (base / name).is_symlink() and not _others_may_read(base / name, directory=False)]
    return sorted(unreadable), sorted(dangling)


def _resolves_inside(link: Path, root: Path) -> bool:
    target = link.resolve()
    return target.exists() and target.is_relative_to(root)


def _others_may_read(path: Path, *, directory: bool) -> bool:
    needed = stat.S_IROTH | stat.S_IXOTH if directory else stat.S_IROTH
    return path.stat().st_mode & needed == needed


def _first_paths(paths: Sequence[Path]) -> str:
    shown = ", ".join(str(path) for path in paths[:_REPORTED_PATHS])
    rest = len(paths) - _REPORTED_PATHS
    return f"{shown} and {rest} more" if rest > 0 else shown


def _pinned_notices(plan: SessionPlan) -> tuple[str, ...]:
    profile = plan.config.profile
    notices = []
    for key, pinned in PINNED_IN_CONTAINER.items():
        section, name = key.split(".")
        value = getattr(getattr(profile, section), name)
        if str(value) != str(pinned):
            notices.append(f"{key} = {value} has no effect under rby1-sim run: Core and the plant share the "
                           f"session container's private network, where the plant uses {pinned}")
    return tuple(notices)


def _mount(kind: str, source: str, target: str, readonly: bool = False) -> str:
    fields = [f"type={kind}", f"source={source}", f"target={target}"] + (["readonly"] if readonly else [])
    return ",".join(_csv_field(field) for field in fields)


def _csv_field(field: str) -> str:
    # docker --mount parses its value as CSV: a path with a comma or a quote must be one quoted field.
    return f'"{field.replace(chr(34), chr(34) * 2)}"' if any(char in field for char in ',"') else field


def sdk_exposure_warning(plan: SessionPlan) -> str | None:
    """What to say when the SDK port is open to more than this host, None when it is not (``run``, ``doctor``)."""
    core = plan.config.profile.core
    if reaches_this_host_only(core.sdk_host):
        return None
    gripper = " The gripper ports stay on 127.0.0.1." if plan.config.sim_gripper_enabled else ""
    return (f"the SDK port will be published on {GrpcAddress(core.sdk_host, core.sdk_port)}. gRPC has no "
            "authentication: anyone who can reach that address can command this simulator. Use it only on a network "
            f"you trust.{gripper}")


def describe_published(ports: Sequence[PublishedPort]) -> str:
    return ", ".join(f"{port.purpose} {port.host_address}/{port.protocol}" for port in ports)
