# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The sessions of this host as ``rby1-sim status`` and ``rby1-sim stop`` see them (P3.10).

A session is what ``rby1-sim run`` created for one name (docs/cli.md, Sessions): its container and network, both
labelled with the session name, and its session directory, where ``runner.pid`` names the ``rby1-sim run`` process
that owns it and ``ready.json`` says it is ready. This module reads those three sources and nothing else; it only
touches what carries the session's label, so a container or network that merely has the name is left alone.

``stop`` asks the owning ``rby1-sim run`` to stop through a request file it polls (never a signal: on Windows that
terminates the run without its cleanup), so the session ends through the run's own cleanup, and removes by itself
only what a run that is gone (killed, crashed, a closed laptop) left behind.
"""
from __future__ import annotations

import enum
import json
import datetime
import os
import time
from collections.abc import Callable, Iterable, Mapping
from contextlib import suppress
from dataclasses import dataclass, field
from pathlib import Path

from rby1_sim.cli import host
from rby1_sim.cli.docker import DockerCli, last_line
from rby1_sim.cli.isolation import (
    CORE_RESTART_REQUEST_FILE,
    CORE_RESTART_STATE_FILE,
    ENGINE_RUNTIMES,
    LAUNCHER_PID_LABEL,
    LAUNCHER_STARTED_LABEL,
    RENDERER_SUFFIX,
    RUN_VOLUME_SUFFIX,
    RUNNER_FILE,
    SESSION_LABEL,
    STOP_FILE,
    STOP_TIMEOUT_S,
    EngineRuntime,
)
from rby1_sim.cli.session import ISAAC_ENGINE, SESSION_NAME_PATTERN, SESSION_PREFIX
from rby1_sim.common.errors import ConfigError
from rby1_sim.common.grpc_address import GrpcAddress
from rby1_sim.common.session_files import READY_FILE_NAME, READY_FORMAT
from rby1_sim.image import labels as image_labels

STATUS_FORMAT = "rby1.sim.status"
# 1.2 (DEC-23): `physics_dynamics` of each session, from its ready.json 1.3 (null: the plant did not say).
# 1.3: `published` of each session, from its ready.json (core.sdk_host can open the SDK port to other machines).
STATUS_FORMAT_VERSION = "1.3"
# How long stop waits for the owning run to finish its cleanup: docker stop's grace period, then removing the
# container and the network.
RUNNER_STOP_WAIT_S = STOP_TIMEOUT_S + 30.0
POLL_S = 0.2
# Files of the session directory that belong to a running session; a session that is gone leaves them stale.
SESSION_FILES = (READY_FILE_NAME, RUNNER_FILE, STOP_FILE, CORE_RESTART_REQUEST_FILE, CORE_RESTART_STATE_FILE,
                 "display.xauth")
# The ready.json major version this reader understands (DEC-20: a minor version only adds fields).
READY_MAJOR = "1"


class SessionState(enum.Enum):
    READY = "ready"  # its run is alive, the container runs, ready.json is written
    STARTING = "starting"  # its run is alive and not ready yet
    STOPPING = "stopping"  # its run is alive and its container is gone or has ended: the run is cleaning up
    ORPHANED = "orphaned"  # a container or network without a live run (the run was killed): rby1-sim stop removes it
    STALE = "stale"  # only files of a session that has ended
    STOPPED = "stopped"  # nothing of the session exists


HINTS = {
    SessionState.ORPHANED: "its rby1-sim run is gone; rby1-sim stop --session {name} removes the container and network",
    SessionState.STARTING: "rby1-sim run is starting it; ready.json appears once Core and the plant are linked",
    SessionState.STOPPING: "its rby1-sim run is removing it",
}


@dataclass(frozen=True)
class OpsHost:
    """What ``status``, ``stop`` and ``reset`` touch besides docker; tests replace every part."""

    environ: Mapping[str, str]
    docker: DockerCli
    # (runner.pid record, session name) -> whether that run still owns the session
    runner_alive: Callable[[host.RunnerRecord | None, str], bool] = host.runner_alive
    now: Callable[[], datetime.datetime] = lambda: datetime.datetime.now(datetime.timezone.utc)
    clock: Callable[[], float] = time.monotonic
    sleep: Callable[[float], None] = time.sleep

    def state_dir(self, name: str) -> Path:
        return host.state_dir(self.environ, name)


@dataclass(frozen=True)
class SessionView:
    """One session as this host shows it now."""

    name: str
    state: SessionState
    state_dir: Path
    container_state: str | None = None  # docker's State.Status (running, exited, created, ...); None: no container
    network: bool = False
    runner_pid: int | None = None
    runner_alive: bool = False
    ready: Mapping[str, object] | None = None
    # The renderer container of a --split-renderer session (P5.03): docker's State.Status, None when there is none.
    renderer_state: str | None = None
    # Stale session files that status removed.
    cleaned: tuple[str, ...] = field(default_factory=tuple)

    @property
    def container(self) -> str:
        return f"{SESSION_PREFIX}{self.name}"

    @property
    def renderer_container(self) -> str:
        return f"{self.container}{RENDERER_SUFFIX}"

    @property
    def epoch(self) -> int | None:
        epoch = (self.ready or {}).get("epoch")
        return epoch if isinstance(epoch, int) else None

    @property
    def headless(self) -> bool:
        # ready.json 1.0 has no `headless`; those sessions were started before reset existed, either way.
        return bool((self.ready or {}).get("headless", True))

    def document(self) -> dict[str, object]:
        ready = self.ready or {}
        hint = HINTS.get(self.state, "")
        return {
            "name": self.name,
            "state": self.state.value,
            "container": {"name": self.container, "state": self.container_state},
            "network": {"name": self.container, "exists": self.network},
            # 1.1: a --split-renderer session's renderer (P5.03), so a renderer left alone shows here too.
            "renderer": {"name": self.renderer_container, "state": self.renderer_state},
            "runner": {"pid": self.runner_pid, "alive": self.runner_alive},
            "endpoint": ready.get("endpoint"),
            "published": ready.get("published"),
            "epoch": ready.get("epoch"),
            "robot": ready.get("robot"),
            "image": ready.get("image"),
            "headless": ready.get("headless"),
            "physics_dynamics": ready.get("physics_dynamics"),
            "started_at": ready.get("started_at"),
            "state_dir": str(self.state_dir),
            "cleaned": list(self.cleaned),
            "hint": hint.format(name=self.name) if hint else None,
        }


# --- reading the host ------------------------------------------------------------------------------------------------


def read_ready(path: Path) -> dict | None:
    """A session's ready.json, None when there is none, it cannot be read, or it is not ``rby1.sim.ready`` 1.x.

    It is replaced whole, never partial. A document of another major version is not understood (DEC-20), so the
    session reads as not ready rather than as ready with fields that mean something else.
    """
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not isinstance(document, dict) or document.get("format") != READY_FORMAT:
        return None
    major = str(document.get("format_version", "")).partition(".")[0]
    return document if major == READY_MAJOR else None


def _container(ops: OpsHost, name: str, suffix: str = "") -> tuple[str | None, host.RunnerRecord | None]:
    """The State.Status of the session's container (``suffix``: of its renderer, P5.03; None when no container of
    the session has the name) and the run its launcher labels name (None for a container started before those
    labels; the renderer carries them since its session watchdog, P3.10b)."""
    result = ops.docker.call("container", "inspect", "--format", "{{json .}}", f"{SESSION_PREFIX}{name}{suffix}")
    if result.returncode != 0:
        return None, None
    try:
        document = json.loads(result.stdout)
    except ValueError:
        return None, None
    labels = (document.get("Config") or {}).get("Labels") or {}
    if labels.get(SESSION_LABEL) != name:
        return None, None
    status = str((document.get("State") or {}).get("Status") or "unknown")
    return status, launcher_record(labels, name)


def container_runtime(ops: OpsHost, container: str) -> EngineRuntime:
    """The engine of a session container, by its image's engine label; Isaac for an image without one (older than
    the label) or a label this release does not know."""
    result = ops.docker.call("container", "inspect", "--format",
                             f'{{{{index .Config.Labels "{image_labels.ENGINE}"}}}}', container)
    engine = result.stdout.strip() if result.returncode == 0 else ""
    return ENGINE_RUNTIMES.get(engine, ENGINE_RUNTIMES[ISAAC_ENGINE])


def launcher_record(labels: Mapping[str, str], name: str) -> host.RunnerRecord | None:
    """The ``rby1-sim run`` a session container's launcher labels name, as a runner.pid record."""
    pid = str(labels.get(LAUNCHER_PID_LABEL, "")).strip()
    if not pid.isdigit():
        return None
    return host.RunnerRecord(int(pid), name, str(labels.get(LAUNCHER_STARTED_LABEL, "")).strip())


def _network_exists(ops: OpsHost, name: str) -> bool:
    result = ops.docker.call("network", "inspect", f"{SESSION_PREFIX}{name}")
    if result.returncode != 0:
        return False
    try:
        document = json.loads(result.stdout)[0]
    except (ValueError, IndexError, KeyError, TypeError):
        return False
    return (document.get("Labels") or {}).get(SESSION_LABEL) == name


def _classify(alive: bool, ready: Mapping | None, container: str | None, network: bool,
              files: bool) -> SessionState:
    if alive:
        if ready is not None and container == "running":
            return SessionState.READY
        if ready is None and container in (None, "created", "running"):
            return SessionState.STARTING
        return SessionState.STOPPING
    if container is not None or network:
        return SessionState.ORPHANED
    return SessionState.STALE if files else SessionState.STOPPED


def inspect_session(ops: OpsHost, name: str) -> SessionView:
    directory = ops.state_dir(name)
    container, launcher = _container(ops, name)
    renderer, renderer_launcher = _container(ops, name, RENDERER_SUFFIX)
    # runner.pid first; the containers' launcher labels when the session directory has none (another HOME or
    # XDG_STATE_HOME, a removed directory), so a container whose run is gone still shows as orphaned. The renderer
    # carries them too, for a renderer left alone.
    record = host.read_runner_record(directory / RUNNER_FILE) or launcher or renderer_launcher
    alive = ops.runner_alive(record, name)
    pid = record.pid if record else None
    ready = read_ready(directory / READY_FILE_NAME)
    network = _network_exists(ops, name)
    files = any((directory / file).exists() for file in (READY_FILE_NAME, RUNNER_FILE))
    # Without a live run a renderer container is as much a leftover as the network: stop removes both.
    state = _classify(alive, ready, container, network or (renderer is not None and not alive), files)
    return SessionView(name, state, directory, container, network, pid, alive, ready, renderer)


def _labelled_names(ops: OpsHost, kind: str) -> set[str]:
    result = ops.docker.call(kind, "ls", *(["--all"] if kind == "container" else []), "--filter",
                             f"label={SESSION_LABEL}", "--format", f'{{{{.Label "{SESSION_LABEL}"}}}}')
    if result.returncode != 0:
        raise ConfigError(f"docker {kind} ls failed: {last_line(result)}")
    return {line.strip() for line in result.stdout.splitlines() if line.strip()}


def _directory_names(ops: OpsHost) -> set[str]:
    root = host.sessions_root(ops.environ)
    try:
        entries = list(root.iterdir())
    except OSError:
        return set()
    return {entry.name for entry in entries
            if entry.is_dir() and SESSION_NAME_PATTERN.fullmatch(entry.name)
            and any((entry / file).exists() for file in (READY_FILE_NAME, RUNNER_FILE))}


def session_names(ops: OpsHost) -> list[str]:
    """Every session this host has a trace of: labelled containers and networks, session directories in use."""
    names = _labelled_names(ops, "container") | _labelled_names(ops, "network") | _directory_names(ops)
    return sorted(name for name in names if SESSION_NAME_PATTERN.fullmatch(name))


# --- status ----------------------------------------------------------------------------------------------------------


def clean_stale(view: SessionView) -> SessionView:
    """Remove the files a session that has ended left behind (nothing else exists of it)."""
    if view.state is not SessionState.STALE:
        return view
    removed = []
    for file in SESSION_FILES:
        path = view.state_dir / file
        with suppress(FileNotFoundError):
            path.unlink()
            removed.append(file)
    return SessionView(view.name, view.state, view.state_dir, runner_pid=view.runner_pid, ready=view.ready,
                       cleaned=tuple(removed))


def status(ops: OpsHost, names: Iterable[str] | None = None) -> list[SessionView]:
    """The sessions named, or every session of the host; stale ones are cleaned on the way."""
    chosen = session_names(ops) if names is None else list(names)
    return [clean_stale(inspect_session(ops, name)) for name in chosen]


def status_document(views: Iterable[SessionView]) -> dict[str, object]:
    """``rby1.sim.status`` 1.3 (docs/cli.md)."""
    return {"format": STATUS_FORMAT, "format_version": STATUS_FORMAT_VERSION,
            "sessions": [view.document() for view in views]}


def _open_sdk_address(ready: Mapping[str, object]) -> str | None:
    """The address the session's SDK port is published on when other machines can reach it, else None."""
    published = ready.get("published")
    for port in published if isinstance(published, list) else ():
        if isinstance(port, Mapping) and port.get("purpose") == "sdk":
            try:
                address = GrpcAddress.parse(port.get("host"))
            except ValueError:
                return None
            return None if address.is_loopback else str(address)
    return None


def status_lines(views: Iterable[SessionView]) -> list[str]:
    """One line per session for the terminal."""
    lines = []
    for view in views:
        details = []
        if view.ready:
            endpoint, open_address = view.ready.get("endpoint"), _open_sdk_address(view.ready)
            details.append(f"SDK {endpoint}")
            if open_address is not None:
                details.append("open to other machines" + ("" if open_address == endpoint else f" on {open_address}"))
            details.append(f"epoch {view.ready.get('epoch')}")
            robot = view.ready.get("robot") or {}
            if isinstance(robot, Mapping) and robot.get("model"):
                details.append(f"Model {str(robot['model']).upper()} v{robot.get('version')}")
            if view.ready.get("physics_dynamics"):
                details.append(f"PhysX dynamics on {str(view.ready['physics_dynamics']).upper()}")
        if view.runner_pid is not None and view.state is not SessionState.STALE:
            details.append(f"run pid {view.runner_pid}{'' if view.runner_alive else ' (gone)'}")
        if view.container_state not in (None, "running"):
            details.append(f"container {view.container_state}")
        if view.renderer_state is not None and view.state is SessionState.ORPHANED:
            details.append(f"renderer {view.renderer_state}")
        if view.cleaned:
            details.append(f"removed stale {', '.join(view.cleaned)}")
        line = f"{view.name}: {view.state.value}{' (' + ', '.join(details) + ')' if details else ''}"
        hint = HINTS.get(view.state)
        lines.append(f"{line}; {hint.format(name=view.name)}" if hint else line)
    return lines


# --- stop ------------------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class StopReport:
    name: str
    before: SessionState
    # What stop did, in order, for the terminal.
    actions: tuple[str, ...]


def stop_session(ops: OpsHost, name: str, *, say: Callable[[str], None] = lambda _: None,
                 wait_s: float = RUNNER_STOP_WAIT_S) -> StopReport:
    """Stop the session: through its own run when that is alive, else remove what the run left behind.

    Raises ConfigError (exit 3) when something of the session is still there afterwards.
    """
    view = inspect_session(ops, name)
    before = view.state
    actions: list[str] = []
    if before is SessionState.STOPPED:
        return StopReport(name, before, ("nothing to stop",))
    if view.runner_alive:
        assert view.runner_pid is not None
        say(f"asking rby1-sim run (pid {view.runner_pid}) to stop session {name!r}")
        request = view.state_dir / STOP_FILE
        host.write_private_file(request, f"requested_by={os.getpid()}\n"
                                         f"requested_at={ops.now().strftime('%Y-%m-%dT%H:%M:%SZ')}\n")
        actions.append(f"asked rby1-sim run pid {view.runner_pid} to stop ({request.name})")
        if _wait(ops, lambda: not _owned_by_a_run(ops, view), wait_s):
            actions.append("its run cleaned up")
        else:
            say(f"rby1-sim run (pid {view.runner_pid}) did not end within {wait_s:g} s; removing the session itself")
            actions.append("the run did not end in time")
        view = inspect_session(ops, name)
    actions += _remove_leftovers(ops, view, say)
    after = inspect_session(ops, name)
    remaining = [what for what, there in ((f"container {after.container}", after.container_state is not None),
                                          (f"renderer container {after.renderer_container}",
                                           after.renderer_state is not None),
                                          (f"network {after.container}", after.network)) if there]
    if remaining:
        raise ConfigError(f"session {name!r}: the {' and the '.join(remaining)} could not be removed; "
                          "see docker's message above")
    return StopReport(name, before, tuple(actions))


def _owned_by_a_run(ops: OpsHost, view: SessionView) -> bool:
    # Read again each time: the run removes runner.pid last in its cleanup.
    return ops.runner_alive(host.read_runner_record(view.state_dir / RUNNER_FILE), view.name)


def _remove_leftovers(ops: OpsHost, view: SessionView, say: Callable[[str], None]) -> list[str]:
    """Remove the container and network of the session, and its files and port locks when its run is gone.

    A run that outlived the wait keeps its files and locks (it releases them itself); its container and network go.
    """
    actions = []
    # The renderer of a --split-renderer session (P5.03) first: it lives in the session container's network namespace.
    renderer = view.renderer_container
    renderer_state = view.renderer_state
    if renderer_state is not None:
        say(f"removing container {renderer}")
        if renderer_state == "running":
            ops.docker.call("stop", "--time", str(STOP_TIMEOUT_S), renderer)
        result = ops.docker.call("rm", "--force", renderer)
        if result.returncode != 0:
            say(f"docker rm {renderer}: {last_line(result)}")
        actions.append(f"removed container {renderer}")
    if view.container_state is not None:
        say(f"removing container {view.container}")
        if view.container_state == "running":
            ops.docker.call("stop", "--time", str(STOP_TIMEOUT_S), view.container)
        result = ops.docker.call("rm", "--force", view.container)
        if result.returncode != 0:
            say(f"docker rm {view.container}: {last_line(result)}")
        actions.append(f"removed container {view.container}")
    if renderer_state is not None:
        # Its run directory volume (tmpfs) holds nothing worth keeping; cache volumes stay, as for the plant.
        ops.docker.call("volume", "rm", f"{view.container}{RUN_VOLUME_SUFFIX}")
    if view.network:
        result = ops.docker.call("network", "rm", view.container)
        if result.returncode != 0:
            say(f"docker network rm {view.container}: {last_line(result)}")
        actions.append(f"removed network {view.container}")
    if not view.runner_alive:
        for file in SESSION_FILES:
            with suppress(FileNotFoundError):
                (view.state_dir / file).unlink()
        released = host.release_locks_of(host.port_lock_root(ops.environ), view.container)
        if released:
            actions.append(f"released port locks {', '.join(map(str, released))}")
    return actions


def _wait(ops: OpsHost, condition: Callable[[], bool], timeout_s: float) -> bool:
    deadline = ops.clock() + timeout_s
    while not condition():
        if ops.clock() >= deadline:
            return False
        ops.sleep(POLL_S)
    return True
