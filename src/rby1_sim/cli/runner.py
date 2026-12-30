# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Start, watch and stop one isolated session (P3.09): the side effects of :class:`isolation.SessionLaunch`.

The session runs in the foreground: ``rby1-sim run`` returns when the session ends, after it has removed the
container and the network (the cache volumes stay, so the next start of the session is warm). Ctrl-C or TERM stops
it. The exit code is the one of the side that ended it (DEC-08): the plant's own code, Core's code (5 when Core
ended with 0, which a running session never asks for), 5 when the session did not get ready in time, 3 for a
host problem before the start, 130/143 for INT/TERM and 129 for HUP (a closed terminal or a dropped SSH
connection, which would otherwise end the launcher without its cleanup and leave the container running).

A ``--split-renderer`` session (P5.03) has a second container, the renderer, started right after the plant's. When
it ends (its window was closed, or it failed), the session ends with the renderer's exit code, as a closed window
of the plant ends it today; with ``--keep-running-without-viewer`` the session goes on without a viewer.
"""
from __future__ import annotations

import datetime
import json
import os
import queue
import re
import signal
import subprocess
import threading
import time
from collections.abc import Callable, Iterable, Mapping, Sequence
from contextlib import suppress
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import TextIO

from rby1_sim.cli import core_restart, diagnostics, host, processes, sessions
from rby1_sim.cli.docker import DockerCli, Process, last_line
from rby1_sim.cli.session import DEFAULT_SESSION
from rby1_sim.cli.isolation import (
    CACHE_VOLUMES,
    DEFAULT_READY_TIMEOUT_S,
    SESSION_LABEL,
    SESSION_SDK_PORTS,
    STOP_TIMEOUT_S,
    SessionLaunch,
    Volume,
    describe_published,
)
from rby1_sim.cli.session import ENGINE_WINDOWS
from rby1_sim.common.compile_wait import ReadyDeadline
from rby1_sim.common.errors import ConfigError, ExitCode
from rby1_sim.common.physics_dynamics import dynamics_of_line

# The plant prints this when it waits for Core: rby1_sim.common.udp_link.WAITING_FOR_CORE_MARKER, spelled out because
# that module loads numpy, which the host command does not import (tests keep the two equal).
PLANT_WAITING_MARKER = "[RBY1UdpBridge] waiting for rby1 core"
# CoreLink prints this once Core has acknowledged the plant's HELLO (plant protocol v1).
_LINKED = re.compile(r"\[CoreLink\] linked with rby1 core (?P<version>\S+) \(epoch (?P<epoch>\d+)")
POLL_S = 0.2
# A Core restart: INT, then KILL when Core has not ended after the grace period. INT, as Ctrl-C on a robot PC:
# Core's handler flushes its log (and a --servo-trace) before it exits; TERM would end it without that.
CORE_STOP_GRACE_S = 10.0
CORE_KILL_GRACE_S = 5.0
GRPC_PROBE_INTERVAL_S = 1.0
# The signals that stop a session through its cleanup, with their DEC-08 exit codes. SIGHUP does not exist on
# Windows, where closing the console ends the process anyway.
SIGNAL_EXIT = {number: 128 + number for number in (signal.SIGINT, signal.SIGTERM, getattr(signal, "SIGHUP", None))
               if number is not None}


@dataclass
class _Progress:
    """What the session's output has shown so far."""

    plant_waiting: bool = False
    linked: re.Match | None = None
    ready: bool = False
    # A link the plant made after the session got ready (a reset or a Core restart: epoch + 1), not yet in ready.json.
    relinked: re.Match | None = None


@dataclass
class Machine:
    """The parts of the host the runner touches besides docker; tests replace them."""

    environ: Mapping[str, str]
    read_proc: Callable[[str], str] | None = None
    address_is_local: Callable[[str], bool] = host.address_is_local
    xauth: host.XauthRunner | None = None
    clock: Callable[[], float] = time.monotonic
    sleep: Callable[[float], None] = time.sleep
    now: Callable[[], datetime.datetime] = lambda: datetime.datetime.now(datetime.timezone.utc)
    pid: int = field(default_factory=os.getpid)
    probe: processes.ProcessProbe = field(default_factory=lambda: processes.PROBE)
    install_signals: bool = True


@dataclass(frozen=True)
class Companion:
    """A command the run starts in the session container once the session is ready, for ``docker/run.sh``'s demo.

    Its output goes to the terminal. The session outlives it, whatever its exit code; it ends with the session.
    """

    name: str
    # The docker command line (without the executable) for the session.
    arguments: Callable[[SessionLaunch], Sequence[str]]


class SessionRunner:
    def __init__(self, launch: SessionLaunch, docker: DockerCli, machine: Machine, *, out: TextIO, err: TextIO,
                 image_info: Mapping[str, object], ready_timeout: float = DEFAULT_READY_TIMEOUT_S,
                 companion: Companion | None = None):
        self.launch = launch
        self.docker = docker
        self.machine = machine
        self.out, self.err = out, err
        self.image_info = dict(image_info)
        self.ready_timeout = ready_timeout
        self.companion = companion
        self._companion_process: Process | None = None
        self._locks: list[host.PortLock] = []
        self._created_network = False
        self._prepared = False
        self._started_container = False
        self._logs: Process | None = None
        self._core: Process | None = None
        self._watchdog: Process | None = None
        # How Core is started; a Core restart with --control-override changes the control JSON it runs.
        self._core_args = launch.core_exec_args()
        # The restart whose new Core the plant has not linked to yet: its request stays until then (see below).
        self._open_restart: core_restart.RestartState | None = None
        self._record: host.RunnerRecord | None = None
        self._created_run_volume = False
        self._started_renderer = False
        self._renderer_logs: Process | None = None
        self._renderer_watchdog: Process | None = None
        self._lines: queue.Queue[str | None] = queue.Queue()
        self._signal: int | None = None
        self._ready_at: datetime.datetime | None = None
        # The device the plant said its dynamics run on (rby1_sim.common.physics_dynamics).
        self._physics_dynamics: str | None = None

    # --- entry ---------------------------------------------------------------------------------------------------

    def run(self) -> int:
        previous = self._install_signal_handlers()
        try:
            self._preflight()
            self._prepare()
            self._start_container()
            self._start_renderer()
            return self._supervise()
        finally:
            try:
                self._cleanup()
            finally:
                self._restore_signal_handlers(previous)

    def say(self, message: str) -> None:
        _to_terminal(self.err, f"[rby1-sim] {message}\n")

    # --- before anything is created --------------------------------------------------------------------------------

    def _preflight(self) -> None:
        launch = self.launch
        if launch.gui:
            window = ENGINE_WINDOWS.get(launch.plan.engine, "the engine window")
            if launch.display is None:
                raise ConfigError(f"{window} needs an X server: DISPLAY is not set (on Wayland, the "
                                  "desktop's XWayland sets it); or run with --headless")
            if host.local_display_number(launch.display) is None:
                raise ConfigError(f"DISPLAY={launch.display} is not a display of this host's X socket (an SSH or "
                                  "TCP display does not reach the session's network); run with --headless")
        if self.docker.call("container", "inspect", launch.container).returncode == 0:
            raise ConfigError(f"session {launch.session!r} is already running (container {launch.container}); "
                              f"choose another --session, or remove it: docker rm -f {launch.container}")
        self._check_network()
        self._take_ports()
        if launch.exposure_warning is not None:
            self.say(f"WARNING: {launch.exposure_warning}")

    def _check_network(self) -> None:
        result = self.docker.call("network", "inspect", self.launch.network)
        if result.returncode != 0:
            return
        try:
            document = json.loads(result.stdout)[0]
        except (ValueError, IndexError, KeyError):
            document = {}
        labels = document.get("Labels") or {}
        if labels.get(SESSION_LABEL) != self.launch.session or document.get("Containers"):
            raise ConfigError(f"docker network {self.launch.network} exists and is not a free network of session "
                              f"{self.launch.session!r}; remove it (docker network rm {self.launch.network}) or "
                              "choose another --session")
        # A network a stopped session left behind (the launcher was killed): reuse it, remove it at the end.
        self._created_network = True

    def _take_ports(self) -> None:
        sdk_host = self.launch.sdk_port.address
        if not self.machine.address_is_local(sdk_host):
            raise ConfigError(f"core.sdk_host = {sdk_host} is not an address of this host that a client can "
                              "connect to: pass one of its own addresses with --sdk-host, or 0.0.0.0 for all of them")
        root = host.port_lock_root(self.machine.environ)
        for port in self.launch.locked_ports:
            lock = host.PortLock(root, port, container=self.launch.container, pid=self.machine.pid,
                                 container_running=self._container_running)
            lock.acquire()
            self._locks.append(lock)
        # Checked after the locks, so two launchers cannot both find a port free (DEC-18).
        busy = host.ports_in_use([port.host_port_ref for port in self.launch.published], self.machine.read_proc)
        if busy:
            sdk = self.launch.sdk_port.host_port
            hint = self._free_sdk_port_hint(root) if any(port.number == sdk for port in busy) else ""
            raise ConfigError(f"host port(s) in use: {', '.join(map(str, busy))}{hint}")
        gripper = self.launch.gripper
        if gripper is not None and host.ports_in_use([host.Port(gripper.state, "udp")], self.machine.read_proc):
            # Bound by the client that is to receive the state, most likely; not a reason to refuse.
            self.say(f"udp {gripper.state} is already bound on the host: the gripper state of this session goes "
                     "to the process that holds it")

    def _free_sdk_port_hint(self, root: Path) -> str:
        free = host.first_free_port(SESSION_SDK_PORTS, root, self.machine.read_proc)
        sessions = f"{SESSION_SDK_PORTS.start}-{SESSION_SDK_PORTS.stop - 1}"
        if free is None:
            return f"; every session SDK port ({sessions}, DEC-18) is taken: stop a session first"
        return f"; pass a free session SDK port ({sessions}, DEC-18), for example --sdk-port {free}"

    def _container_running(self, name: str) -> bool:
        result = self.docker.call("container", "inspect", "--format", "{{.State.Running}}", name)
        if result.returncode == 0:
            return result.stdout.strip() == "true"
        # Only a container docker says is gone is not running; a docker that cannot answer leaves the lock held.
        return "no such" not in f"{result.stdout}{result.stderr}".lower()

    # --- host side of the session ------------------------------------------------------------------------------------

    def _prepare(self) -> None:
        launch = self.launch
        host.prepare_state_dir(launch.state_dir)
        # From here on the session directory is this run's: a running session of the name was refused above.
        self._prepared = True
        launch.ready_file.unlink(missing_ok=True)
        # A request left by a stop that found no run; removed before runner.pid names this run, so every request
        # written from then on is for this run.
        launch.stop_file.unlink(missing_ok=True)
        # The same for a Core restart nobody answered; its command gave up long ago.
        launch.core_restart_request_file.unlink(missing_ok=True)
        launch.core_restart_state_file.unlink(missing_ok=True)
        # Who owns the session, for stop, status and reset in other terminals (ready.json exists only once ready).
        record = host.RunnerRecord.of_process(self.machine.pid, launch.session, self.machine.probe)
        host.write_private_file(launch.runner_file, record.render())
        self._record = record
        host.write_container_file(launch.profile_file, launch.container_profile())
        if launch.gui:
            host.write_display_cookie(launch.display or "", launch.cookie_file, self.machine.environ,
                                      **({"run": self.machine.xauth} if self.machine.xauth else {}))
        owners = [(launch.container, launch.volumes)]
        if launch.renderer is not None:
            owners.append((launch.renderer.container, launch.renderer.volumes))
        for owner, volumes in owners:
            self._note_unused_session_caches(owner, volumes)
            for volume in volumes:
                self._docker_ok(launch.volume_create_args(volume), f"cannot create the cache volume {volume.name}")
        if launch.run_volume is not None:
            # A run directory a killed launcher left behind holds another plant's layout file: start empty.
            self.docker.call("volume", "rm", launch.run_volume.name)
            self._docker_ok(launch.run_volume_create_args(), f"cannot create the run volume {launch.run_volume.name}")
            self._created_run_volume = True
        if not self._created_network:
            self._docker_ok(launch.network_create_args(), f"cannot create the network {launch.network}")
            self._created_network = True

    def _note_unused_session_caches(self, owner: str, volumes: Iterable[Volume]) -> None:
        """Say once, when the shared caches are created, that the container ``owner`` has compile caches of its own
        from an earlier version: they are kept, but this start compiles again."""
        for volume in volumes:
            if not volume.shared or self._volume_exists(volume.name):
                continue
            own = f"{owner}-{next(part for part, target in CACHE_VOLUMES if target == volume.target)}"
            if self._volume_exists(own):
                self.say(f"sessions now share the volume {volume.name}, which this start fills; the session's own "
                         f"{own} is kept but not used (--session-caches uses it, docker volume rm removes it)")

    def _volume_exists(self, name: str) -> bool:
        return self.docker.call("volume", "inspect", name).returncode == 0

    def _start_container(self) -> None:
        result = self.docker.call(*self.launch.run_args(launcher=self._record))
        if result.returncode != 0:
            message = last_line(result)
            if "port is already allocated" in message or "address already in use" in message:
                raise ConfigError(f"docker could not publish {describe_published(self.launch.published)}: {message}")
            # 125: docker itself failed (no GPU runtime, a daemon error): an environment error (DEC-08 rules).
            raise ConfigError(f"docker run failed: {message}")
        self._started_container = True
        # Stops the session if this process is killed before its cleanup (SIGKILL, a crash): the container would
        # otherwise keep the GPU busy with nobody to stop it. stop and status still remove what is left.
        self._watchdog = self.docker.spawn_tied(self.launch.watchdog_args())
        self.say(f"session {self.launch.session!r} started: container {self.launch.container}, network "
                 f"{self.launch.network}, published {describe_published(self.launch.published)}")
        self.say(f"logs: {self.launch.plant_log}, {self.launch.core_log}")
        self._logs = self.docker.spawn(["logs", "--follow", self.launch.container], stdout=subprocess.PIPE)
        threading.Thread(target=self._read_lines, name="rby1-sim-logs", daemon=True).start()

    def _start_renderer(self) -> None:
        """The renderer container of a --split-renderer session; it waits in the session for the layout file."""
        renderer = self.launch.renderer
        if renderer is None:
            return
        result = self.docker.call(*self.launch.renderer_run_args(launcher=self._record))
        if result.returncode != 0:
            raise ConfigError(f"docker run of the renderer failed: {last_line(result)}")
        self._started_renderer = True
        # As for the session container: a killed run must not leave the renderer holding the GPU.
        self._renderer_watchdog = self.docker.spawn_tied(self.launch.renderer_watchdog_args())
        after = ("the session goes on without it" if renderer.keep_running else "the session ends with it")
        self.say(f"renderer {renderer.container} started ({renderer.mode}, {renderer.render_hz:g} Hz); when it "
                 f"ends, {after}; log: {self.launch.renderer_log}")
        log = self.launch.renderer_log.open("a", encoding="utf-8")
        try:
            self._renderer_logs = self.docker.spawn(["logs", "--follow", renderer.container], stdout=log)
        finally:
            log.close()  # the child holds its own descriptor

    def _renderer_ended(self) -> int | None:
        """The renderer's exit code once its container has ended (its log follower returned), else None."""
        follower = self._renderer_logs
        if follower is None or follower.poll() is None:
            return None
        self._renderer_logs = None
        assert self.launch.renderer is not None
        result = self.docker.call("container", "inspect", "--format", "{{.State.ExitCode}}",
                                  self.launch.renderer.container)
        try:
            return int(result.stdout.strip())
        except ValueError:
            return int(ExitCode.PEER_LOST)

    def _read_lines(self) -> None:
        assert self._logs is not None and self._logs.stdout is not None
        try:
            for line in self._logs.stdout:
                self._lines.put(line)
        finally:
            self._lines.put(None)

    # --- watching --------------------------------------------------------------------------------------------------

    def _supervise(self) -> int:
        progress = _Progress()
        # Extended while the plant reports that a first start still compiles GPU code.
        self._ready_deadline = ReadyDeadline(self.machine.clock(), self.ready_timeout)
        next_probe = 0.0
        logs_ended = False
        # Line-buffered: rby1-sim reset and users tail plant.log while the session runs.
        with self.launch.plant_log.open("a", encoding="utf-8", buffering=1) as plant_log:
            # plant.log keeps earlier runs of the name: readers of this run's lines start after this one.
            plant_log.write(f"{diagnostics.RUN_START_MARKER} {self.launch.container}\n")
            while True:
                logs_ended |= self._drain(plant_log, progress)
                if self._signal is None and self.launch.stop_file.exists():
                    self.say("rby1-sim stop asked to end the session")
                    # The same end as TERM, exit 143, on every host (docs/cli.md, stop).
                    self._signal = int(signal.SIGTERM)
                if self._signal is not None:
                    self.say(f"{signal.Signals(self._signal).name}: stopping the session")
                    return SIGNAL_EXIT.get(self._signal, 128 + self._signal)
                if self.launch.core_restart_request_file.exists():
                    self._on_restart_request(progress.ready)
                if logs_ended:
                    return self._container_ended(progress)
                renderer_code = self._renderer_ended()
                if renderer_code is not None:
                    if not self.launch.renderer.keep_running:
                        self.say(f"the renderer exited with {renderer_code} (its window was closed, or see "
                                 f"{self.launch.renderer_log}); stopping the session")
                        return renderer_code
                    self.say(f"the renderer exited with {renderer_code}; physics and Core keep running "
                             f"(--keep-running-without-viewer): stop the session with {_stop_hint(self.launch)}")
                if self._core is not None and self._core.poll() is not None:
                    if not self._container_running(self.launch.container):
                        # The plant ended the session (a FAULT it held, exit 5): docker exec of Core ends with the
                        # container, and the code that says why is the plant's.
                        logs_ended |= self._drain(plant_log, progress)
                        return self._container_ended(progress)
                    code = self._core.returncode or int(ExitCode.PEER_LOST)
                    self.say(f"Core (app_main) exited with {self._core.returncode}; stopping the session "
                             f"(see {self.launch.core_log})")
                    return code
                if progress.plant_waiting and self._core is None:
                    self._start_core()
                if progress.linked and not progress.ready and self.machine.clock() >= next_probe:
                    next_probe = self.machine.clock() + GRPC_PROBE_INTERVAL_S
                    if self.docker.call(*self.launch.grpc_probe_args()).returncode == 0:
                        self._write_ready(progress.linked)
                        progress.ready = True
                        self._start_companion()
                self._watch_companion()
                if progress.relinked is not None:
                    self._write_ready(progress.relinked, announce=False)
                    progress.linked, progress.relinked = progress.relinked, None
                    self._close_restart(int(progress.linked.group("epoch")))
                if not progress.ready and self._ready_deadline.expired(self.machine.clock()):
                    why = self._ready_deadline.explain(self.machine.clock(), "--ready-timeout")
                    self.say(f"the session {why}; see {self.launch.plant_log}")
                    return int(ExitCode.PEER_LOST)
                self.machine.sleep(POLL_S)

    def _drain(self, plant_log: TextIO, progress: _Progress) -> bool:
        """Copy the plant's new output to the terminal and the log; True once the output has ended."""
        while True:
            try:
                line = self._lines.get_nowait()
            except queue.Empty:
                return False
            if line is None:
                return True
            _to_terminal(self.out, line)
            plant_log.write(line)
            if not progress.ready and self._ready_deadline.on_plant_line(line, self.machine.clock()):
                self.say(f"Isaac Sim compiles GPU code (first start): waiting longer than --ready-timeout "
                         f"({self.ready_timeout:g} s) while it makes progress, at most "
                         f"{self._ready_deadline.limit_s:g} s")
            self._physics_dynamics = dynamics_of_line(line) or self._physics_dynamics
            if PLANT_WAITING_MARKER in line:
                progress.plant_waiting = True
            if match := _LINKED.search(line):
                # The latest link counts: ready.json names the epoch the plant runs now, and rby1-sim reset waits
                # for a new one there.
                if progress.ready:
                    progress.relinked = match
                else:
                    progress.linked = match

    def _start_companion(self) -> None:
        if self.companion is not None:
            self.say(f"starting {self.companion.name}")
            self._companion_process = self.docker.spawn(self.companion.arguments(self.launch), stdout=None)

    def _watch_companion(self) -> None:
        """Say once how the companion ended."""
        process = self._companion_process
        if process is None or process.poll() is None:
            return
        self._companion_process = None
        self.say(f"{self.companion.name} ended with exit code {process.returncode}; the session keeps running "
                 "(Ctrl-C stops it)")

    def _start_core(self) -> None:
        self.say("the plant waits for Core: starting app_main in the session container")
        self._spawn_core()

    def _spawn_core(self) -> None:
        log = self.launch.core_log.open("a", encoding="utf-8")
        try:
            self._core = self.docker.spawn(self._core_args, stdout=log)
        finally:
            log.close()  # the child holds its own descriptor

    # --- core restart (rby1-sim core restart) ------------------------------------------------------------------------

    def _on_restart_request(self, ready: bool) -> None:
        """A ``core-restart.request`` is there: the open restart's own (still waiting for the link), or a new one.

        The request file is the lock ``rby1-sim core restart`` takes (exclusive create), so it stays while the
        restart is open: a second restart then is refused instead of stopping a Core the first one waits for. A
        command that gives up withdraws its request; a new one may follow before the late link arrives.
        """
        launch = self.launch
        request = core_restart.read_request(launch.core_restart_request_file)
        if request is None:
            launch.core_restart_request_file.unlink(missing_ok=True)
            self.say(f"ignored an unreadable {launch.core_restart_request_file.name}")
            return
        if self._open_restart is not None and self._open_restart.id == request.id:
            return
        self._open_restart = None
        self._restart_core(request, ready)

    def _close_restart(self, epoch: int) -> None:
        """The plant linked again: the open restart is done; its request no longer holds the lock."""
        if self._open_restart is None:
            return
        launch = self.launch
        state = replace(self._open_restart, phase=core_restart.Phase.LINKED,
                        message=f"{self._open_restart.message}; the plant linked at epoch {epoch}")
        core_restart.write_state(launch.core_restart_state_file, state)
        current = core_restart.read_request(launch.core_restart_request_file)
        if current is not None and current.id == state.id:
            launch.core_restart_request_file.unlink(missing_ok=True)
        self._open_restart = None

    def _restart_core(self, request: core_restart.RestartRequest, ready: bool) -> None:
        """Answer ``request``: stop Core, start it again; the plant relinks with epoch + 1.

        Runs inside the supervision loop, so no Core exit in between is taken for the end of the session.
        """
        launch = self.launch

        def answer(phase: str, message: str, **fields) -> core_restart.RestartState:
            state = core_restart.RestartState(request.id, phase, message, **fields)
            core_restart.write_state(launch.core_restart_state_file, state)
            if phase == core_restart.Phase.FAILED:
                launch.core_restart_request_file.unlink(missing_ok=True)  # nothing is open
            return state

        if not ready or self._core is None or self._core.poll() is not None:
            answer(core_restart.Phase.FAILED, "the session is not ready yet: Core has not linked with the plant")
            return
        control = request.control_json or "the control JSON it ran"
        self.say(f"rby1-sim core restart: stopping Core (app_main); the new one runs {control}")
        previous = self._stop_core()
        if previous is None:
            answer(core_restart.Phase.FAILED, f"Core did not end within {CORE_STOP_GRACE_S + CORE_KILL_GRACE_S:g} s "
                                              "of INT and KILL; it was left running")
            return
        if request.control_json is not None:
            self._core_args = launch.core_exec_args(request.control_json)
        with launch.core_log.open("a", encoding="utf-8") as log:
            log.write(f"[rby1-sim] core restart {request.id}: Core ended with {previous}; starting "
                      f"{' '.join(self._core_args[self._core_args.index('./app_main'):])}\n")
            offset = log.tell()
        self._spawn_core()
        self._open_restart = answer(core_restart.Phase.STARTED, f"Core ended with {previous} and was started again",
                                    core_log_offset=offset, previous_exit=previous)

    def _stop_core(self) -> int | None:
        """INT to Core, KILL if it does not end; its exit code, None when it still runs."""
        assert self._core is not None
        for signal_name, grace in (("INT", CORE_STOP_GRACE_S), ("KILL", CORE_KILL_GRACE_S)):
            result = self.docker.call(*self.launch.core_signal_args(signal_name))
            if result.returncode != 0:
                self.say(f"signalling Core failed: {last_line(result)}")
            deadline = self.machine.clock() + grace
            while self._core.poll() is None and self.machine.clock() < deadline:
                self.machine.sleep(POLL_S)
            if self._core.poll() is not None:
                return self._core.returncode
        return None

    def _write_ready(self, linked: re.Match, announce: bool = True) -> None:
        if announce:
            self._ready_at = self.machine.now()
        document = self.launch.ready_document(pid=self.machine.pid, image=self.image_info,
                                              epoch=int(linked.group("epoch")), core_version=linked.group("version"),
                                              started_at=self._ready_at or self.machine.now(),
                                              physics_dynamics=self._physics_dynamics)
        temporary = self.launch.ready_file.with_name(".ready.json.tmp")
        temporary.write_text(json.dumps(document, indent=2) + "\n", encoding="utf-8")
        os.replace(temporary, self.launch.ready_file)
        if announce:
            address = self.launch.sdk_port.host_address
            published = "" if address == document["endpoint"] else f", published on {address}"
            self.say(f"ready: SDK {document['endpoint']}{published} (session {self.launch.session!r}, "
                     f"{self.launch.ready_file}); Ctrl-C stops the session")
        else:
            self.say(f"linked again at epoch {document['epoch']} (ready.json updated)")

    def _container_ended(self, progress: _Progress) -> int:
        result = self.docker.call("container", "inspect", "--format", "{{.State.ExitCode}}", self.launch.container)
        try:
            code = int(result.stdout.strip())
        except ValueError:
            code = int(ExitCode.PEER_LOST)
        if code == 0 and not progress.ready:
            # A plant that ends without an error before it was ready still leaves nothing to drive.
            code = int(ExitCode.PEER_LOST)
        self.say(f"the plant exited with {code}")
        return code

    # --- teardown --------------------------------------------------------------------------------------------------

    def _cleanup(self) -> None:
        launch = self.launch
        if self._prepared:
            launch.ready_file.unlink(missing_ok=True)
        if self._started_renderer:
            # First: it lives in the session container's network namespace.
            assert launch.renderer is not None
            self.docker.call("stop", "--time", str(STOP_TIMEOUT_S), launch.renderer.container)
            self.docker.call("rm", "--force", launch.renderer.container)
        if self._started_container:
            # docker stop sends TERM to the entry point, which hands it to the plant; Core goes with the container.
            self.docker.call("stop", "--time", str(STOP_TIMEOUT_S), launch.container)
            self.docker.call("rm", "--force", launch.container)
        if self._created_run_volume:
            assert launch.run_volume is not None
            self.docker.call("volume", "rm", launch.run_volume.name)
        for process in (self._core, self._logs, self._watchdog, self._renderer_logs, self._renderer_watchdog,
                        self._companion_process):
            if process is not None and process.poll() is None:
                process.terminate()
                with suppress(Exception):
                    process.wait(timeout=5)
        if self._created_network:
            self.docker.call("network", "rm", launch.network)
        for lock in self._locks:
            lock.release()
        if self._prepared:
            launch.cookie_file.unlink(missing_ok=True)
            launch.stop_file.unlink(missing_ok=True)
            launch.core_restart_request_file.unlink(missing_ok=True)
            launch.core_restart_state_file.unlink(missing_ok=True)
            # Last: until here, rby1-sim stop in another terminal waits for this process instead of cleaning up.
            launch.runner_file.unlink(missing_ok=True)

    def _docker_ok(self, args: list[str], what: str) -> None:
        result = self.docker.call(*args)
        if result.returncode != 0:
            raise ConfigError(f"{what}: {last_line(result)}")

    # --- signals ---------------------------------------------------------------------------------------------------

    def _install_signal_handlers(self) -> dict[int, object]:
        if not self.machine.install_signals:
            return {}
        previous = {}
        for number in SIGNAL_EXIT:
            previous[number] = signal.signal(number, self._on_signal)
        return previous

    def _restore_signal_handlers(self, previous: dict[int, object]) -> None:
        for number, handler in previous.items():
            signal.signal(number, handler)

    def _on_signal(self, number: int, _frame) -> None:
        if self._signal is None:
            self._signal = number


def _stop_hint(launch: SessionLaunch) -> str:
    return "rby1-sim stop" if launch.session == DEFAULT_SESSION else f"rby1-sim stop --session {launch.session}"


def _to_terminal(stream: TextIO, text: str) -> None:
    # After HUP the terminal is gone and writes fail (EIO); the session must still reach its cleanup.
    with suppress(OSError, ValueError):
        stream.write(text)
        stream.flush()


def read_ready(path: Path) -> dict | None:
    """A session's ready.json, None when the session is not ready (for clients; status uses the same reader)."""
    return sessions.read_ready(path)
