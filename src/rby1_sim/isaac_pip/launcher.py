# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Run a pip session (P5.07, experimental): Core's container and network, then the plant on the host, until either
ends; then remove everything the session created.

The order matters for what a failure leaves behind: the DEC-18 port locks come first and go last, so no other
session takes the ports while Docker objects of this one may still exist.

Exit codes (DEC-08), as ``rby1-sim run`` reports a session: the plant's own code when it ended the session (5 when it
ended with 0 before it was ready); Core's code when Core ended it (5 when Core ended with 0); 5 when the session
was not ready within the ready timeout; 130, 143 or 129 after INT, TERM or HUP; 3 when Docker could not create
something.
"""
from __future__ import annotations

import enum
import ipaddress
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from collections.abc import Callable, Mapping, Sequence
from contextlib import suppress
from dataclasses import dataclass, field
from pathlib import Path
from typing import IO, TextIO

from rby1_sim.cli import host
from rby1_sim.cli.docker import DockerCli, Process, last_line
from rby1_sim.common.compile_wait import ReadyDeadline
from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError, SimError
from rby1_sim.isaac_pip.plan import CONTAINER_SDK_PORT, PipSession, container_name, files_container_name

__all__ = ["Machine", "PlantKind", "PipSessionRunner", "remove_session"]

# What CoreLink prints once Core acknowledged the plant (the same line rby1-sim run waits for).
LINKED = re.compile(r"\[CoreLink\] linked with rby1 core (?P<version>\S+) \(epoch (?P<epoch>\d+)")
PLANT_STOP_TIMEOUT_S = 30.0  # Kit's shutdown, as rby1-sim run gives the plant
DEFAULT_READY_TIMEOUT_S = 900.0  # the first start of Kit fetches extensions and compiles shaders
_POLL_S = 0.1
_CORE_POLL_S = 1.0
# Core may link the plant before its gRPC server listens (it builds the server after the app), so readiness is
# probed until it holds, at the interval rby1-sim run uses.
_GRPC_PROBE_S = 1.0
_LOG = "[rby1-sim pip]"
_STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)


class CoreEndedError(SimError):
    """Core's container ended before the session could use it; the exit code is Core's when DEC-08 knows it."""

    exit_code = ExitCode.PEER_LOST


class PlantKind(enum.Enum):
    """What runs on the host side of the link."""

    ISAAC = "isaac"  # the Isaac Sim plant from the pip install
    LINK_PROBE = "link-probe"  # rby1_sim.isaac_pip.link_probe: the link without an engine


def _term_when_parent_dies() -> None:
    """In the plant, before exec: TERM when this launcher dies without its cleanup (SIGKILL, a crash), so a plant
    never keeps the GPU for a session nobody supervises. Linux only, like the pip path."""
    import ctypes

    pr_set_pdeathsig = 1  # linux/prctl.h
    ctypes.CDLL(None, use_errno=True).prctl(pr_set_pdeathsig, signal.SIGTERM, 0, 0, 0)


def _spawn_plant(argv: Sequence[str], env: Mapping[str, str], log: IO[str]) -> subprocess.Popen:
    # Own session: Ctrl-C reaches this process only, which stops the plant itself (TERM, then Kit's shutdown).
    # Output goes to a file, never to a pipe this process reads: a slow reader must not stall the 2 ms loop.
    return subprocess.Popen(list(argv), env=dict(env), stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                            start_new_session=True, preexec_fn=_term_when_parent_dies)


@dataclass
class Machine:
    """What a run touches besides Docker; tests replace it."""

    environ: Mapping[str, str] = field(default_factory=lambda: dict(os.environ))
    python: str = sys.executable
    clock: Callable[[], float] = time.monotonic
    sleep: Callable[[float], None] = time.sleep
    spawn_plant: Callable[[Sequence[str], Mapping[str, str], IO[str]], subprocess.Popen] = _spawn_plant
    read_proc: Callable[[str], str] | None = None  # /proc/net tables for host.ports_in_use

    @property
    def lock_root(self) -> Path:
        return host.port_lock_root(self.environ)


class _StopSignals:
    """INT, TERM and HUP set a flag the supervision loop reads; the loop stops the session in order."""

    def __init__(self) -> None:
        self.received: int | None = None
        self._previous: dict[int, object] = {}

    def install(self) -> None:
        for signum in _STOP_SIGNALS:
            with suppress(ValueError):  # not the main thread (tests): no handler, no signal
                self._previous[signum] = signal.signal(signum, self._handle)

    def restore(self) -> None:
        for signum, handler in self._previous.items():
            signal.signal(signum, handler)

    def _handle(self, signum, _frame) -> None:
        self.received = signum


class PipSessionRunner:
    """Start, supervise and remove one pip session (:class:`PipSession`)."""

    def __init__(self, session: PipSession, plant: PlantKind, docker: DockerCli, machine: Machine, *,
                 plant_env: Mapping[str, str], out: TextIO = sys.stdout, err: TextIO = sys.stderr,
                 ready_timeout_s: float = DEFAULT_READY_TIMEOUT_S, probe_duration_s: float = 60.0):
        self.session = session
        self.plant = plant
        self.docker = docker
        self.machine = machine
        self.plant_env = dict(plant_env)
        self.out, self.err = out, err
        self.ready_timeout_s = ready_timeout_s
        self.probe_duration_s = probe_duration_s
        self.gateway: str | None = None
        self.core_address: str | None = None
        self._locks: list[host.PortLock] = []
        self._created: list[tuple[str, ...]] = []  # docker rm commands, in creation order
        self._log_follower: Process | None = None
        self._core_log: IO[str] | None = None
        self._plant: subprocess.Popen | None = None
        self._plant_log: IO[str] | None = None
        self._linked = False  # the plant printed LINKED; the line does not repeat, so it is remembered
        self._ready = False
        self._ready_deadline = ReadyDeadline(machine.clock(), ready_timeout_s)  # counted from _supervise on

    # --- paths ---------------------------------------------------------------------------------------------------

    @property
    def plant_log(self) -> Path:
        return self.session.state_dir / "plant.log"

    @property
    def plant_pid_file(self) -> Path:
        return self.session.state_dir / "plant.pid"

    # --- run -----------------------------------------------------------------------------------------------------

    def run(self) -> int:
        stop = _StopSignals()
        stop.install()
        try:
            self._start()
            return self._supervise(stop)
        finally:
            self._remove()
            stop.restore()

    def _start(self) -> None:
        session, docker = self.session, self.docker
        if docker.call("container", "inspect", session.container).returncode == 0:
            raise ConfigError(f"pip session {session.name!r} is already running (container {session.container}); "
                              f"stop it with: python -m rby1_sim.isaac_pip stop --session {session.name}")
        busy = host.ports_in_use(session.bound_ports, self.machine.read_proc)
        if busy:
            raise ConfigError(f"host port {', '.join(map(str, busy))} is in use; give the session other ports "
                              "(--sdk-port, --state-port, --cmd-port), or remove what a killed run of it left with: "
                              f"python -m rby1_sim.isaac_pip stop --session {session.name}")
        for port in session.locked_ports:
            lock = host.PortLock(self.machine.lock_root, port, container=session.container,
                                 container_running=self._container_running)
            lock.acquire()
            self._locks.append(lock)

        host.prepare_state_dir(session.state_dir)
        shutil.rmtree(session.core_dir, ignore_errors=True)  # a copy of another image's install must not linger
        session.run_dir.mkdir(parents=True, exist_ok=True)
        # Not every run writes these (the default loop writes neither), so an old one would read as this run's.
        for report in (session.physics_status, session.probe_report):
            report.unlink(missing_ok=True)
        self._copy_core_files()

        self._docker("create the session network", *session.network_create_args())
        self._created.append(("network", "rm", session.network))
        self.gateway = self._gateway()
        self._docker("start Core", *session.core_run_args(self.gateway))
        self._created.append(("container", "rm", "--force", session.container))
        self.core_address = self._core_address()
        self._core_log = session.core_log.open("w", encoding="utf-8")
        self._log_follower = docker.spawn(["logs", "--follow", session.container], self._core_log)
        self.say(f"Core {session.image.ref} in {session.container} at {self.core_address} (network "
                 f"{session.network}, gateway {self.gateway}); SDK on {session.endpoint}")

        host.write_private_file(session.profile_file, session.profile_text())
        argv = self._plant_argv()
        self._plant_log = self.plant_log.open("w", encoding="utf-8")
        self._plant = self.machine.spawn_plant(argv, self.plant_env, self._plant_log)
        host.write_private_file(self.plant_pid_file, f"{self._plant.pid}\n")
        self.say(f"plant ({self.plant.value}) started, pid {self._plant.pid}: {' '.join(argv)}")

    def _plant_argv(self) -> list[str]:
        session, python = self.session, self.machine.python
        if self.plant is PlantKind.ISAAC:
            return session.plant_argv(python, self.core_address, self.gateway)
        model = session.image.model
        return [python, "-m", "rby1_sim.isaac_pip.link_probe", "--model", f"{model.robot}_{model.version}",
                "--core-dir", str(session.core_dir), "--state-ip", self.core_address,
                "--state-port", str(session.state_port), "--cmd-port", str(session.cmd_port),
                "--cmd-bind", self.gateway, "--duration-s", f"{self.probe_duration_s:g}",
                "--report", str(session.probe_report)]

    def _supervise(self, stop: _StopSignals) -> int:
        clock = self.machine.clock
        self._ready_deadline = ReadyDeadline(clock(), self.ready_timeout_s)
        next_core_check = clock()
        next_grpc_probe = clock()
        pending = ""
        with self.plant_log.open("r", encoding="utf-8", errors="replace") as log:
            while True:
                pending = self._echo(log, pending)
                code = self._plant.poll()
                if code is not None:
                    self._echo(log, pending)
                    return self._plant_ended(code)
                if stop.received is not None:
                    self.say(f"{signal.Signals(stop.received).name}: stopping the session")
                    return 128 + stop.received
                if clock() >= next_core_check:
                    next_core_check = clock() + _CORE_POLL_S
                    core_code = self._core_exit_code()
                    if core_code is not None:
                        self.say(f"Core ended with {core_code}; log {self.session.core_log}")
                        return core_code or ExitCode.PEER_LOST
                if self._linked and not self._ready and clock() >= next_grpc_probe:
                    next_grpc_probe = clock() + _GRPC_PROBE_S
                    if self._core_accepts_grpc():
                        self._announce_ready()
                if not self._ready and self._ready_deadline.expired(clock()):
                    self.say(f"the session {self._ready_deadline.explain(clock(), '--ready-timeout')}")
                    return ExitCode.PEER_LOST
                self.machine.sleep(_POLL_S)

    def _echo(self, log: TextIO, pending: str) -> str:
        """Print the plant's new complete lines, and note when the plant has linked to Core.
        Returns the start of a line the plant has not finished writing yet."""
        while chunk := log.readline():
            pending += chunk
            if not pending.endswith("\n"):
                break  # the rest of the line comes with a later read
            line, pending = pending, ""
            self.out.write(line)
            self.out.flush()
            if self._ready_deadline.on_plant_line(line, self.machine.clock()):
                self.say("Isaac Sim compiles GPU code (first start): waiting longer than --ready-timeout while it "
                         "makes progress")
            if LINKED.search(line):
                self._linked = True
        return pending

    def _announce_ready(self) -> None:
        self._ready = True
        reset = f"; reset with: touch {self.session.reset_marker}" if self.plant is PlantKind.ISAAC else ""
        self.say(f"ready: connect the SDK to {self.session.endpoint}{reset}")

    def _plant_ended(self, code: int) -> int:
        self._plant = None
        if self.plant is PlantKind.LINK_PROBE and code == 0:
            self.say(f"link check report: {self.session.probe_report}")
            return 0
        if code == 0 and not self._ready:
            self.say("the plant ended with 0 before the session was ready")
            return ExitCode.PEER_LOST
        self.say(f"the plant ended with {code}; log {self.plant_log}")
        return code if code >= 0 else 128 - code

    # --- Docker --------------------------------------------------------------------------------------------------

    def _docker(self, what: str, *args: str) -> str:
        result = self.docker.call(*args)
        if result.returncode != 0:
            raise ConfigError(f"cannot {what}: {last_line(result)}")
        return result.stdout

    def _copy_core_files(self) -> None:
        session = self.session
        self.docker.call("container", "rm", "--force", session.files_container)  # one a killed run left
        self._docker("read Core's install from the image", *session.files_create_args())
        try:
            for source, destination in session.core_file_sources():
                destination.parent.mkdir(parents=True, exist_ok=True)
                self._docker(f"copy {source} out of {session.image.ref}", "container", "cp",
                             f"{session.files_container}:{source}", str(destination))
        finally:
            self.docker.call("container", "rm", "--force", session.files_container)

    def _gateway(self) -> str:
        addresses = self._docker("read the network gateway", *self.session.network_gateway_args()).split()
        ipv4 = [address for address in addresses if _is_ipv4(address)]
        if not ipv4:
            raise MismatchError(f"network {self.session.network} has no IPv4 gateway ({addresses}): the pip path "
                                "needs Docker's default IPv4 bridge driver")
        return ipv4[0]

    def _core_address(self) -> str:
        address = self._docker("read Core's address", *self.session.container_address_args()).strip()
        if _is_ipv4(address):
            return address
        code = self._core_exit_code()
        if code is not None:  # a container that has exited has no address: say why Core ended
            tail = self.docker.call("container", "logs", "--tail", "5", self.session.container)
            error = CoreEndedError(f"Core ended with {code} at startup: "
                                   f"{(tail.stdout + tail.stderr).strip() or '(no output)'}")
            error.exit_code = ExitCode(code) if code in ExitCode._value2member_map_ else ExitCode.PEER_LOST
            raise error
        raise MismatchError(f"Core's container has no IPv4 address on {self.session.network} ({address!r})")

    def _core_accepts_grpc(self) -> bool:
        probe = ["exec", self.session.container, "bash", "-c", f"exec 3<>/dev/tcp/127.0.0.1/{CONTAINER_SDK_PORT}"]
        return self.docker.call(*probe).returncode == 0

    def _core_exit_code(self) -> int | None:
        result = self.docker.call("container", "inspect", "--format", "{{.State.Running}} {{.State.ExitCode}}",
                                  self.session.container)
        if result.returncode != 0:
            return ExitCode.PEER_LOST  # removed under us
        running, _, code = result.stdout.strip().partition(" ")
        return None if running == "true" else int(code or ExitCode.PEER_LOST)

    def _container_running(self, name: str) -> bool:
        result = self.docker.call("container", "inspect", "--format", "{{.State.Running}}", name)
        return result.returncode == 0 and result.stdout.strip() == "true"

    # --- removal -------------------------------------------------------------------------------------------------

    def _remove(self) -> None:
        """Plant first (it may still send to Core), then Core, the network, the log follower and the locks."""
        if self._plant is not None:
            _stop_process(self._plant, PLANT_STOP_TIMEOUT_S)
            self._plant = None
        if self._plant_log is not None:
            self._plant_log.close()
        with suppress(FileNotFoundError):
            self.plant_pid_file.unlink()
        for command in reversed(self._created):
            result = self.docker.call(*command)
            if result.returncode != 0:
                self.say(f"could not remove ({' '.join(command)}): {last_line(result)}")
        if self._log_follower is not None:
            with suppress(OSError):
                self._log_follower.terminate()
            with suppress(subprocess.TimeoutExpired):
                self._log_follower.wait(timeout=5)
        if self._core_log is not None:
            self._core_log.close()
        for lock in reversed(self._locks):
            lock.release()

    def say(self, text: str) -> None:
        print(f"{_LOG} {text}", file=self.err, flush=True)


def remove_session(name: str, state_dir: Path, docker: DockerCli, machine: Machine,
                   say: Callable[[str], None]) -> int:
    """``stop``: what a run of session ``name`` left behind (it was killed, or runs in another terminal): the plant,
    Core's container, the network and the locks. Exit 0 also when nothing was left."""
    pid_file = state_dir / "plant.pid"
    with suppress(FileNotFoundError, ValueError):
        pid = int(pid_file.read_text(encoding="ascii"))
        if _is_session_plant(pid, state_dir):
            say(f"stopping the plant, pid {pid}")
            with suppress(ProcessLookupError):
                os.kill(pid, signal.SIGTERM)
        pid_file.unlink()
    container = container_name(name)
    for command in (("container", "rm", "--force", container),
                    ("container", "rm", "--force", files_container_name(name)), ("network", "rm", container)):
        result = docker.call(*command)
        # docker prints the name of what it removed; rm --force of a missing container succeeds silently.
        if result.returncode == 0 and result.stdout.strip():
            say(f"removed {command[0]} {command[-1]}")
    released = host.release_locks_of(machine.lock_root, container)
    if released:
        say(f"released the port locks {', '.join(map(str, released))}")
    return 0


def _is_session_plant(pid: int, state_dir: Path) -> bool:
    """Whether ``pid`` is still a plant of this session (its command line names the session directory), not a
    process that reuses the number."""
    try:
        cmdline = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
    except OSError:
        return False
    marker = str(state_dir).encode()
    return any(marker in argument for argument in cmdline)


def _stop_process(process: subprocess.Popen, timeout_s: float) -> None:
    if process.poll() is not None:
        return
    with suppress(ProcessLookupError):
        process.terminate()
    try:
        process.wait(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        with suppress(ProcessLookupError):
            process.kill()
        process.wait()


def _is_ipv4(text: str) -> bool:
    try:
        ipaddress.IPv4Address(text)
    except ValueError:
        return False
    return True

