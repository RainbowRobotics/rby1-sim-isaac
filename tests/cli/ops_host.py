# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""A host with sessions for the ``status``, ``stop`` and ``reset`` tests: docker objects, run processes, files."""
from __future__ import annotations

import json
import subprocess
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from pathlib import Path

from rby1_sim.cli import docker, host, sessions
from rby1_sim.cli.isolation import SESSION_LABEL


@dataclass
class SessionDocker:
    """docker as status/stop/reset see it: labelled containers and networks; records every call."""

    containers: dict[str, dict] = field(default_factory=dict)  # name -> {"status": ..., "session": ...}
    networks: dict[str, str] = field(default_factory=dict)  # name -> session label
    calls: list[list[str]] = field(default_factory=list)
    # exec argv (after the container name) -> handler returning a CompletedProcess
    on_exec: Callable[[list[str]], subprocess.CompletedProcess] | None = None
    refuse_rm: bool = False

    def add_session(self, name: str, status: str = "running", network: bool = True,
                    labels: dict[str, str] | None = None) -> None:
        self.containers[f"rby1-sim-{name}"] = {"status": status, "session": name, "labels": labels or {}}
        if network:
            self.networks[f"rby1-sim-{name}"] = name

    def capture(self, argv: Sequence[str]) -> subprocess.CompletedProcess:
        args = list(argv[1:])
        self.calls.append(args)

        def done(code: int = 0, out: str = "", err: str = "") -> subprocess.CompletedProcess:
            return subprocess.CompletedProcess(argv, code, out, err)

        match args:
            case ["container", "inspect", "--format", "{{json .}}", name]:
                if name not in self.containers:
                    return done(1, err=f"Error response from daemon: No such container: {name}")
                entry = self.containers[name]
                labels = {**entry.get("labels", {}), SESSION_LABEL: entry["session"]}
                return done(out=json.dumps({"State": {"Status": entry["status"]}, "Config": {"Labels": labels}}))
            case ["network", "inspect", name]:
                if name not in self.networks:
                    return done(1, err="network not found")
                return done(out=json.dumps([{"Labels": {SESSION_LABEL: self.networks[name]}, "Containers": {}}]))
            case ["container", "ls", "--all", "--filter", _, "--format", _]:
                return done(out="".join(f"{entry['session']}\n" for entry in self.containers.values()))
            case ["network", "ls", "--filter", _, "--format", _]:
                return done(out="".join(f"{label}\n" for label in self.networks.values()))
            case ["stop", "--time", _, name]:
                if name in self.containers:
                    self.containers[name]["status"] = "exited"
                return done()
            case ["rm", "--force", name]:
                if self.refuse_rm:
                    return done(1, err="Error response from daemon: cannot remove container")
                self.containers.pop(name, None)
                return done()
            case ["network", "rm", name]:
                self.networks.pop(name, None)
                return done()
            case ["exec", name, *rest]:
                if self.containers.get(name, {}).get("status") != "running":
                    return done(1, err=f"Error response from daemon: container {name} is not running")
                return self.on_exec(rest) if self.on_exec else done()
        return done()

    def cli(self) -> docker.DockerCli:
        def no_spawn(argv, stdout):
            raise AssertionError(f"status/stop/reset spawned {list(argv)}")

        return docker.DockerCli(capture=self.capture, spawner=no_spawn, tied_spawner=lambda argv: no_spawn(argv, None))


@dataclass
class Clock:
    now: float = 0.0
    # Called on every sleep: lets a test change the host while a command waits.
    on_sleep: Callable[[float], None] | None = None

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds
        if self.on_sleep:
            self.on_sleep(self.now)


@dataclass
class OpsWorld:
    """Session directories under ``tmp_path``, live run processes and docker."""

    tmp_path: Path
    docker: SessionDocker = field(default_factory=SessionDocker)
    live: set[int] = field(default_factory=set)
    clock: Clock = field(default_factory=Clock)
    # session -> what its run does once it sees stop.request (the run's cleanup), checked on every sleep
    on_stop_request: dict[str, Callable[[], None]] = field(default_factory=dict)
    # stop requests the runs have seen, in order
    stop_requests: list[str] = field(default_factory=list)

    @property
    def environ(self) -> dict[str, str]:
        return {"HOME": str(self.tmp_path), "XDG_STATE_HOME": str(self.tmp_path / "state"),
                "RBY1_SIM_PORT_LOCK_DIR": str(self.tmp_path / "locks")}

    def state_dir(self, name: str) -> Path:
        return host.state_dir(self.environ, name)

    def write_session(self, name: str, *, pid: int | None = 4242, ready: dict | None = None, alive: bool = True,
                      epoch: int = 1, headless: bool = True) -> Path:
        directory = self.state_dir(name)
        directory.mkdir(parents=True, exist_ok=True)
        if pid is not None:
            (directory / "runner.pid").write_text(host.RunnerRecord(pid, name, f"test:{pid}").render())
            if alive:
                self.live.add(pid)
        if ready is None:
            ready = {"format": "rby1.sim.ready", "format_version": "1.1", "session": name,
                     "endpoint": "127.0.0.1:50681", "epoch": epoch, "robot": {"model": "m", "version": "1.3"},
                     "image": {"ref": "engine:local"}, "headless": headless, "pid": pid,
                     "started_at": "2026-12-20T12:00:00Z"}
        if ready:
            (directory / "ready.json").write_text(json.dumps(ready))
        return directory

    def set_epoch(self, name: str, epoch: int) -> None:
        path = self.state_dir(name) / "ready.json"
        document = json.loads(path.read_text())
        document["epoch"] = epoch
        path.write_text(json.dumps(document))

    def runner_alive(self, record: host.RunnerRecord | None, session: str) -> bool:
        return host.runner_alive(record, session, probe=FakeProbe(self.live))

    def _sleep(self, seconds: float) -> None:
        self.clock.sleep(seconds)
        for name, action in list(self.on_stop_request.items()):
            if (self.state_dir(name) / "stop.request").exists():
                self.stop_requests.append(name)
                del self.on_stop_request[name]
                action()

    def ops(self) -> sessions.OpsHost:
        return sessions.OpsHost(environ=self.environ, docker=self.docker.cli(), runner_alive=self.runner_alive,
                                clock=self.clock, sleep=self._sleep)


@dataclass
class FakeProbe:
    """Processes by PID: the live ones started at ``test:<pid>`` unless ``started`` says otherwise."""

    live: set[int]
    started: dict[int, str | None] = field(default_factory=dict)

    def running(self, pid: int) -> bool:
        return pid in self.live

    def start_token(self, pid: int) -> str | None:
        if pid not in self.live:
            return None
        return self.started.get(pid, f"test:{pid}")
