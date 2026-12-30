# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Start and stop the three SIL plants, each behind one gRPC port on 127.0.0.1 (P4.07).

Strategy pattern: ``three_plant.py`` drives every plant through the same :class:`Plant` interface (``start`` gives
the SDK endpoint, ``stop`` collects the logs and removes everything the plant created), so adding an engine is one
class and the scenario code never asks which plant it talks to.

- :class:`CoreSimPlant` (a): ``app_main sim --headless`` (Core's built-in MuJoCo, internal lockstep) from the
  MuJoCo engine image, in a container of its own on a bridge network of its own. Core sim mode has no
  ``rby1-sim`` session, so this class does what a session does for it: DEC-18 port lock, kernel socket check,
  publish only ``127.0.0.1:<port>`` -> Core's 50051.
- :class:`SessionPlant` (b, c): ``rby1-sim run`` with ``--engine mujoco`` (Python MuJoCo plant + Core isaac torque
  mode) or ``--engine isaac``, i.e. the user's own path; it takes the port lock, publishes the SDK port and
  writes ready.json. Its state directory goes under the SIL output directory (``XDG_STATE_HOME``). It runs through
  ``session_shim.py``, which lets the session take control overrides while release.toml pins a 0.12.0 Core.
"""
from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import time
from abc import ABC, abstractmethod
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path

from rby1_sim.cli import host
from rby1_sim.common.compile_wait import launcher_hang_limit_s
from rby1_sim.common.errors import ConfigError, PeerLostError

SDK_HOST = "127.0.0.1"
CORE_APP_DIR = "/opt/rby1/core/app"  # DEC-10: Core's <exe_dir> in the engine images
CONTAINER_SDK_PORT = 50051  # Core's fixed gRPC port inside a container
SESSION_SHIM = Path(__file__).resolve().parent / "session_shim.py"


@dataclass(frozen=True)
class PlantSpec:
    """What one plant runs: its key in the report (``a``/``b``/``c``), a description, image and host port."""

    key: str
    description: str
    image: str
    port: int
    control_overrides: tuple[str, ...] = ()  # merge patches for the plant and Core
    core_overrides: tuple[str, ...] = ()  # merge patches for Core only (sessions; Core-side keys)
    extra_args: tuple[str, ...] = ()


@dataclass
class Docker:
    """The docker command line, so the tests can record what would run."""

    argv: Sequence[str] = ("docker",)
    runner: object = field(default=subprocess.run)

    def __call__(self, *args: str, check: bool = True, capture: bool = True) -> subprocess.CompletedProcess:
        try:
            result = self.runner([*self.argv, *args], capture_output=capture, text=True, check=False)
        except FileNotFoundError:
            raise ConfigError(f"{self.argv[0]} is not installed") from None
        if check and result.returncode != 0:
            raise ConfigError(f"docker {args[0]} failed ({result.returncode}): {(result.stderr or '').strip()}")
        return result

    def running(self, container: str) -> bool:
        result = self(*("inspect", "--format", "{{.State.Running}}", container), check=False)
        return result.returncode == 0 and result.stdout.strip() == "true"


class Plant(ABC):
    def __init__(self, spec: PlantSpec, log_dir: Path) -> None:
        self.spec = spec
        self.log_dir = log_dir

    @property
    def endpoint(self) -> str:
        return f"{SDK_HOST}:{self.spec.port}"

    @abstractmethod
    def start(self) -> str:
        """Start the plant; return its SDK endpoint once Core is expected to answer there."""

    @abstractmethod
    def stop(self) -> dict:
        """Stop it, keep its logs under ``log_dir``, remove what it created; return exit codes and log paths."""

    @abstractmethod
    def alive(self) -> bool:
        """Whether the plant still runs (a plant that died mid-run is reported as lost, exit 5)."""

    def __enter__(self) -> Plant:
        return self

    def __exit__(self, *exc) -> None:
        self.stop()


class CoreSimPlant(Plant):
    """(a) Core sim mode, internal lockstep, wall-clock paced (``--realtime``, Core's default)."""

    def __init__(self, spec: PlantSpec, log_dir: Path, *, docker: Docker | None = None,
                 environ: Mapping[str, str] = os.environ, name_suffix: str | None = None) -> None:
        super().__init__(spec, log_dir)
        self._docker = docker or Docker()
        suffix = name_suffix or str(os.getpid())
        self.container = f"rby1-sil-{spec.key}-{suffix}"
        self.network = self.container
        self._lock = host.PortLock(host.port_lock_root(environ), host.Port(spec.port, "tcp"),
                                   container=self.container, container_running=self._docker.running)
        self._started = False

    def run_argv(self) -> list[str]:
        overrides = [argument for text in self.spec.control_overrides for argument in ("--control-override", text)]
        return ["run", "-d", "--name", self.container, "--network", self.network,
                "--publish", f"{SDK_HOST}:{self.spec.port}:{CONTAINER_SDK_PORT}", "--ulimit", "rtprio=10",
                "--entrypoint", f"{CORE_APP_DIR}/app_main", "--env", f"LD_LIBRARY_PATH={CORE_APP_DIR}",
                "--env", "RBY1_HOME=/tmp/rby1", "--workdir", CORE_APP_DIR, self.spec.image,
                "sim", "--headless", *overrides, *self.spec.extra_args]

    def start(self) -> str:
        self._lock.acquire()
        busy = host.ports_in_use([host.Port(self.spec.port, "tcp")])
        if busy:
            self._lock.release()
            raise ConfigError(f"port {self.spec.port} is already bound on this host (ss -tln); choose another")
        self._started = True
        self._docker("network", "create", self.network)
        self._docker(*self.run_argv())
        return self.endpoint

    def alive(self) -> bool:
        return self._docker.running(self.container)

    def stop(self) -> dict:
        if not self._started:
            return {}
        self._started = False
        self.log_dir.mkdir(parents=True, exist_ok=True)
        log = self.log_dir / f"{self.container}.core.log"
        try:
            # TERM first: app_main's INT handler is the known SIGSEGV-on-exit path (pre-existing Core defect).
            self._docker("stop", "--time", "5", self.container, check=False)
            logs = self._docker("logs", self.container, check=False)
            log.write_text((logs.stdout or "") + (logs.stderr or ""), encoding="utf-8")
            state = self._docker("inspect", "--format", "{{.State.ExitCode}}", self.container, check=False)
            exit_code = int(state.stdout.strip()) if state.returncode == 0 and state.stdout.strip() else None
        finally:
            self._docker("rm", "-f", self.container, check=False)
            self._docker("network", "rm", self.network, check=False)
            self._lock.release()
        return {"core_exit": exit_code, "core_log": str(log)}


class SessionPlant(Plant):
    """(b, c) One ``rby1-sim run`` session in the foreground of a child process."""

    def __init__(self, spec: PlantSpec, log_dir: Path, *, engine: str, model: str, ready_timeout_s: float,
                 environ: Mapping[str, str] = os.environ, accept_nvidia_eula: bool = False,
                 session: str | None = None, python: str = sys.executable) -> None:
        super().__init__(spec, log_dir)
        self.engine = engine
        self.model = model
        self.session = session or f"sil-{spec.key}"
        self.ready_timeout_s = ready_timeout_s
        # Session files and the NVIDIA consent record (DEC-45) stay in the SIL output, not in the user's dirs.
        self._environ = {**environ, "XDG_STATE_HOME": str(log_dir / "state"), "XDG_CONFIG_HOME": str(log_dir / "config")}
        self._accept_eula = accept_nvidia_eula
        self._python = python
        self._process: subprocess.Popen | None = None
        self._output = None

    @property
    def state_dir(self) -> Path:
        return Path(self._environ["XDG_STATE_HOME"]) / "rby1-sim" / self.session

    def run_argv(self) -> list[str]:
        overrides = [argument for text in self.spec.control_overrides for argument in ("--control-override", text)]
        eula = ["--accept-nvidia-eula"] if self._accept_eula and self.engine == "isaac" else []
        core = [argument for text in self.spec.core_overrides for argument in ("--core-override", text)]
        return [self._python, str(SESSION_SHIM), *core, "--", "run", "--engine", self.engine, "--model", self.model,
                "--image", self.spec.image, "--session", self.session, "--sdk-port", str(self.spec.port),
                "--headless", "--no-sim-gripper", "--ready-timeout", f"{self.ready_timeout_s:g}", *eula,
                *overrides, *self.spec.extra_args]

    def start(self) -> str:
        self.log_dir.mkdir(parents=True, exist_ok=True)
        ready = self.state_dir / "ready.json"
        self._output = (self.log_dir / f"{self.session}.run.log").open("w", encoding="utf-8")
        self._process = subprocess.Popen(self.run_argv(), env=self._environ, stdout=self._output,
                                         stderr=subprocess.STDOUT)
        limit_s = launcher_hang_limit_s(self.ready_timeout_s)
        deadline = time.monotonic() + limit_s
        while not ready.is_file():
            code = self._process.poll()
            if code is not None:
                raise PeerLostError(f"rby1-sim run of plant {self.spec.key} exited {code} before it was ready "
                                    f"(log {self._output.name})")
            if time.monotonic() > deadline:
                raise PeerLostError(f"plant {self.spec.key} was neither ready nor ended within {limit_s:.0f} s")
            time.sleep(0.5)
        document = json.loads(ready.read_text(encoding="utf-8"))
        if document.get("endpoint") != self.endpoint:
            raise ConfigError(f"plant {self.spec.key}: ready.json names {document.get('endpoint')}, not "
                              f"{self.endpoint}")
        return self.endpoint

    def alive(self) -> bool:
        return self._process is not None and self._process.poll() is None

    def stop(self) -> dict:
        if self._process is None:
            return {}
        process, self._process = self._process, None
        if process.poll() is None:
            process.send_signal(signal.SIGINT)  # rby1-sim run removes its container, network and locks on INT
            try:
                process.wait(timeout=90)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        self._output.close()
        logs = {name: str(self.state_dir / f"{name}.log") for name in ("plant", "core")
                if (self.state_dir / f"{name}.log").is_file()}
        return {"run_exit": process.returncode, "run_log": self._output.name, **logs}
