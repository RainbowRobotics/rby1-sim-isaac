# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The pip session runner (P5.07) against a scripted docker and plant: order, exit codes and cleanup."""
from __future__ import annotations

import subprocess
from pathlib import Path, PurePosixPath

import pytest

from rby1_sim.cli import host
from rby1_sim.cli.docker import DockerCli
from rby1_sim.common.errors import ConfigError
from rby1_sim.isaac.physics_process import DEFAULT_STATUS_FILE
from rby1_sim.isaac_pip import launcher
from rby1_sim.isaac_pip.plan import CoreImage, PipSession
from rby1_sim.models import registry

LINKED = "[CoreLink] linked with rby1 core 0.12.0 (epoch 1, friction engine, servo model 0, protection on)\n"


class FakeDocker:
    """Answers the docker calls of a run; ``core_running`` and the exit code describe Core's container."""

    def __init__(self, *, exists=False, core_running=True, core_code=0, address="172.30.0.2", grpc_ok=True,
                 core_running_after: int | None = None, grpc_fails: int = 0):
        self.calls: list[list[str]] = []
        self.exists = exists
        self.core_running = core_running
        self.core_code = core_code
        self.address = address
        self.grpc_ok = grpc_ok
        self.grpc_fails = grpc_fails  # gRPC probes that fail before grpc_ok applies (Core not listening yet)
        self.core_running_after = core_running_after  # Core exits after this many state checks
        self._state_checks = 0
        self.spawned: list[list[str]] = []

    def capture(self, argv):
        args = list(argv[1:])
        self.calls.append(args)
        ok = subprocess.CompletedProcess(argv, 0, "", "")
        match args:
            case ["container", "inspect", "--format", fmt, _] if "State.Running" in fmt:
                self._state_checks += 1
                running = self.core_running and (self.core_running_after is None
                                                 or self._state_checks <= self.core_running_after)
                text = "true 0" if running else f"false {self.core_code}"
                return subprocess.CompletedProcess(argv, 0, text if "ExitCode" in fmt else text.split()[0], "")
            case ["container", "inspect", "--format", _, _]:
                return subprocess.CompletedProcess(argv, 0, self.address + "\n", "")
            case ["container", "inspect", _]:
                return subprocess.CompletedProcess(argv, 0 if self.exists else 1, "", "no such container")
            case ["network", "inspect", *_]:
                return subprocess.CompletedProcess(argv, 0, "172.30.0.1 \n", "")
            case ["exec", *_]:
                if self.grpc_fails > 0:
                    self.grpc_fails -= 1
                    return subprocess.CompletedProcess(argv, 1, "", "")
                return subprocess.CompletedProcess(argv, 0 if self.grpc_ok else 1, "", "")
            case ["container", "logs", *_]:
                return subprocess.CompletedProcess(argv, 0, "app_main: not implemented\n", "")
        return ok

    def spawn(self, argv, stdout):
        self.spawned.append(list(argv))
        return FakeProcess(polls_before_exit=None)

    def cli(self) -> DockerCli:
        return DockerCli(capture=self.capture, spawner=self.spawn)

    def commands(self, *prefix: str) -> list[list[str]]:
        return [call for call in self.calls if call[:len(prefix)] == list(prefix)]


class FakeProcess:
    """A plant (or a docker logs child): exits with ``code`` after ``polls_before_exit`` polls; None: never."""

    pid = 4242

    def __init__(self, polls_before_exit: int | None, code: int = 0):
        self._left = polls_before_exit
        self.code = code
        self.returncode: int | None = None
        self.terminated = False
        self.stdout = None

    def poll(self):
        if self.returncode is not None:
            return self.returncode
        if self._left is None:
            return None
        if self._left <= 0:
            self.returncode = self.code
            return self.code
        self._left -= 1
        return None

    def terminate(self):
        self.terminated = True
        self.returncode = -15

    def kill(self):
        self.returncode = -9

    def wait(self, timeout=None):
        return self.returncode if self.returncode is not None else 0


def make_machine(tmp_path: Path, plant: FakeProcess, lines: tuple[str, ...] = (LINKED,), argv_seen: list | None = None,
                 busy: str = "") -> launcher.Machine:
    clock = [0.0]

    def spawn_plant(argv, env, log):
        if argv_seen is not None:
            argv_seen.append((list(argv), dict(env)))
        log.write("".join(lines))
        log.flush()
        return plant

    def sleep(seconds):
        clock[0] += seconds

    tables = {"/proc/net/tcp": _table(busy), "/proc/net/tcp6": _table(""), "/proc/net/udp": _table(""),
              "/proc/net/udp6": _table("")}
    return launcher.Machine(environ={"XDG_RUNTIME_DIR": str(tmp_path / "run")}, python="/venv/bin/python",
                            clock=lambda: clock[0], sleep=sleep, spawn_plant=spawn_plant, read_proc=tables.__getitem__)


def _table(listening_port_hex: str) -> str:
    header = "  sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode\n"
    if not listening_port_hex:
        return header
    return header + f"   0: 0100007F:{listening_port_hex} 00000000:0000 0A 00000000:00000000 00:00000000 00000000  1000 0 1\n"


def pip_session(tmp_path: Path) -> PipSession:
    image = CoreImage("rby1-sim-core:local-m_v1.3", registry.parse_model("m_1.3"), PurePosixPath("/root/exe/app"))
    return PipSession("t", image, tmp_path / "state")


def runner(tmp_path, docker: FakeDocker, machine, kind=launcher.PlantKind.ISAAC, **options):
    out = (tmp_path / "out.txt").open("w")
    err = (tmp_path / "err.txt").open("w")
    return launcher.PipSessionRunner(pip_session(tmp_path), kind, docker.cli(), machine, plant_env={"E": "1"},
                                     out=out, err=err, **options)


def err_text(tmp_path) -> str:
    return (tmp_path / "err.txt").read_text()


def lock_dir(tmp_path) -> Path:
    return tmp_path / "run" / "rby1-sim" / "port-locks"


def test_a_session_runs_in_order_and_removes_everything(tmp_path):
    docker = FakeDocker()
    seen: list = []
    plant = FakeProcess(polls_before_exit=3, code=0)
    run = runner(tmp_path, docker, make_machine(tmp_path, plant, argv_seen=seen))
    assert run.run() == 0
    order = [call[:2] for call in docker.calls if call[0] in ("network", "run", "container")
             and call[1] in ("create", "cp", "rm", "--detach")]
    assert order[:4] == [["container", "rm"], ["container", "create"], ["container", "cp"], ["container", "cp"]]
    assert ["network", "create"] in order and ["run", "--detach"] in order
    # Removal: Core's container before its network, the locks last.
    removal = docker.calls[-2:]
    assert removal == [["container", "rm", "--force", "rby1-sim-pip-t"], ["network", "rm", "rby1-sim-pip-t"]]
    assert not any(lock_dir(tmp_path).glob("5*"))
    argv, env = seen[0]
    assert argv[argv.index("--state-ip") + 1] == "172.30.0.2" and argv[argv.index("--cmd-bind") + 1] == "172.30.0.1"
    assert env == {"E": "1"}
    assert "ready: connect the SDK to 127.0.0.1:50691" in err_text(tmp_path)
    assert LINKED in (tmp_path / "out.txt").read_text()
    profile = (tmp_path / "state" / "profile.toml").read_text()
    assert 'grpc_address = "127.0.0.1:50691"' in profile
    assert not (tmp_path / "state" / "plant.pid").exists()


def _old_reports(tmp_path: Path) -> tuple[Path, Path]:
    session = pip_session(tmp_path)
    session.run_dir.mkdir(parents=True)
    reports = session.physics_status, session.probe_report
    for report in reports:
        report.write_text("{}")
    return reports


@pytest.mark.parametrize("kind", launcher.PlantKind)
def test_a_new_session_drops_the_reports_of_the_previous_one(tmp_path, kind):
    reports = _old_reports(tmp_path)
    machine = make_machine(tmp_path, FakeProcess(3))
    spawn_plant, present = machine.spawn_plant, []

    def spawn_and_look(argv, env, log):
        present.extend(report.exists() for report in reports)
        return spawn_plant(argv, env, log)

    machine.spawn_plant = spawn_and_look
    assert runner(tmp_path, FakeDocker(), machine, kind=kind).run() == 0
    assert present == [False, False]  # gone before the plant can write its own


def test_a_refused_session_keeps_the_reports_of_the_running_one(tmp_path):
    reports = _old_reports(tmp_path)
    with pytest.raises(ConfigError, match="already running"):
        runner(tmp_path, FakeDocker(exists=True), make_machine(tmp_path, FakeProcess(1))).run()
    assert all(report.exists() for report in reports)


def test_the_status_file_is_the_one_the_plant_writes(tmp_path):
    assert pip_session(tmp_path).physics_status.name == DEFAULT_STATUS_FILE.name


def test_a_plant_that_ends_with_0_before_it_linked_is_exit_5(tmp_path):
    docker = FakeDocker()
    run = runner(tmp_path, docker, make_machine(tmp_path, FakeProcess(2, 0), lines=("starting\n",)))
    assert run.run() == 5
    assert "before the session was ready" in err_text(tmp_path)


def test_the_plant_code_is_the_session_code(tmp_path):
    run = runner(tmp_path, FakeDocker(), make_machine(tmp_path, FakeProcess(2, 4)))
    assert run.run() == 4


def test_core_ending_stops_the_plant_with_cores_code(tmp_path):
    plant = FakeProcess(polls_before_exit=None)
    docker = FakeDocker(core_code=3, core_running_after=2)
    run = runner(tmp_path, docker, make_machine(tmp_path, plant))
    assert run.run() == 3
    assert plant.terminated
    assert "Core ended with 3" in err_text(tmp_path)


def test_core_ending_with_0_is_exit_5(tmp_path):
    run = runner(tmp_path, FakeDocker(core_code=0, core_running_after=1),
                 make_machine(tmp_path, FakeProcess(None)))
    assert run.run() == 5


def test_not_ready_in_time_is_exit_5(tmp_path):
    plant = FakeProcess(None)
    run = runner(tmp_path, FakeDocker(grpc_ok=False), make_machine(tmp_path, plant), ready_timeout_s=2.0)
    assert run.run() == 5
    assert plant.terminated and "did not get ready within 2 s" in err_text(tmp_path)


def test_compile_progress_extends_the_ready_timeout(tmp_path):
    progress = "[Simulation] still compiling GPU code: waited 30 s\n"
    plant = FakeProcess(None)
    run = runner(tmp_path, FakeDocker(grpc_ok=False), make_machine(tmp_path, plant, lines=(progress,)),
                 ready_timeout_s=2.0)
    assert run.run() == 5
    text = err_text(tmp_path)
    assert "waiting longer than --ready-timeout while it makes progress" in text
    assert "it has reported no more progress (180 s after the start)" in text


def test_grpc_that_listens_after_the_link_is_probed_until_ready(tmp_path):
    # LINKED is printed once; Core's gRPC server may start listening only after it.
    # The plant ends with 0 after ~3 s (30 polls of 0.1 s): 0 only if the session got ready before, else 5.
    plant = FakeProcess(polls_before_exit=30, code=0)
    docker = FakeDocker(grpc_fails=1)
    run = runner(tmp_path, docker, make_machine(tmp_path, plant), ready_timeout_s=5.0)
    assert run.run() == 0
    probes = docker.commands("exec")
    assert len(probes) == 2  # one failed probe, one that succeeded, none after
    assert "ready: connect the SDK to 127.0.0.1:50691" in err_text(tmp_path)


def test_a_busy_host_port_refuses_before_docker_creates_anything(tmp_path):
    docker = FakeDocker()
    run = runner(tmp_path, docker, make_machine(tmp_path, FakeProcess(1), busy=f"{50691:04X}"))
    with pytest.raises(ConfigError, match="tcp:50691 is in use"):
        run.run()
    assert not docker.commands("network", "create") and not docker.commands("container", "create")


def test_a_running_session_of_the_name_is_refused(tmp_path):
    docker = FakeDocker(exists=True)
    with pytest.raises(ConfigError, match="already running"):
        runner(tmp_path, docker, make_machine(tmp_path, FakeProcess(1))).run()
    assert not docker.commands("network", "create")


def test_a_held_lock_refuses_the_session(tmp_path):
    root = lock_dir(tmp_path)
    other = host.PortLock(root, host.Port(56006, "udp"), container="someone-else", container_running=lambda n: True)
    other.acquire()
    docker = FakeDocker()
    with pytest.raises(ConfigError, match="port 56006 is locked"):
        runner(tmp_path, docker, make_machine(tmp_path, FakeProcess(1))).run()
    assert (root / "56006").exists() and not (root / "50691").exists()


def test_core_that_exits_at_startup_reports_its_code_and_log(tmp_path):
    docker = FakeDocker(address="invalid IP", core_running=False, core_code=4)
    with pytest.raises(launcher.CoreEndedError, match="Core ended with 4 at startup: app_main: not implemented") as e:
        runner(tmp_path, docker, make_machine(tmp_path, FakeProcess(1))).run()
    assert int(e.value.exit_code) == 4
    assert docker.calls[-1] == ["network", "rm", "rby1-sim-pip-t"]


def test_link_probe_runs_the_engine_less_plant_and_reports(tmp_path):
    seen: list = []
    run = runner(tmp_path, FakeDocker(), make_machine(tmp_path, FakeProcess(3, 0), argv_seen=seen),
                 kind=launcher.PlantKind.LINK_PROBE, probe_duration_s=5)
    assert run.run() == 0
    argv = seen[0][0]
    assert argv[:3] == ["/venv/bin/python", "-m", "rby1_sim.isaac_pip.link_probe"]
    assert argv[argv.index("--duration-s") + 1] == "5" and argv[argv.index("--model") + 1] == "m_1.3"
    assert "reset with" not in err_text(tmp_path)


def test_stop_removes_what_a_killed_run_left(tmp_path):
    root = lock_dir(tmp_path)
    left = host.PortLock(root, host.Port(50691, "tcp"), container="rby1-sim-pip-t", pid=2**22 + 7)
    left.acquire()  # a lock whose run is gone
    docker = FakeDocker()
    said: list[str] = []
    machine = make_machine(tmp_path, FakeProcess(1))
    assert launcher.remove_session("t", tmp_path / "state", docker.cli(), machine, said.append) == 0
    assert ["container", "rm", "--force", "rby1-sim-pip-t"] in docker.calls
    assert ["network", "rm", "rby1-sim-pip-t"] in docker.calls
    assert not (root / "50691").exists() and "released the port locks 50691" in said
