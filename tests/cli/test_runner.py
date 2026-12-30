# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``rby1-sim run`` starting, watching and stopping a session (P3.09), against a scripted docker."""
from __future__ import annotations

import io
import json
import subprocess
import sys
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from pathlib import Path

import pytest
from cli_host import NEW_CORE_RELEASE_TEXT, RELEASE_TEXT, Host
from ops_host import FakeProbe

from rby1_sim import release
from rby1_sim.cli import core_restart, diagnostics, docker, host, isolation, runner, session
from rby1_sim.cli.main import build_parser
from rby1_sim.common.compile_wait import READY_GRACE_S
from rby1_sim.common.errors import ConfigError, ExitCode
from rby1_sim.common.physics_dynamics import dynamics_line

PLANT_LINES = (
    "[Simulation] Starting... [model=m_v1.3]\n",
    "[RBY1UdpBridge] waiting for rby1 core: HELLO sent (plant protocol v1, epoch 1), no physics step until ACK\n",
    "[CoreLink] linked with rby1 core 0.12.0 (epoch 1, friction engine, servo model 0, protection on)\n",
)
NO_TABLES: Callable[[str], str] = lambda path: (_ for _ in ()).throw(FileNotFoundError(path))  # noqa: E731


class FakeProcess:
    def __init__(self, lines: Sequence[str] = (), returncode: int | None = None):
        self.stdout = io.StringIO("".join(lines))
        self.returncode = returncode
        self.terminated = False

    def poll(self) -> int | None:
        return self.returncode

    def wait(self, timeout: float | None = None) -> int:
        return self.returncode or 0

    def terminate(self) -> None:
        self.terminated = True
        if self.returncode is None:
            self.returncode = -15

    def kill(self) -> None:
        self.terminate()


@dataclass
class ScriptedDocker:
    """docker as a session sees it: answers by command, records every call."""

    plant_lines: Sequence[str] = PLANT_LINES
    plant_exit: int = 0
    core_exit: int | None = None  # None: Core keeps running
    existing: set[str] = field(default_factory=set)
    # Volumes on the host before the session (docker volume inspect).
    volumes: set[str] = field(default_factory=set)
    # Containers docker reports as running (the DEC-18 lock owner check).
    running: set[str] = field(default_factory=set)
    networks: dict[str, dict] = field(default_factory=dict)
    run_error: str = ""
    grpc_open: bool = True
    calls: list[list[str]] = field(default_factory=list)
    on_stop: Callable[[], None] | None = None
    on_exit_query: Callable[[], None] | None = None
    # The plant keeps running (its output does not end) until it is stopped, or until the session is ready when
    # plant_exits_after_ready is set.
    keep_logs_open: bool = False
    plant_exits_after_ready: bool = False
    # The renderer container (P5.03): its exit code once it has ended, and its docker run failure.
    renderer_exit: int = 0
    renderer_run_error: str = ""
    renderer: "FakeProcess" = field(default_factory=FakeProcess)
    _logs: "FakeProcess | None" = None

    def capture(self, argv: Sequence[str]) -> subprocess.CompletedProcess:
        args = list(argv[1:])
        self.calls.append(args)
        ok = subprocess.CompletedProcess(argv, 0, "", "")
        match args:
            case ["container", "inspect", "--format", "{{.State.Running}}", name]:
                if name in self.running:
                    return subprocess.CompletedProcess(argv, 0, "true\n", "")
                return subprocess.CompletedProcess(argv, 1, "", f"Error response from daemon: No such container: {name}")
            case ["container", "inspect", "--format", _, name] if name.endswith(isolation.RENDERER_SUFFIX):
                return subprocess.CompletedProcess(argv, 0, f"{self.renderer_exit}\n", "")
            case ["container", "inspect", "--format", _, name]:
                if self.on_exit_query:
                    self.on_exit_query()
                return subprocess.CompletedProcess(argv, 0, f"{self.plant_exit}\n", "")
            case ["container", "inspect", name]:
                return ok if name in self.existing else subprocess.CompletedProcess(argv, 1, "", "No such container")
            case ["volume", "inspect", name]:
                return ok if name in self.volumes else subprocess.CompletedProcess(argv, 1, "", "no such volume")
            case ["network", "inspect", name]:
                if name in self.networks:
                    return subprocess.CompletedProcess(argv, 0, json.dumps([self.networks[name]]), "")
                return subprocess.CompletedProcess(argv, 1, "", "network not found")
            case ["run", *rest] if "renderer" in rest:
                if self.renderer_run_error:
                    return subprocess.CompletedProcess(argv, 125, "", f"docker: {self.renderer_run_error}.\n")
                return ok
            case ["run", *_]:
                if self.run_error:
                    return subprocess.CompletedProcess(argv, 125, "", f"docker: {self.run_error}.\n")
                return subprocess.CompletedProcess(argv, 0, "c0ffee\n", "")
            case ["exec", _, "bash", "-c", _]:
                if self.grpc_open and self.plant_exits_after_ready and self._logs is not None:
                    self._logs.terminate()
                return ok if self.grpc_open else subprocess.CompletedProcess(argv, 1, "", "refused")
            case ["stop", *_]:
                if self.on_stop:
                    self.on_stop()
                return ok
        return ok

    def spawn(self, argv: Sequence[str], stdout) -> FakeProcess:
        args = list(argv[1:])
        self.calls.append(args)
        if args[:2] == ["logs", "--follow"] and args[2].endswith(isolation.RENDERER_SUFFIX):
            return self.renderer
        if args[0] == "logs":
            if self.keep_logs_open or self.plant_exits_after_ready:
                self._logs = _OpenLogs(self.plant_lines)
                return self._logs
            return FakeProcess(self.plant_lines, returncode=0)
        return FakeProcess(returncode=self.core_exit)

    def spawn_tied(self, argv: Sequence[str]) -> FakeProcess:
        self.calls.append(list(argv[1:]))
        return FakeProcess()

    def cli(self) -> docker.DockerCli:
        return docker.DockerCli(capture=self.capture, spawner=self.spawn, tied_spawner=self.spawn_tied)


class _OpenLogs(FakeProcess):
    """``docker logs -f`` of a container that keeps running: the lines, then nothing until it is stopped."""

    def __init__(self, lines: Sequence[str]):
        super().__init__(lines)
        import threading

        self._stopped = threading.Event()
        text = "".join(lines)
        self.stdout = _BlockingStream(text, self._stopped)

    def terminate(self) -> None:
        self._stopped.set()
        super().terminate()


class _BlockingStream:
    def __init__(self, text: str, stopped):
        self._lines = text.splitlines(keepends=True)
        self._stopped = stopped

    def __iter__(self):
        yield from self._lines
        self._stopped.wait(timeout=5)


class FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds


def _launch(tmp_path: Path, *argv: str) -> isolation.SessionLaunch:
    args = build_parser().parse_args(["run", "--session", "s1", "--sdk-port", "50681", "--headless", *argv])
    env = {"HOME": str(tmp_path)}
    # Control overrides need a Core that reads control JSON.
    text = NEW_CORE_RELEASE_TEXT if "--control-override" in argv else RELEASE_TEXT
    plan = session.plan_session("run", args, env, release.parse(text, "release.toml"), "linux")
    return isolation.plan_launch(plan, env, "engine:local")


def _runner(tmp_path: Path, fake: ScriptedDocker, *argv: str, read_proc=NO_TABLES, ready_timeout: float = 60.0,
            clock: FakeClock | None = None) -> tuple[runner.SessionRunner, io.StringIO, io.StringIO]:
    clock = clock or FakeClock()
    machine = runner.Machine(environ={"HOME": str(tmp_path), "RBY1_SIM_PORT_LOCK_DIR": str(tmp_path / "locks")},
                          read_proc=read_proc, clock=clock, sleep=lambda s: (clock.sleep(s), __import__("time").sleep(0.001)),
                          pid=4242, probe=FakeProbe({4242}), install_signals=False)
    out, err = io.StringIO(), io.StringIO()
    return (runner.SessionRunner(_launch(tmp_path, *argv), fake.cli(), machine, out=out, err=err,
                                 image_info={"ref": "engine:local"}, ready_timeout=ready_timeout), out, err)


def _commands(fake: ScriptedDocker) -> list[str]:
    return [" ".join(call[:2]) for call in fake.calls]


def test_session_gets_ready_then_ends_with_the_plant_code(tmp_path) -> None:
    seen = {}
    fake = ScriptedDocker(plant_exits_after_ready=True)
    session_runner, out, err = _runner(tmp_path, fake)
    # Read while the session runs: the cleanup removes ready.json first, so no client connects to a stopping session.
    fake.on_exit_query = lambda: seen.update(ready=runner.read_ready(session_runner.launch.ready_file))
    assert session_runner.run() == 0
    ready = seen["ready"]
    assert (ready["endpoint"], ready["epoch"], ready["core_version"], ready["pid"]) == \
        ("127.0.0.1:50681", 1, "0.12.0", 4242)
    assert ready["container"] == ready["network"] == "rby1-sim-s1"
    # Created in this order, removed in reverse; Core started only after the plant said it waits for it.
    commands = _commands(fake)
    assert commands.index("network create") < commands.index("run --detach") < commands.index("logs --follow")
    core_exec = next(call for call in fake.calls if call[:1] == ["exec"] and "./app_main" in call)
    assert core_exec[-3:] == ["./app_main", "isaac", "--headless"]
    assert commands.index("stop --time") < commands.index("rm --force") < commands.index("network rm")
    assert sum(command == "volume create" for command in commands) == len(isolation.CACHE_VOLUMES)
    launch = session_runner.launch
    assert not launch.ready_file.exists() and not (tmp_path / "locks" / "50681").exists()
    assert launch.plant_log.read_text().count("[CoreLink] linked") == 1
    # The run's part of plant.log starts with its own line (thread dumps read only that part); the terminal does not
    # get it.
    assert launch.plant_log.read_text().startswith(f"{diagnostics.RUN_START_MARKER} rby1-sim-s1\n")
    assert "".join(PLANT_LINES) == out.getvalue()
    assert "ready: SDK 127.0.0.1:50681" in err.getvalue()
    profile = launch.profile_file.read_text()
    assert "[robot]" in profile and "sdk_port" not in profile


@pytest.mark.parametrize("name, code", [("SIGINT", 130), ("SIGTERM", 143), ("SIGHUP", 129)])
def test_signal_stops_the_session_with_128_plus_signal(tmp_path, name, code) -> None:
    import signal

    if not hasattr(signal, name):
        pytest.skip(f"no {name} on this platform")
    number = getattr(signal, name)
    # A closed terminal (HUP) must stop the session through its cleanup like Ctrl-C, not leave the container running.
    assert runner.SIGNAL_EXIT[number] == code
    fake = ScriptedDocker(keep_logs_open=True)
    session_runner, _, err = _runner(tmp_path, fake)
    original = session_runner._write_ready

    def ready_then_interrupt(linked):
        original(linked)
        session_runner._on_signal(number, None)

    session_runner._write_ready = ready_then_interrupt
    assert session_runner.run() == code
    assert f"{name}: stopping the session" in err.getvalue()
    assert "network rm" in _commands(fake)
    assert not session_runner.launch.ready_file.exists()


def test_a_stop_request_ends_the_session_as_term_does(tmp_path) -> None:
    """rby1-sim stop writes stop.request instead of signalling (a signal is TerminateProcess on Windows)."""
    fake = ScriptedDocker(keep_logs_open=True)
    session_runner, _, err = _runner(tmp_path, fake)
    launch = session_runner.launch
    launch.state_dir.mkdir(parents=True)
    # A request a stop left while no run owned the session: removed before this run names itself, so it is ignored.
    launch.stop_file.write_text("requested_by=1\n")
    original = session_runner._write_ready
    seen = {}

    def ready_then_stop(linked):
        original(linked)
        seen["stale request removed"] = not launch.stop_file.exists()
        launch.stop_file.write_text("requested_by=2\n")

    session_runner._write_ready = ready_then_stop
    assert session_runner.run() == 143
    assert seen == {"stale request removed": True}
    assert "rby1-sim stop asked to end the session" in err.getvalue()
    assert {"stop --time", "rm --force", "network rm"} <= set(_commands(fake))
    assert not launch.stop_file.exists() and not launch.runner_file.exists()


class _ClosedTerminal(io.StringIO):
    def write(self, text: str) -> int:
        raise OSError(5, "Input/output error")


def test_hangup_with_the_terminal_gone_still_cleans_up(tmp_path) -> None:
    import signal

    if not hasattr(signal, "SIGHUP"):
        pytest.skip("no SIGHUP on this platform")
    fake = ScriptedDocker(keep_logs_open=True)
    session_runner, _, _ = _runner(tmp_path, fake)
    original = session_runner._write_ready

    def ready_then_hang_up(linked):
        original(linked)
        session_runner.out = session_runner.err = _ClosedTerminal()
        session_runner._on_signal(signal.SIGHUP, None)

    session_runner._write_ready = ready_then_hang_up
    assert session_runner.run() == 129
    assert {"stop --time", "rm --force", "network rm"} <= set(_commands(fake))
    assert not session_runner.launch.ready_file.exists() and sorted((tmp_path / "locks").iterdir()) == []


def test_core_ending_with_0_is_a_lost_peer(tmp_path) -> None:
    fake = ScriptedDocker(core_exit=0, keep_logs_open=True, running={"rby1-sim-s1"})
    session_runner, _, err = _runner(tmp_path, fake)
    assert session_runner.run() == ExitCode.PEER_LOST
    assert "Core (app_main) exited with 0" in err.getvalue()


def test_core_exit_code_passes_through(tmp_path) -> None:
    fake = ScriptedDocker(core_exit=3, keep_logs_open=True, running={"rby1-sim-s1"})
    assert _runner(tmp_path, fake)[0].run() == 3


def test_the_plant_s_code_wins_when_the_container_ended_with_core(tmp_path) -> None:
    # The MuJoCo plant ends the session after a held FAULT (exit 5); docker exec of Core dies with the container
    # (137) before docker logs reports the end. The session's code is the plant's, not docker exec's.
    fake = ScriptedDocker(core_exit=137, keep_logs_open=True, plant_exit=5)
    session_runner, _, err = _runner(tmp_path, fake)
    assert session_runner.run() == ExitCode.PEER_LOST
    assert "the plant exited with 5" in err.getvalue() and "Core (app_main) exited" not in err.getvalue()


def test_plant_ending_before_ready_with_0_is_a_lost_peer_and_its_own_code_passes(tmp_path) -> None:
    assert _runner(tmp_path, ScriptedDocker(plant_lines=PLANT_LINES[:1]))[0].run() == ExitCode.PEER_LOST
    assert _runner(tmp_path, ScriptedDocker(plant_lines=PLANT_LINES[:1], plant_exit=4))[0].run() == 4


def test_not_ready_in_time_exits_5(tmp_path) -> None:
    fake = ScriptedDocker(grpc_open=False, keep_logs_open=True)
    session_runner, _, err = _runner(tmp_path, fake, ready_timeout=5)
    assert session_runner.run() == ExitCode.PEER_LOST
    assert "did not get ready within 5 s" in err.getvalue()
    assert "rm --force" in _commands(fake)


PROGRESS_LINE = "[Simulation] still compiling GPU code: waited 30 s; since the start Kit's cache grew 21 MB\n"


def test_compile_progress_extends_the_ready_timeout_until_it_stops(tmp_path) -> None:
    clock = FakeClock()
    fake = ScriptedDocker(plant_lines=PLANT_LINES[:1] + (PROGRESS_LINE,), keep_logs_open=True, grpc_open=False)
    session_runner, _, err = _runner(tmp_path, fake, ready_timeout=5, clock=clock)
    # The time of a test second: the plant said "still compiling" at the start and nothing after.
    clock.sleep = lambda seconds: setattr(clock, "now", clock.now + 5.0)
    assert session_runner.run() == ExitCode.PEER_LOST
    assert READY_GRACE_S <= clock.now <= READY_GRACE_S + 10.0
    text = err.getvalue()
    assert text.count("waiting longer than --ready-timeout (5 s) while it makes progress, at most 1500 s") == 1
    assert "was extended while Isaac Sim compiled GPU code, but it has reported no more progress" in text


def test_a_session_with_its_own_old_compile_caches_is_told_once(tmp_path) -> None:
    fake = ScriptedDocker(volumes={"rby1-sim-s1-kit-cache"})
    session_runner, _, err = _runner(tmp_path, fake)
    session_runner.run()
    assert err.getvalue().count("rby1-sim-s1-kit-cache is kept but not used (--session-caches uses it") == 1
    assert not any(call[:2] == ["volume", "rm"] for call in fake.calls)
    # From the next start on the shared cache exists, and there is nothing to say.
    fake = ScriptedDocker(volumes={"rby1-sim-s1-kit-cache", "rby1-isaac-cache-6.2.0-kit-cache"})
    session_runner, _, err = _runner(tmp_path, fake)
    session_runner.run()
    assert "is kept but not used" not in err.getvalue()


def test_ready_json_names_the_dynamics_device_the_plant_reported(tmp_path) -> None:
    seen = {}
    line = dynamics_line("cpu", "gpu") + "\n"
    fake = ScriptedDocker(plant_lines=(line, *PLANT_LINES), plant_exits_after_ready=True)
    session_runner, _, _ = _runner(tmp_path, fake)
    fake.on_exit_query = lambda: seen.update(ready=runner.read_ready(session_runner.launch.ready_file))
    assert session_runner.run() == 0
    assert seen["ready"]["physics_dynamics"] == "cpu"


def test_running_session_is_refused_and_its_files_are_left_alone(tmp_path) -> None:
    fake = ScriptedDocker(existing={"rby1-sim-s1"})
    session_runner, _, _ = _runner(tmp_path, fake)
    session_runner.launch.state_dir.mkdir(parents=True)
    session_runner.launch.ready_file.write_text("{}")
    with pytest.raises(ConfigError, match="already running"):
        session_runner.run()
    assert session_runner.launch.ready_file.exists()
    assert not any(call[0] in ("run", "stop", "rm") for call in fake.calls)


def _bound(*ports: tuple[str, int]) -> Callable[[str], str]:
    tables: dict[str, str] = {}
    for protocol, number in ports:
        state = "0A" if protocol == "tcp" else "07"
        tables.setdefault(f"/proc/net/{protocol}", "header\n")
        tables[f"/proc/net/{protocol}"] += f" 0: 0100007F:{number:04X} 00000000:0000 {state}\n"

    def read(path: str) -> str:
        if path in tables:
            return tables[path]
        raise FileNotFoundError(path)

    return read


def test_busy_sdk_port_is_refused_with_a_free_session_port_as_hint(tmp_path) -> None:
    # 50682 is bound, 50683 locked by another session: the hint names the first free DEC-18 session port.
    (tmp_path / "locks" / "50683").mkdir(parents=True)
    (tmp_path / "locks" / "50683" / "owner").write_text("container=rby1-sim-x\npid=1\ncreated=x\n")
    fake = ScriptedDocker()
    session_runner, _, _ = _runner(tmp_path, fake, read_proc=_bound(("tcp", 50681), ("tcp", 50682)))
    with pytest.raises(ConfigError, match=r"tcp:50681.*50681-50690, DEC-18\), for example --sdk-port 50684$") as error:
        session_runner.run()
    assert error.value.exit_code == ExitCode.CONFIG
    assert not (tmp_path / "locks" / "50681").exists()
    assert not any(call[0] == "run" for call in fake.calls)


def test_an_sdk_host_of_another_machine_is_refused_before_anything_is_locked(tmp_path) -> None:
    fake = ScriptedDocker()
    session_runner, _, err = _runner(tmp_path, fake, "--sdk-host", "192.0.2.10")
    with pytest.raises(ConfigError, match=r"192\.0\.2\.10 is not an address of this host") as error:
        session_runner.run()
    assert "WARNING" not in err.getvalue()  # nothing is exposed
    assert error.value.exit_code == ExitCode.CONFIG
    assert not (tmp_path / "locks" / "50681").exists()
    assert not any(call[0] == "run" for call in fake.calls)


def test_ready_names_where_to_connect_and_where_the_port_is_open(tmp_path) -> None:
    fake = ScriptedDocker(plant_exits_after_ready=True)
    session_runner, _, err = _runner(tmp_path, fake, "--sdk-host", "0.0.0.0")
    assert session_runner.run() == 0
    assert "ready: SDK 127.0.0.1:50681, published on 0.0.0.0:50681 (session" in err.getvalue()
    assert err.getvalue().count("WARNING: the SDK port will be published on 0.0.0.0:50681.") == 1


def test_no_free_session_port_says_so(tmp_path) -> None:
    taken = [("tcp", number) for number in isolation.SESSION_SDK_PORTS]
    session_runner, _, _ = _runner(tmp_path, ScriptedDocker(), read_proc=_bound(*taken))
    with pytest.raises(ConfigError, match="every session SDK port"):
        session_runner.run()


def test_port_held_by_a_running_harness_container_is_refused_with_exit_3(tmp_path) -> None:
    lock = tmp_path / "locks" / "50681"
    lock.mkdir(parents=True)
    (lock / "owner").write_text("container=rby1-p0-harness-a\npid=999999999\ncreated=x\n")
    (lock / "extra").write_text("")
    fake = ScriptedDocker(running={"rby1-p0-harness-a"})
    with pytest.raises(ConfigError, match="locked by container rby1-p0-harness-a") as error:
        _runner(tmp_path, fake)[0].run()
    assert error.value.exit_code == ExitCode.CONFIG
    assert (lock / "owner").exists() and not any(call[0] == "run" for call in fake.calls)


def test_gripper_session_locks_its_state_port_and_tolerates_a_bound_client(tmp_path) -> None:
    seen = {}
    fake = ScriptedDocker(plant_exits_after_ready=True)
    session_runner, _, err = _runner(tmp_path, fake, "--gripper", read_proc=_bound(("udp", 55008)))
    fake.on_exit_query = lambda: seen.update(locks=sorted(path.name for path in (tmp_path / "locks").iterdir()))
    assert session_runner.run() == 0
    assert seen["locks"] == ["50681", "55007", "55008"]
    assert "udp 55008 is already bound on the host" in err.getvalue()
    assert sorted((tmp_path / "locks").iterdir()) == []


def test_port_docker_cannot_publish_is_an_environment_error(tmp_path) -> None:
    fake = ScriptedDocker(run_error="Bind for 127.0.0.1:50681 failed: port is already allocated")
    with pytest.raises(ConfigError, match="could not publish"):
        _runner(tmp_path, fake)[0].run()
    assert "network rm" in _commands(fake)


def test_stale_network_of_the_session_is_reused_and_removed(tmp_path) -> None:
    stale = {"Labels": {isolation.SESSION_LABEL: "s1"}, "Containers": {}}
    fake = ScriptedDocker(networks={"rby1-sim-s1": stale}, plant_exits_after_ready=True)
    assert _runner(tmp_path, fake)[0].run() == 0
    commands = _commands(fake)
    assert "network create" not in commands and "network rm" in commands


def test_foreign_network_of_the_name_is_refused(tmp_path) -> None:
    fake = ScriptedDocker(networks={"rby1-sim-s1": {"Labels": {}, "Containers": {}}})
    with pytest.raises(ConfigError, match="not a free network"):
        _runner(tmp_path, fake)[0].run()
    assert "network rm" not in _commands(fake)


def test_gui_without_display_is_refused_before_docker(tmp_path) -> None:
    args = build_parser().parse_args(["run", "--session", "gui"])
    plan = session.plan_session("run", args, {"HOME": str(tmp_path)}, release.parse(RELEASE_TEXT, "release.toml"),
                                "linux")
    for environ, message in (({}, "DISPLAY is not set"), ({"DISPLAY": "localhost:10.0"}, "SSH or TCP display")):
        launch = isolation.plan_launch(plan, {"HOME": str(tmp_path), **environ}, "engine:local")
        fake = ScriptedDocker()
        machine = runner.Machine(environ={"HOME": str(tmp_path)}, install_signals=False)
        with pytest.raises(ConfigError, match=message):
            runner.SessionRunner(launch, fake.cli(), machine, out=io.StringIO(), err=io.StringIO(),
                                 image_info={}).run()
        assert fake.calls == []


# --- through the command line ----------------------------------------------------------------------------------------


class FakeImages:
    def __init__(self, labels: dict[str, str] | None = None):
        self.labels = labels or {}

    def inspect(self, reference: str) -> dict:
        return {"Id": "sha256:" + "e" * 64, "RepoDigests": [], "Config": {"Labels": self.labels}}

    def read_file(self, reference: str, path: str) -> bytes | None:
        return None


def test_run_without_consent_exits_3_and_starts_nothing(host: Host) -> None:
    result = host.run("run", "--headless")
    assert result.code == ExitCode.CONFIG
    assert "--accept-nvidia-eula" in result.stderr
    assert host.docker.calls == []


def test_run_refuses_the_pinned_pre_p3_image_with_exit_4(host: Host) -> None:
    result = host.run("run", "--headless", "--accept-nvidia-eula")
    assert result.code == ExitCode.MISMATCH
    assert "git checkout sim-v1.0.0" in result.stderr and "--image" in result.stderr
    assert (Path(host.environ["XDG_CONFIG_HOME"]) / "rby1-sim" / "consent.toml").is_file()


def test_run_checks_a_local_image_before_it_starts_it(host: Host) -> None:
    host.images = FakeImages()
    result = host.run("run", "--headless", "--accept-nvidia-eula", "--image", "engine:local", "--model", "m_v1.3")
    assert result.code == ExitCode.MISMATCH
    assert "failed the image check" in result.stderr
    assert "label com.rainbow-robotics.rby1.robot is missing" in result.stderr
    assert host.docker.calls == []


def test_plant_marker_is_the_plant_s_own_text() -> None:
    pytest.importorskip("numpy")
    from rby1_sim.common.udp_link import WAITING_FOR_CORE_MARKER

    assert runner.PLANT_WAITING_MARKER == WAITING_FOR_CORE_MARKER


def test_the_host_command_imports_no_simulator_stack() -> None:
    """The host command starts without numpy, gRPC, rby1_sdk or Isaac Sim: they belong to the image or the client."""
    import os
    import sys

    probe = ("import sys, rby1_sim.cli.main\n"
             "print(','.join(m for m in ('numpy', 'grpc', 'rby1_sdk', 'isaacsim') if m in sys.modules))")
    src = str(Path(runner.__file__).resolve().parents[2])
    found = subprocess.run([sys.executable, "-c", probe], capture_output=True, text=True, check=True,
                           env={**os.environ, "PYTHONPATH": src}).stdout.strip()
    assert found == ""


# --- P3.10: what other commands read while the session runs ----------------------------------------------------------


class _FeedLogs(FakeProcess):
    """``docker logs -f`` whose lines the test adds while the session runs (a reset after ready)."""

    def __init__(self, lines: Sequence[str]):
        super().__init__()
        import queue

        self.queue: queue.Queue[str | None] = queue.Queue()
        for line in lines:
            self.queue.put(line)
        self.stdout = iter(self.queue.get, None)

    def terminate(self) -> None:
        self.queue.put(None)
        super().terminate()


RELINK_LINES = (
    "[Simulation] Reset requested; resetting Core first, physics steps until it is done\n",
    "[CoreLink] linked again after the world reset at epoch 2: the same rby1 core\n",
    "[CoreLink] linked with rby1 core 0.12.0 (epoch 2, friction engine, servo model 0, protection on)\n",
)


def test_ready_json_follows_the_epoch_of_a_reset_and_the_runner_file_names_the_run(tmp_path) -> None:
    seen: dict = {}
    fake = ScriptedDocker(keep_logs_open=True)
    logs = _FeedLogs(PLANT_LINES)
    spawn = fake.spawn
    fake.spawn = lambda argv, stdout: logs if list(argv[1:2]) == ["logs"] else spawn(argv, stdout)
    session_runner, _, err = _runner(tmp_path, fake)
    launch = session_runner.launch
    original = session_runner._write_ready

    def record(linked, announce=True):
        original(linked, announce)
        ready = runner.read_ready(launch.ready_file)
        seen.setdefault("epochs", []).append(ready["epoch"])
        seen.setdefault("runner", host.read_runner_record(launch.runner_file))
        if announce:
            for line in RELINK_LINES:
                logs.queue.put(line)
        else:
            seen["started_at"] = ready["started_at"]
            seen["plant_log"] = launch.plant_log.read_text(encoding="utf-8")
            logs.terminate()  # the plant ends: the session stops

    session_runner._write_ready = record
    assert session_runner.run() == 0
    assert seen["epochs"] == [1, 2] and seen["runner"] == host.RunnerRecord(4242, "s1", "test:4242")
    assert "linked again at epoch 2 (ready.json updated)" in err.getvalue()
    # rby1-sim reset relays the plant's reset lines from plant.log while the run goes on.
    assert RELINK_LINES[0] in seen["plant_log"]
    assert not launch.runner_file.exists() and not launch.ready_file.exists()


def test_a_link_before_ready_is_the_one_ready_json_names(tmp_path) -> None:
    seen = {}
    lines = (*PLANT_LINES, RELINK_LINES[-1])
    fake = ScriptedDocker(plant_lines=lines, plant_exits_after_ready=True)
    session_runner, _, _ = _runner(tmp_path, fake)
    fake.on_exit_query = lambda: seen.update(ready=runner.read_ready(session_runner.launch.ready_file))
    assert session_runner.run() == 0
    assert seen["ready"]["epoch"] == 2


# --- P3.10: the watchdog, the launcher labels and core restart -------------------------------------------------------


class _CoreProcesses:
    """The ``docker exec`` children of Core: each restart spawns a new one; an INT to Core ends the current one
    (its handler exits 0)."""

    def __init__(self, fake: ScriptedDocker, *, ends_on: tuple[str, ...] = ("INT",)):
        self.fake, self.ends_on = fake, ends_on
        self.spawned: list[tuple[list[str], FakeProcess]] = []
        self.signals: list[str] = []
        capture, spawn = fake.capture, fake.spawn

        def on_capture(argv):
            args = list(argv[1:])
            if args[:1] == ["exec"] and args[-2:-1] == ["core-signal"]:
                fake.calls.append(args)
                self.signals.append(args[-1])
                if args[-1] in self.ends_on and self.spawned:
                    self.spawned[-1][1].returncode = {"INT": 0, "KILL": 137}[args[-1]]
                return subprocess.CompletedProcess(argv, 0, "1\n", "")
            return capture(argv)

        def on_spawn(argv, stdout):
            process = spawn(argv, stdout)
            if "./app_main" in argv:
                self.spawned.append((list(argv[1:]), process))
            return process

        fake.capture, fake.spawn = on_capture, on_spawn


def _restart_session(tmp_path: Path, fake: ScriptedDocker, request: Callable[[isolation.SessionLaunch], None],
                     *argv: str) -> tuple[runner.SessionRunner, io.StringIO, dict]:
    """A ready session; ``request`` writes a restart request once it is ready, the plant relinks, then it ends."""
    seen: dict = {}
    logs = _FeedLogs(PLANT_LINES)
    spawn = fake.spawn
    fake.spawn = lambda argv, stdout: logs if list(argv[1:2]) == ["logs"] else spawn(argv, stdout)
    session_runner, _, err = _runner(tmp_path, fake, *argv)
    launch = session_runner.launch
    original = session_runner._write_ready

    def record(linked, announce=True):
        original(linked, announce)
        if announce:
            request(launch)
            seen["request_written"] = True
        else:
            seen["epoch"] = runner.read_ready(launch.ready_file)["epoch"]
            seen["state"] = core_restart.read_state(launch.core_restart_state_file)
            seen["core_log"] = launch.core_log.read_text()
            logs.terminate()

    original_restart = session_runner._restart_core

    def restart(request, ready):
        original_restart(request, ready)
        seen.setdefault("states", []).append(core_restart.read_state(launch.core_restart_state_file))
        if seen["states"][-1].phase == core_restart.Phase.STARTED:
            logs.queue.put("[CoreLink] relinked at epoch 2: rby1 core restarted (new instance)\n")
            logs.queue.put("[CoreLink] linked with rby1 core 0.12.0 (epoch 2, friction engine, servo model 0, "
                           "protection on)\n")
        else:
            logs.terminate()

    session_runner._write_ready = record
    session_runner._restart_core = restart
    return session_runner, err, seen


def _request(control_json: str | None = None, restart_id: str = "r1") -> Callable[[isolation.SessionLaunch], None]:
    def write(launch: isolation.SessionLaunch) -> None:
        launch.core_restart_request_file.write_text(
            core_restart.RestartRequest(restart_id, control_json, 1, "2026-12-20T00:00:00Z").render())

    return write


def test_core_restart_stops_core_starts_it_with_the_new_document_and_the_plant_relinks(tmp_path) -> None:
    fake = ScriptedDocker(keep_logs_open=True)
    cores = _CoreProcesses(fake)
    session_runner, err, seen = _restart_session(tmp_path, fake, _request("/tmp/rby1-sim/control/core-restart/r1.json"))
    assert session_runner.run() == 0
    assert cores.signals == ["INT"]
    (first, first_process), (second, _) = cores.spawned
    assert first[-3:] == ["./app_main", "isaac", "--headless"] and first_process.returncode == 0
    assert second[-5:] == ["./app_main", "isaac", "--headless", "--control-json",
                           "/tmp/rby1-sim/control/core-restart/r1.json"]
    state = seen["state"]
    assert (state.id, state.phase, state.previous_exit) == ("r1", core_restart.Phase.STARTED, 0)
    # The run's note in core.log, then the new Core's lines start at the offset the state names.
    assert seen["core_log"][:state.core_log_offset].rstrip().endswith(
        "./app_main isaac --headless --control-json /tmp/rby1-sim/control/core-restart/r1.json")
    assert seen["epoch"] == 2  # ready.json follows the relink
    assert "rby1-sim core restart: stopping Core" in err.getvalue()
    assert "Core (app_main) exited" not in err.getvalue()  # the planned end of the old Core does not end the session
    launch = session_runner.launch
    assert not launch.core_restart_request_file.exists() and not launch.core_restart_state_file.exists()


def test_the_request_stays_until_the_plant_links_to_the_new_core(tmp_path) -> None:
    fake = ScriptedDocker(keep_logs_open=True)
    _CoreProcesses(fake)
    session_runner, _, seen = _restart_session(tmp_path, fake, _request())
    launch = session_runner.launch
    restart, close = session_runner._restart_core, session_runner._close_restart
    restarts = []

    def counted(request, ready):
        restart(request, ready)
        restarts.append(request.id)
        # Open: a second rby1-sim core restart finds the request and exits 3 (its create is exclusive).
        seen["kept"] = launch.core_restart_request_file.exists()

    def recorded(epoch):
        close(epoch)
        seen["closed"] = (core_restart.read_state(launch.core_restart_state_file),
                          launch.core_restart_request_file.exists())

    session_runner._restart_core, session_runner._close_restart = counted, recorded
    assert session_runner.run() == 0
    # The request is read on every pass while it is open, yet Core is restarted once.
    assert restarts == ["r1"] and seen["kept"] is True
    state, request_left = seen["closed"]
    assert (state.id, state.phase) == ("r1", core_restart.Phase.LINKED) and "linked at epoch 2" in state.message
    assert state.core_log_offset > 0 and request_left is False


def test_a_new_request_replaces_an_open_restart_its_command_gave_up(tmp_path) -> None:
    fake = ScriptedDocker(keep_logs_open=True)
    session_runner, _, _ = _runner(tmp_path, fake)
    launch = session_runner.launch
    host.prepare_state_dir(launch.state_dir)
    taken = []
    session_runner._restart_core = lambda request, ready: taken.append(request.id)
    session_runner._open_restart = core_restart.RestartState("old", core_restart.Phase.STARTED, "started")
    _request(restart_id="old")(launch)
    session_runner._on_restart_request(True)
    assert taken == []  # still the open one
    _request(restart_id="new")(launch)
    session_runner._on_restart_request(True)
    assert taken == ["new"] and session_runner._open_restart is None


def test_an_unreadable_request_is_removed_and_the_session_goes_on(tmp_path) -> None:
    fake = ScriptedDocker(keep_logs_open=True)
    session_runner, _, err = _runner(tmp_path, fake)
    launch = session_runner.launch
    host.prepare_state_dir(launch.state_dir)
    launch.core_restart_request_file.write_text("{not json")
    session_runner._on_restart_request(True)
    assert not launch.core_restart_request_file.exists() and "ignored an unreadable" in err.getvalue()


def test_core_restart_without_a_document_keeps_core_s_arguments(tmp_path) -> None:
    fake = ScriptedDocker(keep_logs_open=True)
    cores = _CoreProcesses(fake)
    session_runner, _, seen = _restart_session(tmp_path, fake, _request(None), "--control-override",
                                               '{"protection": {"enabled": false}}')
    assert session_runner.run() == 0
    (first, _), (second, _) = cores.spawned
    assert first == second and first[-2:] == ["--control-json", "/tmp/rby1-sim/control/a_1.2.effective.json"]
    assert seen["state"].phase == core_restart.Phase.STARTED


def test_a_core_that_ignores_int_is_killed(tmp_path) -> None:
    fake = ScriptedDocker(keep_logs_open=True)
    cores = _CoreProcesses(fake, ends_on=("KILL",))
    session_runner, _, seen = _restart_session(tmp_path, fake, _request())
    assert session_runner.run() == 0
    assert cores.signals == ["INT", "KILL"] and seen["state"].previous_exit == 137


def test_a_core_that_does_not_end_is_left_running_and_the_restart_fails(tmp_path) -> None:
    fake = ScriptedDocker(keep_logs_open=True)
    cores = _CoreProcesses(fake, ends_on=())
    session_runner, _, seen = _restart_session(tmp_path, fake, _request())
    assert session_runner.run() == 0
    state, = seen["states"]
    assert state.phase == core_restart.Phase.FAILED and "left running" in state.message
    assert len(cores.spawned) == 1 and cores.signals == ["INT", "KILL"]


def test_a_restart_request_before_the_session_is_ready_is_refused(tmp_path) -> None:
    fake = ScriptedDocker(plant_lines=PLANT_LINES[:2], keep_logs_open=True)
    cores = _CoreProcesses(fake)
    session_runner, _, _ = _runner(tmp_path, fake, ready_timeout=3)
    launch = session_runner.launch
    original = session_runner._start_core
    answers = []

    def start_then_request():
        original()
        _request()(launch)

    original_restart = session_runner._restart_core

    def restart(request, ready):
        original_restart(request, ready)
        answers.append(core_restart.read_state(launch.core_restart_state_file))

    session_runner._start_core = start_then_request
    session_runner._restart_core = restart
    assert session_runner.run() == ExitCode.PEER_LOST  # never ready: the plant never linked
    assert answers[0].phase == core_restart.Phase.FAILED and "not ready" in answers[0].message
    assert cores.signals == [] and len(cores.spawned) == 1


def test_the_container_names_its_launcher_and_a_watchdog_is_tied_to_the_run(tmp_path) -> None:
    fake = ScriptedDocker(plant_exits_after_ready=True)
    tied: list[list[str]] = []
    watchdog = FakeProcess()

    def spawn_tied(argv):
        tied.append(list(argv[1:]))
        return watchdog

    session_runner, _, _ = _runner(tmp_path, fake)
    session_runner.docker = docker.DockerCli(capture=fake.capture, spawner=fake.spawn, tied_spawner=spawn_tied)
    assert session_runner.run() == 0
    run_call = next(call for call in fake.calls if call[:1] == ["run"])
    assert f"{isolation.LAUNCHER_PID_LABEL}=4242" in run_call
    assert f"{isolation.LAUNCHER_STARTED_LABEL}=test:4242" in run_call
    assert tied == [["exec", "--interactive", "rby1-sim-s1", "bash", "-c", isolation.WATCHDOG_SCRIPT]]
    assert watchdog.terminated  # the cleanup ends it after the container is gone
    commands = _commands(fake)
    assert commands.index("run --detach") < commands.index("stop --time")


@pytest.mark.skipif(sys.platform == "win32", reason="the script runs in the session's Linux container")
def test_the_watchdog_ends_on_end_of_file_and_stops_pid_1() -> None:
    """The script itself: cat until end-of-file, then TERM to the entry point (PID 1), whose output docker keeps."""
    script = isolation.WATCHDOG_SCRIPT
    assert script.startswith("cat >/dev/null;") and script.endswith("kill -TERM 1")
    result = subprocess.run(["bash", "-c", script.replace("/proc/1/fd/1", "/dev/stdout").replace(
        "kill -TERM 1", "echo stopped")], input="", capture_output=True, text=True, timeout=10, check=True)
    assert result.stdout.splitlines() == ["[rby1-sim] watchdog: rby1-sim run is gone; stopping the session",
                                          "stopped"]


def test_the_dry_run_names_no_launcher(tmp_path) -> None:
    launch = _launch(tmp_path)
    assert not any(isolation.LAUNCHER_PID_LABEL in arg for arg in launch.run_args())
    assert launch.core_exec_args("/x.json")[-2:] == ["--control-json", "/x.json"]


def test_a_mujoco_core_restart_keeps_the_torque_protocol(tmp_path) -> None:
    launch = _launch(tmp_path, "--engine", "mujoco", "--model", "m_v1.3")
    assert launch.core_exec_args("/x.json")[-7:] == ["./app_main", "isaac", "--headless", "--plant-protocol",
                                                    "torque", "--control-json", "/x.json"]


# --- renderer container (P5.03) -----------------------------------------------------------------------------------------

def _close_viewer_when_ready(session_runner: runner.SessionRunner, fake: ScriptedDocker, code: int,
                             then_stop: bool = False) -> None:
    """Once the session is ready, end the renderer container with ``code`` (its window closed, or TERM)."""
    original = session_runner._write_ready

    def ready_then_close(linked, announce=True):
        original(linked, announce)
        fake.renderer_exit = code
        fake.renderer.returncode = 0  # its docker logs --follow returns
        if then_stop:
            # After the runner noticed the renderer: a later rby1-sim stop ends the session.
            fake.on_exit_query = None
            threading_timer = __import__("threading").Timer(
                0.3, lambda: session_runner.launch.stop_file.write_text("requested_by=2\n"))
            threading_timer.start()

    session_runner._write_ready = ready_then_close


def test_closing_the_viewer_ends_a_renderer_session_with_its_code(tmp_path) -> None:
    fake = ScriptedDocker(keep_logs_open=True)
    session_runner, _, err = _runner(tmp_path, fake, "--split-renderer")
    _close_viewer_when_ready(session_runner, fake, 0)
    assert session_runner.run() == 0
    assert "the renderer exited with 0" in err.getvalue() and "stopping the session" in err.getvalue()
    runs = [call for call in fake.calls if call[:1] == ["run"]]
    assert [call[call.index("--name") + 1] for call in runs] == ["rby1-sim-s1", "rby1-sim-s1-renderer"]
    stops = [call[-1] for call in fake.calls if call[:1] == ["stop"]]
    assert stops == ["rby1-sim-s1-renderer", "rby1-sim-s1"]  # out of the shared namespace first
    volume_calls = [" ".join(call) for call in fake.calls if call[:1] == ["volume"]]
    assert sum(" create " in f" {call} " and "-renderer-" in call for call in volume_calls) == \
        len(isolation.CACHE_VOLUMES)
    assert volume_calls[-1] == "volume rm rby1-sim-s1-run"
    assert any(call.startswith("volume create --driver local") for call in volume_calls)


def test_keep_running_without_viewer_outlives_the_renderer(tmp_path) -> None:
    fake = ScriptedDocker(keep_logs_open=True)
    session_runner, _, err = _runner(tmp_path, fake, "--split-renderer", "--keep-running-without-viewer")
    _close_viewer_when_ready(session_runner, fake, 143, then_stop=True)
    # It ends only through rby1-sim stop (exit 143 as TERM), not with the renderer.
    assert session_runner.run() == 143
    text = err.getvalue()
    assert "the renderer exited with 143; physics and Core keep running" in text
    assert "rby1-sim stop --session s1" in text and "rby1-sim stop asked to end the session" in text
    assert text.index("physics and Core keep running") < text.index("rby1-sim stop asked")


def test_a_renderer_that_cannot_start_ends_the_session_cleanly(tmp_path) -> None:
    fake = ScriptedDocker(keep_logs_open=True, renderer_run_error="no such image")
    session_runner, _, _ = _runner(tmp_path, fake, "--split-renderer")
    with pytest.raises(ConfigError, match="docker run of the renderer failed"):
        session_runner.run()
    stops = [call[-1] for call in fake.calls if call[:1] == ["stop"]]
    assert stops == ["rby1-sim-s1"]  # no renderer to stop; the plant goes
    assert ["volume", "rm", "rby1-sim-s1-run"] in fake.calls


def test_the_renderer_has_its_own_watchdog_and_names_its_run(tmp_path) -> None:
    """P3.10b covers the renderer (wave 8): a SIGKILLed run leaves neither container holding the GPU."""
    fake = ScriptedDocker(keep_logs_open=True)
    session_runner, _, _ = _runner(tmp_path, fake, "--split-renderer")
    _close_viewer_when_ready(session_runner, fake, 0)
    assert session_runner.run() == 0
    watchdogs = [call for call in fake.calls if call[:2] == ["exec", "--interactive"]]
    assert [call[2] for call in watchdogs] == ["rby1-sim-s1", "rby1-sim-s1-renderer"]
    assert all(call[3:5] == ["bash", "-c"] and call[5] == isolation.WATCHDOG_SCRIPT for call in watchdogs)
    renderer_run = next(call for call in fake.calls if call[:1] == ["run"] and "rby1-sim-s1-renderer" in call)
    assert f"{isolation.LAUNCHER_PID_LABEL}=4242" in renderer_run
    # The renderer's watchdog starts only once its container does.
    assert fake.calls.index(renderer_run) < fake.calls.index(watchdogs[1])


def test_a_renderer_that_cannot_start_gets_no_watchdog(tmp_path) -> None:
    fake = ScriptedDocker(keep_logs_open=True, renderer_run_error="no such image")
    session_runner, _, _ = _runner(tmp_path, fake, "--split-renderer")
    with pytest.raises(ConfigError):
        session_runner.run()
    assert [call[2] for call in fake.calls if call[:2] == ["exec", "--interactive"]] == ["rby1-sim-s1"]
