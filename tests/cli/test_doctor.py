# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``rby1-sim doctor`` (P3.11): table tests of every check against fake command outputs, and the command line."""
from __future__ import annotations

import json
import subprocess
import sys
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path

import pytest
from cli_host import RELEASE_TEXT, Host

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "image"))
from image_fakes import ENGINE_DIGEST, FakeImages, build_info, engine_labels, inspect  # noqa: E402

from rby1_sim import release  # noqa: E402
from rby1_sim.cli import docker, doctor, session  # noqa: E402
from rby1_sim.cli.doctor import Status  # noqa: E402
from rby1_sim.cli.main import build_parser  # noqa: E402
from rby1_sim.common.errors import ConfigError, ExitCode  # noqa: E402

LOCAL_IMAGE = "rby1-sim-isaac-local:0.13.0-m_v1.3"
GPU_ROW = "NVIDIA GeForce RTX 5090, 580.95.05, 32607 MiB"
INFO = {"ServerVersion": "29.1.3", "Runtimes": {"runc": {}, "nvidia": {}}, "DockerRootDir": "/var/lib/docker",
        "SecurityOptions": ["name=apparmor", "name=seccomp,profile=builtin"]}


class Images(FakeImages):
    def inspect(self, reference: str) -> Mapping:
        if reference not in self.inspects:
            raise ConfigError(f"image {reference} is not on this host")
        return super().inspect(reference)


def _good_images() -> Images:
    images = Images()
    images.add(LOCAL_IMAGE, inspect(engine_labels(), ENGINE_DIGEST), build_info())
    return images


@dataclass
class FakeHost:
    """The host programs doctor runs, as a table of results; everything not listed fails like a missing tool."""

    info: Mapping | str | None = field(default_factory=lambda: dict(INFO))
    info_error: str = ""
    programs: dict[str, subprocess.CompletedProcess] = field(default_factory=dict)
    containers: dict[str, subprocess.CompletedProcess] = field(default_factory=dict)  # entrypoint -> result
    which: set[str] = field(default_factory=set)
    free_gb: float | None = 120.0
    bound: Sequence[tuple[str, int]] = ()
    existing: set[str] = field(default_factory=lambda: {"/tmp/.X11-unix/X0"})
    running_containers: set[str] = field(default_factory=set)
    calls: list[list[str]] = field(default_factory=list)

    def __post_init__(self) -> None:
        self.programs.setdefault("nvidia-smi", subprocess.CompletedProcess([], 0, GPU_ROW + "\n", ""))
        self.programs.setdefault("xauth", subprocess.CompletedProcess([], 0, "0100 0004 6b6a 0001 30 0012 ...\n", ""))
        self.containers.setdefault("nvidia-smi", subprocess.CompletedProcess(
            [], 0, "GPU 0: NVIDIA GeForce RTX 5090 (UUID: GPU-0)\n", ""))
        self.containers.setdefault("chrt", subprocess.CompletedProcess([], 0, "", ""))

    def docker_capture(self, argv: Sequence[str]) -> subprocess.CompletedProcess:
        args = list(argv[1:])
        self.calls.append(args)
        match args:
            case ["info", *_]:
                if self.info is None:
                    raise FileNotFoundError("docker")
                if self.info_error:
                    return subprocess.CompletedProcess(argv, 1, "", self.info_error)
                text = self.info if isinstance(self.info, str) else json.dumps(self.info)
                return subprocess.CompletedProcess(argv, 0, text, "")
            case ["run", *rest]:
                entrypoint = rest[rest.index("--entrypoint") + 1]
                return self.containers[entrypoint]
            case ["container", "inspect", "--format", _, name]:
                if name in self.running_containers:
                    return subprocess.CompletedProcess(argv, 0, "true\n", "")
                return subprocess.CompletedProcess(argv, 1, "", f"Error: No such container: {name}")
        raise AssertionError(f"unexpected docker call {args}")

    def run(self, argv: Sequence[str]) -> subprocess.CompletedProcess:
        self.calls.append(list(argv))
        if argv[0] not in self.programs:
            raise FileNotFoundError(argv[0])
        return self.programs[argv[0]]

    def read_proc(self, path: str) -> str:
        protocol = Path(path).name.rstrip("6")
        rows = [f" 0: 0100007F:{number:04X} 00000000:0000 {'0A' if kind == 'tcp' else '07'}"
                for kind, number in self.bound if kind == protocol]
        if path.endswith("6"):
            raise FileNotFoundError(path)
        return "header\n" + "\n".join(rows) + "\n"

    def machine(self, tmp_path: Path, environ: Mapping[str, str], *, platform: str = "linux", arch: str = "x86_64",
                python=(3, 12, 3), images: Images | None = None, grippers: Sequence[str] = ("rb_gripper",)):
        root = tmp_path / "assets" / "gripper"
        for name in grippers:
            (root / name).mkdir(parents=True, exist_ok=True)
        return doctor.DoctorHost(
            environ=environ, platform=platform, machine=arch, python=python,
            docker=docker.DockerCli(capture=self.docker_capture, spawner=_no_spawn),
            images=images if images is not None else _good_images(), run=self.run,
            which=lambda name: f"/usr/bin/{name}" if name in self.which else None,
            disk_free_gb=lambda path: self.free_gb, read_proc=self.read_proc,
            path_exists=lambda path: not self.existing.isdisjoint({str(path), path.as_posix()}), gripper_root=root,
            address_is_local=lambda address: address != "192.0.2.10")


def _no_spawn(argv, stdout):
    raise AssertionError("doctor spawned a process")


def _target(tmp_path: Path, *argv: str, platform: str = "linux", environ: Mapping[str, str] | None = None,
            image: str | None = LOCAL_IMAGE, fifo: bool = False) -> doctor.Target:
    args = build_parser().parse_args(["doctor", "--model", "m_v1.3", *argv])
    environ = environ if environ is not None else {"HOME": str(tmp_path)}
    plan = session.plan_session("doctor", args, environ, release.parse(RELEASE_TEXT, "release.toml"), platform)
    return doctor.Target(plan, image or plan.image.pinned_ref, local_image=image is not None, fifo=fifo)


def _environ(tmp_path: Path, **extra: str) -> dict[str, str]:
    return {"HOME": str(tmp_path), "XDG_CONFIG_HOME": str(tmp_path / "config"),
            "RBY1_SIM_PORT_LOCK_DIR": str(tmp_path / "locks"), **extra}


def _accept_eula(environ: Mapping[str, str]) -> None:
    path = Path(environ["XDG_CONFIG_HOME"]) / "rby1-sim" / "consent.toml"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("nvidia_isaac_sim_eula_accepted = true\n")


def _by_name(checks: Sequence[doctor.Check]) -> dict[str, doctor.Check]:
    return {check.name: check for check in checks}


# --- the whole table on a good host ----------------------------------------------------------------------------------


def test_a_good_host_passes_every_check(tmp_path) -> None:
    environ = _environ(tmp_path, DISPLAY=":0")
    _accept_eula(environ)
    fake = FakeHost()
    checks = doctor.run_checks(fake.machine(tmp_path, environ), _target(tmp_path, "--sdk-port", "50681",
                                                                        environ=environ))
    statuses = {check.name: check.status for check in checks}
    assert doctor.failed(checks) == 0, doctor.report_lines(checks)
    assert statuses == {
        "Python": Status.OK, "platform": Status.OK, "docker daemon": Status.OK, "GPU": Status.OK,
        "NVIDIA Container Toolkit": Status.OK, "disk space": Status.OK, LOCAL_IMAGE: Status.OK,
        "GPU in a container": Status.OK, "SCHED_FIFO": Status.SKIP, "DISPLAY": Status.OK, "X11 cookie": Status.OK,
        "tcp:50681": Status.OK, "NVIDIA Isaac Sim license": Status.OK, "gripper folders": Status.OK,
    }
    # the GPU container runs offline and never pulls
    gpu = next(call for call in fake.calls if call[:1] == ["run"])
    assert gpu[:7] == ["run", "--rm", "--pull", "never", "--network", "none", "--gpus"]


# --- one row per finding -----------------------------------------------------------------------------------------


@dataclass
class Row:
    name: str  # the check that must report it
    status: Status
    detail: str  # a part of its detail
    fake: dict = field(default_factory=dict)
    argv: tuple[str, ...] = ("--headless",)
    machine: dict = field(default_factory=dict)
    environ: dict = field(default_factory=dict)
    image: str | None = LOCAL_IMAGE
    fix: str = ""


ROWS = [
    Row("Python", Status.FAIL, "3.9.18", machine={"python": (3, 9, 18)}, fix="apt install python3"),
    Row("platform", Status.WARN, "arm64 engine images are experimental", machine={"arch": "aarch64"}),
    Row("platform", Status.WARN, "darwin arm64", machine={"platform": "darwin", "arch": "arm64"}),
    Row("docker", Status.FAIL, "not installed", fake={"info": None}, fix="docs.docker.com"),
    Row("docker daemon", Status.FAIL, "permission denied", fix="usermod -aG docker",
        fake={"info_error": "permission denied while trying to connect to the Docker daemon socket"}),
    Row("docker daemon", Status.FAIL, "Cannot connect", fake={"info_error": "Cannot connect to the Docker daemon"},
        fix="systemctl start docker"),
    Row("docker daemon", Status.FAIL, "Docker 19.03.8", fake={"info": {**INFO, "ServerVersion": "19.03.8"}}),
    Row("docker daemon", Status.OK, "rootless", fake={"info": {**INFO, "SecurityOptions": ["name=rootless"]}}),
    Row("docker daemon", Status.FAIL, "no JSON", fake={"info": "not json"}),
    Row("GPU", Status.FAIL, "nvidia-smi not found", fake={"programs": {"nvidia-smi": None}}),
    Row("GPU", Status.FAIL, "reports no GPU",
        fake={"programs": {"nvidia-smi": subprocess.CompletedProcess([], 9, "", "NVIDIA-SMI has failed")}}),
    Row("NVIDIA Container Toolkit", Status.FAIL, "not found", fake={"info": {**INFO, "Runtimes": {"runc": {}}}},
        fix="nvidia-ctk runtime configure"),
    Row("NVIDIA Container Toolkit", Status.OK, "installed",
        fake={"info": {**INFO, "Runtimes": {"runc": {}}}, "which": {"nvidia-ctk"}}),
    # the reference machine of P3.11: 19 GB free fails for a pull of the isaac image
    Row("disk space", Status.FAIL, "19 GB free at /var/lib/docker; pulling the engine image needs 40 GB",
        fake={"free_gb": 19.0}, image=None),
    Row("disk space", Status.OK, "19 GB free", fake={"free_gb": 19.0}),
    # a local --image is built, never pulled: missing, it fails the image check and the disk check asks for no pull
    Row("disk space", Status.OK, "19 GB free at /var/lib/docker", fake={"free_gb": 19.0},
        machine={"images": Images()}),
    Row("disk space", Status.WARN, "4 GB free at /var/lib/docker; a session's Isaac Sim caches",
        fake={"free_gb": 4.0}, machine={"images": Images()}),
    Row("disk space", Status.WARN, "4 GB free", fake={"free_gb": 4.0}),
    Row("disk space", Status.SKIP, "Docker Desktop", fake={"free_gb": None}),
    Row(LOCAL_IMAGE, Status.FAIL, "not on this host", machine={"images": Images()}),
    Row("example/rby1-sim-isaac:0.12.0-m_v1.3-isaac6.2.0@sha256:" + "c" * 64, Status.WARN,
        "rby1-sim run pulls it", machine={"images": Images()}, image=None, fix="rby1-sim pull --model m_v1.3"),
    Row("pinned image", Status.WARN, "rby1-sim run cannot start it", image=None, fix="--image"),
    Row(LOCAL_IMAGE, Status.FAIL, "label com.rainbow-robotics.rby1.robot is 'a'",
        machine={"images": Images().add(LOCAL_IMAGE, inspect(engine_labels(**{
            "com.rainbow-robotics.rby1.robot": "a"})), build_info())}),
    Row("GPU in a container", Status.FAIL, "could not select device driver",
        fake={"containers": {"nvidia-smi": subprocess.CompletedProcess(
            [], 125, "", "docker: Error response from daemon: could not select device driver \"\"")}}),
    Row("GPU in a container", Status.SKIP, "not on this host yet", machine={"images": Images()}, image=None),
    Row("SCHED_FIFO", Status.OK, "SCHED_FIFO 10", argv=("--headless", "--fifo")),
    Row("SCHED_FIFO", Status.FAIL, "Operation not permitted", argv=("--headless", "--fifo"),
        fake={"containers": {"chrt": subprocess.CompletedProcess([], 1, "", "chrt: failed to set pid 0's policy: "
                                                                          "Operation not permitted")}}),
    Row("X11", Status.SKIP, "headless session"),
    Row("X11", Status.SKIP, "forced headless", argv=(), machine={"platform": "win32", "arch": "AMD64"}),
    Row("DISPLAY", Status.FAIL, "not set", argv=(), fix="--headless"),
    Row("DISPLAY", Status.FAIL, "TCP or SSH display", argv=(), environ={"DISPLAY": "localhost:10.0"}),
    Row("X socket", Status.FAIL, "/tmp/.X11-unix/X1 does not exist", argv=(), environ={"DISPLAY": ":1"}),
    Row("X11 cookie", Status.FAIL, "none for :0", argv=(), environ={"DISPLAY": ":0"},
        fake={"programs": {"xauth": subprocess.CompletedProcess([], 0, "", "")}}),
    Row("xauth", Status.FAIL, "not installed", argv=(), environ={"DISPLAY": ":0"},
        fake={"programs": {"xauth": None}}, fix="apt install xauth"),
    # DEC-09: the default SDK port, taken by another Core on this host
    Row("tcp:50051", Status.FAIL, "in use on this host", fake={"bound": [("tcp", 50051)]}, fix="50681-50690"),
    Row("udp:55008", Status.FAIL, "in use", fake={"bound": [("udp", 55008)]},
        argv=("--headless", "--gripper", "--sdk-port", "50681")),
    # DEC-87: the address of the SDK port
    Row("SDK address", Status.WARN, "published on 0.0.0.0:50051. gRPC has no authentication",
        argv=("--headless", "--sdk-host", "0.0.0.0"), fix="Leave --sdk-host out"),
    Row("SDK address", Status.OK, "127.0.0.2, reachable from this host only",
        argv=("--headless", "--sdk-host", "127.0.0.2")),
    Row("SDK address", Status.FAIL, "192.0.2.10 is not an address of this host",
        argv=("--headless", "--sdk-host", "192.0.2.10")),
    Row("udp:55007", Status.OK, "free", argv=("--headless", "--gripper", "--sdk-port", "50681")),
    Row("NVIDIA Isaac Sim license", Status.WARN, "not accepted yet", environ={"_no_eula": "1"},
        fix="--accept-nvidia-eula"),
    Row("old gripper folders", Status.WARN, "custom_gripper, my_hand in", machine={"grippers": (
        "rb_gripper", "custom_gripper", "my_hand")}, fix="--gripper-dir"),
    Row("gripper.name", Status.FAIL, "'custom_gripper': the engine image carries only rb_gripper",
        argv=("--headless", "--gripper", "--gripper-name", "custom_gripper", "--sdk-port", "50681")),
]


@pytest.mark.parametrize("row", ROWS, ids=[f"{row.name}-{row.status.value}-{index}" for index, row in enumerate(ROWS)])
def test_each_finding_is_reported_with_its_fix(tmp_path, row: Row) -> None:
    environ = _environ(tmp_path, **{key: value for key, value in row.environ.items() if not key.startswith("_")})
    if "_no_eula" not in row.environ:
        _accept_eula(environ)
    fake_options = dict(row.fake)
    programs = fake_options.pop("programs", {})
    fake = FakeHost(**fake_options)
    for program, result in programs.items():
        # None: the program is not installed
        if result is None:
            fake.programs.pop(program)
        else:
            fake.programs[program] = result
    machine_options = dict(row.machine)
    platform = machine_options.get("platform", "linux")
    machine = fake.machine(tmp_path, environ, **machine_options)
    fifo = "--fifo" in row.argv
    argv = tuple(arg for arg in row.argv if arg != "--fifo")
    checks = doctor.run_checks(machine, _target(tmp_path, *argv, platform=platform, environ=environ,
                                                image=row.image, fifo=fifo))
    found = [check for check in checks if check.name == row.name]
    assert found, f"no check {row.name!r} in {[check.name for check in checks]}"
    check = next((check for check in found if check.status is row.status), found[0])
    assert check.status is row.status, doctor.report_lines(checks)
    assert row.detail in check.detail
    assert row.fix in check.fix


def test_a_port_locked_by_a_running_session_fails(tmp_path) -> None:
    environ = _environ(tmp_path)
    lock = tmp_path / "locks" / "50681"
    lock.mkdir(parents=True)
    (lock / "owner").write_text("container=rby1-sim-other\npid=999999901\ncreated=x\n")
    fake = FakeHost(running_containers={"rby1-sim-other"})
    checks = _by_name(doctor.run_checks(fake.machine(tmp_path, environ), _target(
        tmp_path, "--headless", "--sdk-port", "50681", environ=environ)))
    assert checks["tcp:50681"].status is Status.FAIL
    assert "locked by container rby1-sim-other" in checks["tcp:50681"].detail
    # a stale lock (container gone, PID gone) is taken over by run: not a failure
    fake.running_containers.clear()
    checks = _by_name(doctor.run_checks(fake.machine(tmp_path, environ), _target(
        tmp_path, "--headless", "--sdk-port", "50681", environ=environ)))
    assert checks["tcp:50681"].status is Status.OK


def test_without_docker_the_docker_checks_are_skipped_not_crashed(tmp_path) -> None:
    environ = _environ(tmp_path)
    checks = _by_name(doctor.run_checks(FakeHost(info=None).machine(tmp_path, environ),
                                        _target(tmp_path, "--headless", environ=environ)))
    assert checks["docker"].status is Status.FAIL
    assert checks[LOCAL_IMAGE].status is Status.SKIP and "GPU in a container" not in checks


def test_the_image_grippers_are_the_dockerfile_s() -> None:
    dockerfile = (Path(__file__).resolve().parents[2] / "docker" / "isaac.Dockerfile").read_text()
    copied = {line.split("assets/grippers/")[1].split("/")[0] for line in dockerfile.splitlines()
              if line.startswith("COPY") and "assets/grippers/" in line}
    assert copied == set(doctor.IMAGE_GRIPPERS)


# --- command line ------------------------------------------------------------------------------------------------


def _cli(tmp_path: Path, fake: FakeHost, environ: dict[str, str], **machine) -> Host:
    cli = Host(tmp_path, environ, platform=machine.get("platform", "linux"))
    cli.doctor_host = fake.machine(tmp_path, environ, **machine)
    return cli


def test_doctor_json_document_and_exit_codes(tmp_path) -> None:
    environ = _environ(tmp_path)
    _accept_eula(environ)
    good = _cli(tmp_path, FakeHost(), environ).run("doctor", "--json", "--headless", "--model", "m_v1.3",
                                                    "--image", LOCAL_IMAGE, "--sdk-port", "50681")
    assert good.code == 0, good.stdout
    document = good.json()
    assert (document["format"], document["format_version"], document["ok"]) == ("rby1.sim.doctor", "1.0", True)
    assert document["session"] == {"name": "default", "robot": {"model": "m", "version": "1.3"}, "engine": "isaac",
                                   "image_ref": LOCAL_IMAGE, "headless": True, "ports": ["tcp:50681"]}
    assert set(document["summary"]) == {"ok", "warn", "fail", "skip", "info"}
    assert all(set(check) == {"section", "name", "status", "detail", "fix"} for check in document["checks"])
    bad = _cli(tmp_path, FakeHost(free_gb=19.0), environ).run("doctor", "--headless", "--model", "m_v1.3")
    assert bad.code == ExitCode.CONFIG
    assert "[FAIL] disk space: 19 GB free" in bad.stdout and "summary: 1 failed" in bad.stdout


def test_doctor_on_a_host_without_docker_still_prints_json(tmp_path) -> None:
    """What the hosted macOS and Windows CI runs (cli-hosts): no Docker there, a valid document, exit 3."""
    environ = _environ(tmp_path)
    result = _cli(tmp_path, FakeHost(info=None), environ, platform="darwin", arch="arm64").run("doctor", "--json")
    assert result.code == ExitCode.CONFIG
    document = result.json()
    assert document["ok"] is False and document["session"]["headless"] is True
    assert {check["name"]: check["status"] for check in document["checks"]}["docker"] == "fail"


def test_doctor_resolves_the_settings_as_run_does(tmp_path, monkeypatch) -> None:
    monkeypatch.chdir(tmp_path)
    profile = Host(tmp_path, _environ(tmp_path)).profile("bad.toml", 'schema_version = "1.0"\n[engine]\nheadles = 1\n')
    result = _cli(tmp_path, FakeHost(), _environ(tmp_path)).run("doctor", "--profile", profile)
    assert result.code == ExitCode.CONFIG
    assert "engine.headles: unknown key" in result.stderr


def test_the_fifo_check_asks_for_scheduling_as_a_session_does(tmp_path) -> None:
    """Only the rtprio limit, as `run --fifo-priority` gives the plant: no capability (wave 8)."""
    environ = _environ(tmp_path)
    fake = FakeHost()
    doctor.run_checks(fake.machine(tmp_path, environ), _target(tmp_path, "--headless", environ=environ, fifo=True))
    chrt = next(call for call in fake.calls if call[:1] == ["run"] and "chrt" in call)
    assert "--cap-add" not in chrt and not any("SYS_NICE" in argument for argument in chrt)
    assert chrt[chrt.index("--ulimit") + 1] == f"rtprio={doctor.FIFO_PRIORITY}:{doctor.FIFO_PRIORITY}"
    assert chrt[chrt.index("--network") + 1] == "none"
