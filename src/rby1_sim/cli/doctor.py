# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``rby1-sim doctor``: can this host run the session ``rby1-sim run`` would start, and how to fix what is missing.

Adapted from the reference release's ``tools/doctor.py`` (reuse cleared by S0.06): the same idea of running the real
operation where it is cheap (``docker info``, ``xauth nlist``, a container that runs ``nvidia-smi``) and of naming
the fix with every failure, applied to what a P3.09 session needs: Docker without sudo, the NVIDIA container
toolkit, disk space, an X display and cookie for the window, free and unlocked host ports, the engine image and its
labels, the license consent, and no user gripper left in the old ``assets/gripper/<name>/`` layout. The settings
are resolved exactly as ``run`` resolves them, so ``rby1-sim doctor --model m_v1.3 --gripper --sdk-port 50681``
checks that session.

Every check is a function of :class:`DoctorHost`, the only way to the host, so the tests feed them fake command
outputs (table tests, P3.11). A failed check makes ``doctor`` exit 3 (DEC-08: environment); warnings do not.
"""
from __future__ import annotations

import enum
import json
import os
import platform as platform_module
import re
import shutil
import subprocess
import sys
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path

from rby1_sim.cli import host, isolation
from rby1_sim.cli.docker import DockerCli, last_line
from rby1_sim.cli.session import SessionPlan
from rby1_sim.common.errors import ConfigError
from rby1_sim.common.paths import repo_assets_dir
from rby1_sim.image import verify
from rby1_sim.image.docker import DockerImages

DOCTOR_FORMAT = "rby1.sim.doctor"
DOCTOR_FORMAT_VERSION = "1.0"
MIN_PYTHON = (3, 10)
# `docker run --pull never` and `--mount` CSV quoting, which sessions use, need Docker 20.10.
MIN_DOCKER = (20, 10)
# An Isaac engine image is about 32 GB, and a pull unpacks its layers next to the download.
MIN_FREE_GB_FOR_PULL = 40.0
# What a session with the image already present still writes: Isaac Sim caches (named volumes) and logs.
MIN_FREE_GB_WITH_IMAGE = 10.0
# Grippers the engine image carries (docker/isaac.Dockerfile, assets-tree): the only ones a session can load.
IMAGE_GRIPPERS = ("rb_gripper",)
# The SCHED_FIFO priority a FIFO opt-in would ask for (the reference release ran Core and the plant at 10).
FIFO_PRIORITY = 10
X11_SOCKET_DIR = Path(isolation.X11_SOCKET_DIR)


class Status(enum.Enum):
    OK = "ok"
    WARN = "warn"
    FAIL = "fail"
    SKIP = "skip"
    INFO = "info"


_MARKS = {Status.OK: "[ OK ]", Status.WARN: "[WARN]", Status.FAIL: "[FAIL]", Status.SKIP: "[SKIP]",
          Status.INFO: "[INFO]"}


@dataclass(frozen=True)
class Check:
    section: str
    name: str
    status: Status
    detail: str = ""
    fix: str = ""

    def document(self) -> dict[str, str]:
        return {"section": self.section, "name": self.name, "status": self.status.value, "detail": self.detail,
                "fix": self.fix}


CommandRunner = Callable[[Sequence[str]], subprocess.CompletedProcess]


def _run_command(argv: Sequence[str]) -> subprocess.CompletedProcess:
    return subprocess.run(list(argv), capture_output=True, text=True, stdin=subprocess.DEVNULL, check=False,
                          timeout=120)


def _disk_free_gb(path: str) -> float | None:
    try:
        stat = os.statvfs(path)
    except (OSError, AttributeError):  # Docker Desktop: the root dir is inside its VM; Windows has no statvfs
        return None
    return stat.f_bavail * stat.f_frsize / 1e9


@dataclass(frozen=True)
class DoctorHost:
    """Everything the checks read; tests replace every part (no check touches the host otherwise)."""

    environ: Mapping[str, str]
    platform: str
    docker: DockerCli
    images: DockerImages
    machine: str = field(default_factory=platform_module.machine)
    python: tuple[int, int, int] = tuple(sys.version_info[:3])
    run: CommandRunner = _run_command
    which: Callable[[str], str | None] = shutil.which
    disk_free_gb: Callable[[str], float | None] = _disk_free_gb
    read_proc: Callable[[str], str] | None = None
    address_is_local: Callable[[str], bool] = host.address_is_local
    path_exists: Callable[[Path], bool] = Path.exists
    gripper_root: Path = field(default_factory=lambda: Path(repo_assets_dir()) / "gripper")

    def command(self, *argv: str) -> subprocess.CompletedProcess | None:
        """A host program's result, None when it is not installed or hangs."""
        try:
            return self.run(list(argv))
        except (FileNotFoundError, subprocess.TimeoutExpired):
            return None


@dataclass(frozen=True)
class Target:
    """The session the checks are about, from the resolved settings."""

    plan: SessionPlan
    image_ref: str
    local_image: bool  # --image: a local build, never pulled
    fifo: bool = False

    @property
    def engine(self) -> str:
        return self.plan.config.profile.engine.name

    @property
    def isaac(self) -> bool:
        return self.engine == "isaac"

    @property
    def headless(self) -> bool:
        return self.plan.config.profile.engine.headless


# --- host ----------------------------------------------------------------------------------------------------------


def check_platform(machine: DoctorHost, target: Target) -> list[Check]:
    checks = []
    version = ".".join(map(str, machine.python))
    if machine.python[:2] >= MIN_PYTHON:
        checks.append(Check("host", "Python", Status.OK, version))
    else:
        checks.append(Check("host", "Python", Status.FAIL, f"{version}; rby1-sim needs {'.'.join(map(str, MIN_PYTHON))}"
                            " or newer", "Ubuntu 22.04 ships Python 3.10: sudo apt install python3"))
    arch = machine.machine.lower()
    if machine.platform == "linux" and arch in ("x86_64", "amd64"):
        checks.append(Check("host", "platform", Status.OK, f"Linux {machine.machine}"))
    elif machine.platform == "linux" and arch in ("aarch64", "arm64"):
        checks.append(Check("host", "platform", Status.WARN, f"Linux {machine.machine}: arm64 engine images are "
                            "experimental (DEC-47)"))
    else:
        checks.append(Check("host", "platform", Status.WARN,
                            f"{machine.platform} {machine.machine}: Isaac Sim sessions are tested on Linux x86_64 with "
                            "an NVIDIA GPU; here they run headless at best (DEC-48)",
                            "Use a Linux PC with an NVIDIA GPU for Isaac Sim sessions"))
    return checks


# --- docker --------------------------------------------------------------------------------------------------------


def docker_info(machine: DoctorHost) -> tuple[list[Check], dict | None]:
    """``docker info``: installed, reachable without sudo, its version. The info is None when it is not usable."""
    try:
        result = machine.docker.call("info", "--format", "{{json .}}")
    except ConfigError:
        return [Check("docker", "docker", Status.FAIL, "not installed",
                      "Install Docker Engine: https://docs.docker.com/engine/install/")], None
    if result.returncode != 0:
        message = last_line(result)
        fix = "Start the Docker daemon (sudo systemctl start docker) or Docker Desktop"
        if "permission denied" in f"{result.stderr}{result.stdout}".lower():
            fix = ("Allow this account to use Docker without sudo: sudo usermod -aG docker $USER, then log out and "
                   "back in (or use rootless Docker)")
        return [Check("docker", "docker daemon", Status.FAIL, message, fix)], None
    try:
        info = json.loads(result.stdout)
    except ValueError:
        info = None
    if not isinstance(info, dict):
        return [Check("docker", "docker daemon", Status.FAIL, "docker info printed no JSON object",
                      "Update Docker")], None
    checks = []
    server = str(info.get("ServerVersion") or "?")
    if _version_tuple(server) >= MIN_DOCKER:
        rootless = any("rootless" in str(option) for option in info.get("SecurityOptions") or ())
        checks.append(Check("docker", "docker daemon", Status.OK,
                            f"Docker {server}{', rootless' if rootless else ''}, usable without sudo"))
    else:
        checks.append(Check("docker", "docker daemon", Status.FAIL,
                            f"Docker {server}; sessions need {'.'.join(map(str, MIN_DOCKER))} or newer",
                            "Update Docker: https://docs.docker.com/engine/install/"))
    return checks, info


def _version_tuple(text: str) -> tuple[int, ...]:
    numbers = re.findall(r"\d+", text)[:2]
    return tuple(int(number) for number in numbers) if numbers else (0,)


def check_nvidia(machine: DoctorHost, target: Target, info: Mapping) -> list[Check]:
    if not target.isaac:
        return [Check("gpu", "NVIDIA", Status.SKIP, f"engine {target.engine} needs no GPU")]
    checks = []
    smi = machine.command("nvidia-smi", "--query-gpu=name,driver_version,memory.total", "--format=csv,noheader")
    if smi is not None and smi.returncode == 0 and smi.stdout.strip():
        for row in smi.stdout.strip().splitlines():
            checks.append(Check("gpu", "GPU", Status.OK, row.strip()))
    else:
        checks.append(Check("gpu", "GPU", Status.FAIL, "nvidia-smi reports no GPU" if smi is not None
                            else "nvidia-smi not found", "Install the NVIDIA driver (Ubuntu: sudo ubuntu-drivers "
                                                         "install), then reboot"))
    runtimes = info.get("Runtimes") or {}
    if "nvidia" in runtimes or machine.which("nvidia-ctk") or machine.which("nvidia-container-runtime"):
        checks.append(Check("gpu", "NVIDIA Container Toolkit", Status.OK, "installed"))
    else:
        checks.append(Check("gpu", "NVIDIA Container Toolkit", Status.FAIL, "not found (docker run --gpus needs it)",
                            "https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/"
                            "install-guide.html, then: sudo nvidia-ctk runtime configure --runtime=docker && sudo "
                            "systemctl restart docker"))
    return checks


def check_disk(machine: DoctorHost, target: Target, info: Mapping, image_present: bool) -> list[Check]:
    root = info.get("DockerRootDir")
    if not root:
        return [Check("disk", "disk space", Status.SKIP, "docker info names no DockerRootDir")]
    free = machine.disk_free_gb(str(root))
    if free is None:
        return [Check("disk", "disk space", Status.SKIP, f"{root} is not readable from this host (Docker Desktop "
                                                         "keeps it in its VM)")]
    detail = f"{free:.0f} GB free at {root}"
    # A local --image is built, never pulled: a missing one is the image check's failure, not a pull to make room for.
    pull_needed = not image_present and not target.local_image
    if pull_needed and free < MIN_FREE_GB_FOR_PULL:
        return [Check("disk", "disk space", Status.FAIL, f"{detail}; pulling the engine image needs "
                      f"{MIN_FREE_GB_FOR_PULL:.0f} GB", "Free disk space (docker builder prune, docker image prune) "
                                                        "or move Docker's data-root to a larger disk")]
    if not pull_needed and free < MIN_FREE_GB_WITH_IMAGE:
        return [Check("disk", "disk space", Status.WARN, f"{detail}; a session's Isaac Sim caches and logs need "
                      f"about {MIN_FREE_GB_WITH_IMAGE:.0f} GB", "Free disk space")]
    return [Check("disk", "disk space", Status.OK, detail)]


def check_image(machine: DoctorHost, target: Target) -> tuple[list[Check], bool]:
    """Is the image ``run`` would start here, and does it pass the P3.07 label check? Returns (checks, present)."""
    plan, reference = target.plan, target.image_ref
    checks = []
    if not target.local_image and not plan.image.labelled:
        checks.append(Check("image", "pinned image", Status.WARN,
                            f"release.toml pins {plan.image.tag}, an image from before the engine images that carry "
                            "the plant: rby1-sim run cannot start it (exit 4)",
                            "Build an engine image (python -m rby1_sim.image build) and pass it with --image, or "
                            f"start the pinned image from its own release (git checkout {plan.image.repo_tag})"))
    try:
        machine.images.inspect(reference)
    except ConfigError:
        if target.local_image:
            checks.append(Check("image", reference, Status.FAIL, "not on this host",
                                "Build it (python -m rby1_sim.image build) or check the name"))
        else:
            checks.append(Check("image", reference, Status.WARN, "not on this host; rby1-sim run pulls it",
                                "rby1-sim pull" + _model_flag(target)))
        return checks, False
    try:
        if target.local_image:
            report = verify.verify_built_image(reference, plan.config.profile.robot.model, machine.images,
                                               plan.engine)
        elif plan.image.labelled:
            report = verify.verify_pinned_image(plan.release, plan.image, machine.images, reference)
        else:
            # Checked by digest only: the reference is the digest itself, so presence is the check.
            report = verify.ImageReport(reference)
    except ConfigError as error:
        checks.append(Check("image", reference, Status.FAIL, f"cannot read the image: {error}"))
        return checks, True
    if report.ok:
        checks.append(Check("image", reference, Status.OK, "present" + ("; labels match" if target.local_image or
                                                                        plan.image.labelled else "")))
    else:
        checks.append(Check("image", reference, Status.FAIL, "; ".join(report.problems),
                            "Start the image release.toml pins, or rebuild it (python -m rby1_sim.image build)"))
    return checks, True


def _model_flag(target: Target) -> str:
    model = target.plan.config.profile.robot.model
    return f" --model {model.robot}_v{model.version}"


def check_container_gpu(machine: DoctorHost, target: Target, image_present: bool) -> list[Check]:
    """The GPU inside a container of the image (the real ``--gpus all`` path), as the reference doctor ran it."""
    if not target.isaac:
        return []
    if not image_present:
        return [Check("gpu", "GPU in a container", Status.SKIP, "the image is not on this host yet")]
    result = machine.docker.call("run", "--rm", "--pull", "never", "--network", "none", "--gpus", "all",
                                 "--entrypoint", "nvidia-smi", target.image_ref, "-L")
    if result.returncode == 0 and "GPU" in result.stdout:
        return [Check("gpu", "GPU in a container", Status.OK, result.stdout.strip().splitlines()[0])]
    return [Check("gpu", "GPU in a container", Status.FAIL, last_line(result),
                  "Configure the toolkit: sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl "
                  "restart docker")]


def check_rtprio(machine: DoctorHost, target: Target, image_present: bool) -> list[Check]:
    """SCHED_FIFO in a container, only for a FIFO opt-in (``--fifo``): sessions run without it in this release."""
    if not target.fifo:
        return [Check("realtime", "SCHED_FIFO", Status.SKIP, "sessions run without real-time priority in this "
                                                             "release; --fifo checks it for a FIFO opt-in")]
    if not image_present:
        return [Check("realtime", "SCHED_FIFO", Status.SKIP, "the image is not on this host yet")]
    # As a session asks for it (isolation.SessionLaunch.run_args): the rtprio limit alone, no capability. The image's
    # user (uid 1234) gets no effective capability from --cap-add, so the limit is what SCHED_FIFO rests on.
    result = machine.docker.call("run", "--rm", "--pull", "never", "--network", "none",
                                 "--ulimit", f"rtprio={FIFO_PRIORITY}:{FIFO_PRIORITY}", "--entrypoint", "chrt",
                                 target.image_ref, "-f", str(FIFO_PRIORITY), "true")
    if result.returncode == 0:
        return [Check("realtime", "SCHED_FIFO", Status.OK, f"a container may run at SCHED_FIFO {FIFO_PRIORITY}")]
    return [Check("realtime", "SCHED_FIFO", Status.FAIL, last_line(result),
                  "Use the system Docker daemon (rootless Docker cannot raise the rtprio limit) without a seccomp or "
                  "AppArmor override")]


# --- session -------------------------------------------------------------------------------------------------------


def check_display(machine: DoctorHost, target: Target) -> list[Check]:
    if target.headless:
        why = "forced headless on this host" if target.plan.platform != "linux" else "headless session"
        return [Check("display", "X11", Status.SKIP, why)]
    display = machine.environ.get("DISPLAY")
    if not display:
        return [Check("display", "DISPLAY", Status.FAIL, "not set",
                      "Run from the desktop session (on Wayland, XWayland sets DISPLAY), or pass --headless")]
    number = host.local_display_number(display)
    if number is None:
        return [Check("display", "DISPLAY", Status.FAIL, f"{display} is a TCP or SSH display, which the session's "
                      "network cannot reach", "Run on the desktop of this host, or pass --headless")]
    checks = [Check("display", "DISPLAY", Status.OK, display)]
    socket = X11_SOCKET_DIR / f"X{number}"
    if not machine.path_exists(socket):
        checks.append(Check("display", "X socket", Status.FAIL, f"{socket.as_posix()} does not exist",
                            "Log in to a desktop session (X11 or XWayland) on this host, or pass --headless"))
    source = ["xauth"] + (["-f", machine.environ["XAUTHORITY"]] if machine.environ.get("XAUTHORITY") else [])
    listed = machine.command(*source, "nlist", display)
    if listed is None:
        checks.append(Check("display", "xauth", Status.FAIL, "not installed", "Ubuntu: sudo apt install xauth"))
    elif listed.returncode == 0 and listed.stdout.strip():
        checks.append(Check("display", "X11 cookie", Status.OK, f"found for {display}; the session gets a copy, no "
                                                                "xhost"))
    else:
        checks.append(Check("display", "X11 cookie", Status.FAIL, f"none for {display}",
                            "Log in to the desktop session on this host, or pass --headless"))
    return checks


def check_ports(machine: DoctorHost, target: Target, ports: Sequence[host.Port],
                container_running: Callable[[str], bool]) -> list[Check]:
    """The host ports the session would publish and lock: bound by a socket, or locked by a session or harness."""
    checks = []
    root = host.port_lock_root(machine.environ)
    busy = set(host.ports_in_use(ports, machine.read_proc))
    for port in ports:
        holder = host.PortLock(root, port, container="", container_running=container_running).holder()
        if port in busy:
            fix = ("Choose a free session port with --sdk-port (DEC-18: 50681-50690)"
                   if port.number == target.plan.config.profile.core.sdk_port else
                   "Stop what holds it, or set the gripper ports (--gripper-cmd-port, --gripper-state-port)")
            checks.append(Check("ports", str(port), Status.FAIL, "in use on this host", fix))
        elif holder is not None:
            checks.append(Check("ports", str(port), Status.FAIL, f"locked by {holder} (DEC-18)",
                                "Stop that session (rby1-sim status lists them) or choose another port"))
        else:
            checks.append(Check("ports", str(port), Status.OK, "free"))
    return checks


def check_sdk_host(machine: DoctorHost, target: Target) -> list[Check]:
    """The address of ``core.sdk_host``; nothing to say about the default, 127.0.0.1."""
    address = target.plan.config.profile.core.sdk_host
    if address == isolation.LOOPBACK_HOST:
        return []
    if not machine.address_is_local(address):
        return [Check("ports", "SDK address", Status.FAIL,
                      f"{address} is not an address of this host that a client can connect to",
                      "Pass one of this host's own addresses with --sdk-host, or 0.0.0.0 for all of them")]
    warning = isolation.sdk_exposure_warning(target.plan)
    if warning is None:
        return [Check("ports", "SDK address", Status.OK, f"{address}, reachable from this host only")]
    return [Check("ports", "SDK address", Status.WARN, warning, "Leave --sdk-host out and forward the port from the "
                  "other host instead (README, Ports)")]


def check_eula(machine: DoctorHost, target: Target) -> list[Check]:
    if not target.isaac:
        return []
    path = host.consent_file(machine.environ)
    try:
        accepted = host.eula_accepted(path)
    except ConfigError as error:
        return [Check("license", "NVIDIA Isaac Sim license", Status.FAIL, str(error), f"Fix or delete {path}")]
    if accepted:
        return [Check("license", "NVIDIA Isaac Sim license", Status.OK, f"accepted ({path})")]
    return [Check("license", "NVIDIA Isaac Sim license", Status.WARN, "not accepted yet; rby1-sim run refuses to start",
                  f"Read {host.EULA_URL} and, if you accept it, run once with --accept-nvidia-eula")]


def check_grippers(machine: DoctorHost, target: Target, folders: Iterable[str]) -> list[Check]:
    """User grippers in the old ``assets/gripper/<name>/`` layout, which an engine image does not carry."""
    legacy = sorted(name for name in folders if name not in IMAGE_GRIPPERS)
    checks = []
    if legacy:
        checks.append(Check("gripper", "old gripper folders", Status.WARN,
                            f"{', '.join(legacy)} in {machine.gripper_root}: rby1-sim run starts the engine image, "
                            f"which carries only {', '.join(IMAGE_GRIPPERS)}",
                            "Pass the folder that holds them with --gripper-dir (README, Custom gripper assets)"))
    config = target.plan.config.profile.gripper
    if target.plan.config.profile.gripper.enabled and config.name not in IMAGE_GRIPPERS:
        checks.append(Check("gripper", "gripper.name", Status.FAIL,
                            f"{config.name!r}: the engine image carries only {', '.join(IMAGE_GRIPPERS)}",
                            "Use --gripper-name rb_gripper, or --gripper-dir for a gripper of your own"))
    if not checks:
        checks.append(Check("gripper", "gripper folders", Status.OK, "no user gripper in the old layout"))
    return checks


def gripper_folders(root: Path) -> list[str]:
    try:
        return sorted(entry.name for entry in root.iterdir() if entry.is_dir() and not entry.name.startswith("."))
    except OSError:
        return []


# --- all of it -----------------------------------------------------------------------------------------------------


def session_ports(target: Target) -> list[host.Port]:
    plan = target.plan
    ports = [host.Port(plan.config.profile.core.sdk_port, "tcp")]
    if plan.config.sim_gripper_enabled:
        gripper = isolation.session_gripper_ports(plan)
        ports += [host.Port(gripper.cmd, "udp"), host.Port(gripper.state, "udp")]
    return ports


def run_checks(machine: DoctorHost, target: Target) -> list[Check]:
    checks = check_platform(machine, target)
    docker_checks, info = docker_info(machine)
    checks += docker_checks
    image_present = False
    if info is not None:
        image_checks, image_present = check_image(machine, target)
        checks += check_nvidia(machine, target, info)
        checks += check_container_gpu(machine, target, image_present)
        checks += check_disk(machine, target, info, image_present)
        checks += image_checks
        checks += check_rtprio(machine, target, image_present)
    else:
        checks.append(Check("image", target.image_ref, Status.SKIP, "Docker is not usable"))
    checks += check_display(machine, target)
    checks += check_ports(machine, target, session_ports(target), _container_running(machine, info is not None))
    checks += check_sdk_host(machine, target)
    checks += check_eula(machine, target)
    checks += check_grippers(machine, target, gripper_folders(machine.gripper_root))
    return checks


def _container_running(machine: DoctorHost, docker_usable: bool) -> Callable[[str], bool] | None:
    if not docker_usable:
        return None  # a lock that names a container counts as held (PortLock)

    def running(name: str) -> bool:
        result = machine.docker.call("container", "inspect", "--format", "{{.State.Running}}", name)
        if result.returncode == 0:
            return result.stdout.strip() == "true"
        return "no such" not in f"{result.stdout}{result.stderr}".lower()

    return running


def failed(checks: Iterable[Check]) -> int:
    return sum(check.status is Status.FAIL for check in checks)


def document(checks: Sequence[Check], target: Target, version: str, platform: str) -> dict[str, object]:
    """``rby1.sim.doctor`` 1.0 (docs/cli.md)."""
    model = target.plan.config.profile.robot.model
    return {
        "format": DOCTOR_FORMAT,
        "format_version": DOCTOR_FORMAT_VERSION,
        "rby1_sim_version": version,
        "host": {"platform": platform},
        "session": {"name": target.plan.session, "robot": {"model": model.robot, "version": model.version},
                    "engine": target.engine, "image_ref": target.image_ref, "headless": target.headless,
                    "ports": [str(port) for port in session_ports(target)]},
        "checks": [check.document() for check in checks],
        "summary": {status.value: sum(check.status is status for check in checks) for status in Status},
        "ok": failed(checks) == 0,
    }


def report_lines(checks: Sequence[Check]) -> list[str]:
    lines, section = [], None
    for check in checks:
        if check.section != section:
            section = check.section
            lines.append(f"{section}:")
        lines.append(f"  {_MARKS[check.status]} {check.name}{': ' + check.detail if check.detail else ''}")
        if check.fix and check.status in (Status.FAIL, Status.WARN):
            lines.append(f"         fix: {check.fix}")
    fails = failed(checks)
    warns = sum(check.status is Status.WARN for check in checks)
    lines.append(f"summary: {fails} failed, {warns} warning(s)")
    return lines
