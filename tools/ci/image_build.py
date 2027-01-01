#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Build an engine image the way a hosted CI runner can: without loading it, and without the Isaac Sim base (P3.15).

A hosted runner has about 14 GB of free disk; the Isaac Sim base alone is larger. ``docker/isaac.Dockerfile`` runs
its builder stages on a small Python image and its final stage only does ``COPY --link``, so BuildKit can assemble
the image without downloading the base. This tool does the build that way, on a temporary ``docker-container``
builder of its own, and checks what it can without the base:

1. the ``delta`` stage (everything the image adds to the base, with owners and modes) is exported as a tar and
   checked: the labels the image will carry against the ``build_info.json`` and control JSON it holds (the check of
   ``python -m rby1_sim.image verify --built``), the owners of the layout, and the size limit of P3.06;
2. the ``runtime`` stage is built with ``--output type=cacheonly``: the whole image assembles on this runner;
3. the builder's disk usage shows that the Isaac Sim base was not downloaded.

The Core comes from the Core image ``release.toml`` pins for the model (``core_image``, schema 1.1), or from
``--core-image``. Without either (no labelled Core image is published yet) a stub Core stands in: a tree with a
``build_info.json`` and a control JSON but no ``app_main``. It checks the build, not a Core.

    python tools/ci/image_build.py models [--github-output]      # the models release.toml pins images for
    python tools/ci/image_build.py isaac --model m_v1.3 [--core-image REF] [--platform linux/arm64]
    python tools/ci/image_build.py mujoco --model m_v1.3 [--core-image REF] [--platform linux/arm64]

The MuJoCo image (P4.05) is small enough to build whole: its ``runtime`` stage is exported as a file system tar and
checked for the same labels, its layout (Core and rby1_sim owned by the container user, the plant's venv), the
MuJoCo of the venv against the Core's (DEC-11) and the size limit of P4.05, then the tar is deleted. When the
runner can run the image (same platform), the image is then loaded under a temporary tag and smoke-tested without
network by ``tools/ci/mujoco_image_smoke.py`` (the plant's MuJoCo library, its entry point and, with a real Core,
lockstep steps against the mock Core of ``tests/link``), and the tag is removed.

Nothing is pushed. Only the MuJoCo image is loaded, for its smoke run (``--no-smoke`` skips both). Exit codes (DEC-08): 0 ok, 2 usage, 3 Docker, git or release.toml problem, 4 a check
of the built image failed.
"""
from __future__ import annotations

import argparse
import contextlib
import hashlib
import json
import os
import re
import subprocess
import sys
import tarfile
import tempfile
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "src"))

from rby1_sim import release as release_pins  # noqa: E402  (src/ is not installed in every CI job)
from rby1_sim.common.errors import ConfigError, MismatchError, exit_on_sim_error  # noqa: E402
from rby1_sim.image import build as image_build  # noqa: E402
from rby1_sim.image import labels as L  # noqa: E402
from rby1_sim.image.docker import DockerCommandLine  # noqa: E402
from rby1_sim.image.verify import verify_built_image  # noqa: E402
from rby1_sim.models.registry import ModelId, parse_model  # noqa: E402
from rby1_sim.mujoco.version import core_mujoco_version  # noqa: E402

# The named build context that stands in for the Core image (`FROM ${CORE_FROM}`): a docker-container builder cannot
# see images of the local Docker daemon, so the Core's /root/exe is handed to it as a directory.
CORE_CONTEXT = "rby1-ci-core"
STUB_CORE_REFERENCE = "rby1-ci-stub-core"
STUB_CORE_COMMIT = "0" * 40
# P3.06 acceptance: the image adds at most 0.4 GB to the Isaac Sim base (Model M v1.3 adds about 0.37 GB).
MAX_DELTA_BYTES = 400_000_000
SIM_OWNER = (1234, 1234)  # the Isaac Sim container user
# Paths of the delta and the owner each must have; their parents stay root's (docker/isaac.Dockerfile, TREES).
ROOT_OWNED_DIRS = ("opt", "opt/rby1", "opt/rby1/sim")
SIM_OWNED_TREES = ("opt/rby1/core", "opt/rby1/sim/src", "opt/rby1/sim/site-packages", "opt/rby1/sim/assets")
LEGACY_CORE_LINK = ("opt/rby1-sim-isaac/sdk", L.CORE_ROOT)
ENTRYPOINT = "opt/rby1/sim/bin/entrypoint.sh"
# What Docker and the user run in a container (DEC-93), in both engine images.
EXECUTABLES = (ENTRYPOINT, "opt/rby1/sim/bin/healthcheck.sh", "usr/local/bin/rby1-reset")
ISAAC_EXECUTABLES = (*EXECUTABLES, "opt/rby1/sim/bin/isaac_plant.sh", "opt/rby1/sim/bin/kit_python_status.sh",
                     "opt/rby1/sim/bin/kit_python.sh")
CORE_APP_MAIN = Path("root") / "exe" / "app" / "app_main"
# ELF e_machine of the Core executable per target architecture (TARGETARCH): a Core image of the host's
# architecture copied into an image of another one would pass every label check and fail only at run time.
ELF_MACHINES = {"amd64": 62, "arm64": 183}  # EM_X86_64, EM_AARCH64
# P4.05 acceptance: the whole MuJoCo image (Ubuntu, Python, MuJoCo, Core, rby1_sim) stays under 2 GB.
MAX_MUJOCO_IMAGE_BYTES = 2_000_000_000
MUJOCO_SIM_OWNED_TREES = ("opt/rby1/core", "opt/rby1/sim/src")
MUJOCO_PYTHON = "opt/rby1/sim/venv/bin/python"
MUJOCO_DIST_INFO = re.compile(r"opt/rby1/sim/venv/lib/python3\.\d+/site-packages/mujoco-([^/]+)\.dist-info")
# The smoke run in the loaded MuJoCo image: its script and the mock Core it links to, mounted read-only.
MUJOCO_SMOKE_SCRIPT = Path("tools") / "ci" / "mujoco_image_smoke.py"
MOCK_CORE = Path("tests") / "link" / "mock_core_v1.py"
SMOKE_DIR = "/opt/rby1-ci"


# ---------------------------------------------------------------------------------------------- GitHub annotations

def annotate(level: str, message: str) -> None:
    """A GitHub Actions annotation in a workflow run, a plain line elsewhere."""
    if os.environ.get("GITHUB_ACTIONS") == "true":
        print(f"::{level}::{message}")
    else:
        print(f"[image-ci] {level}: {message}", file=sys.stderr)


def write_step_summary(lines: Sequence[str]) -> None:
    path = os.environ.get("GITHUB_STEP_SUMMARY")
    if path:
        with open(path, "a", encoding="utf-8") as summary:
            summary.write("\n".join(lines) + "\n")


# ------------------------------------------------------------------------------------------------------ Core source

@dataclass(frozen=True)
class CoreSource:
    """Where the Core of the build comes from: the reference its label names and its ``docker image inspect``."""

    reference: str
    inspect: Mapping
    stub: bool


class _SingleImage:
    """DockerImages of one inspected image, for :func:`rby1_sim.image.build.plan_build`."""

    def __init__(self, reference: str, inspect: Mapping) -> None:
        self._reference, self._inspect = reference, inspect

    def inspect(self, reference: str) -> Mapping:
        if reference != self._reference:
            raise ConfigError(f"no image {reference} here")
        return self._inspect

    def read_file(self, reference: str, path: str) -> bytes | None:
        raise ConfigError("the Core image's files are read from the exported tree")


def write_stub_core(directory: Path, release: release_pins.Release, model: ModelId) -> CoreSource:
    """A Core tree with what the image check reads, and the labels a Core image of it would carry."""
    app = directory / "root" / "exe" / "app"
    control_file = f"sim/control/{model.robot}_{model.version}.json"
    control = {"schema": "rby1.sim.control", "schema_version": "1.0", "servo_model": "v1",
               "note": "stub of tools/ci/image_build.py, not a Core control file"}
    control_bytes = (json.dumps(control, indent=2, sort_keys=True) + "\n").encode()
    control_sha256 = hashlib.sha256(control_bytes).hexdigest()
    build_info = {
        "schema": "rby1.core.build_info", "schema_version": "1.0",
        "robot": model.robot, "model_version": model.version,
        "core_version": release.core.version, "core_commit": STUB_CORE_COMMIT,
        "sdk_version": release.sdk.version, "sdk_commit": release.sdk.commit,
        "control_json": {"file": control_file, "file_sha256": control_sha256},
    }
    build_info_bytes = (json.dumps(build_info, indent=2, sort_keys=True) + "\n").encode()
    (app / "sim" / "control").mkdir(parents=True)
    (app / control_file).write_bytes(control_bytes)
    (app / "build_info.json").write_bytes(build_info_bytes)
    labels = {
        L.ROBOT: model.robot, L.MODEL_VERSION: model.version, L.CORE_VERSION: release.core.version,
        L.CORE_COMMIT: STUB_CORE_COMMIT, L.SDK_COMMIT: release.sdk.commit, L.CONTROL_SHA256: control_sha256,
        L.CONTROL_SERVO_MODEL: control["servo_model"],
    }
    # an ID like an image's, so the core.image label names a digest as for a real Core image
    image_id = "sha256:" + hashlib.sha256(build_info_bytes + control_bytes).hexdigest()
    return CoreSource(STUB_CORE_REFERENCE, {"Id": image_id, "RepoDigests": [], "Config": {"Labels": labels}},
                      stub=True)


def export_core_image(reference: str, directory: Path, platform: str, docker: str = "docker") -> CoreSource:
    """Pull ``reference`` for ``platform`` if it is not on this host, inspect it and copy its /root/exe (of
    ``platform``) to ``directory``/root/exe; refuse a Core that is not built for ``platform``."""
    images = DockerCommandLine(docker)
    if _run([docker, "image", "inspect", reference], quiet=True).returncode != 0:
        _check([docker, "pull", "--platform", platform, reference])
    inspect = images.inspect(reference)
    created = _run([docker, "create", "--platform", platform, "--pull", "never", "--network", "none", reference],
                   quiet=True)
    if created.returncode != 0:
        detail = (created.stderr or "").strip()
        # e.g. "image with reference ... was found but does not provide the specified platform (linux/arm64)"
        error = MismatchError if "platform" in detail else ConfigError
        raise error(f"cannot use Core image {reference} for {platform}: {detail}")
    container = created.stdout.strip()
    try:
        (directory / "root").mkdir(parents=True)
        _check([docker, "cp", f"{container}:/root/exe", str(directory / "root")], quiet=True)
    finally:
        _run([docker, "rm", "-f", container], quiet=True)
    # Docker without the containerd image store may only warn about another platform, so the executable decides.
    check_core_architecture(directory / CORE_APP_MAIN, reference, platform)
    return CoreSource(reference, inspect, stub=False)


def elf_machine(path: Path) -> int | None:
    """The e_machine of an ELF file, or None for a file that is not ELF."""
    with path.open("rb") as file:
        header = file.read(20)
    if len(header) < 20 or header[:4] != b"\x7fELF" or header[5] not in (1, 2):
        return None
    return int.from_bytes(header[18:20], "little" if header[5] == 1 else "big")


def check_core_architecture(app_main: Path, reference: str, platform: str) -> None:
    architecture = platform.split("/")[1] if "/" in platform else platform
    expected = ELF_MACHINES.get(architecture)
    if expected is None:
        raise ConfigError(f"no Core architecture check for platform {platform} (known: "
                          f"{', '.join('linux/' + name for name in ELF_MACHINES)})")
    if not app_main.is_file():
        raise MismatchError(f"Core image {reference} has no /{CORE_APP_MAIN.as_posix()}")
    machine = elf_machine(app_main)
    if machine != expected:
        found = {value: name for name, value in ELF_MACHINES.items()}.get(machine, f"ELF machine {machine}")
        raise MismatchError(f"Core image {reference} holds an app_main for {found}, not for {platform}; "
                            f"use a Core image built for {platform}")


def core_image_of(release: release_pins.Release, model: ModelId) -> str:
    """The labelled Core image release.toml pins for ``model``, or "" when it pins none."""
    for image in release.images:
        if (image.robot, image.version) == (model.robot, model.version):
            return image.core_image
    return ""


# ------------------------------------------------------------------------------------------- the image the build makes

def dockerfile_arg_defaults(dockerfile: str) -> dict[str, str]:
    return dict(re.findall(r"^ARG (\w+)=(\S*)$", dockerfile, re.MULTILINE))


def runtime_labels(dockerfile: str, build_args: Mapping[str, str]) -> dict[str, str]:
    """The labels the runtime stage writes, with the build args (and the Dockerfile's ARG defaults) filled in."""
    runtime = dockerfile.split("AS runtime", 1)[-1]
    values = {**dockerfile_arg_defaults(dockerfile), **build_args}
    joined = re.sub(r"\\\n", " ", runtime)
    labels: dict[str, str] = {}
    for instruction in re.findall(r"^LABEL (.+)$", joined, re.MULTILINE):
        for key, value in re.findall(r'([\w.\-]+)="([^"]*)"', instruction):
            labels[key] = re.sub(r"\$\{(\w+)\}", lambda match: values.get(match[1], ""), value)
    return labels


class DeltaImage:
    """DockerImages of the image a build makes, read from its exported ``delta`` tar and the labels it will carry."""

    def __init__(self, reference: str, delta: tarfile.TarFile, labels: Mapping[str, str]) -> None:
        self._reference, self._delta, self._labels = reference, delta, dict(labels)

    def inspect(self, reference: str) -> Mapping:
        return {"Id": "", "RepoDigests": [], "Config": {"Labels": self._labels}}

    def read_file(self, reference: str, path: str) -> bytes | None:
        try:
            member = self._delta.getmember(path.lstrip("/"))
        except KeyError:
            return None
        extracted = self._delta.extractfile(member) if member.isfile() else None
        return extracted.read() if extracted is not None else None


def _members(tar: tarfile.TarFile) -> dict[str, tarfile.TarInfo]:
    # the tar exporter writes "opt/..." and a docker save layer "./opt/...": one name for both
    return {member.name.removeprefix("./").rstrip("/"): member for member in tar.getmembers()}


def owner_problems(members: Mapping[str, tarfile.TarInfo], sim_owned_trees: Sequence[str]) -> list[str]:
    """/opt, /opt/rby1 and /opt/rby1/sim stay root's; the trees the container user writes are all its own."""
    problems: list[str] = []
    for name in ROOT_OWNED_DIRS:
        member = members.get(name)
        if member is None or not member.isdir() or (member.uid, member.gid) != (0, 0):
            problems.append(f"/{name} must be a directory owned by root (the parents stay root's)")
    for tree in sim_owned_trees:
        entries = [member for name, member in members.items() if name == tree or name.startswith(tree + "/")]
        if not entries:
            problems.append(f"/{tree} is missing")
        foreign = [name for name, member in members.items()
                   if (name == tree or name.startswith(tree + "/")) and (member.uid, member.gid) != SIM_OWNER]
        if foreign:
            problems.append(f"/{tree}: {len(foreign)} entries not owned by {SIM_OWNER[0]}:{SIM_OWNER[1]}, "
                            f"e.g. /{foreign[0]}")
    return problems


def executable_problems(members: dict[str, tarfile.TarInfo], names: Sequence[str]) -> list[str]:
    return [f"/{name} must be an executable file" for name in names
            if (member := members.get(name)) is None or not member.isfile() or not member.mode & 0o111]


def delta_problems(delta: tarfile.TarFile, max_bytes: int = MAX_DELTA_BYTES) -> tuple[list[str], int]:
    """The layout and size checks of the delta; returns the problems and the bytes the image adds."""
    members = _members(delta)
    problems = owner_problems(members, SIM_OWNED_TREES)
    link, target = LEGACY_CORE_LINK
    if not (link in members and members[link].issym() and members[link].linkname == target):
        problems.append(f"/{link} must be a link to {target} (DEC-10)")
    problems += executable_problems(members, ISAAC_EXECUTABLES)
    size = sum(member.size for member in members.values() if member.isfile())
    if size > max_bytes:
        problems.append(f"the image adds {size / 1e9:.3f} GB to the base, more than {max_bytes / 1e9:.3f} GB (P3.06)")
    return problems, size


def mujoco_image_problems(image: tarfile.TarFile, core_mujoco: str | None,
                          max_bytes: int = MAX_MUJOCO_IMAGE_BYTES) -> tuple[list[str], int]:
    """The layout, MuJoCo and size checks of the whole MuJoCo image's file system; returns the problems and its
    size. ``core_mujoco`` is the MuJoCo version of the Core copied in, None for a stub Core (nothing to compare)."""
    members = _members(image)
    problems = owner_problems(members, MUJOCO_SIM_OWNED_TREES) + executable_problems(members, EXECUTABLES)
    python = members.get(MUJOCO_PYTHON)
    if python is None or not (python.issym() or python.isfile()):
        problems.append(f"/{MUJOCO_PYTHON} is missing: no plant venv")
    versions = sorted({match[1] for name in members if (match := MUJOCO_DIST_INFO.fullmatch(name))})
    if len(versions) != 1:
        problems.append(f"the plant venv must hold one mujoco, found {', '.join(versions) or 'none'}")
    elif core_mujoco is not None and versions[0] != core_mujoco:
        problems.append(f"the plant venv holds mujoco {versions[0]}, the Core MuJoCo {core_mujoco} (DEC-11); "
                        "pin Core's version in docker/mujoco/requirements.txt")
    if core_mujoco is not None:
        app_main = members.get("opt/rby1/core/app/app_main")
        if app_main is None or not app_main.isfile() or not app_main.mode & 0o111:
            problems.append("/opt/rby1/core/app/app_main must be an executable file")
    size = sum(member.size for member in members.values() if member.isfile())
    if size > max_bytes:
        problems.append(f"the image holds {size / 1e9:.3f} GB, more than {max_bytes / 1e9:.3f} GB (P4.05)")
    return problems, size


# ---------------------------------------------------------------------------------------------------------- builder

@contextlib.contextmanager
def temporary_builder(docker: str = "docker") -> Iterator[str]:
    """A docker-container builder of this run only: its cache starts empty, and is gone afterwards."""
    name = f"rby1-ci-{os.getpid()}"
    _check([docker, "buildx", "create", "--name", name, "--driver", "docker-container", "--bootstrap"], quiet=True)
    try:
        yield name
    finally:
        _run([docker, "buildx", "rm", "--force", name], quiet=True)


def pulled_images(disk_usage: str) -> list[str]:
    """Images a builder downloaded layers of, from ``docker buildx du --verbose`` ("pulled from <reference>")."""
    return re.findall(r"pulled from (\S+)", disk_usage)


def _repository(reference: str) -> str:
    name = reference.split("@", 1)[0]
    return name.rsplit(":", 1)[0] if ":" in name.rsplit("/", 1)[-1] else name


def is_pulled(base: str, pulled: Sequence[str]) -> bool:
    return any(_repository(reference) == _repository(base) for reference in pulled)


def builder_disk_usage(builder: str, docker: str = "docker") -> str:
    return _check([docker, "buildx", "du", "--builder", builder, "--verbose"], quiet=True).stdout


def buildx_argv(context: Path, builder: str, platform: str, build_args: Mapping[str, str], core_dir: Path,
                target: str, output: str, docker: str = "docker",
                dockerfile: Path = image_build.DOCKERFILE) -> list[str]:
    argv = [docker, "buildx", "build", "--builder", builder, "--platform", platform,
            "-f", str(context / dockerfile), "--build-context", f"{CORE_CONTEXT}={core_dir}"]
    for name, value in build_args.items():
        argv += ["--build-arg", f"{name}={value}"]
    return [*argv, "--target", target, "--output", output, "--progress", "plain", str(context)]


# --------------------------------------------------------------------------------------------------------- commands

@dataclass(frozen=True)
class PreparedBuild:
    """The inputs both engine builds share: the Core tree (exported or stub), the build args and the context."""

    core: CoreSource
    core_dir: Path
    plan: image_build.BuildPlan
    build_args: Mapping[str, str]
    context: Path
    dockerfile: str


def prepare_build(root: Path, model: ModelId, core_image: str, platform: str, work: Path, allow_dirty: bool,
                  engine: str, docker: str = "docker") -> PreparedBuild:
    release = release_pins.load(root)
    source = image_build.source_tree(root)
    if source.dirty and not allow_dirty:
        raise ConfigError(f"{root} has uncommitted changes or untracked files; commit them, or pass --allow-dirty")
    core_image = core_image or core_image_of(release, model)
    core_dir = work / "core"
    core_dir.mkdir()
    if core_image:
        core = export_core_image(core_image, core_dir, platform, docker)
    else:
        core = write_stub_core(core_dir, release, model)
        annotate("notice", f"release.toml pins no Core image for {model.display_name}: building on a stub Core "
                           "(the build and the image layout are checked, not a Core)")
    plan = image_build.plan_build(release, model, core.reference, _SingleImage(core.reference, core.inspect),
                                  source, tag="unused:ci", engine=engine)
    context = root
    if not source.dirty:
        context = work / "context"
        context.mkdir()
        image_build.export_committed_tree(source, context)
    dockerfile = (context / plan.recipe.dockerfile).read_text(encoding="utf-8")
    return PreparedBuild(core, core_dir, plan, {**plan.build_args, "CORE_FROM": CORE_CONTEXT}, context, dockerfile)


def report_problems(model: ModelId, summary: str, problems: Sequence[str]) -> None:
    print(f"[image-ci] {summary}")
    write_step_summary([f"- {summary}", *[f"  - {problem}" for problem in problems]])
    for problem in problems:
        annotate("error", problem)
    if problems:
        raise MismatchError(f"the {model.display_name} image failed {len(problems)} check(s)")


def build_isaac(root: Path, model: ModelId, core_image: str, platform: str, work_dir: Path | None,
                allow_dirty: bool, max_delta_bytes: int, docker: str = "docker") -> None:
    with tempfile.TemporaryDirectory(prefix="rby1-image-ci-", dir=work_dir) as work_name:
        work = Path(work_name)
        prepared = prepare_build(root, model, core_image, platform, work, allow_dirty, L.ISAAC_ENGINE, docker)
        core, core_dir, plan, build_args, context, dockerfile = (
            prepared.core, prepared.core_dir, prepared.plan, prepared.build_args, prepared.context,
            prepared.dockerfile)
        base = dockerfile_arg_defaults(dockerfile)["ISAAC_BASE"]
        delta_tar = work / "delta.tar"
        with temporary_builder(docker) as builder:
            _check(buildx_argv(context, builder, platform, build_args, core_dir, "delta",
                               f"type=tar,dest={delta_tar}", docker))
            with tarfile.open(delta_tar) as delta:
                labels = runtime_labels(dockerfile, build_args)
                report = verify_built_image(f"{model.display_name} delta", model,
                                            DeltaImage(plan.tag, delta, labels))
                layout, size = delta_problems(delta, max_delta_bytes)
            delta_tar.unlink()
            _check(buildx_argv(context, builder, platform, build_args, core_dir, "runtime", "type=cacheonly", docker))
            pulled = is_pulled(base, pulled_images(builder_disk_usage(builder, docker)))
    problems = [*report.problems, *layout]
    if pulled:
        problems.append(f"the builder downloaded the Isaac Sim base {base}: the runtime stage is not COPY-only")
    core_note = "stub Core" if core.stub else f"Core {core.reference}"
    summary = (f"{model.display_name} ({platform}, {core_note}): the image adds {size / 1e9:.3f} GB to the base; "
               f"Isaac Sim base downloaded: {'yes' if pulled else 'no'}; {len(problems)} problem(s)")
    report_problems(model, summary, problems)


def mujoco_smoke_argv(image: str, platform: str, context: Path, stub_core: bool, docker: str = "docker") -> list[str]:
    """``docker run`` of the smoke script in ``image``: no network, the image's user, script and mock Core read-only."""
    argv = [docker, "run", "--rm", "--network", "none", "--platform", platform,
            "-v", f"{context / MUJOCO_SMOKE_SCRIPT}:{SMOKE_DIR}/{MUJOCO_SMOKE_SCRIPT.name}:ro",
            "-v", f"{context / MOCK_CORE}:{SMOKE_DIR}/{MOCK_CORE.name}:ro",
            "--entrypoint", image_build.MUJOCO_PYTHON, image,
            f"{SMOKE_DIR}/{MUJOCO_SMOKE_SCRIPT.name}", "--mock-core-dir", SMOKE_DIR]
    return [*argv, "--stub-core"] if stub_core else argv


# The image's own entry point (DEC-93): docker run options, arguments and the exit code. A whole simulator needs a real
# Core, which CI has only once release.toml pins one (tools/acceptance/docker_run_smoke.py runs it).
ENTRYPOINT_TIMEOUT_S = 120.0
ENTRYPOINT_CHECKS: tuple[tuple[tuple[str, ...], tuple[str, ...], int], ...] = (
    ((), ("--help",), 0),
    ((), ("--no-such-flag",), 2),
    (("--env", "RBY1_SIM_CORE=external"), ("--no-such-flag",), 2),
    (("--env", "RBY1_SIM_CORE=elsewhere"), (), 3),
    ((), ("--state-port", "6005"), 3),
)


def entrypoint_problems(image: str, platform: str, stub_core: bool, docker: str = "docker") -> list[str]:
    problems = []
    for options, arguments, expected in ENTRYPOINT_CHECKS:
        if stub_core and "--state-port" in arguments:
            continue  # the plant reads Core's files before it looks at its ports
        argv = [docker, "run", "--rm", "--network", "none", "--platform", platform, *options, image, *arguments]
        try:
            ended = f"exited {(code := _run(argv, quiet=True, timeout=ENTRYPOINT_TIMEOUT_S).returncode)}"
        except subprocess.TimeoutExpired:  # it started a simulator; the runner goes away with it
            code, ended = None, f"still ran after {ENTRYPOINT_TIMEOUT_S:g} s"
        if code != expected:
            problems.append(f"docker run {' '.join([*options, 'IMAGE', *arguments])} {ended}, not {expected}")
    return problems


def smoke_mujoco_image(prepared: PreparedBuild, builder: str, platform: str, docker: str = "docker") -> list[str]:
    """Load the image under a temporary tag (the build is cached), run the smoke and remove the tag; the problems."""
    tag = f"rby1-ci-mujoco-smoke:{os.getpid()}"
    _check(buildx_argv(prepared.context, builder, platform, prepared.build_args, prepared.core_dir, "runtime",
                       f"type=docker,name={tag}", docker, prepared.plan.recipe.dockerfile))
    try:
        code = _run(mujoco_smoke_argv(tag, platform, prepared.context, prepared.core.stub, docker)).returncode
        problems = entrypoint_problems(tag, platform, prepared.core.stub, docker)
    finally:
        _run([docker, "image", "rm", "--force", tag], quiet=True)
    return problems if code == 0 else [f"the smoke run in the image exited {code} (tools/ci/mujoco_image_smoke.py)",
                                       *problems]


def build_mujoco(root: Path, model: ModelId, core_image: str, platform: str, work_dir: Path | None,
                 allow_dirty: bool, max_image_bytes: int, docker: str = "docker", smoke: bool = True) -> None:
    """Build the whole MuJoCo image on a builder of its own, export its file system once, check it, delete it;
    then, on a runner of the image's platform, load it and smoke-test it (``smoke``)."""
    with tempfile.TemporaryDirectory(prefix="rby1-image-ci-", dir=work_dir) as work_name:
        work = Path(work_name)
        prepared = prepare_build(root, model, core_image, platform, work, allow_dirty, L.MUJOCO_ENGINE, docker)
        core = prepared.core
        core_mujoco = None if core.stub else core_mujoco_version(prepared.core_dir / "root" / "exe" / "app")
        image_tar = work / "image.tar"
        runs_here = smoke and image_build.same_platform(platform, image_build.docker_platform(docker))
        smoke_problems: list[str] = []
        with temporary_builder(docker) as builder:
            _check(buildx_argv(prepared.context, builder, platform, prepared.build_args, prepared.core_dir,
                               "runtime", f"type=tar,dest={image_tar}", docker, prepared.plan.recipe.dockerfile))
            try:
                with tarfile.open(image_tar) as image:
                    labels = runtime_labels(prepared.dockerfile, prepared.build_args)
                    report = verify_built_image(f"{model.display_name} MuJoCo image", model,
                                                DeltaImage(prepared.plan.tag, image, labels), L.MUJOCO_ENGINE)
                    layout, size = mujoco_image_problems(image, core_mujoco, max_image_bytes)
            finally:
                image_tar.unlink(missing_ok=True)
            if runs_here:
                smoke_problems = smoke_mujoco_image(prepared, builder, platform, docker)
    problems = [*report.problems, *layout, *smoke_problems]
    core_note = "stub Core" if core.stub else f"Core {core.reference}, MuJoCo {core_mujoco}"
    smoke_note = ("smoke run" + (" (no mock-Core run: stub Core)" if core.stub else " with the mock Core")
                  if runs_here else "no smoke run" + ("" if not smoke else f" (the runner cannot run {platform})"))
    summary = (f"{model.display_name} MuJoCo image ({platform}, {core_note}): {size / 1e9:.3f} GB; {smoke_note}; "
               f"{len(problems)} problem(s)")
    report_problems(model, summary, problems)


def pinned_models(root: Path) -> list[str]:
    return [f"{image.robot}_v{image.version}" for image in release_pins.load(root).images]


# ---------------------------------------------------------------------------------------------------------- helpers

def _run(argv: Sequence[str], quiet: bool = False, timeout: float | None = None) -> subprocess.CompletedProcess:
    if not quiet:
        print("[image-ci] " + " ".join(argv), file=sys.stderr, flush=True)
    try:
        return subprocess.run(list(argv), text=True, check=False, timeout=timeout,
                              **({"capture_output": True} if quiet else {}))
    except FileNotFoundError:
        raise ConfigError(f"'{argv[0]}' not found on PATH; install Docker and try again") from None


def _check(argv: Sequence[str], quiet: bool = False) -> subprocess.CompletedProcess:
    result = _run(argv, quiet)
    if result.returncode != 0:
        detail = (result.stderr or "").strip().splitlines()[-1:] if quiet else []
        raise ConfigError(f"{' '.join(argv[:3])} failed with exit code {result.returncode}"
                          + (f": {detail[0]}" if detail else ""))
    return result


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="tools/ci/image_build.py", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--root", type=Path, default=REPO_ROOT, help="checkout with release.toml")
    commands = parser.add_subparsers(dest="command", required=True)
    models = commands.add_parser("models", help="print the models release.toml pins images for")
    models.add_argument("--github-output", action="store_true", help="also append models=<JSON> to $GITHUB_OUTPUT")
    isaac = commands.add_parser("isaac", help="build the Isaac Sim engine image without loading it")
    isaac.add_argument("--model", required=True, help="robot model, e.g. m_v1.3")
    isaac.add_argument("--core-image", default="",
                       help="Core image rby1-sim to copy Core from (default: release.toml core_image, else a stub)")
    isaac.add_argument("--platform", default="linux/amd64",
                       help="target platform (default linux/amd64); a --core-image must have a variant for it")
    isaac.add_argument("--work-dir", type=Path, help="where the Core, the context and the delta are put (default $TMPDIR)")
    isaac.add_argument("--allow-dirty", action="store_true", help="build the work tree with its changes")
    isaac.add_argument("--max-delta-bytes", type=int, default=MAX_DELTA_BYTES,
                       help=f"largest size the image may add to the base (default {MAX_DELTA_BYTES})")
    mujoco = commands.add_parser("mujoco", help="build the whole MuJoCo engine image and smoke-test it (P4.05)")
    mujoco.add_argument("--model", required=True, help="robot model, e.g. m_v1.3")
    mujoco.add_argument("--core-image", default="",
                        help="Core image rby1-sim to copy Core from (default: release.toml core_image, else a stub)")
    mujoco.add_argument("--platform", default="linux/amd64",
                        help="target platform (default linux/amd64); a --core-image must have a variant for it")
    mujoco.add_argument("--work-dir", type=Path, help="where the Core, the context and the image tar are put "
                                                      "(default $TMPDIR)")
    mujoco.add_argument("--allow-dirty", action="store_true", help="build the work tree with its changes")
    mujoco.add_argument("--max-image-bytes", type=int, default=MAX_MUJOCO_IMAGE_BYTES,
                        help=f"largest size of the whole image (default {MAX_MUJOCO_IMAGE_BYTES})")
    mujoco.add_argument("--smoke", action=argparse.BooleanOptionalAction, default=True,
                        help="load the image and smoke-test it without network when this host can run it "
                             "(default on; --no-smoke loads nothing)")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    with exit_on_sim_error("[image-ci]"):
        if args.command == "models":
            models = pinned_models(args.root)
            print("\n".join(models))
            if args.github_output:
                with open(os.environ["GITHUB_OUTPUT"], "a", encoding="utf-8") as output:
                    output.write(f"models={json.dumps(models)}\n")
        elif args.command == "isaac":
            build_isaac(args.root, parse_model(args.model), args.core_image, args.platform, args.work_dir,
                        args.allow_dirty, args.max_delta_bytes)
        else:
            build_mujoco(args.root, parse_model(args.model), args.core_image, args.platform, args.work_dir,
                         args.allow_dirty, args.max_image_bytes, smoke=args.smoke)
    return 0


if __name__ == "__main__":
    sys.exit(main())
