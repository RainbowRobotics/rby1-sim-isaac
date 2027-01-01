# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Local build of an engine image from a Core image (P3.06 Isaac Sim, P4.05 MuJoCo; the alternative to pulling
it, DEC-24).

:func:`plan_build` turns a checkout, ``release.toml`` and a Core image into the ``docker buildx build`` command of
``docker/isaac.Dockerfile`` or ``docker/mujoco.Dockerfile``; :func:`run_build` runs it and gives the image its name
only after :func:`rby1_sim.image.verify.verify_built_image` has found that its labels describe the Core it holds and
a smoke run of the image's own Python has passed.
"""
from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path, PurePosixPath
from types import MappingProxyType

from rby1_sim.common.errors import ConfigError, MismatchError
from rby1_sim.image import labels as L
from rby1_sim.image.docker import DockerImages, labels_of
from rby1_sim.image.verify import ImageReport, enforce, verify_built_image
from rby1_sim.models.registry import ModelId, model_config
from rby1_sim.release import Release

if sys.version_info >= (3, 11):
    import tomllib
else:  # Python 3.10
    import tomli as tomllib

DOCKERFILE = Path("docker") / "isaac.Dockerfile"
LOCAL_REPOSITORY = "rby1-sim-isaac-local"
MUJOCO_DOCKERFILE = Path("docker") / "mujoco.Dockerfile"
MUJOCO_LOCAL_REPOSITORY = "rby1-sim-mujoco-local"
# The base's own Python: the Dockerfile's builder stages pick the rby1-sdk wheel for PYTHON_VERSION without running
# it, so the build imports both packages with it before the image gets its name (an ABI mismatch fails here).
# Running it needs a Docker host of the target platform: a cross build would need emulation (binfmt), which the
# build itself does not, so a cross build is named without this check and says so.
BASE_PYTHON_SH = "/isaac-sim/python.sh"
IMPORT_SMOKE = "import rby1_sdk, rby1_sim"
# The MuJoCo image's smoke: its mujoco is Core's (DEC-11) and runs its wheel's library (not Core's copy), the plant
# loads the robot of the image with the RB gripper and Core's control JSON from Core's install, as
# `python -m rby1_sim.mujoco` does before it links, and rby1_sdk imports (the reset's Core half, P3.10).
MUJOCO_PYTHON = "/opt/rby1/sim/venv/bin/python"
MUJOCO_SMOKE = (
    "import os; "
    "import rby1_sdk; "
    "from rby1_sim.models import control, registry; "
    "from rby1_sim.mujoco.physics import load_plant_model; "
    "from rby1_sim.mujoco.version import check_plant_mujoco, check_plant_mujoco_library; "
    "core = control.IMAGE_EXE_DIR; "
    "model = registry.select_model(None, os.environ); "
    "version = check_plant_mujoco(core); "
    "check_plant_mujoco_library(); "
    "document = control.load_control(model, control_dir=control.image_control_dir(core)); "
    "plant = load_plant_model(model, document, root=core, gripper=True); "
    "print(f'[image] smoke: {model.display_name}, MuJoCo {version}, {len(plant.bindings)} Core joints')"
)


@dataclass(frozen=True)
class EngineRecipe:
    """What differs between the engine images' builds (Strategy pattern: one build procedure, one recipe per
    engine, so a new engine adds a recipe instead of branches in every step)."""

    engine: str
    dockerfile: Path
    local_repository: str
    # The interpreter and the code of the smoke run (no network) that must pass before the image gets its name.
    smoke_python: str
    smoke_code: str


ENGINE_RECIPES: Mapping[str, EngineRecipe] = MappingProxyType({
    L.ISAAC_ENGINE: EngineRecipe(L.ISAAC_ENGINE, DOCKERFILE, LOCAL_REPOSITORY, BASE_PYTHON_SH, IMPORT_SMOKE),
    L.MUJOCO_ENGINE: EngineRecipe(L.MUJOCO_ENGINE, MUJOCO_DOCKERFILE, MUJOCO_LOCAL_REPOSITORY, MUJOCO_PYTHON,
                                  MUJOCO_SMOKE),
})


def engine_recipe(engine: str) -> EngineRecipe:
    try:
        return ENGINE_RECIPES[engine]
    except KeyError:
        raise ConfigError(f"no engine image {engine!r}; known: {', '.join(ENGINE_RECIPES)}") from None

# Core label -> build arg of docker/isaac.Dockerfile that repeats it on the engine image.
_CORE_LABEL_ARGS = {
    L.ROBOT: "CORE_ROBOT",
    L.MODEL_VERSION: "CORE_MODEL_VERSION",
    L.CORE_VERSION: "CORE_VERSION",
    L.CORE_COMMIT: "CORE_COMMIT",
    L.SDK_COMMIT: "SDK_COMMIT",
    L.CONTROL_SHA256: "CONTROL_SHA256",
    L.CONTROL_SERVO_MODEL: "CONTROL_SERVO_MODEL",
}


@dataclass(frozen=True)
class SourceTree:
    """The checkout an image is built from: its commit and whether the build sees uncommitted changes."""

    root: Path
    commit: str
    dirty: bool

    @property
    def label(self) -> str:
        return self.commit + ("-dirty" if self.dirty else "")


@dataclass(frozen=True)
class BuildPlan:
    model: ModelId
    tag: str
    core_image: str  # "<name>@sha256:<hex>": what the core.image label says
    build_args: Mapping[str, str]
    source: SourceTree
    platform: str = "linux/amd64"
    extra_args: tuple[str, ...] = field(default_factory=tuple)
    engine: str = L.ISAAC_ENGINE

    @property
    def recipe(self) -> EngineRecipe:
        return engine_recipe(self.engine)

    def _common(self, context: Path) -> list[str]:
        argv = ["buildx", "build", "--platform", self.platform, "-f", str(context / self.recipe.dockerfile)]
        for name, value in self.build_args.items():
            argv += ["--build-arg", f"{name}={value}"]
        return argv

    def build_argv(self, context: Path, tag: str, docker: str = "docker") -> list[str]:
        return [docker, *self._common(context), "--load", "-t", tag, *self.extra_args, str(context)]

    def check_argv(self, context: Path, docker: str = "docker") -> list[str]:
        """``docker buildx build --check``: the Dockerfile linter with these build args, nothing is built."""
        return [docker, *self._common(context), "--check", *self.extra_args, str(context)]


def default_tag(release: Release, model: ModelId, core_version: str, engine: str = L.ISAAC_ENGINE) -> str:
    """Local name, never one of the published repository: <core>-<robot>_v<version>-isaac<version> for Isaac Sim,
    <core>-<robot>_v<version> for MuJoCo (its MuJoCo is Core's, DEC-11, and in the labels)."""
    if engine == L.MUJOCO_ENGINE:
        return f"{MUJOCO_LOCAL_REPOSITORY}:{core_version}-{model.robot}_v{model.version}"
    return f"{LOCAL_REPOSITORY}:{core_version}-{model.robot}_v{model.version}-isaac{release.isaac.version}"


def pinned_core_image(reference: str, inspect: Mapping) -> str:
    """The Core image by digest: as given, else a repository digest, else (an image never pushed) its ID."""
    if "@sha256:" in reference:
        return reference
    repository = reference.rsplit(":", 1)[0] if ":" in reference.rsplit("/", 1)[-1] else reference
    repo_digests = [entry for entry in inspect.get("RepoDigests") or () if "@" in entry]
    same_repository = [entry for entry in repo_digests if entry.split("@", 1)[0] == repository]
    if same_repository or repo_digests:
        return (same_repository or repo_digests)[0]
    image_id = str(inspect.get("Id", ""))
    if not image_id.startswith("sha256:"):
        raise ConfigError(f"Core image {reference} has no digest to pin it by")
    return f"{repository}@{image_id}"


def sim_version(root: Path) -> str:
    with (root / "pyproject.toml").open("rb") as file:
        return str(tomllib.load(file)["project"]["version"])


def source_tree(root: Path, git: str = "git") -> SourceTree:
    def call(*args: str) -> str:
        try:
            result = subprocess.run([git, "-C", str(root), *args], capture_output=True, text=True, check=False)
        except FileNotFoundError:
            raise ConfigError(f"'{git}' not found: the local build names the commit it is built from") from None
        if result.returncode != 0:
            raise ConfigError(f"{root} is not a git checkout ({result.stderr.strip()}); the image labels name its commit")
        return result.stdout.strip()

    commit = call("rev-parse", "--verify", "HEAD")
    # Untracked files count: the build context of --allow-dirty would carry them.
    dirty = bool(call("status", "--porcelain", "--untracked-files=normal"))
    return SourceTree(root, commit, dirty)


def plan_build(release: Release, model: ModelId, core_reference: str, images: DockerImages, source: SourceTree,
               tag: str | None = None, extra_args: Sequence[str] = (), engine: str = L.ISAAC_ENGINE) -> BuildPlan:
    """The build of ``model``'s ``engine`` image on the Core of ``core_reference`` (a local or pulled Core image)."""
    engine_recipe(engine)
    core_inspect = images.inspect(core_reference)
    core_labels = labels_of(core_inspect)
    missing = [key for key in _CORE_LABEL_ARGS if not core_labels.get(key)]
    if missing:
        raise MismatchError(f"{core_reference} is not a Core image with labels (missing: {', '.join(missing)}); "
                            "build it with Core tools/sim-image/build.sh (P2.25)")
    core_model = (core_labels[L.ROBOT], core_labels[L.MODEL_VERSION])
    if core_model != (model.robot, model.version):
        raise MismatchError(f"{core_reference} holds the Core of robot {core_model[0]!r} v{core_model[1]}, "
                            f"not of {model.display_name}")
    if core_labels[L.CORE_VERSION] != release.core.version:
        print(f"[image] note: Core {core_labels[L.CORE_VERSION]} in {core_reference}; release.toml pins "
              f"{release.core.version} (a local build is not a release image)", file=sys.stderr)
    core_image = pinned_core_image(core_reference, core_inspect)
    build_args = {
        # FROM takes the reference as given (a never-pushed local image has no registry digest to pull by);
        # the label pins the digest, and verify_built_image compares the copied Core with the labels.
        "CORE_FROM": core_reference,
        "CORE_IMAGE": core_image,
        "ROBOT_MODEL_NAME": model.robot.upper(),
        "ROBOT_MODEL_VERSION": model.version,
        "SIM_VERSION": sim_version(source.root),
        "SIM_COMMIT": source.label,
        **{arg: core_labels[key] for key, arg in _CORE_LABEL_ARGS.items()},
        # both images ship the rby1-sdk wheel: the Isaac plant's tools, and the reset of either plant
        "RBY1_SDK_VERSION": release.sdk.version,
    }
    if engine == L.ISAAC_ENGINE:
        build_args |= {
            # the robot's layered USD directory below assets/ (P5.04): all its layers go into the image
            "MODEL_ASSET_DIR": PurePosixPath(model_config(model).usd_relative_path).parent.as_posix(),
        }
    return BuildPlan(model, tag or default_tag(release, model, core_labels[L.CORE_VERSION], engine), core_image,
                     build_args, source, extra_args=tuple(extra_args), engine=engine)


def export_committed_tree(source: SourceTree, destination: Path, git: str = "git") -> None:
    """The committed tree of ``source.commit``: no uncommitted edit, untracked or ignored file reaches the image."""
    archive = subprocess.Popen([git, "-C", str(source.root), "archive", "--format=tar", source.commit],
                               stdout=subprocess.PIPE)
    extracted = subprocess.run(["tar", "-x", "-C", str(destination)], stdin=archive.stdout, check=False)
    archive.stdout.close()
    if archive.wait() != 0 or extracted.returncode != 0:
        raise ConfigError(f"could not export {source.commit} of {source.root}")


def run_build(plan: BuildPlan, images: DockerImages, allow_dirty: bool = False, check_only: bool = False,
              docker: str = "docker", work_dir: Path | None = None) -> ImageReport | None:
    """Build, verify and name the image (or only lint the Dockerfile with ``check_only``).

    The committed tree is exported to a temporary directory under ``work_dir`` (default: the system temp dir,
    ``$TMPDIR``) and removed after the build.
    """
    if plan.source.dirty and not allow_dirty:
        raise ConfigError(f"{plan.source.root} has uncommitted changes or untracked files; commit them, or pass "
                          "--allow-dirty (the sim.commit label then ends in -dirty)")
    with tempfile.TemporaryDirectory(prefix="rby1-sim-image-", dir=work_dir) as work:
        context = plan.source.root
        if not plan.source.dirty:
            context = Path(work) / "context"
            context.mkdir()
            export_committed_tree(plan.source, context)
        if check_only:
            _docker(plan.check_argv(context, docker))
            return None
        smoke = same_platform(plan.platform, docker_platform(docker))
        candidate = f"{plan.recipe.local_repository}-unverified:{plan.source.commit[:12]}-{os.getpid()}"
        _docker(plan.build_argv(context, candidate, docker))
    try:
        report = verify_built_image(candidate, plan.model, images, plan.engine)
        enforce(report, prefix="[image build]")
        if images.read_file(candidate, L.CORE_NOTICES_PATH) is None:
            # Not an error: the image works, and a local one is not distributed.
            print(f"[image] note: do not publish this image: {plan.core_image} has no third-party notices of Core "
                  f"({L.CORE_NOTICES_PATH}); build on a newer Core image for that", file=sys.stderr)
        if smoke:
            _docker(import_smoke_argv(candidate, plan.platform, docker, plan.engine))
        else:
            print(f"[image] note: {plan.platform} is not the platform of this Docker host, so the image's Python was "
                  "not run (that needs emulation). On a host of that platform, check the image with: "
                  + " ".join(import_smoke_argv(plan.tag, plan.platform, docker, plan.engine)), file=sys.stderr)
        _docker([docker, "tag", candidate, plan.tag])
    finally:
        subprocess.run([docker, "image", "rm", candidate], capture_output=True, check=False)
    return report


def import_smoke_argv(image: str, platform: str, docker: str = "docker", engine: str = L.ISAAC_ENGINE) -> list[str]:
    """The smoke run of ``engine``'s image in a container without network: for Isaac Sim, import rby1_sdk and
    rby1_sim with the base's Python; for MuJoCo, the version guard and the plant's model load (MUJOCO_SMOKE)."""
    recipe = engine_recipe(engine)
    return [docker, "run", "--rm", "--network", "none", "--platform", platform, "--entrypoint", recipe.smoke_python,
            image, "-c", recipe.smoke_code]


def docker_platform(docker: str = "docker") -> str:
    """The ``<os>/<arch>`` of the Docker daemon, which is where ``docker run`` executes the image."""
    try:
        result = subprocess.run([docker, "version", "--format", "{{.Server.Os}}/{{.Server.Arch}}"],
                                capture_output=True, text=True, check=False)
    except FileNotFoundError:
        raise ConfigError(f"'{docker}' not found on PATH; install Docker and try again") from None
    if result.returncode != 0:
        raise ConfigError(f"{docker} version failed with exit code {result.returncode}: {result.stderr.strip()}")
    return result.stdout.strip()


def same_platform(target: str, host: str) -> bool:
    """Whether an image of ``target`` runs natively on ``host``; the variant (``arm64/v8``) does not matter."""
    return target.split("/")[:2] == host.split("/")[:2]


def _docker(argv: Sequence[str]) -> None:
    if shutil.which(argv[0]) is None:
        raise ConfigError(f"'{argv[0]}' not found on PATH; install Docker and try again")
    print("[image] " + " ".join(argv), file=sys.stderr)
    code = subprocess.run(list(argv), check=False).returncode
    if code != 0:
        raise ConfigError(f"{argv[0]} {argv[1]} {argv[2] if len(argv) > 2 else ''} failed with exit code {code}")
