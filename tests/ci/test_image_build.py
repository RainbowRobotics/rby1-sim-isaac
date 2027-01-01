# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""tools/ci/image_build.py: the checks of an image built without loading it (P3.15) [오프].

The builds themselves need Docker and the network; they run in the images workflow and by hand (the tool's
docstring). These tests feed the checks hand-made delta trees.
"""
from __future__ import annotations

import io
import json
import subprocess
import tarfile
from pathlib import Path

import image_build as ib
import pytest

from rby1_sim import release
from rby1_sim.common.errors import ConfigError, MismatchError
from rby1_sim.image import build
from rby1_sim.image import labels as L
from rby1_sim.image.verify import verify_built_image
from rby1_sim.models.registry import ModelId

REPO_ROOT = Path(__file__).resolve().parents[2]
DOCKERFILE = (REPO_ROOT / build.DOCKERFILE).read_text(encoding="utf-8")
M13 = ModelId("m", "1.3")
SIM = ib.SIM_OWNER


def add(tar: tarfile.TarFile, name: str, data: bytes | None = None, owner: tuple[int, int] = SIM,
        mode: int = 0o644, link: str = "") -> None:
    info = tarfile.TarInfo(name)
    info.uid, info.gid = owner
    if link:
        info.type, info.linkname, info.mode = tarfile.SYMTYPE, link, 0o777
    elif data is None:
        info.type, info.mode = tarfile.DIRTYPE, 0o755
    else:
        info.size, info.mode = len(data), mode
    tar.addfile(info, io.BytesIO(data) if data is not None else None)


def delta_tar(path: Path, core_files: dict[str, bytes], skip: frozenset[str] = frozenset(),
              core_owner: tuple[int, int] = SIM, big: int = 0) -> tarfile.TarFile:
    """A delta as docker/isaac.Dockerfile makes it, with the Core files given (paths under /opt/rby1/core)."""
    with tarfile.open(path, "w") as tar:
        for name in ("opt", "opt/rby1", "opt/rby1/sim"):
            if name not in skip:
                add(tar, name, owner=(0, 0))
        add(tar, "opt/rby1/core", owner=core_owner)
        for name, data in core_files.items():
            add(tar, f"opt/rby1/core/{name}", data, owner=core_owner)
        add(tar, "opt/rby1/sim/src")
        add(tar, "opt/rby1/sim/src/rby1_sim/__init__.py", b"")
        add(tar, "opt/rby1/sim/site-packages")
        add(tar, "opt/rby1/sim/site-packages/rby1_sdk/__init__.py", b"" if not big else b"x" * big)
        add(tar, "opt/rby1/sim/assets")
        add(tar, "opt/rby1/sim/assets/model_v_1_3_m.usd", b"usd")
        for name in ib.ISAAC_EXECUTABLES:
            if name not in skip:
                add(tar, name, b"#!/bin/sh\n", owner=(0, 0), mode=0o755)
        if ib.LEGACY_CORE_LINK[0] not in skip:
            add(tar, ib.LEGACY_CORE_LINK[0], owner=(0, 0), link=ib.LEGACY_CORE_LINK[1])
    return tarfile.open(path)


def stub_core_files(tmp_path: Path, model: ModelId = M13) -> tuple[ib.CoreSource, dict[str, bytes]]:
    core = ib.write_stub_core(tmp_path / "core", release.load(REPO_ROOT), model)
    exe = tmp_path / "core" / "root" / "exe"
    return core, {str(path.relative_to(exe)): path.read_bytes() for path in exe.rglob("*") if path.is_file()}


def planned_labels(core: ib.CoreSource, model: ModelId = M13) -> dict[str, str]:
    plan = build.plan_build(release.load(REPO_ROOT), model, core.reference,
                            ib._SingleImage(core.reference, core.inspect),
                            build.SourceTree(REPO_ROOT, "a" * 40, dirty=False), tag="unused:ci")
    return ib.runtime_labels(DOCKERFILE, {**plan.build_args, "CORE_FROM": ib.CORE_CONTEXT})


def test_the_stub_core_passes_the_image_check_of_a_built_image(tmp_path: Path) -> None:
    core, files = stub_core_files(tmp_path)
    with delta_tar(tmp_path / "delta.tar", files) as delta:
        report = verify_built_image("delta", M13, ib.DeltaImage("delta", delta, planned_labels(core)))
        assert report.problems == ()
        assert ib.delta_problems(delta) == ([], sum(len(data) for data in files.values()) + len(b"usd")
                                            + len(ib.ISAAC_EXECUTABLES) * len(b"#!/bin/sh\n"))
    assert "app_main" not in " ".join(files)  # a stub, nothing that could run as Core


def test_a_label_that_differs_from_the_core_in_the_image_is_found(tmp_path: Path) -> None:
    core, files = stub_core_files(tmp_path)
    info = json.loads(files["app/build_info.json"])
    info["core_commit"] = "1" * 40
    files["app/build_info.json"] = json.dumps(info).encode()
    with delta_tar(tmp_path / "delta.tar", files) as delta:
        problems = verify_built_image("delta", M13, ib.DeltaImage("delta", delta, planned_labels(core))).problems
    assert len(problems) == 1 and L.CORE_COMMIT in problems[0]


def test_the_labels_are_those_of_the_runtime_stage_with_the_build_args(tmp_path: Path) -> None:
    core, _ = stub_core_files(tmp_path)
    labels = planned_labels(core)
    assert set(L.CORE_LABELS) | set(L.ENGINE_LABELS) <= set(labels)
    assert labels[L.ENGINE] == "isaac" and labels[L.ROBOT] == "m" and labels[L.MODEL_VERSION] == "1.3"
    # a Dockerfile default fills in what the tool does not pass
    assert labels[L.ISAAC_VERSION] == release.load(REPO_ROOT).isaac.version
    assert labels[L.OCI_BASE_NAME] == ib.dockerfile_arg_defaults(DOCKERFILE)["ISAAC_BASE"]
    assert labels[L.CORE_IMAGE] == f"{ib.STUB_CORE_REFERENCE}@{core.inspect['Id']}"


@pytest.mark.parametrize("skip, expected", [
    (frozenset({"opt/rby1"}), "/opt/rby1 must be a directory owned by root"),
    *((frozenset({name}), f"/{name} must be an executable file") for name in ib.ISAAC_EXECUTABLES),
    (frozenset({ib.LEGACY_CORE_LINK[0]}), "must be a link to /opt/rby1/core"),
])
def test_a_broken_layout_is_found(tmp_path: Path, skip: frozenset[str], expected: str) -> None:
    with delta_tar(tmp_path / "delta.tar", {"app/x": b"x"}, skip=skip) as delta:
        problems, _ = ib.delta_problems(delta)
    assert len(problems) == 1 and expected in problems[0]


def test_core_files_of_another_owner_are_found(tmp_path: Path) -> None:
    with delta_tar(tmp_path / "delta.tar", {"app/x": b"x"}, core_owner=(0, 0)) as delta:
        problems, _ = ib.delta_problems(delta)
    assert len(problems) == 1 and problems[0].startswith("/opt/rby1/core: 2 entries not owned by 1234:1234")


def test_an_image_over_the_size_limit_is_found(tmp_path: Path) -> None:
    with delta_tar(tmp_path / "delta.tar", {"app/x": b"x"}, big=2000) as delta:
        problems, size = ib.delta_problems(delta, max_bytes=1000)
    assert size > 2000 and len(problems) == 1 and "more than 0.000 GB (P3.06)" in problems[0]


def test_the_isaac_base_is_recognised_in_the_builder_records() -> None:
    base = ib.dockerfile_arg_defaults(DOCKERFILE)["ISAAC_BASE"]
    lazy = "Description:  pulled from docker.io/library/python:3.12-slim@sha256:" + "1" * 64 + "\nSize: 1MB\n"
    pulled = f"Description:  pulled from {base}\nDescription:  pulled from docker.io/library/busybox:1\n"
    assert not ib.is_pulled(base, ib.pulled_images(lazy))
    assert ib.is_pulled(base, ib.pulled_images(pulled))
    # another tag of the same repository is the base too
    assert ib.is_pulled(base, ["nvcr.io/nvidia/isaac-sim:6.1.0"]) and not ib.is_pulled(base, ["localhost:5000/x"])


def test_the_build_command_hands_the_core_over_as_a_named_context() -> None:
    argv = ib.buildx_argv(Path("/ctx"), "b1", "linux/arm64", {"CORE_FROM": ib.CORE_CONTEXT, "X": "1"},
                          Path("/core"), "delta", "type=tar,dest=/d.tar")
    assert argv[:7] == ["docker", "buildx", "build", "--builder", "b1", "--platform", "linux/arm64"]
    assert ["--build-context", f"{ib.CORE_CONTEXT}=/core"] == argv[9:11]
    assert ["--target", "delta", "--output", "type=tar,dest=/d.tar", "--progress", "plain"] == argv[-7:-1]
    assert "--load" not in argv and "--push" not in argv and argv[-1] == "/ctx"


def test_the_dockerfile_names_the_core_by_the_build_arg_the_tool_overrides() -> None:
    assert "FROM ${CORE_FROM} AS core" in DOCKERFILE


def elf_header(machine: int, little_endian: bool = True) -> bytes:
    """The first bytes of a 64-bit ELF executable for ``machine``; the check reads no further."""
    order = "little" if little_endian else "big"
    return (b"\x7fELF" + bytes([2, 1 if little_endian else 2, 1]) + bytes(9)
            + (2).to_bytes(2, order) + machine.to_bytes(2, order) + bytes(44))


def write_core(directory: Path, app_main: bytes | None) -> None:
    app = directory / ib.CORE_APP_MAIN.parent
    app.mkdir(parents=True)
    if app_main is not None:
        (directory / ib.CORE_APP_MAIN).write_bytes(app_main)


@pytest.mark.parametrize(("machine", "platform"), [(62, "linux/amd64"), (183, "linux/arm64"), (183, "linux/arm64/v8")])
def test_a_core_of_the_target_architecture_is_accepted(tmp_path: Path, machine: int, platform: str) -> None:
    write_core(tmp_path, elf_header(machine))
    ib.check_core_architecture(tmp_path / ib.CORE_APP_MAIN, "core:1", platform)


def test_an_amd64_core_is_refused_for_an_arm64_image(tmp_path: Path) -> None:
    write_core(tmp_path, elf_header(62))
    with pytest.raises(MismatchError, match="app_main for amd64, not for linux/arm64"):
        ib.check_core_architecture(tmp_path / ib.CORE_APP_MAIN, "core:1", "linux/arm64")


@pytest.mark.parametrize("app_main", [None, b"#!/bin/sh\n", elf_header(183, little_endian=False)[:19]])
def test_a_core_without_an_executable_of_the_target_is_refused(tmp_path: Path, app_main: bytes | None) -> None:
    write_core(tmp_path, app_main)
    with pytest.raises(MismatchError):
        ib.check_core_architecture(tmp_path / ib.CORE_APP_MAIN, "core:1", "linux/arm64")


def test_a_platform_without_a_known_architecture_is_a_configuration_error(tmp_path: Path) -> None:
    write_core(tmp_path, elf_header(40))
    with pytest.raises(ConfigError, match="no Core architecture check for platform linux/arm/v7"):
        ib.check_core_architecture(tmp_path / ib.CORE_APP_MAIN, "core:1", "linux/arm/v7")


class FakeDocker:
    """The docker commands of export_core_image, with a Core image that exists only for ``platform``."""

    def __init__(self, platform: str, machine: int) -> None:
        self.platform, self.machine, self.calls = platform, machine, []

    def run(self, argv: list[str], quiet: bool = False) -> subprocess.CompletedProcess:
        self.calls.append(list(argv))
        command, out, err, code = argv[1], "", "", 0
        if command == "image":
            out = json.dumps([{"Id": "sha256:" + "1" * 64, "Config": {"Labels": {}}}])
        elif command == "create":
            wanted = argv[argv.index("--platform") + 1]
            if wanted != self.platform:
                code = 1
                err = (f"Error response from daemon: image with reference {argv[-1]} was found but does not "
                       f"provide the specified platform ({wanted})")
            out = "c1"
        elif command == "cp":
            write_core(Path(argv[-1]).parent, elf_header(self.machine))
        return subprocess.CompletedProcess(argv, code, out, err)


@pytest.mark.parametrize("platform", ["linux/amd64", "linux/arm64"])
def test_the_core_is_copied_from_the_image_of_the_target_platform(tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
                                                                 platform: str) -> None:
    docker = FakeDocker(platform, ib.ELF_MACHINES[platform.split("/")[1]])
    monkeypatch.setattr(ib, "_run", docker.run)
    monkeypatch.setattr(ib.DockerCommandLine, "inspect", lambda self, reference: {"Id": "sha256:" + "1" * 64})
    core = ib.export_core_image("core:1", tmp_path / "core", platform)
    assert not core.stub
    create = next(argv for argv in docker.calls if argv[1] == "create")
    assert create[create.index("--platform") + 1] == platform


def test_a_local_core_image_of_another_platform_is_refused(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    docker = FakeDocker("linux/amd64", 62)
    monkeypatch.setattr(ib, "_run", docker.run)
    monkeypatch.setattr(ib.DockerCommandLine, "inspect", lambda self, reference: {"Id": "sha256:" + "1" * 64})
    with pytest.raises(MismatchError, match="cannot use Core image core:1 for linux/arm64"):
        ib.export_core_image("core:1", tmp_path / "core", "linux/arm64")
    assert not [argv for argv in docker.calls if argv[1] == "cp"]


def test_docker_that_only_warns_about_the_platform_is_caught_by_the_executable(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    docker = FakeDocker("linux/arm64", 62)  # create succeeds for arm64, but the Core inside is x86-64
    monkeypatch.setattr(ib, "_run", docker.run)
    monkeypatch.setattr(ib.DockerCommandLine, "inspect", lambda self, reference: {"Id": "sha256:" + "1" * 64})
    with pytest.raises(MismatchError, match="app_main for amd64, not for linux/arm64"):
        ib.export_core_image("core:1", tmp_path / "core", "linux/arm64")


def test_the_models_are_those_release_toml_pins_images_for() -> None:
    assert ib.pinned_models(REPO_ROOT) == [f"{i.robot}_v{i.version}" for i in release.load(REPO_ROOT).images]


def test_the_models_command_writes_the_github_output(tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
                                                     capsys: pytest.CaptureFixture[str]) -> None:
    output = tmp_path / "out"
    monkeypatch.setenv("GITHUB_OUTPUT", str(output))
    assert ib.main(["models", "--github-output"]) == 0
    models = json.loads(output.read_text().removeprefix("models="))
    assert models == ib.pinned_models(REPO_ROOT) and capsys.readouterr().out.split() == models


MUJOCO_DOCKERFILE = (REPO_ROOT / build.MUJOCO_DOCKERFILE).read_text(encoding="utf-8")
SITE = "opt/rby1/sim/venv/lib/python3.10/site-packages"


def mujoco_image_tar(path: Path, core_files: dict[str, bytes], mujoco: tuple[str, ...] = ("3.2.0",),
                     sim_owner: tuple[int, int] = SIM, venv: bool = True,
                     executable_mode: int = 0o755) -> tarfile.TarFile:
    """The file system of a MuJoCo image as the tar exporter writes it (the base trimmed to what is checked)."""
    with tarfile.open(path, "w") as tar:
        for name in ("opt", "opt/rby1", "opt/rby1/sim", "opt/rby1/sim/venv", "opt/rby1/sim/venv/bin"):
            add(tar, name, owner=(0, 0))
        if venv:
            add(tar, ib.MUJOCO_PYTHON, owner=(0, 0), link="/usr/bin/python3.10")
        for version in mujoco:
            add(tar, f"{SITE}/mujoco-{version}.dist-info", owner=(0, 0))
            add(tar, f"{SITE}/mujoco-{version}.dist-info/METADATA", b"Name: mujoco\n", owner=(0, 0))
        add(tar, "opt/rby1/core")
        for name, data in core_files.items():
            add(tar, f"opt/rby1/core/{name}", data, mode=0o755 if name.endswith("app_main") else 0o644)
        add(tar, "opt/rby1/sim/src", owner=sim_owner)
        add(tar, "opt/rby1/sim/src/rby1_sim/__init__.py", b"", owner=sim_owner)
        for name in ib.EXECUTABLES:
            add(tar, name, b"#!/bin/sh\n", owner=(0, 0), mode=executable_mode)
    return tarfile.open(path)


def mujoco_labels(core: ib.CoreSource, model: ModelId = M13) -> dict[str, str]:
    plan = build.plan_build(release.load(REPO_ROOT), model, core.reference,
                            ib._SingleImage(core.reference, core.inspect),
                            build.SourceTree(REPO_ROOT, "a" * 40, dirty=False), tag="unused:ci", engine="mujoco")
    return ib.runtime_labels(MUJOCO_DOCKERFILE, {**plan.build_args, "CORE_FROM": ib.CORE_CONTEXT})


def test_the_mujoco_labels_name_the_engine_and_core_s_mujoco(tmp_path: Path) -> None:
    core, _ = stub_core_files(tmp_path)
    labels = mujoco_labels(core)
    assert set(L.CORE_LABELS) | set(L.MUJOCO_ENGINE_LABELS) <= set(labels)
    assert labels[L.ENGINE] == "mujoco" and labels[L.MUJOCO_VERSION] == "3.2.0"
    assert labels[L.OCI_BASE_NAME] == ib.dockerfile_arg_defaults(MUJOCO_DOCKERFILE)["UBUNTU_BASE"]
    assert L.ISAAC_VERSION not in labels


def test_the_mujoco_pins_agree_with_core_s_version() -> None:
    # DEC-11: the Dockerfile label, the venv's requirement and the plant's guard name one MuJoCo.
    from rby1_sim.mujoco.version import MUJOCO_VERSION
    requirements = (REPO_ROOT / "docker" / "mujoco" / "requirements.txt").read_text(encoding="utf-8")
    assert f"mujoco=={MUJOCO_VERSION}" in requirements.split()
    assert ib.dockerfile_arg_defaults(MUJOCO_DOCKERFILE)["MUJOCO_VERSION"] == MUJOCO_VERSION


def test_a_stub_core_mujoco_image_passes_the_checks(tmp_path: Path) -> None:
    core, files = stub_core_files(tmp_path)
    with mujoco_image_tar(tmp_path / "image.tar", files) as image:
        report = verify_built_image("image", M13, ib.DeltaImage("image", image, mujoco_labels(core)), "mujoco")
        assert report.problems == ()
        problems, size = ib.mujoco_image_problems(image, None)
    assert problems == [] and size == (sum(len(data) for data in files.values()) + len(b"Name: mujoco\n")
                                       + len(ib.EXECUTABLES) * len(b"#!/bin/sh\n"))


def test_a_mujoco_image_whose_scripts_cannot_run_is_refused(tmp_path: Path) -> None:
    _, files = stub_core_files(tmp_path)
    with mujoco_image_tar(tmp_path / "image.tar", files, executable_mode=0o644) as image:
        problems, _ = ib.mujoco_image_problems(image, None)
    assert [problem for problem in problems if "executable" in problem] == [
        f"/{name} must be an executable file" for name in ib.EXECUTABLES]


def test_an_isaac_labelled_image_is_not_a_mujoco_image(tmp_path: Path) -> None:
    core, files = stub_core_files(tmp_path)
    with mujoco_image_tar(tmp_path / "image.tar", files) as image:
        report = verify_built_image("image", M13, ib.DeltaImage("image", image, planned_labels(core)), "mujoco")
    assert any("not a mujoco image" in problem for problem in report.problems)


@pytest.mark.parametrize("kwargs, core_mujoco, expected", [
    ({"mujoco": ("3.3.0",)}, "3.2.0", "holds mujoco 3.3.0, the Core MuJoCo 3.2.0 (DEC-11)"),
    ({"mujoco": ()}, None, "must hold one mujoco, found none"),
    ({"venv": False}, None, "no plant venv"),
    ({"sim_owner": (0, 0)}, None, "/opt/rby1/sim/src: 2 entries not owned by 1234:1234"),
    ({}, "3.2.0", "/opt/rby1/core/app/app_main must be an executable file"),
])
def test_a_broken_mujoco_image_is_found(tmp_path: Path, kwargs: dict, core_mujoco: str | None,
                                        expected: str) -> None:
    files = {"app/build_info.json": b"{}"} | ({"app/app_main": b"\x7fELF"} if "mujoco" in kwargs else {})
    with mujoco_image_tar(tmp_path / "image.tar", files, **kwargs) as image:
        problems, _ = ib.mujoco_image_problems(image, core_mujoco)
    assert len(problems) == 1 and expected in problems[0]


def test_a_real_core_with_its_mujoco_passes_and_the_size_limit_holds(tmp_path: Path) -> None:
    files = {"app/app_main": b"\x7fELF", "app/libmujoco.so.3.2.0": b"x" * 100}
    with mujoco_image_tar(tmp_path / "image.tar", files) as image:
        assert ib.mujoco_image_problems(image, "3.2.0")[0] == []
        problems, size = ib.mujoco_image_problems(image, "3.2.0", max_bytes=50)
    assert size > 100 and len(problems) == 1 and "(P4.05)" in problems[0]


def test_the_mujoco_build_uses_its_dockerfile() -> None:
    argv = ib.buildx_argv(Path("/ctx"), "b1", "linux/amd64", {}, Path("/core"), "runtime", "type=tar,dest=/i.tar",
                          dockerfile=build.MUJOCO_DOCKERFILE)
    assert argv[argv.index("-f") + 1] == "/ctx/docker/mujoco.Dockerfile"


@pytest.mark.parametrize("stub", [True, False])
def test_the_mujoco_smoke_runs_without_network_with_the_repository_s_mock_core(stub: bool) -> None:
    argv = ib.mujoco_smoke_argv("rby1-ci-mujoco-smoke:1", "linux/amd64", REPO_ROOT, stub)
    assert argv[:6] == ["docker", "run", "--rm", "--network", "none", "--platform"]
    mounts = [argv[index + 1] for index, arg in enumerate(argv) if arg == "-v"]
    assert all(mount.endswith(":ro") for mount in mounts)
    for path in (ib.MUJOCO_SMOKE_SCRIPT, ib.MOCK_CORE):
        assert (REPO_ROOT / path).is_file()  # what the CI job mounts exists in the checkout
        assert f"{REPO_ROOT / path}:{ib.SMOKE_DIR}/{path.name}:ro" in mounts
    assert argv[argv.index("--entrypoint") + 1] == build.MUJOCO_PYTHON
    assert ("--stub-core" in argv) is stub


def test_the_entry_point_of_the_image_is_run_and_its_exit_codes_compared(monkeypatch: pytest.MonkeyPatch) -> None:
    codes = {arguments: code for _, arguments, code in ib.ENTRYPOINT_CHECKS}
    runs = []

    def run(argv, quiet=False, timeout=None):
        assert timeout is not None
        runs.append(argv)
        image = argv.index("img")
        code = 3 if "RBY1_SIM_CORE=elsewhere" in argv else codes[tuple(argv[image + 1:])]
        return subprocess.CompletedProcess(argv, code, "", "")

    monkeypatch.setattr(ib, "_run", run)
    assert ib.entrypoint_problems("img", "linux/amd64", stub_core=False) == []
    assert len(runs) == len(ib.ENTRYPOINT_CHECKS) and not any("--entrypoint" in argv for argv in runs)
    assert ib.entrypoint_problems("img", "linux/amd64", stub_core=True) == []
    monkeypatch.setattr(ib, "_run", lambda argv, **_: subprocess.CompletedProcess(argv, 0, "", ""))
    assert "docker run IMAGE --no-such-flag exited 0, not 2" in ib.entrypoint_problems("img", "linux/amd64", False)

    def hangs(argv, quiet=False, timeout=None):
        raise subprocess.TimeoutExpired(argv, timeout)

    monkeypatch.setattr(ib, "_run", hangs)
    assert "docker run IMAGE --state-port 6005 still ran after 120 s, not 3" in ib.entrypoint_problems("img", "l", False)


def test_a_failed_smoke_is_a_problem_and_the_temporary_tag_is_removed(tmp_path: Path,
                                                                      monkeypatch: pytest.MonkeyPatch) -> None:
    core, _ = stub_core_files(tmp_path)
    plan = build.plan_build(release.load(REPO_ROOT), M13, core.reference, ib._SingleImage(core.reference, core.inspect),
                            build.SourceTree(REPO_ROOT, "a" * 40, dirty=False), tag="unused:ci", engine="mujoco")
    prepared = ib.PreparedBuild(core, tmp_path / "core", plan, {}, REPO_ROOT, MUJOCO_DOCKERFILE)
    calls = []

    def run(argv, quiet=False):
        calls.append(list(argv))
        return subprocess.CompletedProcess(argv, 4 if argv[1] == "run" else 0, "", "")

    monkeypatch.setattr(ib, "entrypoint_problems", lambda *args: ["another"])

    monkeypatch.setattr(ib, "_run", run)
    monkeypatch.setattr(ib, "_check", run)
    problems = ib.smoke_mujoco_image(prepared, "b1", "linux/amd64")
    assert problems == ["the smoke run in the image exited 4 (tools/ci/mujoco_image_smoke.py)", "another"]
    load, smoke, remove = calls
    assert "type=docker,name=rby1-ci-mujoco-smoke:" in " ".join(load)
    assert smoke[1] == "run" and remove[1:4] == ["image", "rm", "--force"] and remove[-1] in " ".join(load)
