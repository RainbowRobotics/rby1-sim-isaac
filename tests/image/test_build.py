# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""P3.06: the local build command is planned from release.toml and the Core image's labels [오프]."""
from __future__ import annotations

import subprocess
from pathlib import Path

import pytest
from image_fakes import CORE_COMMIT, CORE_DIGEST, CONTROL_SHA256, FakeImages, core_labels, inspect

from rby1_sim import release
from rby1_sim.common.errors import ConfigError, MismatchError
from rby1_sim.image import build
from rby1_sim.image import labels as L
from rby1_sim.models.registry import ModelId

REPO = Path(__file__).resolve().parents[2]
M13 = ModelId("m", "1.3")
SOURCE = build.SourceTree(REPO, "a" * 40, dirty=False)
CORE_REF = "rby1-sim:0.13.0-m_v1.3"


def core_images(labels: dict | None = None, repo_digests: bool = True) -> FakeImages:
    document = inspect(core_labels() if labels is None else labels, CORE_DIGEST, repository="rby1-sim")
    if not repo_digests:
        document["RepoDigests"] = []
    return FakeImages().add(CORE_REF, document)


def plan(**kwargs) -> build.BuildPlan:
    return build.plan_build(release.load(REPO), M13, CORE_REF, kwargs.pop("images", core_images()), SOURCE, **kwargs)


def test_the_build_args_come_from_release_toml_the_registry_and_the_core_labels() -> None:
    args = plan().build_args
    assert args == {
        "CORE_FROM": CORE_REF,
        "CORE_IMAGE": f"rby1-sim@{CORE_DIGEST}",
        "RBY1_SDK_VERSION": release.load(REPO).sdk.version,
        "MODEL_ASSET_DIR": "robots/m/1.3/isaac",
        "ROBOT_MODEL_NAME": "M",
        "ROBOT_MODEL_VERSION": "1.3",
        "SIM_VERSION": build.sim_version(REPO),
        "SIM_COMMIT": "a" * 40,
        "CORE_ROBOT": "m",
        "CORE_MODEL_VERSION": "1.3",
        "CORE_VERSION": "0.13.0",
        "CORE_COMMIT": CORE_COMMIT,
        "SDK_COMMIT": "dc2b2c3",
        "CONTROL_SHA256": CONTROL_SHA256,
        "CONTROL_SERVO_MODEL": "v1",
    }


def test_the_default_name_is_local_and_follows_the_tag_convention() -> None:
    assert plan().tag == "rby1-sim-isaac-local:0.13.0-m_v1.3-isaac6.2.0"
    assert release.image_release(plan().tag.split(":", 1)[1]) == "0.13.0-isaac6.2.0"
    assert plan(tag="mine:1").tag == "mine:1"


def test_the_mujoco_build_has_no_isaac_args_and_its_own_name() -> None:
    # P4.05: no USD in the MuJoCo image; the plant reads the MJCF from Core's install. Since P3.10 for MuJoCo it
    # ships the release's rby1-sdk wheel, for the reset's power cycle.
    planned = plan(engine="mujoco")
    assert planned.engine == "mujoco" and planned.recipe.dockerfile == Path("docker") / "mujoco.Dockerfile"
    assert "MODEL_ASSET_DIR" not in planned.build_args
    assert planned.build_args["RBY1_SDK_VERSION"] == release.load(REPO).sdk.version
    assert planned.build_args["CORE_IMAGE"] == f"rby1-sim@{CORE_DIGEST}"
    assert planned.tag == "rby1-sim-mujoco-local:0.13.0-m_v1.3"
    argv = planned.build_argv(Path("/ctx"), "candidate:1")
    assert argv[argv.index("-f") + 1] == "/ctx/docker/mujoco.Dockerfile"


def test_the_mujoco_smoke_runs_the_venv_python_without_network() -> None:
    argv = build.import_smoke_argv("img:1", "linux/amd64", engine="mujoco")
    assert argv[:7] == ["docker", "run", "--rm", "--network", "none", "--platform", "linux/amd64"]
    assert argv[argv.index("--entrypoint") + 1] == "/opt/rby1/sim/venv/bin/python"
    assert "check_plant_mujoco" in argv[-1] and "gripper=True" in argv[-1]
    compile(argv[-1], "<smoke>", "exec")


def test_an_unknown_engine_is_refused() -> None:
    with pytest.raises(ConfigError, match="no engine image 'gazebo'"):
        plan(engine="gazebo")


def test_a_dirty_tree_is_named_in_the_commit_label() -> None:
    dirty = build.SourceTree(REPO, "a" * 40, dirty=True)
    planned = build.plan_build(release.load(REPO), M13, CORE_REF, core_images(), dirty)
    assert planned.build_args["SIM_COMMIT"] == "a" * 40 + "-dirty"


def test_a_core_image_of_another_robot_is_refused() -> None:
    with pytest.raises(MismatchError, match="robot 'a' v1.2"):
        plan(images=core_images(core_labels(**{"com.rainbow-robotics.rby1.robot": "a",
                                               "com.rainbow-robotics.rby1.model_version": "1.2"})))


def test_an_image_without_core_labels_is_refused() -> None:
    with pytest.raises(MismatchError, match="not a Core image with labels"):
        plan(images=core_images({}))


@pytest.mark.parametrize("reference, document, expected", [
    ("rby1-sim@sha256:" + "1" * 64, {}, "rby1-sim@sha256:" + "1" * 64),
    ("rby1-sim:tag", {"RepoDigests": ["mirror/rby1-sim@sha256:" + "2" * 64, "rby1-sim@sha256:" + "3" * 64]},
     "rby1-sim@sha256:" + "3" * 64),
    ("reg.example:5000/rby1-sim:tag", {"RepoDigests": [], "Id": "sha256:" + "4" * 64},
     "reg.example:5000/rby1-sim@sha256:" + "4" * 64),
    ("rby1-sim", {"Id": "sha256:" + "5" * 64}, "rby1-sim@sha256:" + "5" * 64),
])
def test_the_core_image_label_pins_a_digest(reference: str, document: dict, expected: str) -> None:
    assert build.pinned_core_image(reference, document) == expected


def test_a_core_image_without_any_digest_cannot_be_pinned() -> None:
    with pytest.raises(ConfigError):
        build.pinned_core_image("rby1-sim:tag", {"Id": "abc"})


def test_the_build_and_check_commands() -> None:
    planned = plan(extra_args=["--progress=plain"])
    context = Path("/ctx")
    argv = planned.build_argv(context, "candidate:1")
    assert argv[:7] == ["docker", "buildx", "build", "--platform", "linux/amd64", "-f",
                        str(context / "docker" / "isaac.Dockerfile")]
    assert argv[-5:] == ["--load", "-t", "candidate:1", "--progress=plain", str(context)]
    assert f"CORE_IMAGE=rby1-sim@{CORE_DIGEST}" in argv
    check = planned.check_argv(context)
    assert "--check" in check and "--load" not in check and "-t" not in check


def test_run_build_refuses_a_dirty_tree_without_allow_dirty() -> None:
    dirty = build.BuildPlan(M13, "t:1", "x@sha256:" + "0" * 64, {}, build.SourceTree(REPO, "a" * 40, True))
    with pytest.raises(ConfigError, match="--allow-dirty"):
        build.run_build(dirty, FakeImages())


def test_the_committed_tree_is_exported_under_the_work_dir(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    commit = subprocess.run(["git", "-C", str(REPO), "rev-parse", "HEAD"], capture_output=True, text=True,
                            check=True).stdout.strip()
    planned = build.BuildPlan(M13, "t:1", "x@sha256:" + "0" * 64, {}, build.SourceTree(REPO, commit, False))
    contexts: list[Path] = []

    def lint(argv: list[str]) -> None:
        contexts.append(Path(argv[-1]))
        assert (contexts[-1] / "docker" / "isaac.Dockerfile").is_file()

    monkeypatch.setattr(build, "_docker", lint)
    assert build.run_build(planned, FakeImages(), check_only=True, work_dir=tmp_path) is None
    assert contexts and contexts[0].is_relative_to(tmp_path)
    assert not any(tmp_path.iterdir())  # removed after the build


def passing_check(reference: str, model: object, images: object, engine: str = "isaac") -> build.ImageReport:
    return build.ImageReport(reference, ())


def record_docker(monkeypatch: pytest.MonkeyPatch, host: str = "linux/amd64") -> list[list[str]]:
    """Record the docker commands of run_build on a Docker host of ``host``, with an image that passes the check."""
    calls: list[list[str]] = []
    monkeypatch.setattr(build, "_docker", lambda argv: calls.append(list(argv)))
    monkeypatch.setattr(build.subprocess, "run", lambda argv, **kwargs: calls.append(list(argv)))
    monkeypatch.setattr(build, "docker_platform", lambda docker="docker": host)
    monkeypatch.setattr(build, "verify_built_image", passing_check)
    return calls


def test_run_build_imports_with_the_base_python_before_it_names_the_image(
        monkeypatch: pytest.MonkeyPatch) -> None:
    dirty = build.SourceTree(REPO, "a" * 40, dirty=True)  # the work tree: no export
    planned = build.BuildPlan(M13, "t:1", "x@sha256:" + "0" * 64, {}, dirty)
    calls = record_docker(monkeypatch)
    build.run_build(planned, FakeImages(), allow_dirty=True)
    candidate = calls[0][calls[0].index("-t") + 1]
    assert calls[1] == build.import_smoke_argv(candidate, "linux/amd64")
    assert calls[1][:7] == ["docker", "run", "--rm", "--network", "none", "--platform", "linux/amd64"]
    assert "/isaac-sim/python.sh" in calls[1]
    assert calls[2:] == [["docker", "tag", candidate, "t:1"], ["docker", "image", "rm", candidate]]


def test_an_image_without_the_notices_of_core_is_named_with_a_note(monkeypatch: pytest.MonkeyPatch,
                                                                   capsys: pytest.CaptureFixture[str]) -> None:
    planned = build.BuildPlan(M13, "t:1", "x@sha256:" + "0" * 64, {}, build.SourceTree(REPO, "a" * 40, True))
    calls = record_docker(monkeypatch)
    build.run_build(planned, FakeImages(), allow_dirty=True)
    assert "do not publish this image" in capsys.readouterr().err
    assert [argv for argv in calls if argv[1] == "tag"]

    class WithNotices(FakeImages):
        def read_file(self, reference: str, path: str) -> bytes | None:
            return b"notices" if path == L.CORE_NOTICES_PATH else None

    build.run_build(planned, WithNotices(), allow_dirty=True)
    assert "do not publish" not in capsys.readouterr().err


@pytest.mark.parametrize("engine", ["isaac", "mujoco"])
def test_the_notice_of_an_engine_image_points_to_the_notices_of_core(engine: str) -> None:
    assert L.CORE_NOTICES_PATH in (REPO / "docker" / engine / "NOTICE.md").read_text(encoding="utf-8")


@pytest.mark.parametrize("host", ["linux/amd64", "linux/arm64/v8"])
def test_a_cross_build_is_named_without_running_the_image(monkeypatch: pytest.MonkeyPatch,
                                                          capsys: pytest.CaptureFixture[str], host: str) -> None:
    # P3.06: --platform builds for another target without emulation, so it must not need emulation to finish.
    target = "linux/amd64" if host.startswith("linux/arm64") else "linux/arm64"
    dirty = build.SourceTree(REPO, "a" * 40, dirty=True)
    planned = build.BuildPlan(M13, "t:1", "x@sha256:" + "0" * 64, {}, dirty, platform=target)
    calls = record_docker(monkeypatch, host=host)
    build.run_build(planned, FakeImages(), allow_dirty=True)
    candidate = calls[0][calls[0].index("-t") + 1]
    assert [argv[1] for argv in calls] == ["buildx", "tag", "image"]
    assert calls[1] == ["docker", "tag", candidate, "t:1"]
    note = capsys.readouterr().err
    assert "not the platform of this Docker host" in note and " ".join(build.import_smoke_argv("t:1", target)) in note


@pytest.mark.parametrize(("target", "host", "same"), [
    ("linux/amd64", "linux/amd64", True),
    ("linux/arm64", "linux/arm64", True),
    ("linux/arm64/v8", "linux/arm64", True),
    ("linux/arm64", "linux/amd64", False),
    ("linux/amd64", "linux/arm64", False),
    ("linux/amd64", "windows/amd64", False),
])
def test_the_platform_of_the_docker_host_decides_whether_the_image_can_run(target: str, host: str,
                                                                           same: bool) -> None:
    assert build.same_platform(target, host) is same


def test_a_failed_import_leaves_the_image_unnamed(monkeypatch: pytest.MonkeyPatch) -> None:
    planned = build.BuildPlan(M13, "t:1", "x@sha256:" + "0" * 64, {}, build.SourceTree(REPO, "a" * 40, True))
    calls: list[list[str]] = []
    monkeypatch.setattr(build, "docker_platform", lambda docker="docker": "linux/amd64")

    def docker(argv: list[str]) -> None:
        calls.append(list(argv))
        if argv[1] == "run":
            raise ConfigError("docker run  failed with exit code 1")

    monkeypatch.setattr(build, "_docker", docker)
    monkeypatch.setattr(build.subprocess, "run", lambda argv, **kwargs: calls.append(list(argv)))
    monkeypatch.setattr(build, "verify_built_image", passing_check)
    with pytest.raises(ConfigError):
        build.run_build(planned, FakeImages(), allow_dirty=True)
    assert not [argv for argv in calls if argv[1] == "tag"] and calls[-1][1:3] == ["image", "rm"]


def test_the_source_tree_of_this_checkout() -> None:
    tree = build.source_tree(REPO)
    assert len(tree.commit) == 40 and tree.label.startswith(tree.commit)
