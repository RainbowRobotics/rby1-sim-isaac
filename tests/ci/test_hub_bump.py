# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""tools/ci/hub_bump.py and tools/ci/hub_bump_push.sh (P3.15b), offline: a fake Docker Hub and a local remote.

Docker Hub is a table of canned answers behind the tool's fetch strategy, and the remote of the push script is a
bare repository in tmp_path. Nothing reaches the network or GitHub.
"""
from __future__ import annotations

import hashlib
import json
import os
import shutil
import subprocess
import sys
import urllib.request
from pathlib import Path

import hub_bump as hb
import pytest

from rby1_sim import release
from rby1_sim.common.errors import ConfigError, MismatchError
from rby1_sim.image import labels as L

REPO_ROOT = Path(__file__).resolve().parents[2]
# Frozen 0.12.0 pins, not the live release.toml: on a bump branch the live file already holds the "newer" version
# these tests offer, and the CPU CI the bump workflow starts runs these tests there.
RELEASE_FIXTURE = REPO_ROOT / "tests" / "fixtures" / "release-1.0.toml"
RELEASE_TEXT = RELEASE_FIXTURE.read_text(encoding="utf-8")
PINNED = release.parse(RELEASE_TEXT)
MODELS = {"a_1.2": ("a", "1.2"), "m_1.2": ("m", "1.2"), "m_1.3": ("m", "1.3")}
CORE_COMMIT = "0123456789abcdef0123456789abcdef01234567"
SDK_COMMIT = "dc2b2c35cfc41f9dc0a2793540e94ec25566e8a1"  # the commit the fixture's [sdk] pins (dc2b2c3)


def digest(text: str) -> str:
    return "sha256:" + hashlib.sha256(text.encode()).hexdigest()


def tag(version: str, key: str) -> hb.HubTag:
    robot, model_version = MODELS[key]
    name = f"{version}-{robot}_v{model_version}"
    return hb.HubTag(name, digest(name))


def core_labels(version: str, key: str, **changes: str) -> dict[str, str]:
    robot, model_version = MODELS[key]
    labels = {L.ROBOT: robot, L.MODEL_VERSION: model_version, L.CORE_VERSION: version, L.CORE_COMMIT: CORE_COMMIT,
              L.SDK_COMMIT: SDK_COMMIT, L.CONTROL_SHA256: hashlib.sha256(key.encode()).hexdigest()}
    labels.update(changes)
    return labels


def full_set(version: str) -> list[hb.HubTag]:
    return [tag(version, key) for key in MODELS]


def labels_by_tag(table: dict[str, dict[str, str]]):
    return lambda hub_tag: table.get(hub_tag.name, {})


def labelled(*versions: str) -> dict[str, dict[str, str]]:
    return {tag(version, key).name: core_labels(version, key) for version in versions for key in MODELS}


# --- plan ------------------------------------------------------------------------------------------------------------

def test_the_newest_version_with_every_pinned_model_is_the_bump() -> None:
    tags = [*full_set("0.12.0"), *full_set("0.13.0"), *full_set("0.13.1"),
            tag("0.14.0", "a_1.2"),                          # not every model yet
            hb.HubTag("0.15.0-a_v1.2-rc.1", digest("rc")),   # release candidates are skipped (DEC-26 channel)
            hb.HubTag("latest", digest("latest"))]
    bump = hb.plan(PINNED, tags, labels_by_tag(labelled("0.13.0", "0.13.1")))
    assert (bump.core_version, bump.core_commit, bump.branch) == ("0.13.1", "0123456", "bump/rby1-sim-0.13.1")
    assert [image.key for image in bump.images] == [image.key for image in PINNED.images]
    assert bump.images[0].reference == f"{hb.REPOSITORY}:0.13.1-a_v1.2@{digest('0.13.1-a_v1.2')}"
    assert bump.images[2].control_sha256 == hashlib.sha256(b"m_1.3").hexdigest()
    assert (bump.sdk_commit, bump.sdk_moved) == (SDK_COMMIT, False)


def test_nothing_newer_is_no_bump() -> None:
    assert hb.plan(PINNED, [*full_set("0.11.0"), *full_set("0.12.0")], labels_by_tag(labelled("0.12.0"))) is None
    assert hb.plan(PINNED, [], labels_by_tag({})) is None


def test_a_version_without_core_labels_is_skipped_for_an_older_labelled_one(capsys) -> None:
    bump = hb.plan(PINNED, [*full_set("0.13.0"), *full_set("0.14.0")], labels_by_tag(labelled("0.13.0")))
    assert bump.core_version == "0.13.0"
    assert "0.14.0: skipped, its images carry no Core labels" in capsys.readouterr().err


@pytest.mark.parametrize("changes", [{L.ROBOT: "m"}, {L.MODEL_VERSION: "1.3"}, {L.CORE_VERSION: "0.13.1"},
                                     {L.CONTROL_SHA256: "abc"}])
def test_labels_that_contradict_the_tag_are_a_mismatch(changes) -> None:
    table = labelled("0.13.0")
    table["0.13.0-a_v1.2"] = core_labels("0.13.0", "a_1.2", **changes)
    with pytest.raises(MismatchError, match="0.13.0-a_v1.2"):
        hb.plan(PINNED, full_set("0.13.0"), labels_by_tag(table))


def test_models_built_from_different_commits_are_a_mismatch() -> None:
    table = labelled("0.13.0")
    table["0.13.0-m_v1.3"] = core_labels("0.13.0", "m_1.3", **{L.CORE_COMMIT: "f" * 40})
    with pytest.raises(MismatchError, match="different commits"):
        hb.plan(PINNED, full_set("0.13.0"), labels_by_tag(table))


def test_a_core_built_against_another_sdk_says_so() -> None:
    table = {name: {**labels, L.SDK_COMMIT: "e" * 40} for name, labels in labelled("0.13.0").items()}
    bump = hb.plan(PINNED, full_set("0.13.0"), labels_by_tag(table))
    assert (bump.sdk_commit, bump.sdk_moved) == ("e" * 40, True)


# --- release.toml edit -----------------------------------------------------------------------------------------------

def _bump(version: str = "0.13.0") -> hb.Bump:
    return hb.plan(PINNED, full_set(version), labels_by_tag(labelled(version)))


def test_the_bump_pins_core_images_and_keeps_everything_else() -> None:
    text = hb.apply_to_text(RELEASE_TEXT, _bump())
    bumped = release.parse(text)
    assert bumped.schema_version == "1.1"
    assert "contract `release.toml` 1.1," in text and "contract `release.toml` 1.0" not in text
    assert (bumped.core.version, bumped.core.commit) == ("0.13.0", "0123456")
    for image, original in zip(bumped.images, PINNED.images):
        assert image.core_image == f"{hb.REPOSITORY}:{tag('0.13.0', image.key).name}@{tag('0.13.0', image.key).digest}"
        # the engine images are rebuilt and promoted before merging; the bump leaves their pins alone
        assert (image.ref, image.digest, image.repo_tag) == (original.ref, original.digest, original.repo_tag)
    assert (bumped.sdk, bumped.isaac, bumped.assets, bumped.legacy_images) == \
        (PINNED.sdk, PINNED.isaac, PINNED.assets, PINNED.legacy_images)
    # comments and every line the bump does not own stay byte for byte
    changed = {line for line in text.splitlines()} ^ {line for line in RELEASE_TEXT.splitlines()}
    assert all(line.startswith(("schema_version", "version", "commit", "summary", "core_image", "control_sha256",
                                "# Release pins of this checkout (contract"))
               for line in changed)


def test_a_second_bump_replaces_the_core_images_of_the_first() -> None:
    twice = hb.apply_to_text(hb.apply_to_text(RELEASE_TEXT, _bump("0.13.0")), _bump("0.13.0"))
    assert twice == hb.apply_to_text(RELEASE_TEXT, _bump("0.13.0"))
    later = release.parse(hb.apply_to_text(twice, hb.plan(release.parse(twice), full_set("0.14.0"),
                                                          labels_by_tag(labelled("0.14.0")))))
    assert later.core.version == "0.14.0" and all("0.14.0-" in image.core_image for image in later.images)
    assert twice.count("core_image =") == 3 and twice.count("control_sha256 =") == 3


def test_a_plan_for_a_model_release_toml_does_not_pin_is_refused() -> None:
    bump = _bump()
    extra = hb.Bump(bump.core_version, bump.core_commit, (*bump.images, hb.CoreImage("ub_1.0", "x:y@" + digest("u"),
                                                                                     "0" * 64)),
                    bump.sdk_commit, bump.sdk_moved)
    with pytest.raises(ConfigError, match="pins no image for ub_1.0"):
        hb.apply_to_text(RELEASE_TEXT, extra)


# --- Docker Hub and registry reads through the fetch strategy --------------------------------------------------------

class FakeHub:
    """Canned answers by URL; records every request it was asked."""

    def __init__(self, answers: dict[str, object]):
        self.answers = answers
        self.requests: list[urllib.request.Request] = []

    def __call__(self, request: urllib.request.Request) -> bytes:
        self.requests.append(request)
        if request.full_url not in self.answers:
            raise ConfigError(f"cannot read {request.full_url}: 404")
        return json.dumps(self.answers[request.full_url]).encode()


TAGS_URL = hb.HUB_TAGS_URL.format(namespace="rainbowroboticsofficial", name="rby1-sim")
SECOND_PAGE = TAGS_URL + "&page=2"


def test_the_tag_list_follows_every_page_and_skips_tags_without_a_digest() -> None:
    hub = FakeHub({
        TAGS_URL: {"next": SECOND_PAGE, "results": [{"name": "0.13.0-a_v1.2", "digest": digest("a")},
                                                    {"name": "old", "digest": None}]},
        SECOND_PAGE: {"next": None, "results": [{"name": "0.13.0-m_v1.2", "digest": digest("m")}]},
    })
    assert hb.fetch_tags(hb.REPOSITORY, hub) == [hb.HubTag("0.13.0-a_v1.2", digest("a")),
                                                 hb.HubTag("0.13.0-m_v1.2", digest("m"))]


def test_a_next_page_off_docker_hub_is_refused() -> None:
    hub = FakeHub({TAGS_URL: {"next": "https://example.invalid/tags", "results": []}})
    with pytest.raises(ConfigError, match="points away from hub.docker.com"):
        hb.fetch_tags(hb.REPOSITORY, hub)


def test_labels_come_from_the_amd64_image_config_of_the_index() -> None:
    index, amd64, config = digest("index"), digest("amd64"), digest("config")
    base = hb.REGISTRY_URL.format(repository=hb.REPOSITORY)
    hub = FakeHub({
        hb.AUTH_URL.format(repository=hb.REPOSITORY): {"token": "anonymous-pull"},
        f"{base}/manifests/{index}": {"manifests": [
            {"digest": digest("arm64"), "platform": {"os": "linux", "architecture": "arm64"}},
            {"digest": amd64, "platform": {"os": "linux", "architecture": "amd64"}}]},
        f"{base}/manifests/{amd64}": {"config": {"digest": config}},
        f"{base}/blobs/{config}": {"config": {"Labels": {L.CORE_VERSION: "0.13.0"}}},
    })
    assert hb.fetch_labels(hb.REPOSITORY, index, hub) == {L.CORE_VERSION: "0.13.0"}
    blob = hub.requests[-1]
    # the token goes to the registry only, not to the storage host a blob download is redirected to
    assert blob.unredirected_hdrs == {"Authorization": "Bearer anonymous-pull"} and "Authorization" not in blob.headers


def test_unreadable_docker_hub_is_a_configuration_error() -> None:
    with pytest.raises(ConfigError, match="404"):
        hb.fetch_tags(hb.REPOSITORY, FakeHub({}))


# --- command line ----------------------------------------------------------------------------------------------------

def _fixture_root(directory: Path) -> Path:
    """A root whose release.toml is the fixture's: poll reads only that file."""
    root = directory / "root"
    root.mkdir()
    shutil.copy2(RELEASE_FIXTURE, root / release.RELEASE_FILE)
    return root


def _write_fake_hub(directory: Path, versions: tuple[str, ...], labelled_versions: tuple[str, ...]) -> tuple[Path, Path]:
    tags = directory / "tags.json"
    labels = directory / "labels.json"
    tags.write_text(json.dumps({"results": [{"name": t.name, "digest": t.digest}
                                            for version in versions for t in full_set(version)]}), encoding="utf-8")
    labels.write_text(json.dumps(labelled(*labelled_versions)), encoding="utf-8")
    return tags, labels


def test_poll_from_a_fake_tag_list_writes_the_plan_and_the_outputs(tmp_path, monkeypatch, capsys) -> None:
    tags, labels = _write_fake_hub(tmp_path, ("0.12.0", "0.13.0"), ("0.13.0",))
    outputs = tmp_path / "github_output"
    monkeypatch.setenv("GITHUB_OUTPUT", str(outputs))
    plan = tmp_path / "plan.json"
    assert hb.main(["--root", str(_fixture_root(tmp_path)), "poll", "--tags-file", str(tags), "--labels-file",
                    str(labels), "--plan", str(plan), "--github-output"], fetch=FakeHub({})) == 0
    document = json.loads(plan.read_text())
    assert (document["format"], document["current"], document["bump"]["core_version"]) == \
        ("rby1.sim.hub-bump", "0.12.0", "0.13.0")
    assert json.loads(capsys.readouterr().out) == document
    assert outputs.read_text() == "bump=true\nversion=0.13.0\nbranch=bump/rby1-sim-0.13.0\nsdk_moved=false\n"


def test_poll_without_anything_newer_says_bump_false(tmp_path, monkeypatch) -> None:
    tags, labels = _write_fake_hub(tmp_path, ("0.12.0",), ("0.12.0",))
    monkeypatch.setenv("GITHUB_OUTPUT", str(tmp_path / "github_output"))
    assert hb.main(["--root", str(_fixture_root(tmp_path)), "poll", "--tags-file", str(tags), "--labels-file",
                    str(labels), "--plan", str(tmp_path / "plan.json"), "--github-output"]) == 0
    assert json.loads((tmp_path / "plan.json").read_text())["bump"] is None
    assert (tmp_path / "github_output").read_text() == "bump=false\n"


def test_poll_errors_exit_with_dec_08_codes(tmp_path, capsys) -> None:
    tags, _ = _write_fake_hub(tmp_path, ("0.13.0",), ())
    with pytest.raises(SystemExit) as error:
        hb.main(["--root", str(_fixture_root(tmp_path)), "poll", "--tags-file", str(tags)])
    assert error.value.code == 3 and "--tags-file needs --labels-file" in capsys.readouterr().err
    with pytest.raises(SystemExit) as error:
        hb.main(["--root", str(tmp_path / "root"), "poll"], fetch=FakeHub({}))  # Docker Hub unreachable
    assert error.value.code == 3


# --- the push script against a local remote --------------------------------------------------------------------------

# What hub_bump.py apply reads and writes, and the package parts it imports. release.toml is the fixture's.
CHECKOUT_FILES = ("README.md", "docker/release.env", "tools/ci/hub_bump.py", "tools/ci/hub_bump_push.sh",
                  "src/rby1_sim/__init__.py", "src/rby1_sim/release.py", "src/rby1_sim/common/__init__.py",
                  "src/rby1_sim/common/errors.py", "src/rby1_sim/common/paths.py", "src/rby1_sim/image/__init__.py",
                  "src/rby1_sim/image/labels.py")


def _git(*args: str, cwd: Path) -> str:
    return subprocess.run(["git", *args], cwd=cwd, check=True, capture_output=True, text=True).stdout


@pytest.fixture
def checkout(tmp_path: Path) -> tuple[Path, Path]:
    """A checkout of a base commit holding the files the bump touches, and its bare remote."""
    work = tmp_path / "work"
    for name in CHECKOUT_FILES:
        (work / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(REPO_ROOT / name, work / name)
    shutil.copy2(RELEASE_FIXTURE, work / release.RELEASE_FILE)
    release.write(work)  # the derived files of the fixture's pins
    _git("init", "-q", "-b", "dev", cwd=work)
    _git("add", "-A", cwd=work)
    _git("-c", "user.name=t", "-c", "user.email=t@example.invalid", "commit", "-q", "-m", "base", cwd=work)
    remote = tmp_path / "remote.git"
    _git("clone", "-q", "--bare", str(work), str(remote), cwd=tmp_path)
    return work, remote


def _push(work: Path, remote: Path, plan: Path, tmp_path: Path, token: str = "") -> tuple[subprocess.CompletedProcess,
                                                                                        dict[str, str]]:
    outputs = tmp_path / "github_output"
    outputs.write_text("", encoding="utf-8")
    environ = {key: value for key, value in os.environ.items() if not key.startswith(("GIT_", "GITHUB_"))}
    environ |= {"PLAN": str(plan), "REMOTE": str(remote), "TOKEN": token, "GITHUB_OUTPUT": str(outputs),
                "PYTHON": sys.executable, "HOME": str(tmp_path)}
    run = subprocess.run(["bash", str(work / "tools/ci/hub_bump_push.sh")], cwd=work, env=environ,
                         capture_output=True, text=True, timeout=60)
    return run, dict(line.split("=", 1) for line in outputs.read_text().splitlines())


def _plan_file(work: Path, tmp_path: Path, versions=("0.12.0", "0.13.0"), labelled_versions=("0.13.0",)) -> Path:
    tags, labels = _write_fake_hub(tmp_path, versions, labelled_versions)
    plan = tmp_path / "plan.json"
    subprocess.run([sys.executable, str(work / "tools/ci/hub_bump.py"), "--root", str(work), "poll", "--tags-file",
                    str(tags), "--labels-file", str(labels), "--plan", str(plan)], check=True, capture_output=True)
    return plan


def test_the_script_pushes_one_bump_branch_and_leaves_it_alone_afterwards(checkout, tmp_path) -> None:
    work, remote = checkout
    plan = _plan_file(work, tmp_path)
    run, outputs = _push(work, remote, plan, tmp_path, token="not-a-real-token")
    assert run.returncode == 0, run.stderr
    assert outputs == {"branch": "bump/rby1-sim-0.13.0", "pushed": "true"}
    pushed = _git("show", "bump/rby1-sim-0.13.0:release.toml", cwd=remote)
    assert release.parse(pushed).core.version == "0.13.0" and pushed.count("core_image =") == 3
    files = set(_git("diff", "--name-only", "dev", "bump/rby1-sim-0.13.0", cwd=remote).split())
    assert files == {"release.toml", "README.md", "docker/release.env"}
    author = _git("log", "-1", "--format=%an <%ae>%n%s%n%b", "bump/rby1-sim-0.13.0", cwd=remote)
    assert author.startswith("github-actions[bot] <41898282+github-actions[bot]@users.noreply.github.com>")
    assert "pin the rby1 Core 0.13.0 images" in author and "rby1-sdk: unchanged" in author
    assert "not-a-real-token" not in (work / ".git" / "config").read_text()
    assert _git("rev-parse", "dev", cwd=remote) == _git("rev-parse", "dev", cwd=work)  # the base is untouched

    # The next daily poll finds the same version: the branch, and any work pushed onto it, stays as it is.
    head = _git("rev-parse", "bump/rby1-sim-0.13.0", cwd=remote)
    _git("switch", "-q", "dev", cwd=work)
    _git("reset", "-q", "--hard", "dev", cwd=work)
    again, outputs = _push(work, remote, plan, tmp_path)
    assert again.returncode == 0, again.stderr
    assert outputs == {"branch": "bump/rby1-sim-0.13.0", "pushed": "false"} and "exists already" in again.stdout
    assert _git("rev-parse", "bump/rby1-sim-0.13.0", cwd=remote) == head


def test_the_script_pushes_nothing_without_a_bump(checkout, tmp_path) -> None:
    work, remote = checkout
    run, outputs = _push(work, remote, _plan_file(work, tmp_path, versions=("0.12.0",), labelled_versions=()),
                         tmp_path)
    assert run.returncode == 0 and outputs == {"pushed": "false"}
    assert _git("branch", "--list", "bump/*", cwd=remote) == ""


def test_the_script_fails_when_the_remote_cannot_be_listed(checkout, tmp_path) -> None:
    work, _ = checkout
    run, outputs = _push(work, tmp_path / "no-such-remote.git", _plan_file(work, tmp_path), tmp_path)
    # DEC-08: an unreachable remote is an environment problem (3), whatever status git itself gave
    assert run.returncode == 3 and "cannot list the branches" in run.stderr and "git exit 128" in run.stderr
    assert outputs == {"branch": "bump/rby1-sim-0.13.0"}


def test_a_refused_push_exits_3(checkout, tmp_path) -> None:
    work, remote = checkout
    hook = remote / "hooks" / "pre-receive"
    hook.write_text("#!/bin/sh\necho refused by the test remote >&2\nexit 1\n", encoding="utf-8")
    hook.chmod(0o755)
    run, outputs = _push(work, remote, _plan_file(work, tmp_path), tmp_path)
    assert run.returncode == 3 and "cannot push bump/rby1-sim-0.13.0" in run.stderr, run.stderr
    assert "pushed" not in outputs and _git("branch", "--list", "bump/*", cwd=remote) == ""
