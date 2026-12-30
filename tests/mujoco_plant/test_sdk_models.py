# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Host sparse fetch of the rby1-sdk MJCF (P4.01), against a local repository instead of GitHub."""
from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError
from rby1_sim.mujoco import sdk_models

pytestmark = pytest.mark.skipif(shutil.which("git") is None, reason="git is not installed")


def git(*args: str, cwd: Path, check: bool = True) -> str:
    return subprocess.run(["git", *args], cwd=cwd, check=check, capture_output=True, text=True).stdout.strip()


@pytest.fixture
def origin(tmp_path: Path) -> tuple[str, list[str]]:
    """A repository shaped like rby1-sdk with two commits; returns its URL and the commits, oldest first."""
    repo = tmp_path / "origin"
    files = {
        "models/rby1a/mujoco/model_v1.2.xml": "<mujoco/>",
        "models/rby1a/mujoco/assets/link.stl": "solid",
        "models/rby1a/urdf/model_v1.2.urdf": "<robot/>",
        "src/model.cpp": "int main() {}",
        "README.md": "sdk",
    }
    for name, text in files.items():
        (repo / name).parent.mkdir(parents=True, exist_ok=True)
        (repo / name).write_text(text)
    git("init", "-q", cwd=repo)
    # What GitHub allows and a local repository does not by default: a filtered fetch of one commit by its name.
    git("config", "uploadpack.allowFilter", "true", cwd=repo)
    git("config", "uploadpack.allowAnySHA1InWant", "true", cwd=repo)
    git("-c", "user.name=t", "-c", "user.email=t@example.invalid", "add", "-A", cwd=repo)
    git("-c", "user.name=t", "-c", "user.email=t@example.invalid", "commit", "-qm", "one", cwd=repo)
    first = git("rev-parse", "HEAD", cwd=repo)
    (repo / "models/rby1a/mujoco/model_v1.2.xml").write_text("<mujoco model='two'/>")
    git("-c", "user.name=t", "-c", "user.email=t@example.invalid", "commit", "-qam", "two", cwd=repo)
    return f"file://{repo}", [first, git("rev-parse", "HEAD", cwd=repo)]


def checked_out(root: Path) -> set[str]:
    return {str(path.relative_to(root)) for path in root.rglob("*") if path.is_file() and ".git" not in path.parts}


def test_only_the_mjcf_directories_are_checked_out(tmp_path: Path, origin) -> None:
    url, (first, _) = origin
    dest = sdk_models.fetch_sdk_models(tmp_path / "sdk", commit=first, url=url)
    assert checked_out(dest) == {"models/rby1a/mujoco/model_v1.2.xml", "models/rby1a/mujoco/assets/link.stl"}
    assert git("rev-parse", "HEAD", cwd=dest) == first


def test_a_checkout_at_the_commit_is_reused(tmp_path: Path, origin) -> None:
    url, (first, _) = origin
    dest = sdk_models.fetch_sdk_models(tmp_path / "sdk", commit=first, url=url)
    marker = dest / "models/rby1a/mujoco/model_v1.2.xml"
    stamp = marker.stat().st_mtime_ns
    # No network the second time: an unreachable URL would fail.
    assert sdk_models.fetch_sdk_models(dest, commit=first, url="file:///nonexistent") == dest
    assert marker.stat().st_mtime_ns == stamp


def test_a_checkout_at_another_commit_moves_to_the_pin(tmp_path: Path, origin) -> None:
    url, (first, second) = origin
    dest = sdk_models.fetch_sdk_models(tmp_path / "sdk", commit=first, url=url)
    sdk_models.fetch_sdk_models(dest, commit=second, url=url)
    assert git("rev-parse", "HEAD", cwd=dest) == second
    assert (dest / "models/rby1a/mujoco/model_v1.2.xml").read_text() == "<mujoco model='two'/>"


def test_unrelated_directory_is_refused(tmp_path: Path, origin) -> None:
    url, (first, _) = origin
    dest = tmp_path / "busy"
    dest.mkdir()
    (dest / "notes.txt").write_text("mine")
    with pytest.raises(ConfigError, match="not empty and not a checkout made by this command"):
        sdk_models.fetch_sdk_models(dest, commit=first, url=url)
    assert checked_out(dest) == {"notes.txt"}


@pytest.mark.parametrize("remote", ["origin", "unreachable"])
def test_a_git_repository_it_did_not_make_is_left_alone(tmp_path: Path, origin, remote: str) -> None:
    # Review F2: a user's repository named as --dest, even an rby1-sdk clone, keeps its files, sparsity and HEAD.
    url, (first, second) = origin
    repo = tmp_path / "work"
    git("clone", "-q", url[len("file://"):], str(repo), cwd=tmp_path)
    git("checkout", "-q", first, cwd=repo)
    before = checked_out(repo)
    fetch_url = url if remote == "origin" else "file:///nonexistent"
    with pytest.raises(ConfigError, match="not a checkout made by this command"):
        sdk_models.fetch_sdk_models(repo, commit=second, url=fetch_url)
    assert checked_out(repo) == before
    assert git("rev-parse", "HEAD", cwd=repo) == first
    assert git("config", "--get", "core.sparseCheckout", cwd=repo, check=False) == ""


def test_a_failed_fetch_leaves_nothing_and_the_next_call_starts_afresh(tmp_path: Path, origin) -> None:
    # Review F3: no half-made repository blocks the destination, and a corrected URL is used.
    url, (first, _) = origin
    dest = tmp_path / "cache" / "sdk"
    with pytest.raises(ConfigError, match="git fetch"):
        sdk_models.fetch_sdk_models(dest, commit=first, url="file:///nonexistent")
    assert not dest.exists()
    assert list(dest.parent.iterdir()) == []
    assert sdk_models.fetch_sdk_models(dest, commit=first, url=url) == dest
    assert git("rev-parse", "HEAD", cwd=dest) == first
    assert [path.name for path in dest.parent.iterdir()] == ["sdk"]


def test_an_empty_directory_receives_the_checkout(tmp_path: Path, origin) -> None:
    url, (first, _) = origin
    dest = tmp_path / "empty"
    dest.mkdir()
    assert sdk_models.fetch_sdk_models(dest, commit=first, url=url) == dest
    assert git("config", "--local", "--get", sdk_models.OWNER_CONFIG_KEY, cwd=dest) == "true"


def test_a_failed_move_keeps_the_checkout_it_had(tmp_path: Path, origin) -> None:
    url, (first, _) = origin
    dest = sdk_models.fetch_sdk_models(tmp_path / "sdk", commit=first, url=url)
    before = checked_out(dest)
    with pytest.raises(ConfigError, match="git fetch"):
        sdk_models.fetch_sdk_models(dest, commit="3" * 40, url=url)
    assert checked_out(dest) == before
    assert git("rev-parse", "HEAD", cwd=dest) == first


def test_a_move_uses_the_url_it_is_given(tmp_path: Path, origin) -> None:
    url, (first, second) = origin
    mirror = tmp_path / "mirror"
    shutil.copytree(url[len("file://"):], mirror)
    dest = sdk_models.fetch_sdk_models(tmp_path / "sdk", commit=first, url=url)
    sdk_models.fetch_sdk_models(dest, commit=second, url=f"file://{mirror}")
    assert git("remote", "get-url", "origin", cwd=dest) == f"file://{mirror}"
    assert git("rev-parse", "HEAD", cwd=dest) == second


def test_unknown_commit_is_a_configuration_error(tmp_path: Path, origin) -> None:
    url, _ = origin
    with pytest.raises(ConfigError, match="git fetch") as raised:
        sdk_models.fetch_sdk_models(tmp_path / "sdk", commit="1" * 40, url=url)
    assert raised.value.exit_code == ExitCode.CONFIG


def test_checkout_on_another_commit_is_a_mismatch(tmp_path: Path, origin, monkeypatch) -> None:
    url, (first, second) = origin
    real = sdk_models._checked_out_commit
    calls = iter([second])  # git reports another commit after the checkout
    monkeypatch.setattr(sdk_models, "_checked_out_commit", lambda git_, dest: next(calls, None) or real(git_, dest))
    with pytest.raises(MismatchError, match=f"expected {first}"):
        sdk_models.fetch_sdk_models(tmp_path / "sdk", commit=first, url=url)
    assert list(tmp_path.iterdir()) == [tmp_path / "origin"]  # the refused checkout is not left in place


def test_missing_git_is_a_configuration_error(tmp_path: Path) -> None:
    with pytest.raises(ConfigError, match="'no-such-git' is not installed"):
        sdk_models.fetch_sdk_models(tmp_path / "sdk", git="no-such-git")


def test_default_destination_is_the_user_cache(monkeypatch, tmp_path: Path) -> None:
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path))
    assert sdk_models.default_cache_dir("abc") == tmp_path / "rby1-sim" / "rby1-sdk" / "abc"
    assert sdk_models.default_cache_dir().name == sdk_models.SDK_MODELS_COMMIT


def test_command_prints_the_checkout(tmp_path: Path, origin, capsys) -> None:
    url, (first, _) = origin
    dest = tmp_path / "sdk"
    assert sdk_models.main(["--dest", str(dest), "--commit", first, "--url", url]) == 0
    assert capsys.readouterr().out.strip() == str(dest)


def test_command_exits_3_on_a_failed_fetch(tmp_path: Path, origin) -> None:
    url, _ = origin
    with pytest.raises(SystemExit) as raised:
        sdk_models.main(["--dest", str(tmp_path / "sdk"), "--commit", "2" * 40, "--url", url])
    assert raised.value.code == ExitCode.CONFIG
