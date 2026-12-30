# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The robot MJCF on a host without an engine image: a sparse fetch of rby1-sdk (plan task P4.01).

Engine images hold the MJCF next to Core (``/opt/rby1/core/app/models``). A host run of the MuJoCo plant and the
tests read the same files from rby1-sdk at the release pin instead; the rby1-sdk wheel ships no MJCF. Only
``models/*/mujoco/`` (the MJCF and their meshes) is checked out, from a depth-1 fetch of the pinned commit:

    python -m rby1_sim.mujoco.sdk_models                 # -> ~/.cache/rby1-sim/rby1-sdk/<commit>, prints the path
    python -m rby1_sim.mujoco.sdk_models --dest DIR      # into DIR

The result has the layout of Core's ``<exe_dir>``, so it is a ``root`` for :func:`rby1_sim.mujoco.mjcf.resolve_mjcf`.
A checkout made by this module is reused at the commit and moved to the commit otherwise; any other non-empty
directory, git repositories included, is refused. A new checkout is fetched beside the destination and renamed into
place when complete, so a failed fetch leaves nothing. Exit 3 when git is missing, the fetch fails or the destination
is refused, 4 when the checkout ends on another commit.
"""
from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
import tempfile
from collections.abc import Sequence
from pathlib import Path

from rby1_sim.common.errors import ConfigError, MismatchError, exit_on_sim_error

__all__ = [
    "OWNER_CONFIG_KEY",
    "SDK_MODELS_COMMIT",
    "SDK_REPOSITORY_URL",
    "SPARSE_PATTERNS",
    "default_cache_dir",
    "fetch_sdk_models",
]

SDK_REPOSITORY_URL = "https://github.com/RainbowRobotics/rby1-sdk.git"
# release.toml [sdk] commit in full: GitHub fetches a commit by its full name only. tools/ci/sdk_pin.py checks
# that both name the same commit.
SDK_MODELS_COMMIT = "dc2b2c35cfc41f9dc0a2793540e94ec25566e8a1"
# Non-cone patterns: the MJCF directories of every robot, nothing else of the repository.
SPARSE_PATTERNS = ("/models/*/mujoco/",)
_GIT_TIMEOUT_S = 600.0
# Local git config entry that marks a checkout as made here; only such a checkout is reused or moved.
OWNER_CONFIG_KEY = "rby1-sim.sdk-models"


def default_cache_dir(commit: str = SDK_MODELS_COMMIT) -> Path:
    """``${XDG_CACHE_HOME:-~/.cache}/rby1-sim/rby1-sdk/<commit>``."""
    cache = os.environ.get("XDG_CACHE_HOME") or str(Path.home() / ".cache")
    return Path(cache) / "rby1-sim" / "rby1-sdk" / commit


def _git(git: str, *args: str, cwd: Path) -> str:
    try:
        result = subprocess.run([git, *args], cwd=cwd, capture_output=True, text=True, check=False,
                                timeout=_GIT_TIMEOUT_S)
    except FileNotFoundError:
        raise ConfigError(f"'{git}' is not installed; the rby1-sdk MJCF fetch needs git") from None
    except subprocess.TimeoutExpired:
        raise ConfigError(f"git {' '.join(args)} did not finish within {_GIT_TIMEOUT_S:.0f} s") from None
    if result.returncode != 0:
        detail = (result.stderr or result.stdout).strip().splitlines()[-3:]
        raise ConfigError(f"git {' '.join(args)} failed (exit {result.returncode}): {' | '.join(detail)}")
    return result.stdout.strip()


def _checked_out_commit(git: str, dest: Path) -> str | None:
    if not (dest / ".git").exists():
        return None
    try:
        return _git(git, "rev-parse", "--verify", "--quiet", "HEAD", cwd=dest)
    except ConfigError:
        return None


def _is_own_checkout(git: str, dest: Path) -> bool:
    """True for a checkout this module made (it carries :data:`OWNER_CONFIG_KEY`), the only kind it may change."""
    if not (dest / ".git").is_dir():
        return False
    try:
        return _git(git, "config", "--local", "--get", OWNER_CONFIG_KEY, cwd=dest) == "true"
    except ConfigError:
        return False


def _check_out(git: str, repo: Path, commit: str, url: str) -> None:
    # The fetch comes first: when it fails, the checkout keeps the files and commit it had.
    _git(git, "remote", "set-url", "origin", url, cwd=repo)
    _git(git, "fetch", "--quiet", "--depth", "1", "--filter=blob:none", "origin", commit, cwd=repo)
    _git(git, "sparse-checkout", "set", "--no-cone", *SPARSE_PATTERNS, cwd=repo)
    _git(git, "checkout", "--quiet", "--detach", "FETCH_HEAD", cwd=repo)
    fetched = _checked_out_commit(git, repo)
    if fetched != commit:
        raise MismatchError(f"{repo} is at rby1-sdk {fetched}, expected {commit}")


def _fetch_new(git: str, target: Path, commit: str, url: str) -> None:
    """Fetch into a sibling directory and rename it to ``target`` only when complete.

    A failed fetch then leaves nothing behind, so the next call starts afresh instead of finding a half-made
    repository it does not recognise.
    """
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
        staging = Path(tempfile.mkdtemp(prefix=f".{target.name}.", suffix=".partial", dir=target.parent))
    except OSError as error:
        raise ConfigError(f"cannot create the rby1-sdk checkout beside {target}: {error}") from None
    try:
        _git(git, "init", "--quiet", cwd=staging)
        _git(git, "config", "--local", OWNER_CONFIG_KEY, "true", cwd=staging)
        _git(git, "remote", "add", "origin", url, cwd=staging)
        _check_out(git, staging, commit, url)
        if target.exists():
            target.rmdir()  # empty, checked by the caller; a file that appeared since then makes this fail
        staging.rename(target)
    except OSError as error:
        raise ConfigError(f"cannot move the rby1-sdk checkout into {target}: {error}") from None
    finally:
        if staging.exists():
            shutil.rmtree(staging, ignore_errors=True)


def fetch_sdk_models(dest: Path | None = None, *, commit: str = SDK_MODELS_COMMIT, url: str = SDK_REPOSITORY_URL,
                     git: str = "git") -> Path:
    """Check out rby1-sdk's ``models/*/mujoco/`` at ``commit`` into ``dest`` and return ``dest``.

    ``dest`` defaults to :func:`default_cache_dir`; a new or empty directory receives a new checkout. A checkout this
    function made is returned as it is when it is at ``commit`` and moved to ``commit`` (from ``url``) when it is
    not. Anything else, including any other git repository, is refused (exit 3): the fetch never touches files it
    did not make.
    """
    target = Path(dest) if dest is not None else default_cache_dir(commit)
    if _is_own_checkout(git, target):
        if _checked_out_commit(git, target) != commit:
            _check_out(git, target, commit, url)
        return target
    if target.exists() and (not target.is_dir() or any(target.iterdir())):
        raise ConfigError(f"{target} is not empty and not a checkout made by this command; name a new or empty "
                          "directory")
    _fetch_new(git, target, commit, url)
    return target


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m rby1_sim.mujoco.sdk_models",
                                     description="Sparse-fetch the rby1-sdk MJCF the MuJoCo plant loads on a host.")
    parser.add_argument("--dest", type=Path, help="checkout directory (default: the user cache)")
    parser.add_argument("--commit", default=SDK_MODELS_COMMIT, help="full rby1-sdk commit (default: the release pin)")
    parser.add_argument("--url", default=SDK_REPOSITORY_URL, help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    with exit_on_sim_error("rby1-sim"):
        print(fetch_sdk_models(args.dest, commit=args.commit, url=args.url))
    return 0


if __name__ == "__main__":
    sys.exit(main())
