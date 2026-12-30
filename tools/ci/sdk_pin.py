#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Print the full rby1-sdk commit that CI checks out, after checking that every pin of it agrees.

``release.toml`` ``[sdk] commit`` is the release pin and may be abbreviated. GitHub fetches a commit only by
its full object name, which two files hold: ``SDK_COMMIT`` in ``tools/sync_urdf_to_usd.py`` (the asset sync reads
the URDFs at it) and ``SDK_MODELS_COMMIT`` in ``src/rby1_sim/mujoco/sdk_models.py`` (the MuJoCo plant's MJCF fetch).
All three must name the same commit, or the codec, asset and MuJoCo jobs would test against another rby1-sdk than
the release pins.

    python tools/ci/sdk_pin.py                  # prints the 40-hex commit
    python tools/ci/sdk_pin.py --github-output  # also appends commit=<sha> to $GITHUB_OUTPUT

Exit 4 (DEC-08 MISMATCH) when the pins disagree, 3 when a pin cannot be read.
"""
from __future__ import annotations

import argparse
import ast
import os
import re
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "src"))

from rby1_sim import release  # noqa: E402  (src/ is not installed in every CI job)
from rby1_sim.common.errors import ConfigError, MismatchError, exit_on_sim_error  # noqa: E402

SYNC_TOOL = Path("tools") / "sync_urdf_to_usd.py"
MJCF_FETCH = Path("src") / "rby1_sim" / "mujoco" / "sdk_models.py"
# File -> module-level constant holding the full commit; read without importing (the sync tool imports pxr).
FULL_COMMIT_HOLDERS = ((SYNC_TOOL, "SDK_COMMIT"), (MJCF_FETCH, "SDK_MODELS_COMMIT"))
_FULL_COMMIT = re.compile(r"^[0-9a-f]{40}$")


def module_constant(path: Path, name: str) -> str:
    """The string assigned to ``name`` at module level in ``path``, read without importing the module."""
    try:
        tree = ast.parse(path.read_text(encoding="utf-8"), str(path))
    except (OSError, SyntaxError) as error:
        raise ConfigError(f"cannot read {path}: {error}") from None
    for node in tree.body:
        if (isinstance(node, ast.Assign) and len(node.targets) == 1
                and isinstance(node.targets[0], ast.Name) and node.targets[0].id == name
                and isinstance(node.value, ast.Constant) and isinstance(node.value.value, str)):
            return node.value.value
    raise ConfigError(f"{path}: no {name} = '<sha>' assignment at module level")


def full_sdk_commit(repo_root: Path) -> str:
    pinned = release.load(repo_root).sdk.commit
    full = ""
    for relative, name in FULL_COMMIT_HOLDERS:
        commit = module_constant(repo_root / relative, name)
        if not _FULL_COMMIT.match(commit):
            raise ConfigError(f"{relative}: {name} '{commit}' is not a full 40-hex commit")
        if not pinned or not commit.startswith(pinned) or (full and commit != full):
            raise MismatchError(f"{release.RELEASE_FILE} [sdk] commit '{pinned}' and {relative} {name} "
                                f"'{commit}' name different rby1-sdk commits")
        full = commit
    return full


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=REPO_ROOT, help="repository root")
    parser.add_argument("--github-output", action="store_true", help="append commit=<sha> to $GITHUB_OUTPUT")
    args = parser.parse_args(argv)
    with exit_on_sim_error("[sdk_pin]"):
        commit = full_sdk_commit(args.root)
        if args.github_output:
            output = os.environ.get("GITHUB_OUTPUT")
            if not output:
                raise ConfigError("--github-output needs GITHUB_OUTPUT (set by GitHub Actions)")
            with open(output, "a", encoding="utf-8") as file:
                file.write(f"commit={commit}\n")
    print(commit)
    return 0


if __name__ == "__main__":
    sys.exit(main())
