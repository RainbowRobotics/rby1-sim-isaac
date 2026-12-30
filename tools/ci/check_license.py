#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Check the license files and the SPDX header of every tracked source file (DEC-12, DEC-62).

- ``LICENSE`` holds the Apache License 2.0 and ``NOTICE`` exists (it lists third-party files).
- ``pyproject.toml`` declares ``license = "Apache-2.0"``.
- Every tracked source file (Python, shell, C/C++, a Dockerfile, a GitHub workflow, or any file with a shebang)
  has an ``SPDX-FileCopyrightText`` line and ``SPDX-License-Identifier: Apache-2.0`` in its first lines.
  A third-party file may carry another identifier only if ``NOTICE`` lists its path: one entry per line, the
  path first (optionally after ``- ``), then ``:``, a space or the end of the line, e.g.
  ``vendor/x.h: MIT, Someone``.
- A vendored snapshot must stay byte-identical to its source, so its files cannot gain a header here. Its
  ``SNAPSHOT.toml`` (``VENDORED_SNAPSHOTS``) declares ``license`` and ``copyright`` for the files it pins
  instead, and the license must be Apache-2.0.

    python tools/ci/check_license.py [--root DIR]

Exit 0 when everything holds, 1 otherwise.
"""
from __future__ import annotations

import argparse
import re
import subprocess
import sys
from dataclasses import dataclass
from fnmatch import fnmatchcase
from pathlib import Path, PurePosixPath

if sys.version_info >= (3, 11):
    import tomllib
else:  # Python 3.10
    import tomli as tomllib

REPO_ROOT = Path(__file__).resolve().parents[2]
LICENSE_ID = "Apache-2.0"
SOURCE_SUFFIXES = frozenset({".py", ".sh", ".bash", ".c", ".cc", ".cpp", ".h", ".hpp"})
# Build and CI definitions ship in the image or run with repository rights, so they are code we license too.
SOURCE_NAMES = ("Dockerfile", "*.Dockerfile")  # a file name, in any directory
SOURCE_PATHS = (".github/workflows/*.yml", ".github/workflows/*.yaml")  # a path from the root
HEADER_LINES = 10  # after a shebang and an encoding line there is room for the two SPDX lines
# Phrases of the Apache License 2.0 text; a file without them is not that license.
APACHE_MARKERS = ("Apache License", "Version 2.0, January 2004", "TERMS AND CONDITIONS FOR USE")
# Why the files must be there, so that a red job explains itself.
LICENSE_SOURCE = "the repository is published under Apache-2.0 with a NOTICE (DEC-12, DEC-62; S0.05)"
_IDENTIFIER = re.compile(r"SPDX-License-Identifier:\s*(\S+)")
_NOTICE_SEPARATOR = re.compile(r"[:\s]")
# Manifests of vendored snapshots (tools/ci/plant_protocol_snapshot.py): their [files] carry no header of their own.
VENDORED_SNAPSHOTS = ("src/rby1_sim/vendor/plant_protocol/SNAPSHOT.toml",)


@dataclass(frozen=True)
class Problem:
    path: str
    detail: str

    def __str__(self) -> str:
        return f"{self.path}: {self.detail}"


def tracked_files(root: Path) -> list[str]:
    result = subprocess.run(["git", "-C", str(root), "ls-files", "-z"], capture_output=True, check=True)
    return [name for name in result.stdout.decode("utf-8").split("\0") if name]


def is_source(path: str, head: bytes) -> bool:
    file = PurePosixPath(path)
    return (file.suffix in SOURCE_SUFFIXES
            or any(fnmatchcase(file.name, pattern) for pattern in SOURCE_NAMES)
            or any(fnmatchcase(path, pattern) for pattern in SOURCE_PATHS)
            or head.startswith(b"#!"))


def license_file_problems(root: Path) -> list[Problem]:
    problems = []
    license_file = root / "LICENSE"
    if not license_file.is_file():
        problems.append(Problem("LICENSE", f"missing; {LICENSE_SOURCE}"))
    else:
        text = license_file.read_text(encoding="utf-8", errors="replace")
        missing = [marker for marker in APACHE_MARKERS if marker not in text]
        if missing:
            problems.append(Problem("LICENSE", f"not the Apache License 2.0 text (missing: {'; '.join(missing)})"))
    if not (root / "NOTICE").is_file():
        problems.append(Problem("NOTICE", f"missing; {LICENSE_SOURCE}"))
    return problems


def pyproject_problems(root: Path) -> list[Problem]:
    try:
        declared = tomllib.loads((root / "pyproject.toml").read_text(encoding="utf-8"))["project"].get("license")
    except (OSError, KeyError, tomllib.TOMLDecodeError) as error:
        return [Problem("pyproject.toml", f"cannot read [project]: {error}")]
    if declared != LICENSE_ID:
        return [Problem("pyproject.toml", f"[project] license is {declared!r}, expected {LICENSE_ID!r}")]
    return []


def notice_paths(notice: str) -> frozenset[str]:
    """The paths NOTICE lists; exact entries, so that 'vendor/x.hpp' does not also cover 'vendor/x.h'."""
    entries = (line.strip().removeprefix("- ").strip() for line in notice.splitlines())
    return frozenset(path for entry in entries if (path := _NOTICE_SEPARATOR.split(entry, maxsplit=1)[0]))


def vendored_files(root: Path) -> tuple[frozenset[str], list[Problem]]:
    """Paths whose license a snapshot manifest declares, and the problems of those declarations."""
    covered: set[str] = set()
    problems = []
    for manifest in VENDORED_SNAPSHOTS:
        path = root / manifest
        if not path.is_file():
            continue
        try:
            document = tomllib.loads(path.read_text(encoding="utf-8"))
        except (OSError, tomllib.TOMLDecodeError) as error:
            problems.append(Problem(manifest, f"cannot read: {error}"))
            continue
        if document.get("license") != LICENSE_ID or not str(document.get("copyright", "")).strip():
            problems.append(Problem(manifest, f"must declare license = {LICENSE_ID!r} and a copyright for its files"))
            continue
        base = Path(manifest).parent
        covered.update((base / name).as_posix() for name in document.get("files", {}))
    return frozenset(covered), problems


def header_problems(root: Path) -> list[Problem]:
    notice_file = root / "NOTICE"
    listed = notice_paths(notice_file.read_text(encoding="utf-8", errors="replace")) if notice_file.is_file() \
        else frozenset()
    vendored, problems = vendored_files(root)
    for path in tracked_files(root):
        file = root / path
        if file.is_symlink() or not file.is_file() or path in vendored:
            continue
        with file.open("rb") as stream:
            head = b"".join(stream.readline() for _ in range(HEADER_LINES))
        if not is_source(path, head):
            continue
        text = head.decode("utf-8", errors="replace")
        identifier = _IDENTIFIER.search(text)
        if "SPDX-FileCopyrightText:" not in text:
            problems.append(Problem(path, f"no SPDX-FileCopyrightText line in the first {HEADER_LINES} lines"))
        if identifier is None:
            problems.append(Problem(path, f"no SPDX-License-Identifier line in the first {HEADER_LINES} lines"))
        elif identifier.group(1) != LICENSE_ID and path not in listed:
            problems.append(Problem(path, f"SPDX-License-Identifier {identifier.group(1)} is not {LICENSE_ID} and "
                                          f"NOTICE does not list this third-party file"))
    return problems


def check(root: Path) -> list[Problem]:
    return license_file_problems(root) + pyproject_problems(root) + header_problems(root)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=REPO_ROOT, help="repository root (a git checkout)")
    args = parser.parse_args(argv)
    problems = check(args.root.resolve())
    for problem in problems:
        print(f"[license] {problem}")
    if problems:
        print(f"[license] {len(problems)} problem(s)", file=sys.stderr)
        return 1
    print("[license] LICENSE, NOTICE, pyproject and every SPDX header are in order")
    return 0


if __name__ == "__main__":
    sys.exit(main())
