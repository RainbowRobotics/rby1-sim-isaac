#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Keep the vendored control JSON contract a byte-identical snapshot of rby1 Core's (plan task P3.05).

rby1 Core owns the contract ``rby1.sim.control`` (docs/decisions.md, contract index). This repository vendors
its schema (shipped in the package, used where no Core image is at hand) and its shared test fixtures (the
manifest that pins Core's loader and this package's validator to the same findings). ``control_snapshot.json``
lists every vendored file with its path in Core and its sha256.

    python tools/ci/control_snapshot.py                      # CI: the files match the snapshot list
    python tools/ci/control_snapshot.py --source DIR         # ... and DIR's files, byte for byte
    python tools/ci/control_snapshot.py --update --source DIR --commit SHA   # take a new snapshot

DIR is a Core checkout (its root or ``core/sim/control``), or an image's ``<exe_dir>/sim/control``, which
installs the schema but not the fixtures; there only the schema is compared.

Exit 0 when everything matches, 1 on a difference, 2 for a usage error, 3 when the snapshot list is invalid.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import sys
from dataclasses import dataclass
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
# The snapshot list, relative to the repository root.
SNAPSHOT_LIST = Path("tools/ci/control_snapshot.json")
EXIT_DIFFERENT, EXIT_USAGE, EXIT_CONFIG = 1, 2, 3
# Where the vendored files live here, and where they come from in Core's control directory.
SCHEMA_TARGET = "src/rby1_sim/models/control_contract"
FIXTURES_TARGET = "tests/control/fixtures"
SCHEMA_SOURCE = "schema/rby1.sim.control.v1.schema.json"
FIXTURES_SOURCE = "tests/fixtures"
# Core's control directory inside a Core checkout.
CHECKOUT_CONTROL_DIR = Path("core/sim/control")


class SnapshotError(Exception):
    pass


@dataclass(frozen=True)
class Entry:
    path: str  # in this repository
    source: str  # relative to Core's control directory
    sha256: str

    @property
    def installed(self) -> bool:
        """Images install the schema (``<exe_dir>/sim/control/schema/``), not the fixtures."""
        return self.source.startswith("schema/")


def sha256_of(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_entries(root: Path) -> tuple[dict, list[Entry]]:
    listing = root / SNAPSHOT_LIST
    try:
        document = json.loads(listing.read_text(encoding="utf-8"))
        entries = [Entry(item["path"], item["source"], item["sha256"]) for item in document["files"]]
    except (OSError, ValueError, KeyError, TypeError) as error:
        raise SnapshotError(f"{listing}: not a valid snapshot list: {error}") from None
    return document, entries


def snapshot_files(root: Path) -> set[str]:
    """Every file under the vendored directories (so an unlisted extra file is found too)."""
    files: set[str] = set()
    for directory in (SCHEMA_TARGET, FIXTURES_TARGET):
        base = root / directory
        files.update(str(p.relative_to(root)) for p in base.rglob("*") if p.is_file() and "__pycache__" not in p.parts)
    return files


def check_local(root: Path, entries: list[Entry]) -> list[str]:
    problems = []
    for entry in entries:
        path = root / entry.path
        if not path.is_file():
            problems.append(f"{entry.path}: missing")
        elif sha256_of(path) != entry.sha256:
            problems.append(f"{entry.path}: changed; vendored files are a snapshot of Core and are not edited here "
                            "(take a new snapshot with --update)")
    listed = {entry.path for entry in entries}
    problems += [f"{extra}: not in {SNAPSHOT_LIST.name}" for extra in sorted(snapshot_files(root) - listed)]
    return problems


def control_dir_of(source: Path) -> tuple[Path, bool]:
    """Core's control directory for ``--source`` and whether it is an installed one (schema only)."""
    for candidate in (source / CHECKOUT_CONTROL_DIR, source):
        if (candidate / SCHEMA_SOURCE).is_file():
            return candidate, not (candidate / FIXTURES_SOURCE / "manifest.json").is_file()
    raise SnapshotError(f"{source}: no {SCHEMA_SOURCE} (expected a Core checkout or an image's <exe_dir>/sim/control)")


def source_fixture_files(control_dir: Path) -> set[str]:
    base = control_dir / FIXTURES_SOURCE
    return {str(p.relative_to(control_dir)) for p in base.rglob("*") if p.is_file()}


def check_source(entries: list[Entry], control_dir: Path, installed: bool) -> list[str]:
    problems = []
    for entry in entries:
        if installed and not entry.installed:
            continue
        source = control_dir / entry.source
        if not source.is_file():
            problems.append(f"{entry.source}: listed in the snapshot but missing in {control_dir}")
        elif sha256_of(source) != entry.sha256:
            problems.append(f"{entry.path}: differs from {source}")
    if not installed:
        listed = {entry.source for entry in entries}
        problems += [f"{new}: in {control_dir} but not vendored" for new in sorted(source_fixture_files(control_dir)
                                                                                   - listed)]
    return problems


def update(root: Path, control_dir: Path, commit: str, document: dict) -> None:
    """Replace the vendored files with Core's and rewrite the snapshot list."""
    shutil.rmtree(root / FIXTURES_TARGET, ignore_errors=True)
    pairs = [(SCHEMA_SOURCE, f"{SCHEMA_TARGET}/{Path(SCHEMA_SOURCE).name}")]
    pairs += [(source, f"{FIXTURES_TARGET}/{Path(source).relative_to(FIXTURES_SOURCE)}")
              for source in sorted(source_fixture_files(control_dir))]
    files = []
    for source, target in pairs:
        (root / target).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(control_dir / source, root / target)
        files.append({"path": target, "source": source, "sha256": sha256_of(root / target)})
    document = {**document, "source_commit": commit, "files": files}
    (root / SNAPSHOT_LIST).write_text(json.dumps(document, indent=2) + "\n", encoding="utf-8")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--source", type=Path, help="Core checkout or an image's <exe_dir>/sim/control")
    parser.add_argument("--update", action="store_true", help="take a new snapshot from --source (a checkout)")
    parser.add_argument("--commit", help="Core commit of --source, recorded with --update")
    parser.add_argument("--root", type=Path, default=REPO_ROOT, help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.update and (args.source is None or not args.commit):
        parser.error("--update needs --source and --commit")
    try:
        document, entries = load_entries(args.root)
        if args.update:
            control_dir, installed = control_dir_of(args.source)
            if installed:
                parser.error("--update needs a Core checkout: an image installs the schema but not the fixtures")
            update(args.root, control_dir, args.commit, document)
            document, entries = load_entries(args.root)
        problems = check_local(args.root, entries)
        if args.source is not None:
            problems += check_source(entries, *control_dir_of(args.source))
    except SnapshotError as error:
        print(f"control_snapshot: {error}", file=sys.stderr)
        return EXIT_CONFIG
    for problem in problems:
        print(f"control_snapshot: {problem}", file=sys.stderr)
    if problems:
        return EXIT_DIFFERENT
    compared = f", identical to {args.source}" if args.source is not None else ""
    print(f"control_snapshot: {len(entries)} vendored files match the snapshot of Core "
          f"{document.get('source_commit', '?')[:12]}{compared}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
