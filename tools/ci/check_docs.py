#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Check the Markdown documentation: relative links resolve, and CHANGELOG.md agrees with the package version.

Links (every tracked ``*.md`` file):

- A relative Markdown link or image (``[text](target)``, ``![alt](target)``, a reference definition
  ``[label]: target``) or an HTML ``src``/``href`` attribute names a tracked file or a directory that holds one.
- A ``#fragment``, on its own or after a Markdown file, names a heading of that file (GitHub anchor rules, in any
  case) or an explicit ``id``/``name`` anchor in it (exactly as written, as a browser matches an id).
- Fenced code blocks and inline code hold no links. Absolute URLs (``https:``, ``mailto:``, ...) are not
  fetched: CI does not depend on other sites being up.
- A Markdown file next to a ``SNAPSHOT.toml`` is a byte-identical copy of another repository's file
  (tools/ci/plant_protocol_snapshot.py). Its links are not checked: it cannot be edited here, and its links name
  files of its own repository. It is still a link target.

CHANGELOG.md (docs/RELEASING.md "CHANGELOG", Keep a Changelog 1.1.0):

- The first ``## `` heading is ``## [Unreleased]``. A release heading is ``## [X.Y.Z] - YYYY-MM-DD``; versions are
  unique and descend.
- A development version in ``pyproject.toml`` (``X.Y.Z`` with ``aN``, ``bN``, ``rcN`` or ``.devN``) has no
  heading of its own ``X.Y.Z`` yet. A final version ``X.Y.Z`` is the newest release heading: the release commit
  renames ``[Unreleased]`` and opens a new empty one above it.

    python tools/ci/check_docs.py [--root DIR]

Exit 0 when everything holds, 1 otherwise. Standard library only on Python 3.11 and newer; on Python 3.10 it needs
``tomli``, which the ``rby1_sim`` package depends on there.
"""
from __future__ import annotations

import argparse
import re
import subprocess
import sys
import unicodedata
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path, PurePosixPath
from urllib.parse import unquote

if sys.version_info >= (3, 11):
    import tomllib
else:  # Python 3.10
    import tomli as tomllib

REPO_ROOT = Path(__file__).resolve().parents[2]
CHANGELOG = "CHANGELOG.md"
UNRELEASED = "Unreleased"
SNAPSHOT_MANIFEST = "SNAPSHOT.toml"

_FENCE = re.compile(r"^\s{0,3}(`{3,}|~{3,})")
_INLINE_CODE = re.compile(r"(`+)(?:(?!\1).)+?\1")
# [text](target "title") and ![alt](target) without brackets in the text; a link around an image (a badge) is found
# after the image inside it has been replaced, see link_targets.
_INLINE_LINK = re.compile(r"!?\[[^\[\]]*\]\(\s*<?([^\s<>()]+)>?(?:\s+[\"'(][^)]*)?\)")
_REFERENCE = re.compile(r"^\s{0,3}\[[^\]]+\]:\s*<?(\S+?)>?(?:\s+.*)?$")
_HTML_ATTRIBUTE = re.compile(r"""<[a-zA-Z][^>]*?\s(?:src|href)\s*=\s*["']([^"']+)["']""")
_HTML_ANCHOR = re.compile(r"""<[a-zA-Z][^>]*?\s(?:id|name)\s*=\s*["']([^"']+)["']""")
_HEADING = re.compile(r"^\s{0,3}(#{1,6})\s+(.*?)\s*#*\s*$")
_SCHEME = re.compile(r"^[a-zA-Z][a-zA-Z0-9+.-]*:")
# A pair of _ delimiters around text, not inside a word (CommonMark: an intraword _ never opens or closes emphasis).
_UNDERSCORE_EMPHASIS = re.compile(r"(?<![^\W_])(_{1,3})(?=[^\s_])(.+?)(?<=[^\s_])\1(?![^\W_])")

_CHANGELOG_SECTION = re.compile(r"^## (.*)$")
_RELEASE_HEADING = re.compile(r"^\[(\d+)\.(\d+)\.(\d+)\] - (\d{4}-\d{2}-\d{2})$")
_PACKAGE_VERSION = re.compile(r"^(\d+)\.(\d+)\.(\d+)((?:a|b|rc)\d+)?(\.dev\d+)?$")


@dataclass(frozen=True)
class Problem:
    path: str
    line: int
    detail: str

    def __str__(self) -> str:
        return f"{self.path}:{self.line}: {self.detail}" if self.line else f"{self.path}: {self.detail}"


def tracked_files(root: Path) -> list[str]:
    result = subprocess.run(["git", "-C", str(root), "ls-files", "-z"], capture_output=True, check=True)
    return [name for name in result.stdout.decode("utf-8").split("\0") if name]


def prose_lines(text: str, blank_code: bool = True) -> Iterator[tuple[int, str]]:
    """``(line number, line)`` outside fenced code blocks; inline code is blanked out unless ``blank_code`` is
    false (a heading's anchor keeps the text of its inline code)."""
    fence = ""
    for number, line in enumerate(text.splitlines(), start=1):
        match = _FENCE.match(line)
        if fence:
            if match and match.group(1)[0] == fence[0] and len(match.group(1)) >= len(fence):
                fence = ""
            continue
        if match:
            fence = match.group(1)
            continue
        yield number, _INLINE_CODE.sub(lambda code: " " * len(code.group(0)), line) if blank_code else line


def _strip_underscore_emphasis(text: str) -> str:
    """Drop ``_``/``__`` emphasis delimiters outside inline code; an intraword ``_`` (``snake_case``) is text."""
    parts = []
    last = 0
    for code in _INLINE_CODE.finditer(text):
        parts.append(_strip_underscore_emphasis_in_prose(text[last:code.start()]))
        parts.append(code.group(0))  # rendered as code: its underscores stay in the anchor
        last = code.end()
    parts.append(_strip_underscore_emphasis_in_prose(text[last:]))
    return "".join(parts)


def _strip_underscore_emphasis_in_prose(text: str) -> str:
    # repeated until stable, so nested emphasis (__a _b_ c__) loses every delimiter pair
    while True:
        stripped = _UNDERSCORE_EMPHASIS.sub(r"\2", text)
        if stripped == text:
            return text
        text = stripped


def github_anchor(heading: str) -> str:
    """The anchor GitHub gives a heading, from its rendered text: lower case, every character but letters,
    combining marks, digits, connector punctuation (``_``), spaces and '-' dropped, spaces turned into '-'."""
    text = re.sub(r"!?\[([^\]]*)\]\([^)]*\)", r"\1", heading)  # a link in a heading keeps only its text
    text = _strip_underscore_emphasis(re.sub(r"<[^>]+>", "", text)).lower()
    return "".join(char for char in text if _kept_in_anchor(char)).replace(" ", "-")


def _kept_in_anchor(char: str) -> bool:
    category = unicodedata.category(char)
    return char in " -" or category[0] in "LMN" or category == "Pc"


@dataclass(frozen=True)
class Anchors:
    """The fragments a Markdown file offers. ``fragment in anchors`` compares a heading anchor in any case (the
    anchors are lower case; a capitalised link to a heading is not worth a red CI) and an explicit HTML id exactly
    as written, since a browser matches an id that way."""

    headings: frozenset[str]
    ids: frozenset[str]

    def __contains__(self, fragment: object) -> bool:
        return isinstance(fragment, str) and (fragment.lower() in self.headings or fragment in self.ids)


def anchors(text: str) -> Anchors:
    """Every fragment a link may name in this Markdown text: heading anchors (with GitHub's -1, -2 suffixes for
    repeated headings) and explicit HTML ``id``/``name`` anchors."""
    seen: dict[str, int] = {}
    headings: set[str] = set()
    ids: set[str] = set()
    for _, line in prose_lines(text, blank_code=False):
        ids.update(_HTML_ANCHOR.findall(line))
        heading = _HEADING.match(line)
        if not heading:
            continue
        anchor = github_anchor(heading.group(2))
        count = seen.get(anchor, 0)
        seen[anchor] = count + 1
        headings.add(anchor if count == 0 else f"{anchor}-{count}")
    return Anchors(frozenset(headings), frozenset(ids))


def link_targets(text: str) -> Iterator[tuple[int, str]]:
    for number, line in prose_lines(text):
        for match in _HTML_ATTRIBUTE.finditer(line):
            yield number, match.group(1)
        # innermost first: each found link becomes plain text, which exposes the link around it
        rest = line
        while matches := list(_INLINE_LINK.finditer(rest)):
            for match in matches:
                yield number, match.group(1)
            rest = _INLINE_LINK.sub("link", rest)
        reference = _REFERENCE.match(line)
        if reference:
            yield number, reference.group(1)


class LinkChecker:
    """Resolves links against the tracked files; heading anchors of each Markdown file are read once."""

    def __init__(self, root: Path, tracked: list[str]) -> None:
        self._root = root
        self._files = frozenset(tracked)
        self._directories = frozenset(str(parent) for name in tracked for parent in PurePosixPath(name).parents)
        self._anchors: dict[str, Anchors] = {}

    def _anchors_of(self, path: str) -> Anchors:
        if path not in self._anchors:
            self._anchors[path] = anchors((self._root / path).read_text(encoding="utf-8"))
        return self._anchors[path]

    def problem(self, source: str, target: str) -> str | None:
        """Why ``target``, linked from the tracked file ``source``, does not resolve; None when it does."""
        if _SCHEME.match(target) or target.startswith("//"):
            return None
        target_path, _, fragment = target.partition("#")
        target_path = unquote(target_path.split("?", 1)[0])
        if target_path:
            if target_path.startswith("/"):
                return f"link '{target}' is absolute; link relative to the file instead"
            resolved = PurePosixPath(source).parent / target_path
            parts: list[str] = []
            for part in resolved.parts:
                if part == "..":
                    if not parts:
                        return f"link '{target}' leaves the repository"
                    parts.pop()
                elif part != ".":
                    parts.append(part)
            path = "/".join(parts) or "."
            if path not in self._files and path not in self._directories:
                return f"link '{target}' names '{path}', which is not a tracked file or directory"
        else:
            path = source
        if fragment and path.endswith(".md") and path in self._files:
            if unquote(fragment) not in self._anchors_of(path):
                return f"link '{target}': '{path}' has no heading or anchor '#{fragment}'"
        return None


def link_problems(root: Path) -> list[Problem]:
    tracked = tracked_files(root)
    checker = LinkChecker(root, tracked)
    snapshot_dirs = {str(PurePosixPath(name).parent) for name in tracked if PurePosixPath(name).name == SNAPSHOT_MANIFEST}
    problems = []
    for source in sorted(name for name in tracked if name.endswith(".md")):
        if str(PurePosixPath(source).parent) in snapshot_dirs:
            continue
        text = (root / source).read_text(encoding="utf-8")
        for number, target in link_targets(text):
            detail = checker.problem(source, target)
            if detail:
                problems.append(Problem(source, number, detail))
    return problems


def package_version(root: Path) -> str:
    return tomllib.loads((root / "pyproject.toml").read_text(encoding="utf-8"))["project"]["version"]


def changelog_problems(root: Path) -> list[Problem]:
    try:
        version = package_version(root)
    except (OSError, KeyError, tomllib.TOMLDecodeError) as error:
        return [Problem("pyproject.toml", 0, f"cannot read [project] version: {error}")]
    package = _PACKAGE_VERSION.match(version)
    if not package:
        return [Problem("pyproject.toml", 0, f"[project] version '{version}' is not X.Y.Z[aN|bN|rcN][.devN]")]
    file = root / CHANGELOG
    if not file.is_file():
        return [Problem(CHANGELOG, 0, "missing (docs/RELEASING.md \"CHANGELOG\")")]

    problems: list[Problem] = []
    sections = [(number, match.group(1).strip()) for number, line in prose_lines(file.read_text(encoding="utf-8"))
                if (match := _CHANGELOG_SECTION.match(line))]
    if not sections or sections[0][1] != f"[{UNRELEASED}]":
        problems.append(Problem(CHANGELOG, sections[0][0] if sections else 0,
                                f"the first '## ' heading must be '## [{UNRELEASED}]'"))
    releases: list[tuple[int, tuple[int, int, int]]] = []
    for number, title in sections:
        if title == f"[{UNRELEASED}]":
            if number != sections[0][0]:
                problems.append(Problem(CHANGELOG, number, f"a second '## [{UNRELEASED}]' heading"))
            continue
        if not title.startswith("["):
            continue  # a plain section such as the note on releases before this file
        release = _RELEASE_HEADING.match(title)
        if not release:
            problems.append(Problem(CHANGELOG, number, f"'## {title}' is not '## [X.Y.Z] - YYYY-MM-DD'"))
            continue
        current = tuple(int(part) for part in release.groups()[:3])
        if releases and current >= releases[-1][1]:
            problems.append(Problem(CHANGELOG, number, f"release {'.'.join(map(str, current))} is not older than "
                                                       f"the release above it"))
        releases.append((number, current))

    base = tuple(int(part) for part in package.groups()[:3])
    base_text = ".".join(map(str, base))
    in_development = bool(package.group(4) or package.group(5))
    if in_development and any(release == base for _, release in releases):
        problems.append(Problem(CHANGELOG, 0, f"pyproject.toml version {version} is a development version of "
                                              f"{base_text}, which already has a release heading"))
    if not in_development and (not releases or releases[0][1] != base):
        problems.append(Problem(CHANGELOG, 0, f"pyproject.toml version {version} is not the newest release heading "
                                              f"'## [{base_text}] - YYYY-MM-DD'"))
    return problems


def check(root: Path) -> list[Problem]:
    return link_problems(root) + changelog_problems(root)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=REPO_ROOT, help="repository root (a git checkout)")
    args = parser.parse_args(argv)
    problems = check(args.root.resolve())
    for problem in problems:
        print(f"[docs] {problem}")
    if problems:
        print(f"[docs] {len(problems)} problem(s)", file=sys.stderr)
        return 1
    print("[docs] every relative link resolves and CHANGELOG.md agrees with the package version")
    return 0


if __name__ == "__main__":
    sys.exit(main())
