#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Check that no tracked file carries anything that must stay out of this public repository.

Scans the content of every file ``git ls-files`` lists (text and binary; history and commit authors are
not checked, DEC-27) for private paths, internal addresses, private repository names, measurement run IDs
and personal mail domains (DEC-28), and checks each file against a size limit. A USD layer is scanned a
second time as decoded text, because a binary crate file compresses its strings. Exemptions in
``public_boundary.toml`` are bound to a file's sha256, so they lapse as soon as the file changes.

    python tools/ci/public_boundary.py            # check the checkout this file is in
    python tools/ci/public_boundary.py --root DIR
    python tools/ci/public_boundary.py --hash-name NAME   # the [[private_name]] entry of a new private name

Exit 0 when clean, 1 when there are findings, 3 when the configuration is invalid.
"""
from __future__ import annotations

import argparse
import fnmatch
import hashlib
import re
import subprocess
import sys
from collections.abc import Callable, Iterable, Iterator, Mapping
from dataclasses import dataclass
from pathlib import Path

if sys.version_info >= (3, 11):
    import tomllib
else:  # Python 3.10
    import tomli as tomllib

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG = Path(__file__).with_name("public_boundary.toml")
EXIT_FINDINGS, EXIT_CONFIG = 1, 3
# git's own heuristic: a NUL byte in the first 8000 bytes makes a file binary.
_BINARY_PROBE = 8000


@dataclass(frozen=True)
class Rule:
    name: str
    pattern: re.Pattern[str]
    what: str


# Every pattern is written so that its own source text does not match it (a one-character class such as
# [e], or an escaped dot), so this file passes its own check without an exemption.
RULES: tuple[Rule, ...] = (
    Rule("home-path", re.compile(r"/hom[e]/"), "absolute path into a home directory"),
    Rule("conan-cache", re.compile(r"/root/\.conan2"), "path into a build container's Conan cache"),
    Rule("private-address", re.compile(r"192\.168\."), "private IPv4 address (robots and lab hosts)"),
    Rule("sysid-run-id", re.compile(r"(?<![0-9])20[0-9]{6}_[0-9]{6}_[a-z]"),
         "measurement run ID (YYYYMMDD_HHMMSS_<name>) of a real-robot record"),
    Rule("personal-mail", re.compile(r"gmail\.com", re.IGNORECASE), "personal mail address domain"),
)
# Names of private repositories and workspaces are matched by hash (the [[private_name]] entries of the
# config), so that this public check does not itself publish the names it guards.
PRIVATE_NAME = "private-name"
# A name is one to MAX_NAME_WORDS words of letters and digits joined by '-', '_', '.' or a space, and its first
# word starts with a letter. Only such first words are hashed, which keeps the long number runs of a decoded
# USD layer out of the scan.
MAX_NAME_WORDS = 4
_FIRST_WORD = re.compile(r"(?<![A-Za-z0-9])[A-Za-z][A-Za-z0-9]*")
_NEXT_WORD = re.compile(r"[-_. ]([A-Za-z0-9]+)")
_NAME_SEPARATOR = re.compile(r"[-_. ]")
RULE_NAMES = frozenset({rule.name for rule in RULES} | {PRIVATE_NAME})
# Layers that Sdf can decode; .usd may be either the text or the binary (crate) format.
USD_SUFFIXES = frozenset({".usd", ".usda", ".usdc"})


class ConfigurationError(Exception):
    pass


@dataclass(frozen=True)
class SizeAllowance:
    glob: str
    max_bytes: int


@dataclass(frozen=True)
class Exemption:
    path: str
    sha256: str
    rules: frozenset[str]
    reason: str


@dataclass(frozen=True)
class Config:
    default_max_bytes: int
    allowances: tuple[SizeAllowance, ...]
    exemptions: tuple[Exemption, ...]
    private_names: frozenset[str] = frozenset()
    """sha256 of each private name in its normal form (:func:`normal_name`)."""

    def max_bytes(self, path: str) -> int:
        """The largest limit of the allowances that match path (fnmatch: ``*`` crosses ``/``)."""
        return max((a.max_bytes for a in self.allowances if fnmatch.fnmatchcase(path, a.glob)),
                   default=self.default_max_bytes)


def normal_name(words: Iterable[str]) -> str:
    return "-".join(word.lower() for word in words)


def name_digest(name: str) -> str:
    """The [[private_name]] sha256 of a name such as ``Some_Repo-name``: case and separators do not matter."""
    words = _NAME_SEPARATOR.split(name.strip())
    if not 1 <= len(words) <= MAX_NAME_WORDS or not all(re.fullmatch(r"[A-Za-z0-9]+", w) for w in words) \
            or not words[0][0].isalpha():
        raise ValueError(f"a private name is 1 to {MAX_NAME_WORDS} words of letters and digits joined by '-', '_', "
                         f"'.' or a space, the first starting with a letter: {name!r}")
    return hashlib.sha256(normal_name(words).encode()).hexdigest()


def _positive_int(table: Mapping, key: str, where: str) -> int:
    value = table.get(key)
    if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
        raise ConfigurationError(f"{where}: '{key}' must be a positive integer")
    return value


def _string(table: Mapping, key: str, where: str) -> str:
    value = table.get(key)
    if not isinstance(value, str) or not value.strip():
        raise ConfigurationError(f"{where}: '{key}' must be a non-empty string")
    return value


def _sha256(table: Mapping, key: str, where: str) -> str:
    value = _string(table, key, where)
    if not re.fullmatch(r"[0-9a-f]{64}", value):
        raise ConfigurationError(f"{where}: '{key}' must be 64 lower-case hex digits")
    return value


def _only_keys(table: Mapping, allowed: set[str], where: str) -> None:
    unknown = sorted(set(table) - allowed)
    if unknown:
        raise ConfigurationError(f"{where}: unknown key(s) {', '.join(unknown)}")


def parse_config(text: str, where: str = str(CONFIG)) -> Config:
    try:
        document = tomllib.loads(text)
    except tomllib.TOMLDecodeError as error:
        raise ConfigurationError(f"{where}: {error}") from None
    _only_keys(document, {"blob_size", "exempt", "private_name"}, where)
    sizes = document.get("blob_size", {})
    _only_keys(sizes, {"default_max_bytes", "allow"}, f"{where} [blob_size]")
    allowances = []
    for index, entry in enumerate(sizes.get("allow", [])):
        at = f"{where} [[blob_size.allow]] #{index + 1}"
        _only_keys(entry, {"glob", "max_bytes", "reason"}, at)
        _string(entry, "reason", at)
        allowances.append(SizeAllowance(_string(entry, "glob", at), _positive_int(entry, "max_bytes", at)))
    exemptions = []
    for index, entry in enumerate(document.get("exempt", [])):
        at = f"{where} [[exempt]] #{index + 1}"
        _only_keys(entry, {"path", "sha256", "rules", "reason"}, at)
        sha256 = _sha256(entry, "sha256", at)
        rules = entry.get("rules")
        if not isinstance(rules, list) or not rules or any(rule not in RULE_NAMES for rule in rules):
            raise ConfigurationError(f"{at}: 'rules' must list rule names from {', '.join(sorted(RULE_NAMES))}")
        exemptions.append(Exemption(_string(entry, "path", at), sha256, frozenset(rules), _string(entry, "reason", at)))
    private_names = set()
    for index, entry in enumerate(document.get("private_name", [])):
        at = f"{where} [[private_name]] #{index + 1}"
        _only_keys(entry, {"sha256"}, at)
        private_names.add(_sha256(entry, "sha256", at))
    return Config(_positive_int(sizes, "default_max_bytes", f"{where} [blob_size]"), tuple(allowances),
                  tuple(exemptions), frozenset(private_names))


def tracked_files(root: Path) -> list[str]:
    result = subprocess.run(["git", "-C", str(root), "ls-files", "-z"], capture_output=True, check=True)
    return [name for name in result.stdout.decode("utf-8").split("\0") if name]


@dataclass(frozen=True)
class Finding:
    path: str
    where: str
    rule: str
    detail: str

    def __str__(self) -> str:
        return f"{self.path}{self.where}: [{self.rule}] {self.detail}"


def _excerpt(text: str, start: int, end: int) -> str:
    """The match with a little context, printable characters only, so a binary hit stays on one line."""
    snippet = text[max(0, start - 20):end + 20]
    return "".join(ch if ch.isprintable() and ord(ch) < 127 else "." for ch in snippet)


def private_name_spans(text: str, private_names: frozenset[str]) -> Iterator[tuple[int, int]]:
    """Start and end of each private name in text: every run of 1 to MAX_NAME_WORDS words is hashed."""
    if not private_names:
        return
    digests: dict[str, str] = {}  # a layer repeats few distinct names, so each is hashed once
    for first in _FIRST_WORD.finditer(text):
        words, end = [first.group()], first.end()
        while True:
            name = normal_name(words)
            digest = digests.get(name)
            if digest is None:
                digest = digests[name] = hashlib.sha256(name.encode()).hexdigest()
            if digest in private_names:
                yield first.start(), end
                break
            following = _NEXT_WORD.match(text, end) if len(words) < MAX_NAME_WORDS else None
            if following is None:
                break
            words.append(following.group(1))
            end = following.end()


def _scan_text(path: str, text: str, locate: Callable[[int], str], skipped: set[str],
               private_names: frozenset[str]) -> list[Finding]:
    findings = []
    for rule in RULES:
        if rule.name not in skipped:
            findings += [Finding(path, locate(m.start()), rule.name,
                                 f"{rule.what}: '{_excerpt(text, m.start(), m.end())}'")
                         for m in rule.pattern.finditer(text)]
    if PRIVATE_NAME not in skipped:
        findings += [Finding(path, locate(start), PRIVATE_NAME,
                             f"name of a private repository or workspace: '{_excerpt(text, start, end)}'")
                     for start, end in private_name_spans(text, private_names)]
    return findings


def scan_content(path: str, content: bytes, skipped_rules: Iterable[str] = (),
                 private_names: frozenset[str] = frozenset()) -> list[Finding]:
    binary = b"\0" in content[:_BINARY_PROBE]

    def locate(offset: int) -> str:
        if binary:
            return f" (byte {offset})"
        line = content.count(b"\n", 0, offset) + 1
        return f":{line}"

    # latin-1 maps every byte to one character, so offsets stay byte offsets and binary files scan too
    return _scan_text(path, content.decode("latin-1"), locate, set(skipped_rules), private_names)


def usd_layer_text(file: Path) -> str:
    """The layer as USDA text; raises RuntimeError when it cannot be decoded."""
    try:
        from pxr import Sdf
    except ImportError:
        raise RuntimeError("cannot decode the USD layer: pxr is missing (python -m pip install usd-core)") from None
    try:
        # anonymous, so that the layer registry keeps no copy of a large asset after the scan
        layer = Sdf.Layer.OpenAsAnonymous(str(file))
    except Exception as error:  # Sdf raises pxr.Tf.ErrorException; any failure means the layer is unreadable
        raise RuntimeError(f"Sdf cannot open the layer: {str(error).strip().splitlines()[-1]}") from None
    if layer is None:
        raise RuntimeError("Sdf cannot open the layer")
    return layer.ExportToString()


def scan_usd_layer(path: str, file: Path, skipped_rules: Iterable[str] = (),
                   private_names: frozenset[str] = frozenset()) -> list[Finding]:
    """Scan the decoded text of a USD layer: a crate file LZ4-compresses its strings, which hides repeats from
    a scan of the raw bytes. A layer that cannot be decoded is itself a finding, so the check fails closed."""
    try:
        text = usd_layer_text(file)
    except RuntimeError as error:
        return [Finding(path, "", "usd-decode", str(error))]

    def locate(offset: int) -> str:
        line = text.count("\n", 0, offset) + 1
        return f" (decoded USD line {line})"

    return _scan_text(path, text, locate, set(skipped_rules), private_names)


def check(root: Path, config: Config) -> list[Finding]:
    findings: list[Finding] = []
    exemptions_by_path: dict[str, list[Exemption]] = {}
    for exemption in config.exemptions:
        exemptions_by_path.setdefault(exemption.path, []).append(exemption)
    used: set[Exemption] = set()
    for path in tracked_files(root):
        file = root / path
        if file.is_symlink() or not file.is_file():
            continue  # a symlink's content is its target name, which git ls-files does not resolve; deleted files
        content = file.read_bytes()
        limit = config.max_bytes(path)
        if len(content) > limit:
            findings.append(Finding(path, "", "blob-size", f"{len(content)} bytes > limit {limit} bytes "
                                                           f"(add an allowance in {CONFIG.name} only for a reason)"))
        digest = hashlib.sha256(content).hexdigest()
        matching = [e for e in exemptions_by_path.get(path, []) if e.sha256 == digest]
        used.update(matching)
        skipped = {rule for e in matching for rule in e.rules}
        findings += scan_content(path, content, skipped, config.private_names)
        if Path(path).suffix in USD_SUFFIXES:
            findings += scan_usd_layer(path, file, skipped, config.private_names)
    for exemption in config.exemptions:
        if exemption not in used:
            findings.append(Finding(exemption.path, "", "stale-exemption",
                                    f"no tracked file with sha256 {exemption.sha256[:12]}...: the file changed or "
                                    f"was removed, so delete or renew this exemption in {CONFIG.name}"))
    return findings


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=REPO_ROOT, help="repository root (a git checkout)")
    parser.add_argument("--config", type=Path, default=CONFIG, help="rules file")
    parser.add_argument("--hash-name", metavar="NAME",
                        help=f"print the [[private_name]] entry of NAME for {CONFIG.name} and exit")
    args = parser.parse_args(argv)
    if args.hash_name is not None:
        try:
            print(f'[[private_name]]\nsha256 = "{name_digest(args.hash_name)}"')
        except ValueError as error:
            print(f"[public-boundary] ERROR: {error}", file=sys.stderr)
            return EXIT_CONFIG
        return 0
    try:
        config = parse_config(args.config.read_text(encoding="utf-8"), str(args.config))
    except (OSError, ConfigurationError) as error:
        print(f"[public-boundary] ERROR: {error}", file=sys.stderr)
        return EXIT_CONFIG
    findings = check(args.root.resolve(), config)
    for finding in findings:
        print(f"[public-boundary] {finding}")
    if findings:
        print(f"[public-boundary] {len(findings)} finding(s): remove the content, or for a reviewed binary that "
              f"cannot change yet add a sha256-bound exemption to {CONFIG.name}", file=sys.stderr)
        return EXIT_FINDINGS
    print(f"[public-boundary] {len(tracked_files(args.root))} tracked files: no findings")
    return 0


if __name__ == "__main__":
    sys.exit(main())
