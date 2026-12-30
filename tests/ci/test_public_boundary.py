# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""tools/ci/public_boundary.py: each rule fires on a deliberate violation; exemptions are bound to sha256."""
from __future__ import annotations

import hashlib
import sys
from pathlib import Path

import public_boundary as pb
import pytest

# Synthetic samples only (no real path, address or record ID), assembled at run time so that this file itself
# stays clean for the check.
PRIVATE_SAMPLE = "Example_Private-repo"
VIOLATIONS = {
    "home-path": "/ho" + "me/someone/project",
    "conan-cache": "/root" + "/.conan2/p/b",
    "private-address": "subnet 192" + ".168.0.0/16",
    "sysid-run-id": "runs/2000" + "0101_000000_step_example",
    "personal-mail": "someone@G" + "mail.com",
    "private-name": f"../{PRIVATE_SAMPLE}/runs",
}
CONFIG = pb.Config(default_max_bytes=1024, allowances=(), exemptions=(),
                   private_names=frozenset({pb.name_digest("example-private-repo")}))


def rules_of(findings: list[pb.Finding]) -> set[str]:
    return {finding.rule for finding in findings}


def test_every_rule_has_a_violation_sample() -> None:
    assert set(VIOLATIONS) == pb.RULE_NAMES


@pytest.mark.parametrize("rule", sorted(VIOLATIONS))
def test_rule_fires_on_a_text_file(git_repo, rule: str) -> None:
    root = git_repo({"README.md": "fine\n", "docs/notes.md": f"line one\nsee {VIOLATIONS[rule]}\n"})
    findings = pb.check(root, CONFIG)
    assert rules_of(findings) == {rule}
    assert str(findings[0]).startswith("docs/notes.md:2: [")


def test_binary_files_are_scanned_with_byte_offsets(git_repo) -> None:
    content = b"\0\1\2" + VIOLATIONS["home-path"].encode() + b"\0"
    findings = pb.check(git_repo({"assets/x.bin": content}), CONFIG)
    assert [(f.rule, f.where) for f in findings] == [("home-path", " (byte 3)")]


@pytest.mark.parametrize("text", ["example-private-repo", "EXAMPLE.PRIVATE.REPO", "x/example private_repo-2/y"])
def test_private_name_matches_any_case_and_separator(text: str) -> None:
    assert len(list(pb.private_name_spans(text, CONFIG.private_names))) == 1


@pytest.mark.parametrize("text", ["example-private", "xexample-private-repo", "example-private-repos",
                                  "example--private-repo", "1example-private-repo"])
def test_private_name_needs_the_whole_words(text: str) -> None:
    assert list(pb.private_name_spans(text, CONFIG.private_names)) == []


def test_hash_name_prints_an_entry_that_the_check_uses(capsys) -> None:
    assert pb.main(["--hash-name", PRIVATE_SAMPLE]) == 0
    entry = capsys.readouterr().out
    assert pb.parse_config("[blob_size]\ndefault_max_bytes = 10\n" + entry).private_names == CONFIG.private_names
    assert pb.main(["--hash-name", "9lives"]) == pb.EXIT_CONFIG
    assert pb.main(["--hash-name", "a-b-c-d-e"]) == pb.EXIT_CONFIG


def test_untracked_files_are_not_checked(git_repo) -> None:
    root = git_repo({"ok.txt": "fine\n"})
    (root / "untracked.txt").write_text(VIOLATIONS["private-address"])
    assert pb.check(root, CONFIG) == []


def test_blob_size_limit_and_allowance(git_repo) -> None:
    root = git_repo({"big.bin": b"x" * 1025, "assets/a.bin": b"y" * 2000})
    assert [(f.path, f.rule) for f in pb.check(root, CONFIG)] == [("assets/a.bin", "blob-size"), ("big.bin", "blob-size")]
    allowed = pb.Config(1024, (pb.SizeAllowance("assets/*.bin", 4096),), ())
    assert [(f.path, f.rule) for f in pb.check(root, allowed)] == [("big.bin", "blob-size")]


def test_exemption_applies_only_to_the_pinned_content_and_rule(git_repo) -> None:
    content = b"\0" + VIOLATIONS["home-path"].encode() + VIOLATIONS["private-address"].encode()
    root = git_repo({"assets/a.bin": content})
    exempt = pb.Exemption("assets/a.bin", hashlib.sha256(content).hexdigest(), frozenset({"home-path"}), "test")
    findings = pb.check(root, pb.Config(1024, (), (exempt,)))
    assert rules_of(findings) == {"private-address"}  # the other rule still fires


def test_changed_file_makes_its_exemption_stale(git_repo) -> None:
    content = b"\0" + VIOLATIONS["home-path"].encode()
    root = git_repo({"assets/a.bin": content + b"changed"})
    exempt = pb.Exemption("assets/a.bin", hashlib.sha256(content).hexdigest(), frozenset({"home-path"}), "test")
    assert rules_of(pb.check(root, pb.Config(1024, (), (exempt,)))) == {"home-path", "stale-exemption"}


def crate_layer(tmp_path: Path, leaks: list[str]) -> bytes:
    """A binary (crate) USD layer whose metadata holds each leak twice, as a doc string and as layer data."""
    sdf = pytest.importorskip("pxr.Sdf")
    path = tmp_path / "layer.usdc"
    layer = sdf.Layer.CreateNew(str(path))
    layer.documentation = " ".join(leaks)
    layer.customLayerData = {f"note{i}": leak for i, leak in enumerate(leaks)}
    sdf.CreatePrimInLayer(layer, "/World")
    layer.Save()
    content = path.read_bytes()
    assert content.startswith(b"PXR-USDC")
    return content


def test_decoded_usd_layer_finds_what_crate_compression_hides(git_repo, tmp_path) -> None:
    leaks = [f"{VIOLATIONS['home-path']}/{i:02d}/{VIOLATIONS['sysid-run-id']}" for i in range(40)]
    root = git_repo({"assets/robot.usd": crate_layer(tmp_path, leaks)})
    raw = pb.scan_content("assets/robot.usd", (root / "assets/robot.usd").read_bytes())
    decoded = pb.scan_usd_layer("assets/robot.usd", root / "assets/robot.usd")
    assert len(raw) < 80  # the reason for the decoded scan: LZ4 back-references split the repeated strings
    assert {(f.rule, sum(g.rule == f.rule for g in decoded)) for f in decoded} == {("home-path", 80),
                                                                                  ("sysid-run-id", 80)}
    assert decoded[0].where.startswith(" (decoded USD line ")
    assert rules_of(pb.check(root, pb.Config(1 << 20, (), ()))) == {"home-path", "sysid-run-id"}


def test_exemption_covers_the_decoded_layer_too(git_repo, tmp_path) -> None:
    content = crate_layer(tmp_path, [VIOLATIONS["home-path"], VIOLATIONS["private-name"]])
    root = git_repo({"assets/robot.usd": content})
    exempt = pb.Exemption("assets/robot.usd", hashlib.sha256(content).hexdigest(), frozenset({"home-path"}), "t")
    findings = pb.check(root, pb.Config(1 << 20, (), (exempt,), CONFIG.private_names))
    assert rules_of(findings) == {"private-name"}
    assert any(f.where.startswith(" (decoded USD line ") for f in findings)


def test_undecodable_usd_layer_fails_closed(git_repo, monkeypatch) -> None:
    pytest.importorskip("pxr.Sdf")
    root = git_repo({"assets/broken.usd": b"PXR-USDC" + b"\0" * 64})
    assert [(f.path, f.rule) for f in pb.check(root, CONFIG)] == [("assets/broken.usd", "usd-decode")]
    (root / "assets/text.usda").write_text("#usda 1.0\n")
    monkeypatch.setitem(sys.modules, "pxr", None)  # as on a runner without usd-core
    findings = pb.scan_usd_layer("assets/text.usda", root / "assets/text.usda")
    assert [f.rule for f in findings] == ["usd-decode"] and "usd-core" in findings[0].detail


def test_config_rejects_unknown_rules_and_keys() -> None:
    good = 'reason = "r"\npath = "a"\nsha256 = "' + "0" * 64 + '"\n'
    pb.parse_config('[blob_size]\ndefault_max_bytes = 10\n[[exempt]]\nrules = ["home-path"]\n' + good)
    with pytest.raises(pb.ConfigurationError, match="64 lower-case hex"):
        pb.parse_config('[blob_size]\ndefault_max_bytes = 10\n[[private_name]]\nsha256 = "abc"\n')
    with pytest.raises(pb.ConfigurationError, match="unknown key"):
        pb.parse_config('[blob_size]\ndefault_max_bytes = 10\n[[private_name]]\nname = "x"\n')
    with pytest.raises(pb.ConfigurationError, match="rules"):
        pb.parse_config('[blob_size]\ndefault_max_bytes = 10\n[[exempt]]\nrules = ["nope"]\n' + good)
    with pytest.raises(pb.ConfigurationError, match="unknown key"):
        pb.parse_config("[blob_size]\ndefault_max_bytes = 10\nmax = 3\n")
    with pytest.raises(pb.ConfigurationError, match="default_max_bytes"):
        pb.parse_config("[blob_size]\n")


def test_shipped_config_parses() -> None:
    config = pb.parse_config(pb.CONFIG.read_text(encoding="utf-8"))
    assert config.default_max_bytes > 0 and all(e.rules for e in config.exemptions)
    assert len(config.private_names) >= 3


def test_main_exit_codes(git_repo, tmp_path, capsys) -> None:
    config = tmp_path / "rules.toml"
    config.write_text("[blob_size]\ndefault_max_bytes = 100\n")
    assert pb.main(["--root", str(git_repo({"a.txt": "fine\n"})), "--config", str(config)]) == 0
    (tmp_path / "repo" / "b.txt").write_text(VIOLATIONS["personal-mail"])
    assert pb.main(["--root", str(git_repo({})), "--config", str(config)]) == pb.EXIT_FINDINGS
    config.write_text("[blob_size]\n")
    assert pb.main(["--root", str(tmp_path / "repo"), "--config", str(config)]) == pb.EXIT_CONFIG
    assert "personal-mail" in capsys.readouterr().out
