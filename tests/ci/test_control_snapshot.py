# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""tools/ci/control_snapshot.py: the vendored control JSON contract stays a byte-identical snapshot of Core's."""
from __future__ import annotations

import json
import shutil
from pathlib import Path

import control_snapshot as cs
import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
SCHEMA_NAME = "rby1.sim.control.v1.schema.json"


def test_this_checkout_matches_its_snapshot(capsys):
    assert cs.main([]) == 0
    assert "vendored files match" in capsys.readouterr().out


def make_core(root: Path, *, schema: str = '{"s": 1}', fixtures: dict[str, str] | None = None) -> Path:
    control = root / "core" / "sim" / "control"
    (control / "schema").mkdir(parents=True)
    (control / "schema" / SCHEMA_NAME).write_text(schema)
    for name, text in (fixtures or {"manifest.json": "{}", "valid/a.json": "{}"}).items():
        path = control / "tests" / "fixtures" / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    return root


@pytest.fixture
def repo(tmp_path: Path) -> Path:
    """A checkout with a snapshot taken from a fake Core checkout."""
    root = tmp_path / "repo"
    (root / "tools" / "ci").mkdir(parents=True)
    (root / cs.SNAPSHOT_LIST).write_text(json.dumps({"contract": "rby1.sim.control", "files": []}))
    make_core(tmp_path / "core")
    assert cs.main(["--root", str(root), "--update", "--source", str(tmp_path / "core"), "--commit", "abc"]) == 0
    return root


def test_update_copies_schema_and_fixtures(repo, tmp_path):
    listing = json.loads((repo / cs.SNAPSHOT_LIST).read_text())
    assert listing["source_commit"] == "abc"
    assert {entry["path"] for entry in listing["files"]} == {
        f"{cs.SCHEMA_TARGET}/{SCHEMA_NAME}", f"{cs.FIXTURES_TARGET}/manifest.json", f"{cs.FIXTURES_TARGET}/valid/a.json"}
    assert cs.main(["--root", str(repo), "--source", str(tmp_path / "core")]) == 0


def test_edited_vendored_file_fails(repo, capsys):
    (repo / cs.FIXTURES_TARGET / "valid" / "a.json").write_text('{"edited": true}')
    assert cs.main(["--root", str(repo)]) == cs.EXIT_DIFFERENT
    assert "valid/a.json: changed" in capsys.readouterr().err


def test_missing_and_unlisted_files_fail(repo, capsys):
    (repo / cs.FIXTURES_TARGET / "manifest.json").unlink()
    (repo / cs.FIXTURES_TARGET / "valid" / "new.json").write_text("{}")
    assert cs.main(["--root", str(repo)]) == cs.EXIT_DIFFERENT
    err = capsys.readouterr().err
    assert "manifest.json: missing" in err and "new.json: not in control_snapshot.json" in err


def test_core_change_is_found(repo, tmp_path, capsys):
    (tmp_path / "core" / "core" / "sim" / "control" / "schema" / SCHEMA_NAME).write_text('{"s": 2}')
    (tmp_path / "core" / "core" / "sim" / "control" / "tests" / "fixtures" / "valid" / "b.json").write_text("{}")
    assert cs.main(["--root", str(repo), "--source", str(tmp_path / "core")]) == cs.EXIT_DIFFERENT
    err = capsys.readouterr().err
    assert f"{SCHEMA_NAME}: differs" in err and "valid/b.json: in" in err


def test_installed_image_dir_compares_the_schema_only(repo, tmp_path):
    installed = tmp_path / "app" / "sim" / "control"
    (installed / "schema").mkdir(parents=True)
    shutil.copy(tmp_path / "core" / "core" / "sim" / "control" / "schema" / SCHEMA_NAME, installed / "schema")
    assert cs.main(["--root", str(repo), "--source", str(installed)]) == 0
    (installed / "schema" / SCHEMA_NAME).write_text("{}")
    assert cs.main(["--root", str(repo), "--source", str(installed)]) == cs.EXIT_DIFFERENT


def test_update_refuses_an_installed_dir_and_bad_sources(repo, tmp_path, capsys):
    installed = tmp_path / "app" / "sim" / "control" / "schema"
    installed.mkdir(parents=True)
    (installed / SCHEMA_NAME).write_text("{}")
    with pytest.raises(SystemExit) as caught:
        cs.main(["--root", str(repo), "--update", "--source", str(installed.parent), "--commit", "x"])
    assert caught.value.code == cs.EXIT_USAGE
    assert cs.main(["--root", str(repo), "--source", str(tmp_path / "nowhere")]) == cs.EXIT_CONFIG
    capsys.readouterr()
