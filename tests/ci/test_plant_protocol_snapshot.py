# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""tools/ci/plant_protocol_snapshot.py: the vendored plant protocol stays byte-identical to Core's directory."""
from __future__ import annotations

import shutil
from pathlib import Path

import plant_protocol_snapshot as snap
import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture
def repo(tmp_path: Path) -> Path:
    """A root with a copy of this repository's snapshot."""
    shutil.copytree(REPO_ROOT / snap.SNAPSHOT_DIR, tmp_path / snap.SNAPSHOT_DIR)
    return tmp_path


def source_copy(repo: Path, tmp_path: Path) -> Path:
    source = tmp_path / "core-sim-protocol"
    source.mkdir()
    for name in snap.SHIPPED_FILES:
        shutil.copy2(repo / snap.SNAPSHOT_DIR / name, source / name)
    return source


def test_the_committed_snapshot_passes_check() -> None:
    assert snap.main(["check"]) == 0


def test_an_edited_file_fails_check_with_exit_4(repo: Path, capsys) -> None:
    path = repo / snap.SNAPSHOT_DIR / "plant_protocol.py"
    path.write_bytes(path.read_bytes() + b"\n")
    assert snap.main(["--root", str(repo), "check"]) == 4
    assert "plant_protocol.py: does not match its pin" in capsys.readouterr().err


def test_a_foreign_file_in_the_snapshot_fails_check(repo: Path, capsys) -> None:
    (repo / snap.SNAPSHOT_DIR / "notes.txt").write_text("x")
    assert snap.main(["--root", str(repo), "check"]) == 4
    assert "notes.txt: not part of the snapshot" in capsys.readouterr().err


def test_compare_with_an_identical_directory_passes(repo: Path, tmp_path: Path) -> None:
    assert snap.main(["--root", str(repo), "compare", "--dir", str(source_copy(repo, tmp_path))]) == 0


def test_compare_names_every_difference(repo: Path, tmp_path: Path, capsys) -> None:
    source = source_copy(repo, tmp_path)
    (source / "PLANT_PROTOCOL.md").write_text("changed")
    (source / "generate_vectors.py").unlink()
    (source / "new_tool.py").write_text("")
    assert snap.main(["--root", str(repo), "compare", "--dir", str(source)]) == 4
    err = capsys.readouterr().err
    assert "PLANT_PROTOCOL.md: differs" in err and "generate_vectors.py: missing in the source" in err
    assert "new_tool.py: in the source but not in the snapshot" in err


def test_update_rewrites_files_and_pins_then_check_passes(repo: Path, tmp_path: Path) -> None:
    source = source_copy(repo, tmp_path)
    generator = source / "generate_vectors.py"
    generator.write_bytes(generator.read_bytes() + b"# a later generator\n")
    assert snap.main(["--root", str(repo), "update", "--dir", str(source), "--source", "core test"]) == 0
    manifest = snap.load_manifest(repo / snap.SNAPSHOT_DIR)
    assert manifest.source == "core test" and manifest.license == "Apache-2.0"
    assert manifest.files["generate_vectors.py"] == snap.sha256_of(generator.read_bytes())
    assert snap.main(["--root", str(repo), "check"]) == 0


def test_check_runs_the_vendored_vector_checker(repo: Path, tmp_path: Path, capsys) -> None:
    """A snapshot whose spec and vectors disagree is refused even when every pin holds."""
    source = source_copy(repo, tmp_path)
    (source / "PLANT_PROTOCOL.md").write_bytes(b"# a spec without the byte tables\n")
    assert snap.main(["--root", str(repo), "update", "--dir", str(source), "--source", "core test"]) == 0
    assert snap.main(["--root", str(repo), "check"]) == 4
    assert "validate_vectors.py exit" in capsys.readouterr().err


def test_missing_source_is_an_environment_error(repo: Path, tmp_path: Path) -> None:
    assert snap.main(["--root", str(repo), "compare", "--dir", str(tmp_path / "nope")]) == 3


def test_usage_errors_exit_2() -> None:
    assert snap.main(["compare"]) == 2
