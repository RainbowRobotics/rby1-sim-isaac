# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""tools/ci/sdk_pin.py: the full rby1-sdk commit CI checks out agrees with release.toml."""
from __future__ import annotations

import re
from pathlib import Path

import pytest
import sdk_pin

from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError

REPO_ROOT = Path(__file__).resolve().parents[2]
FULL = "dc2b2c35cfc41f9dc0a2793540e94ec25566e8a1"


def make_root(tmp_path: Path, release_commit: str, tool_commit: str, fetch_commit: str | None = None) -> Path:
    text = (REPO_ROOT / "release.toml").read_text(encoding="utf-8")
    text = re.sub(r'(\[sdk\][^\[]*?commit = )"[0-9a-f]+"', rf'\1"{release_commit}"', text, count=1)
    (tmp_path / "release.toml").write_text(text, encoding="utf-8")
    (tmp_path / "tools").mkdir()
    (tmp_path / "tools" / "sync_urdf_to_usd.py").write_text(f'import pxr\nSDK_COMMIT = "{tool_commit}"\n')
    fetch = tmp_path / sdk_pin.MJCF_FETCH
    fetch.parent.mkdir(parents=True)
    fetch.write_text(f'import mujoco\nSDK_MODELS_COMMIT = "{fetch_commit or tool_commit}"\n')
    return tmp_path


def test_this_checkout_agrees() -> None:
    assert re.fullmatch(r"[0-9a-f]{40}", sdk_pin.full_sdk_commit(REPO_ROOT))


def test_abbreviated_release_pin_resolves_to_the_full_commit(tmp_path: Path) -> None:
    assert sdk_pin.full_sdk_commit(make_root(tmp_path, FULL[:7], FULL)) == FULL


def test_different_commits_are_a_mismatch(tmp_path: Path) -> None:
    with pytest.raises(MismatchError, match="different rby1-sdk commits"):
        sdk_pin.full_sdk_commit(make_root(tmp_path, "abcdef1", FULL))


def test_mjcf_fetch_commit_must_be_the_same(tmp_path: Path) -> None:
    other = "0" * 40
    with pytest.raises(MismatchError, match="SDK_MODELS_COMMIT"):
        sdk_pin.full_sdk_commit(make_root(tmp_path, FULL[:7], FULL, other))


def test_this_checkout_pins_one_commit_in_every_holder() -> None:
    commits = {sdk_pin.module_constant(REPO_ROOT / path, name) for path, name in sdk_pin.FULL_COMMIT_HOLDERS}
    assert commits == {sdk_pin.full_sdk_commit(REPO_ROOT)}


def test_abbreviated_tool_commit_is_refused(tmp_path: Path) -> None:
    with pytest.raises(ConfigError, match="full 40-hex"):
        sdk_pin.full_sdk_commit(make_root(tmp_path, FULL[:7], FULL[:12]))


def test_github_output(tmp_path: Path, monkeypatch, capsys) -> None:
    output = tmp_path / "out"
    monkeypatch.setenv("GITHUB_OUTPUT", str(output))
    assert sdk_pin.main(["--root", str(make_root(tmp_path, FULL[:7], FULL)), "--github-output"]) == 0
    assert output.read_text() == f"commit={FULL}\n" and capsys.readouterr().out == f"{FULL}\n"


def test_mismatch_exits_with_dec08_code(tmp_path: Path) -> None:
    with pytest.raises(SystemExit) as raised:
        sdk_pin.main(["--root", str(make_root(tmp_path, "abcdef1", FULL))])
    assert raised.value.code == ExitCode.MISMATCH
