# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""release.toml is the only place that holds the release pins (P1.04)."""
from __future__ import annotations

import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from rby1_sim import release
from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError

REPO = Path(__file__).resolve().parents[1]
# The format tests edit a frozen schema 1.0 file; the tests of the checkout read its live release.toml, whose pins a
# release bump (tools/ci/hub_bump.py) changes.
FIXTURE = Path(__file__).resolve().parent / "fixtures" / "release-1.0.toml"
FIXTURE_DEFAULT_DIGEST = "sha256:cefc623416196be6489da91f47bc0090859a890eb2a64b9061027822b20b6625"
DEFAULT_DIGEST = release.load(REPO).default_image.digest
OTHER_DIGEST = "sha256:" + "0" * 64


@pytest.fixture
def repo_copy(tmp_path: Path) -> Path:
    """The files release.py reads and writes, without assets/ (68 MB)."""
    for relative in (release.RELEASE_FILE, release.RELEASE_ENV, release.README):
        (tmp_path / relative).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(REPO / relative, tmp_path / relative)
    return tmp_path


def replace_in(path: Path, old: str, new: str) -> None:
    text = path.read_text(encoding="utf-8")
    assert old in text
    path.write_text(text.replace(old, new, 1), encoding="utf-8")


def stale_files(root: Path) -> list[str]:
    return [problem.split(":", 1)[0] for problem in release.check(root, assets=False)]


def test_checked_in_files_agree_with_release_toml() -> None:
    assert release.check(REPO) == []


def test_release_pins() -> None:
    pins = release.parse(FIXTURE.read_text(encoding="utf-8"))
    assert (pins.core.version, pins.sdk.version, pins.isaac.version) == ("0.12.0", "0.10.2", "6.2.0")
    assert [image.key for image in pins.images] == ["a_1.2", "m_1.2", "m_1.3"]
    assert pins.default_image.pinned_ref == (
        f"rainbowroboticsofficial/rby1-sim-isaac:0.12.0-a_v1.2-isaac6.2.0@{FIXTURE_DEFAULT_DIGEST}")
    assert {pins.repo_tag_for(image.tag) for image in pins.images} == {"v0.12.0-isaac6.2.0"}


def test_the_checkout_pins_every_image_by_digest_with_a_repository_tag() -> None:
    pins = release.load(REPO)
    assert pins.default_image in pins.images
    for image in pins.images:
        assert image.pinned_ref == f"{image.ref}@{image.digest}"
        assert pins.repo_tag_for(image.tag), image.key


def test_the_sdk_extra_pins_the_release_sdk() -> None:
    pyproject = (REPO / "pyproject.toml").read_text(encoding="utf-8")
    pins = re.findall(r'"rby1-sdk==([^"]+)"', pyproject)
    assert pins == [release.load(REPO).sdk.version]


@pytest.mark.parametrize("edited", [release.RELEASE_FILE, str(release.RELEASE_ENV), str(release.README)])
def test_a_digest_edited_in_one_place_only_fails(repo_copy: Path, edited: str) -> None:
    replace_in(repo_copy / edited, DEFAULT_DIGEST, OTHER_DIGEST)
    stale = stale_files(repo_copy)
    if edited == release.RELEASE_FILE:
        assert stale == [str(release.RELEASE_ENV), str(release.README)]
    else:
        assert stale == [edited]


def test_write_regenerates_the_derived_files(repo_copy: Path) -> None:
    replace_in(repo_copy / release.RELEASE_FILE, DEFAULT_DIGEST, OTHER_DIGEST)
    assert release.write(repo_copy) == [release.RELEASE_ENV, release.README]
    assert stale_files(repo_copy) == []
    assert OTHER_DIGEST in (repo_copy / release.RELEASE_ENV).read_text()
    assert release.write(repo_copy) == []


def test_readme_outside_the_generated_block_is_kept(repo_copy: Path) -> None:
    readme = repo_copy / release.README
    before = readme.read_text()
    replace_in(repo_copy / release.RELEASE_FILE, DEFAULT_DIGEST, OTHER_DIGEST)
    release.write(repo_copy)
    after = readme.read_text()
    begin, end = release.README_BEGIN, release.README_END
    assert before[:before.index(begin)] == after[:after.index(begin)]
    assert before[before.index(end):] == after[after.index(end):]


@pytest.fixture
def assets_copy(tmp_path: Path) -> Path:
    """assets/ with the shipped gripper and the flat forwarding files copied and the layered robots linked."""
    for gripper_dir in ("grippers", "gripper"):  # the P5.06 folder and its forwarding files at the old paths
        shutil.copytree(REPO / "assets" / gripper_dir / "rb_gripper", tmp_path / gripper_dir / "rb_gripper")
    for name in ("model_v_1_2_a.usd", "model_v_1_2_m.usd", "model_v_1_3_m.usd"):
        shutil.copy(REPO / "assets" / name, tmp_path / name)
    (tmp_path / "robots").symlink_to(REPO / "assets" / "robots")
    return tmp_path


def test_user_grippers_are_not_release_assets(assets_copy: Path) -> None:
    # README: users put their own gripper USDs in assets/gripper/<name>/ (gitignored)
    user_gripper = assets_copy / "gripper" / "custom_gripper"
    (user_gripper / "parts").mkdir(parents=True)
    (user_gripper / "custom_gripper_left.usd").write_bytes(b"#usda 1.0\n")
    (user_gripper / "parts" / "finger.usd").write_bytes(b"#usda 1.0\n")
    assert release.asset_problems(release.load(REPO), assets_copy) == []


def test_an_edited_asset_fails(assets_copy: Path) -> None:
    tmp_path = assets_copy
    pins = release.load(REPO)
    assert release.asset_problems(pins, tmp_path) == []
    (tmp_path / "grippers" / "rb_gripper" / "isaac" / "rb_gripper_left.usd").write_bytes(b"#usda 1.0\n")
    (tmp_path / "gripper" / "rb_gripper" / "rb_gripper_right.usd").write_bytes(b"#usda 1.0\n")
    (tmp_path / "extra.usd").write_bytes(b"")
    assert release.asset_problems(pins, tmp_path) == [
        "assets/extra.usd: not listed in [assets]",
        "assets/gripper/rb_gripper/rb_gripper_right.usd: sha256 differs from [assets]",
        "assets/grippers/rb_gripper/isaac/rb_gripper_left.usd: sha256 differs from [assets]",
    ]


def test_an_edited_robot_layer_fails(tmp_path: Path) -> None:
    """Each layer of a layered robot (P5.04) is pinned: a hand edit of urdf.usda shows in release --check too."""
    for gripper_dir in ("grippers", "gripper"):  # the P5.06 folder and its forwarding files at the old paths
        shutil.copytree(REPO / "assets" / gripper_dir / "rb_gripper", tmp_path / gripper_dir / "rb_gripper")
    for path in (REPO / "assets").glob("*.usd"):
        shutil.copy(path, tmp_path / path.name)
    edited = Path("robots/a/1.2/isaac/urdf.usda")
    for path in (REPO / "assets" / "robots").rglob("*"):
        relative = path.relative_to(REPO / "assets")
        target = tmp_path / relative
        if path.is_dir():
            target.mkdir(parents=True, exist_ok=True)
            continue
        target.parent.mkdir(parents=True, exist_ok=True)  # files of robots/ itself come before any directory
        if relative == edited:
            target.write_text(path.read_text().replace("physics:mass = ", "physics:mass = 1", 1))
        else:
            target.symlink_to(path)
    assert release.asset_problems(release.load(REPO), tmp_path) == [f"assets/{edited.as_posix()}: sha256 differs "
                                                                     "from [assets]"]


def test_release_env_holds_the_pins_and_the_launch_scripts_none() -> None:
    script = 'source docker/release.env && printf "%s\\n" "${RELEASE_DEFAULT_IMAGE}" ${RELEASE_IMAGES}'
    result = subprocess.run(["bash", "-c", script], cwd=REPO, capture_output=True, text=True, check=True)
    pins = release.load(REPO)
    assert result.stdout.split() == [pins.default_image.pinned_ref, *(image.pinned_ref for image in pins.images)]
    # no pin of their own: every image reference in the launch scripts is a comment or an example
    for script_name in ("run.sh", "run_sdk.sh"):
        for line in (REPO / "docker" / script_name).read_text().splitlines():
            assert line.lstrip().startswith("#") or not re.search(r"rby1-sim-isaac:\d|sha256:[0-9a-f]", line), line


def toml_with(replacements: dict[str, str]) -> str:
    text = FIXTURE.read_text(encoding="utf-8")
    for old, new in replacements.items():
        assert old in text
        text = text.replace(old, new, 1)
    return text


@pytest.mark.parametrize("replacements, error, exit_code", [
    ({'schema_version = "1.0"': 'schema_version = "2.0"'}, MismatchError, ExitCode.MISMATCH),
    ({'schema_version = "1.0"': 'schema_version = "1.2"'}, MismatchError, ExitCode.MISMATCH),
    ({'[isaac]\nversion = "6.2.0"': '[isaac]\nversion = "6.2.0"\nbuild = "x"'}, ConfigError, ExitCode.CONFIG),
    ({FIXTURE_DEFAULT_DIGEST: "sha256:cefc"}, ConfigError, ExitCode.CONFIG),
    ({'default = "a_1.2"': 'default = "a_1.3"'}, ConfigError, ExitCode.CONFIG),
    ({'robot = "a"\nversion = "1.2"': 'robot = "m"\nversion = "1.2"'}, ConfigError, ExitCode.CONFIG),
    ({'"0.12.0-isaac6.2.0" = "v0.12.0-isaac6.2.0", ': ""}, ConfigError, ExitCode.CONFIG),
    ({'unsupported = "use a 6.x image"': 'note = "x"'}, ConfigError, ExitCode.CONFIG),
    # a pinned image takes its repository tag from one place only, in the form DEC-13 gives it
    ({'label = "built-in gripper"\n': 'label = "built-in gripper"\nrepo_tag = "sim-v1.0.0"\n'},
     ConfigError, ExitCode.CONFIG),
    ({'"0.11.0-isaac6.2.0" = "v0.11.0-isaac6.2.0"': '"0.11.0-isaac6.2.0" = "sim-v1.0.0"'},
     ConfigError, ExitCode.CONFIG),
])
def test_invalid_release_toml_is_refused(replacements: dict[str, str], error: type, exit_code: ExitCode) -> None:
    with pytest.raises(error) as raised:
        release.parse(toml_with(replacements))
    assert raised.value.exit_code == exit_code


def with_next_release_image(repo_tag_line: str) -> str:
    """release.toml plus an image of a release cut after release.toml existed (core 0.13.0, M v1.4)."""
    image = (
        "[[images.isaac]]\n"
        'robot = "m"\n'
        'version = "1.4"\n'
        'ref = "rainbowroboticsofficial/rby1-sim-isaac:0.13.0-m_v1.4-isaac6.2.0"\n'
        f'digest = "sha256:{"1" * 64}"\n'
        f"{repo_tag_line}\n"
    )
    return toml_with({"# sha256 of every USD": image + "# sha256 of every USD"})


def test_an_image_released_with_release_toml_names_its_sim_v_tag() -> None:
    # DEC-13: the next release pins its images to its own sim-vX.Y.Z tag without touching [legacy]
    pins = release.parse(with_next_release_image('repo_tag = "sim-v1.0.0"'))
    new_image = pins.images[-1]
    assert (new_image.key, new_image.repo_tag) == ("m_1.4", "sim-v1.0.0")
    assert pins.repo_tag_for(new_image.tag) == "sim-v1.0.0"
    assert pins.repo_tag_for("0.12.0-a_v1.2-isaac6.2.0") == "v0.12.0-isaac6.2.0"
    assert "| `0.13.0-m_v1.4-isaac6.2.0` | `sim-v1.0.0` |" in release.render_supported_images(pins)


@pytest.mark.parametrize("repo_tag_line, message", [
    ("", "needs repo_tag"),
    ('repo_tag = "v1.0.0"', "'repo_tag' must be a string matching"),
    ('repo_tag = "sim-v1.0"', "'repo_tag' must be a string matching"),
])
def test_a_new_image_needs_a_dec13_repository_tag(repo_tag_line: str, message: str) -> None:
    with pytest.raises(ConfigError, match=message):
        release.parse(with_next_release_image(repo_tag_line))


def test_cli_check_exit_codes(repo_copy: Path) -> None:
    command = [sys.executable, "-m", "rby1_sim.release", "--check", "--root", str(repo_copy)]
    env = {"PYTHONPATH": str(REPO / "src")}
    (repo_copy / "assets").symlink_to(REPO / "assets")
    assert subprocess.run(command, env=env, capture_output=True, check=False).returncode == 0
    replace_in(repo_copy / release.RELEASE_ENV, DEFAULT_DIGEST, OTHER_DIGEST)
    result = subprocess.run(command, env=env, capture_output=True, text=True, check=False)
    assert result.returncode == ExitCode.CONFIG and "docker/release.env: out of date" in result.stderr


# ------------------------------------------------------------------
# Schema 1.1: labelled images (P3.07)
# ------------------------------------------------------------------

CORE_IMAGE = "example/rby1-sim:0.13.0-m_v1.3@sha256:" + "a" * 64
CONTROL_SHA256 = "b" * 64
M13_ENTRY = 'label = "built-in gripper"\n'


def labelled_toml(schema: str = "1.1", extra: str = f'core_image = "{CORE_IMAGE}"\ncontrol_sha256 = "{CONTROL_SHA256}"\n'
                  ) -> str:
    return toml_with({'schema_version = "1.0"': f'schema_version = "{schema}"', M13_ENTRY: M13_ENTRY + extra})


def test_a_1_0_file_is_read_by_the_1_1_reader() -> None:
    pins = release.parse(FIXTURE.read_text(encoding="utf-8"))
    assert pins.schema_version == "1.0"
    assert not any(image.labelled for image in pins.images)


def test_a_labelled_image_carries_its_core_pins() -> None:
    pins = release.parse(labelled_toml())
    m13 = next(image for image in pins.images if image.key == "m_1.3")
    assert (m13.labelled, m13.core_image, m13.control_sha256) == (True, CORE_IMAGE, CONTROL_SHA256)
    assert not next(image for image in pins.images if image.key == "a_1.2").labelled


def test_the_readme_digest_table_names_the_core_image_of_labelled_images() -> None:
    table = release.render_supported_images(release.parse(labelled_toml()))
    assert "| Image | Digest | Core image |" in table
    assert f"`{CORE_IMAGE}`" in table


@pytest.mark.parametrize("schema, extra", [
    ("1.0", f'core_image = "{CORE_IMAGE}"\n'),  # a 1.1 key in a file that says 1.0
    ("1.1", 'core_image = "example/rby1-sim:0.13.0-m_v1.3"\n'),  # not by digest
    ("1.1", f'core_image = "{CORE_IMAGE}"\ncontrol_sha256 = "sha256:{CONTROL_SHA256}"\n'),  # Core writes bare hex
    ("1.1", f'control_sha256 = "{CONTROL_SHA256}"\n'),  # control pins without the Core image they describe
])
def test_invalid_labelled_image_pins_are_refused(schema: str, extra: str) -> None:
    with pytest.raises(ConfigError):
        release.parse(labelled_toml(schema, extra))
