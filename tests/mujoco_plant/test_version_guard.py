# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""MuJoCo version guard (P4.06, DEC-11): the plant's mujoco is the one built into Core."""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest
from mujoco_fixtures import DUMP_CASES, REPO_ROOT, core_dump

from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError
from rby1_sim.mujoco import mjcf, version

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib


def core_dir(tmp_path: Path, build_info: dict | None, libraries: tuple[str, ...] = ("libmujoco.so.3.2.0",)) -> Path:
    """A Core ``<exe_dir>`` as an image installs it: build_info.json and the MuJoCo library next to app_main."""
    if build_info is not None:
        (tmp_path / "build_info.json").write_text(json.dumps(build_info), encoding="utf-8")
    for name in libraries:
        (tmp_path / name).write_bytes(b"")
    (tmp_path / "app_main").write_bytes(b"")
    return tmp_path


BUILD_INFO_1_0 = {"schema": "rby1.core.build_info", "schema_version": "1.0", "robot": "m", "model_version": "1.3"}


def test_pin_is_the_version_built_into_core() -> None:
    assert version.MUJOCO_VERSION == "3.2.0"


def test_mujoco_extra_pins_the_same_version() -> None:
    project = tomllib.loads((REPO_ROOT / "pyproject.toml").read_text(encoding="utf-8"))["project"]
    pins = [spec for spec in project["optional-dependencies"]["mujoco"] if spec.startswith("mujoco")]
    assert len(pins) == 1
    assert re.fullmatch(rf"mujoco=={re.escape(version.MUJOCO_VERSION)}(;.*)?", pins[0].replace(" ", ""))


@pytest.mark.parametrize("model", mjcf.core_variants(), ids=str)
def test_core_ran_the_pinned_version(model) -> None:
    # The MuJoCo that Core's app_main reported at run time (mj_versionString) in every reference dump.
    assert {core_dump(model, case)["mujoco_version"] for case in DUMP_CASES} == {version.MUJOCO_VERSION}


def test_installed_plant_mujoco_is_the_pin(mujoco, tmp_path: Path) -> None:
    # The CI guard: the mujoco job installs the extra, so a pin that drifted from Core's version fails here.
    assert version.plant_mujoco_version() == mujoco.__version__ == version.MUJOCO_VERSION
    assert version.check_plant_mujoco(core_dir(tmp_path, BUILD_INFO_1_0)) == version.MUJOCO_VERSION


def test_core_version_from_the_library_next_to_app_main(tmp_path: Path) -> None:
    # rby1.core.build_info 1.0 has no MuJoCo key: the installed library names the version.
    assert version.core_mujoco_version(core_dir(tmp_path, BUILD_INFO_1_0)) == "3.2.0"


def test_core_version_from_build_info_wins(tmp_path: Path) -> None:
    info = {**BUILD_INFO_1_0, "schema_version": "1.1", version.BUILD_INFO_VERSION_KEY: "3.3.7"}
    assert version.core_mujoco_version(core_dir(tmp_path, info)) == "3.3.7"


def test_core_build_info_1_1_as_core_writes_it(tmp_path: Path) -> None:
    # Key order and neighbours of Core's own document (mujoco_version right after sdk_commit). The library next to
    # app_main is named for another version: build info names what app_main loads, so it wins over a file name.
    info = {"schema": "rby1.core.build_info", "schema_version": "1.1", "robot": "m", "model_version": "1.3",
            "robot_name": "rby1m", "core_version": "0.12.0", "core_commit": "0" * 40, "sdk_version": "0.10.2",
            "sdk_commit": "1" * 7, "mujoco_version": "3.2.0", "modes": ["sim", "new", "hw", "isaac"],
            "control_json": {"file": "sim/control/m_1.3.json", "file_sha256": "2" * 64}}
    directory = core_dir(tmp_path, info, ("libmujoco.so.3.3.0",))
    assert version.core_mujoco_version(directory) == "3.2.0"
    assert version.check_plant_mujoco(directory, plant_version="3.2.0") == "3.2.0"


@pytest.mark.parametrize("declared", [None, ""], ids=["null", "empty"])
def test_core_build_info_1_1_without_a_version_falls_back_to_the_library(tmp_path: Path, declared) -> None:
    # Core writes null when it has no version text (TextOrNull); the library name still tells it.
    info = {**BUILD_INFO_1_0, "schema_version": "1.1", version.BUILD_INFO_VERSION_KEY: declared}
    assert version.core_mujoco_version(core_dir(tmp_path, info)) == "3.2.0"


def test_plant_of_another_version_is_a_mismatch(tmp_path: Path) -> None:
    with pytest.raises(MismatchError, match=r"runs mujoco 4\.1\.0, but the rby1 Core .* MuJoCo 3\.2\.0") as raised:
        version.check_plant_mujoco(core_dir(tmp_path, BUILD_INFO_1_0), plant_version="4.1.0")
    assert raised.value.exit_code == ExitCode.MISMATCH
    assert "mujoco==3.2.0" in str(raised.value)


def test_matching_plant_passes(tmp_path: Path) -> None:
    assert version.check_plant_mujoco(core_dir(tmp_path, BUILD_INFO_1_0), plant_version="3.2.0") == "3.2.0"


def test_no_build_info_is_a_mismatch(tmp_path: Path) -> None:
    with pytest.raises(MismatchError, match="no rby1 Core with build info"):
        version.core_mujoco_version(core_dir(tmp_path, None))


def test_unreadable_build_info_is_a_configuration_error(tmp_path: Path) -> None:
    (tmp_path / "build_info.json").write_text("{not json", encoding="utf-8")
    with pytest.raises(ConfigError, match="cannot read"):
        version.core_mujoco_version(tmp_path)


@pytest.mark.parametrize("libraries", [(), ("libmujoco.so.3.2.0", "libmujoco.so.3.3.0")], ids=["none", "two"])
def test_no_single_library_is_a_mismatch(tmp_path: Path, libraries: tuple[str, ...]) -> None:
    with pytest.raises(MismatchError, match="cannot tell the MuJoCo version"):
        version.core_mujoco_version(core_dir(tmp_path, BUILD_INFO_1_0, libraries))


def test_missing_plant_mujoco_is_a_configuration_error(monkeypatch) -> None:
    monkeypatch.setitem(sys.modules, "mujoco", None)
    with pytest.raises(ConfigError, match=r"install rby1-sim\[mujoco\]"):
        version.plant_mujoco_version()


def test_missing_plant_mujoco_on_a_python_without_wheels_names_the_limit(monkeypatch) -> None:
    monkeypatch.setitem(sys.modules, "mujoco", None)
    # A stand-in for version's sys only, so pytest itself keeps the real interpreter version.
    monkeypatch.setattr(version, "sys", SimpleNamespace(version_info=(3, 13, 0, "final", 0)))
    with pytest.raises(ConfigError, match=r"wheels for Python 3\.10-3\.12 only and this is Python 3\.13"):
        version.plant_mujoco_version()


def test_a_namespace_package_named_mujoco_is_not_the_plant_mujoco(monkeypatch, tmp_path: Path) -> None:
    # What the unit job without the extra imported when tests/ held a directory named mujoco (review F1).
    (tmp_path / "mujoco").mkdir()
    monkeypatch.setitem(sys.modules, "mujoco", None)  # records the entry, so the namespace module is undone too
    monkeypatch.delitem(sys.modules, "mujoco")
    # An installed mujoco would win over a namespace portion wherever it sits on the path, so the package dirs go.
    no_packages = [entry for entry in sys.path if not entry.endswith(("site-packages", "dist-packages"))]
    monkeypatch.setattr(sys, "path", [str(tmp_path), *no_packages])
    with pytest.raises(ConfigError, match="not the MuJoCo package"):
        version.plant_mujoco_version()


def test_no_test_directory_shadows_the_mujoco_package() -> None:
    # pytest puts tests/ on sys.path, so tests/mujoco would import as mujoco where the package is not installed.
    assert not (REPO_ROOT / "tests" / "mujoco").exists()


# --- the library the binding runs (F1 of the P4.05 review: Core's libmujoco next to app_main has the same name) ---

def maps_file(tmp_path: Path, *paths: Path) -> Path:
    """A /proc/<pid>/maps with one mapping per path (the format the kernel writes)."""
    lines = [f"7f00000{index}000-7f00000{index}fff r-xp 00000000 08:02 {index} {path}"
             for index, path in enumerate(paths)]
    maps = tmp_path / "maps"
    maps.write_text("\n".join([*lines, "7ffd0000-7ffd1000 rw-p 00000000 00:00 0 [stack]"]) + "\n", encoding="utf-8")
    return maps


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="reads /proc/self/maps")
def test_this_process_runs_the_wheel_s_library(mujoco) -> None:
    library = version.check_plant_mujoco_library()
    assert library.resolve().is_relative_to(Path(mujoco.__file__).resolve().parent)


def test_core_s_library_in_the_plant_exits_4(mujoco, tmp_path) -> None:
    core_library = tmp_path / "core" / "app" / "libmujoco.so.3.2.0"  # what LD_LIBRARY_PATH=<exe_dir> loads
    with pytest.raises(MismatchError, match="unset LD_LIBRARY_PATH") as raised:
        version.check_plant_mujoco_library(maps_file(tmp_path, core_library))
    assert raised.value.exit_code == ExitCode.MISMATCH and str(core_library) in str(raised.value)


def test_no_library_mapped_exits_4(mujoco, tmp_path) -> None:
    with pytest.raises(MismatchError, match="it runs none"):
        version.check_plant_mujoco_library(maps_file(tmp_path))


def test_the_wheel_s_library_from_a_fake_map_is_accepted(mujoco, tmp_path) -> None:
    wheel_library = Path(mujoco.__file__).resolve().parent / "libmujoco.so.3.2.0"
    assert version.check_plant_mujoco_library(maps_file(tmp_path, wheel_library)) == wheel_library
