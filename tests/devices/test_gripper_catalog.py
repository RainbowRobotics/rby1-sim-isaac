# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Where a gripper comes from (P3.12b): --gripper-dir, the rby1_sim.devices entry points, assets/gripper."""
from __future__ import annotations

import importlib.metadata as metadata
import re
import textwrap
from pathlib import Path

import pytest

from rby1_sim.common.errors import ConfigError
from rby1_sim.devices import gripper_catalog
from rby1_sim.devices.gripper_catalog import GripperOrigin, locate_gripper

REPO = Path(__file__).resolve().parents[2]


def _gripper_folder(parent: Path, name: str) -> Path:
    """A folder in the layout of assets/gripper/<name>/ (contents are placeholders)."""
    folder = parent / name
    folder.mkdir(parents=True)
    for file_name in ("gripper.json", f"{name}_left.usd", f"{name}_right.usd"):
        (folder / file_name).write_text("{}\n", encoding="utf-8")
    return folder


def _entry_point(name: str, value: str) -> metadata.EntryPoint:
    return metadata.EntryPoint(name=name, value=value, group=gripper_catalog.ENTRY_POINT_GROUP)


@pytest.fixture
def plugin(tmp_path, monkeypatch):
    """A plugin module on sys.path whose entry points provide grippers."""
    def make(module: str, body: str) -> None:
        (tmp_path / "plugins").mkdir(exist_ok=True)
        (tmp_path / "plugins" / f"{module}.py").write_text(textwrap.dedent(body), encoding="utf-8")
    monkeypatch.syspath_prepend(str(tmp_path / "plugins"))
    return make


def test_the_shipped_gripper_comes_from_assets(tmp_path) -> None:
    asset = locate_gripper("rb_gripper", entry_points=[])
    assert (asset.origin, asset.directory) == (GripperOrigin.SHIPPED, REPO / "assets" / "grippers" / "rb_gripper")
    assert asset.missing_files() == [] and asset.deprecation is None


def test_an_old_layout_user_gripper_still_loads_with_a_deprecation(tmp_path) -> None:
    folder = _gripper_folder(tmp_path / "assets" / "gripper", "my_hand")
    asset = locate_gripper("my_hand", assets_dir=tmp_path / "assets", entry_points=[])
    assert (asset.origin, asset.directory, asset.missing_files()) == (GripperOrigin.LEGACY_ASSETS, folder, [])
    assert gripper_catalog.LEGACY_LAYOUT_REMOVED_IN in asset.deprecation
    assert f"--gripper-dir {folder.parent}" in asset.deprecation


def test_gripper_dir_wins_over_entry_points_and_assets(tmp_path, plugin) -> None:
    own = _gripper_folder(tmp_path / "mine", "rb_gripper")
    plugin("hands", f"""
        from rby1_sim.devices.gripper_catalog import GripperDevice
        DEVICE = GripperDevice(asset_dir={str(tmp_path / 'elsewhere')!r})
    """)
    entries = [_entry_point("rb_gripper", "hands:DEVICE")]
    asset = locate_gripper("rb_gripper", gripper_dir=tmp_path / "mine", entry_points=entries)
    assert (asset.origin, asset.directory) == (GripperOrigin.GRIPPER_DIR, own)
    # A gripper-dir without the name falls through to the next place.
    assert locate_gripper("rb_gripper", gripper_dir=tmp_path, entry_points=[]).origin is GripperOrigin.SHIPPED


def test_an_entry_point_provides_a_device_or_a_callable(tmp_path, plugin) -> None:
    folder = _gripper_folder(tmp_path, "soft_hand")
    plugin("soft", f"""
        from rby1_sim.devices.gripper_catalog import GripperDevice
        from rby1_sim.devices.gripper_servers import RbGripperServer
        def device():
            return GripperDevice(asset_dir={str(folder)!r}, server=RbGripperServer)
        DEVICE = GripperDevice(asset_dir={str(folder)!r})
    """)
    by_callable = locate_gripper("soft_hand", entry_points=[_entry_point("soft_hand", "soft:device")])
    assert (by_callable.origin, by_callable.directory) == (GripperOrigin.ENTRY_POINT, folder)
    assert by_callable.server_factory is not None and by_callable.detail == "soft:device"
    by_object = locate_gripper("soft_hand", entry_points=[_entry_point("soft_hand", "soft:DEVICE")])
    assert by_object.server_factory is None


@pytest.mark.parametrize(("module", "body", "message"), [
    ("broken_import", "raise ImportError('missing dependency')", "failed to load: ImportError: missing dependency"),
    ("broken_type", "DEVICE = 42", "must provide a rby1_sim.devices.gripper_catalog.GripperDevice"),
    ("broken_dir", "from rby1_sim.devices.gripper_catalog import GripperDevice\n"
                   "DEVICE = GripperDevice(asset_dir='/nonexistent')", "is not a directory"),
])
def test_a_broken_entry_point_is_a_config_error(plugin, module: str, body: str, message: str) -> None:
    plugin(module, body)
    with pytest.raises(ConfigError, match=re.escape(message)):
        locate_gripper("broken_hand", entry_points=[_entry_point("broken_hand", f"{module}:DEVICE")])


def test_two_entry_points_for_one_name_are_refused() -> None:
    entries = [_entry_point("dup", "a:DEVICE"), _entry_point("dup", "b:DEVICE")]
    with pytest.raises(ConfigError, match="more than one entry point"):
        locate_gripper("dup", entry_points=entries)


def test_a_missing_gripper_names_every_place_searched(tmp_path) -> None:
    with pytest.raises(ConfigError) as caught:
        locate_gripper("nowhere", gripper_dir=tmp_path, assets_dir=tmp_path / "assets", entry_points=[])
    message = str(caught.value)
    for place in (str(tmp_path / "nowhere"), "entry point 'nowhere'", str(tmp_path / "assets" / "gripper")):
        assert place in message


def test_gripper_dir_must_be_a_directory(tmp_path) -> None:
    with pytest.raises(ConfigError, match="is not a directory"):
        locate_gripper("rb_gripper", gripper_dir=tmp_path / "absent", entry_points=[])
