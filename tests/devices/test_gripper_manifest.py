# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""gripper.json (P5.06, contract rby1.sim.gripper 1.0): the shipped folder, the strict reader, the legacy layout."""
from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from rby1_sim.common.errors import ConfigError, MismatchError
from rby1_sim.devices import gripper_catalog
from rby1_sim.devices.gripper_manifest import LEGACY_VERSION, SCHEMA_VERSION, load_manifest, usd_paths
from rby1_sim.devices.gripper_servers.rb_gripper import RbGripperServer
from rby1_sim.models import registry

REPO = Path(__file__).resolve().parents[2]
SHIPPED = REPO / "assets" / "grippers" / "rb_gripper"
FORWARDERS = REPO / "assets" / "gripper" / "rb_gripper"

VALID = {
    "schema_version": "1.0",
    "name": "my_hand",
    "joints": ["finger_a", "finger_b"],
    "open_sign": 1,
    "left": {"parent_link": "link_left_arm_6", "body": "base", "mount_pos": [0, 0, -0.1], "mount_rot": [1, 0, 0, 0]},
    "right": {"parent_link": "link_right_arm_6", "body": "base", "mount_pos": [0, 0, -0.1], "mount_rot": [1, 0, 0, 0]},
    "isaac": {"left": "isaac/left.usd", "right": "isaac/right.usd"},
    "mujoco": None,
}


def _folder(tmp_path: Path, document: dict, name: str = "my_hand") -> Path:
    folder = tmp_path / name
    (folder / "isaac").mkdir(parents=True)
    (folder / "gripper.json").write_text(json.dumps(document), encoding="utf-8")
    for side in ("left", "right"):
        (folder / "isaac" / f"{side}.usd").write_text("#usda 1.0\n", encoding="utf-8")
    return folder


def test_the_shipped_gripper_is_schema_1_0_and_complete() -> None:
    manifest = load_manifest(SHIPPED, "rb_gripper")
    assert manifest.schema_version == SCHEMA_VERSION and not manifest.is_legacy
    assert manifest.missing_files() == []
    assert manifest.isaac_usd == {side: SHIPPED / "isaac" / f"rb_gripper_{side}.usd" for side in ("left", "right")}
    assert {side: mount.parent_link for side, mount in manifest.mounts.items()} == {
        "left": "link_left_arm_6", "right": "link_right_arm_6"}
    assert manifest.joints == RbGripperServer.JOINT_NAMES


@pytest.mark.parametrize("model", registry.registered_models(), ids=str)
def test_the_open_sign_agrees_with_the_registry(model: registry.ModelId) -> None:
    """One sign per model: the registry drives the server; gripper.json only describes it (informational in 1.0)."""
    config = registry.model_config(model)
    manifest = load_manifest(SHIPPED, "rb_gripper")
    if config.integrated_gripper:
        assert str(model) in manifest.integrated_in
    else:
        assert str(model) not in manifest.integrated_in
    assert manifest.open_sign_for(str(model)) == config.finger_open_sign


def test_the_old_folder_forwards_and_keeps_its_legacy_mounts() -> None:
    old, new = load_manifest(FORWARDERS, "rb_gripper"), load_manifest(SHIPPED, "rb_gripper")
    assert old.is_legacy and old.schema_version == LEGACY_VERSION and old.missing_files() == []
    assert {side: (m.body, m.mount_pos, m.mount_rot) for side, m in old.mounts.items()} == {
        side: (m.body, m.mount_pos, m.mount_rot) for side, m in new.mounts.items()}
    for side in ("left", "right"):
        assert f"../../grippers/rb_gripper/isaac/rb_gripper_{side}.usd" in old.isaac_usd[side].read_text()


def test_a_valid_user_manifest_loads(tmp_path: Path) -> None:
    document = {**VALID, "integrated_in": {"m_1.3": {"open_sign": -1}}}
    manifest = load_manifest(_folder(tmp_path, document), "my_hand")
    assert manifest.joints == ("finger_a", "finger_b") and manifest.open_sign == 1.0
    assert manifest.open_sign_for("m_1.3") == -1.0 and manifest.open_sign_for("a_1.2") == 1.0
    assert manifest.mounts["left"].mount_pos == (0.0, 0.0, -0.1)


@pytest.mark.parametrize(("change", "text"), [
    ({"extra": 1}, "unknown key 'extra'"),
    ({"name": "other"}, "name must be the folder's gripper name"),
    ({"joints": []}, "joints must be a non-empty array"),
    ({"open_sign": 0}, "open_sign must be 1 or -1"),
    ({"open_sign": True}, "open_sign must be 1 or -1"),
    ({"mujoco": {}}, "mujoco must be null"),
    ({"isaac": {"left": "../x.usd", "right": "isaac/right.usd"}}, "isaac.left must be a relative path inside"),
    ({"isaac": {"left": "/abs.usd", "right": "isaac/right.usd"}}, "isaac.left must be a relative path inside"),
    ({"isaac": {"left": "isaac/left.usd"}}, "isaac must be an object with exactly"),
    ({"integrated_in": {"m-1.3": {"open_sign": 1}}}, "is not a robot model name"),
    ({"integrated_in": {"m_1.3": {"open_sign": 1, "x": 2}}}, "must be an object with exactly 'open_sign'"),
    ({"left": {"body": "base", "mount_pos": [0, 0, 0], "mount_rot": [1, 0, 0, 0]}}, "'left.parent_link' is required"),
    ({"left": {**VALID["left"], "mount_pos": [0, 0, float("nan")]}}, "'left.mount_pos' must be a list of 3 finite"),
    ({"right": {**VALID["right"], "tilt": 1}}, "right: unknown key 'tilt'"),
])
def test_invalid_manifests_exit_3(tmp_path: Path, change: dict, text: str) -> None:
    document = {**copy.deepcopy(VALID), **change}
    with pytest.raises(ConfigError) as caught:
        load_manifest(_folder(tmp_path, document), "my_hand")
    assert text in str(caught.value) and int(caught.value.exit_code) == 3


@pytest.mark.parametrize("version", ["1.1", "2.0"])
def test_newer_or_other_major_versions_exit_4(tmp_path: Path, version: str) -> None:
    with pytest.raises(MismatchError) as caught:
        load_manifest(_folder(tmp_path, {**VALID, "schema_version": version}), "my_hand")
    assert repr(version) in str(caught.value) and "1.0" in str(caught.value) and int(caught.value.exit_code) == 4


@pytest.mark.parametrize("version", [1.0, "1", "v1.0", "01.0"])
def test_a_malformed_version_is_a_config_error(tmp_path: Path, version) -> None:
    with pytest.raises(ConfigError, match="schema_version must be a version string"):
        load_manifest(_folder(tmp_path, {**VALID, "schema_version": version}), "my_hand")


def test_joints_are_informational_and_a_server_driving_others_is_named(tmp_path: Path) -> None:
    manifest = load_manifest(_folder(tmp_path, VALID), "my_hand")
    assert manifest.joints_disagreement(["finger_a", "finger_b"]) is None
    assert manifest.joints_disagreement([]) is None  # a server without a protocol drives nothing
    text = manifest.joints_disagreement(["finger_x"])
    assert "['finger_x']" in text and "['finger_a', 'finger_b']" in text and "informational" in text
    assert load_manifest(SHIPPED, "rb_gripper").joints_disagreement(RbGripperServer.JOINT_NAMES) is None


def test_the_legacy_layout_still_loads(tmp_path: Path) -> None:
    folder = tmp_path / "old_hand"
    folder.mkdir()
    mount = {"body": "base", "mount_pos": [0, 0, 0], "mount_rot": [1, 0, 0, 0], "comment": "kept"}
    (folder / "gripper.json").write_text(json.dumps({"left": mount, "right": mount}), encoding="utf-8")
    manifest = load_manifest(folder, "old_hand")
    assert manifest.is_legacy and manifest.joints == () and manifest.open_sign is None
    assert manifest.mounts["right"].parent_link is None
    assert manifest.missing_files() == [folder / "old_hand_left.usd", folder / "old_hand_right.usd"]


def test_a_legacy_file_is_read_as_before_p5_06(tmp_path: Path) -> None:
    """DEC-16: numbers as strings were accepted (float()) and parent_link was ignored; both stay so."""
    folder = tmp_path / "old_hand"
    folder.mkdir()
    mount = {"body": " base ", "mount_pos": ["0.1", 0, True], "mount_rot": [1, "0", 0, 0], "parent_link": "torso_5"}
    (folder / "gripper.json").write_text(json.dumps({"left": mount, "right": mount}), encoding="utf-8")
    manifest = load_manifest(folder, "old_hand")
    left = manifest.mounts["left"]
    assert (left.body, left.mount_pos, left.mount_rot, left.parent_link) == ("base", (0.1, 0.0, 1.0),
                                                                             (1.0, 0.0, 0.0, 0.0), None)
    (folder / "gripper.json").write_text(json.dumps({"left": {**mount, "mount_pos": ["x", 0, 0]}, "right": mount}),
                                         encoding="utf-8")
    with pytest.raises(ConfigError, match=r"'left.mount_pos' must be a list of 3 numbers"):
        load_manifest(folder, "old_hand")


def test_usd_paths_reads_1_0_and_does_not_validate_legacy(tmp_path: Path) -> None:
    folder = _folder(tmp_path, VALID)
    assert usd_paths(folder, "my_hand") == {side: folder / "isaac" / f"{side}.usd" for side in ("left", "right")}
    placeholder = tmp_path / "placeholder"
    placeholder.mkdir()
    (placeholder / "gripper.json").write_text("{}\n", encoding="utf-8")
    assert usd_paths(placeholder, "placeholder")["left"] == placeholder / "placeholder_left.usd"
    with pytest.raises(ConfigError):
        usd_paths(_folder(tmp_path, {**VALID, "name": "x"}, name="bad"), "bad")


def test_a_1_0_user_folder_is_located_with_its_own_usd_paths(tmp_path: Path) -> None:
    folder = _folder(tmp_path / "dir", VALID)
    asset = gripper_catalog.locate_gripper("my_hand", gripper_dir=tmp_path / "dir", entry_points=[])
    assert asset.directory == folder and asset.missing_files() == []
    assert asset.left_usd_path == folder / "isaac" / "left.usd"
    (folder / "isaac" / "right.usd").unlink()
    assert asset.missing_files() == [folder / "isaac" / "right.usd"]


def test_a_shipped_name_falls_back_to_the_layout_before_p5_06(tmp_path: Path) -> None:
    """An image or checkout of an earlier release has rb_gripper only under assets/gripper/."""
    old = tmp_path / "gripper" / "rb_gripper"
    old.mkdir(parents=True)
    asset = gripper_catalog.locate_gripper("rb_gripper", assets_dir=tmp_path, entry_points=[])
    assert (asset.origin, asset.directory) == (gripper_catalog.GripperOrigin.SHIPPED, old)
    new = tmp_path / "grippers" / "rb_gripper"
    new.mkdir(parents=True)
    assert gripper_catalog.locate_gripper("rb_gripper", assets_dir=tmp_path, entry_points=[]).directory == new


def test_a_user_gripper_in_assets_grippers_is_found_before_the_old_layout(tmp_path: Path) -> None:
    """The place the --gripper-name help and docker/run.sh name for a checkout's own gripper (P5.06)."""
    with pytest.raises(ConfigError) as caught:
        gripper_catalog.locate_gripper("my_hand", assets_dir=tmp_path, entry_points=[])
    assert str(tmp_path / "grippers" / "my_hand") in str(caught.value)
    assert str(tmp_path / "gripper" / "my_hand") in str(caught.value)
    (tmp_path / "gripper" / "my_hand").mkdir(parents=True)
    folder = _folder(tmp_path / "grippers", VALID)
    asset = gripper_catalog.locate_gripper("my_hand", assets_dir=tmp_path, entry_points=[])
    assert (asset.origin, asset.directory) == (gripper_catalog.GripperOrigin.USER_ASSETS, folder)
    assert asset.deprecation is None and asset.missing_files() == []
    assert asset.manifest().isaac_usd["left"] == folder / "isaac" / "left.usd"
