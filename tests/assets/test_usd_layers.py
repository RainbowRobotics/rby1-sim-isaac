# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""P5.04/P5.05: the layered robot USD keeps its layer contract, composes to the 4bb8828 robot except the declared
changes, and the URDF sync writes urdf.usda only and fails on an injected mass."""
from __future__ import annotations

import hashlib
import os
import subprocess
import sys
from pathlib import Path

import pytest
import sync_urdf_to_usd as sync
import usd_layers as layers
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

from rby1_sim.models import registry

REPO_ROOT = Path(__file__).resolve().parents[2]
ASSET_IDS = [str(asset.model) for asset in layers.ROBOT_ASSETS]


def urdf_names(asset: layers.RobotAsset) -> layers.UrdfNames:
    """The names of the pinned URDF, as assets/robots/urdf_names.json records them.

    The record is checked against the URDFs themselves by ``sync_urdf_to_usd.py --check`` in the CI assets job
    (the URDFs are fetched there, not here). Names read back from urdf.usda would make these tests circular: a
    URDF attribute moved from urdf.usda into another layer would also drop out of the names and pass.
    """
    return layers.committed_urdf_names(asset)


# ------------------------------------------------------------------
# The committed assets
# ------------------------------------------------------------------

@pytest.mark.parametrize("asset", layers.ROBOT_ASSETS, ids=ASSET_IDS)
def test_committed_layers_keep_the_layer_contract(asset: layers.RobotAsset) -> None:
    names = urdf_names(asset)
    assert names.inertial_links and names.limited_joints
    assert layers.ownership_problems(asset, names) == []


def test_urdf_names_record_covers_every_robot_of_the_pinned_sdk() -> None:
    record = layers.read_urdf_names_record()
    assert record["rby1_sdk_commit"] == sync.SDK_COMMIT
    assert set(record["robots"]) == set(ASSET_IDS)


@pytest.mark.parametrize("asset", layers.ROBOT_ASSETS, ids=ASSET_IDS)
def test_urdf_layer_authors_only_recorded_urdf_names(asset: layers.RobotAsset) -> None:
    names = urdf_names(asset)
    overlay = Sdf.Layer.OpenAsAnonymous(str(asset.path(layers.URDF)))
    for spec in layers.prim_specs(overlay):
        authored = set(spec.attributes.keys())
        if layers.URDF_INERTIAL_ATTRIBUTES & authored:
            assert spec.name in names.inertial_links, spec.path
        if layers.URDF_LIMIT_ATTRIBUTES & authored:
            assert spec.name in names.limited_joints, spec.path


def test_a_urdf_attribute_moved_into_the_base_breaks_the_layer_contract(tmp_path: Path) -> None:
    """The offline gate the names record gives: URDF inertials of a link moved from urdf.usda into robot.usd."""
    asset = layers.ROBOT_ASSETS[0]
    assets = tmp_path / "assets"
    directory = assets / asset.directory
    directory.mkdir(parents=True)
    for layer in (layers.BASE, layers.URDF, layers.PHYSICS, layers.COLLISION, layers.INTERFACE):
        (directory / layer).write_bytes(asset.path(layer).read_bytes())
    overlay = Sdf.Layer.FindOrOpen(str(directory / layers.URDF))
    base = Sdf.Layer.FindOrOpen(str(directory / layers.BASE))
    spec = next(spec for spec in layers.prim_specs(overlay) if layers.URDF_INERTIAL_ATTRIBUTES & set(spec.attributes.keys()))
    for name in list(spec.attributes.keys()):
        Sdf.CopySpec(overlay, spec.path.AppendProperty(name), base, spec.path.AppendProperty(name))
        spec.RemoveProperty(spec.attributes[name])
    overlay.Save()
    base.Save()
    problems = layers.ownership_problems(asset, urdf_names(asset), assets)
    assert problems and all(f"{spec.path}." in problem and "belongs to urdf.usda" in problem for problem in problems)


@pytest.mark.parametrize("asset", layers.ROBOT_ASSETS, ids=ASSET_IDS)
def test_registry_points_at_the_interface_layer(asset: layers.RobotAsset) -> None:
    assert asset.config.usd_relative_path == f"robots/{asset.model.robot}/{asset.model.version}/isaac/interface.usda"
    assert asset.path(layers.INTERFACE).is_file()


@pytest.mark.parametrize("asset", layers.ROBOT_ASSETS, ids=ASSET_IDS)
def test_frozen_base_keeps_the_4bb8828_crate_version(asset: layers.RobotAsset) -> None:
    header = asset.path(layers.BASE).read_bytes()[:16]
    assert header[:8] == b"PXR-USDC" and tuple(header[8:11]) == (0, 9, 0)


@pytest.mark.parametrize("asset", layers.ROBOT_ASSETS, ids=ASSET_IDS)
def test_flat_paths_forward_to_the_interface_layer(asset: layers.RobotAsset) -> None:
    flat = Sdf.Layer.OpenAsAnonymous(str(layers.ASSETS_DIR / asset.config.base_usd_file_name))
    base = Sdf.Layer.OpenAsAnonymous(str(asset.path(layers.BASE)))
    assert list(flat.subLayerPaths) == [f"./{asset.config.usd_relative_path}"]
    assert not flat.rootPrims and flat.defaultPrim == base.defaultPrim
    assert flat.timeCodesPerSecond == layers.TIME_CODES_PER_SECOND


@pytest.mark.parametrize("asset", layers.ROBOT_ASSETS, ids=ASSET_IDS)
def test_layers_users_open_keep_the_root_metadata_of_the_4bb8828_crate(asset: layers.RobotAsset,
                                                                       frozen_crate) -> None:
    """USD and Kit read stage, camera and render settings from the opened layer only, not from robot.usd."""
    old = layers.root_layer_metadata(Sdf.Layer.OpenAsAnonymous(str(frozen_crate(asset))))
    assert "customLayerData" in old
    for path in (asset.path(layers.INTERFACE), layers.ASSETS_DIR / asset.config.base_usd_file_name):
        assert layers.root_layer_metadata(Sdf.Layer.OpenAsAnonymous(str(path))) == old, path


def test_composed_differences_see_root_layer_metadata(tmp_path: Path) -> None:
    old, new = Usd.Stage.CreateInMemory(), Usd.Stage.CreateInMemory()
    old.GetRootLayer().customLayerData = {"cameraSettings": {"boundCamera": "/OmniverseKit_Persp"},
                                          layers.AUTHORING_TOOL_LAYER_DATA: {"locked": True}}
    differences = layers.composed_differences(old, new)
    assert [difference.path for difference in differences] == ["@root layer@customLayerData"]
    assert layers.undeclared_differences(layers.ROBOT_ASSETS[0], differences) == differences
    new.GetRootLayer().customLayerData = {"cameraSettings": {"boundCamera": "/OmniverseKit_Persp"}}
    assert layers.composed_differences(old, new) == []  # the authoring tool's entry is not compared


def test_a_flat_path_composes_the_layered_robot() -> None:
    asset = layers.ROBOT_ASSETS[0]
    flat = Usd.Stage.Open(str(layers.ASSETS_DIR / asset.config.base_usd_file_name))
    layered = Usd.Stage.Open(str(asset.path(layers.INTERFACE)))
    assert layers.composed_differences(flat, layered) == []


@pytest.mark.parametrize("asset", layers.ROBOT_ASSETS, ids=ASSET_IDS)
def test_composed_robot_is_the_4bb8828_robot_but_the_declared_changes(asset: layers.RobotAsset, frozen_crate) -> None:
    """The P5.04 acceptance: flatten(interface.usda) vs the old crate differs only in the declared list.

    collision.usda is muted: it changes the colliders on purpose, and test_collision_layer.py checks that it changes
    exactly what the shape table says.
    """
    old = Usd.Stage.Open(str(frozen_crate(asset)))
    new = Usd.Stage.Open(str(asset.path(layers.INTERFACE)))
    new.MuteLayer(str(asset.path(layers.COLLISION)))
    assert [Path(layer.realPath).name for layer in new.GetLayerStack(includeSessionLayers=False)] == [
        layers.INTERFACE, layers.URDF, layers.PHYSICS, layers.BASE]
    differences = layers.composed_differences(old, new)
    assert layers.undeclared_differences(asset, differences) == []
    changed = {difference.path.rpartition(".")[2] for difference in differences}
    assert set(layers.SOLVER_ITERATIONS) <= changed
    for name in asset.control_joints:
        joint = next(prim for prim in new.Traverse() if prim.GetName() == name and prim.IsA(UsdPhysics.Joint))
        drive = UsdPhysics.DriveAPI(joint, "angular")
        assert (drive.GetStiffnessAttr().Get(), drive.GetDampingAttr().Get()) == (0.0, 0.0), name
    for prim in new.Traverse():
        assert not any(layers.owner_of(prim.GetName(), attribute.GetName(), layers.UrdfNames(frozenset(), frozenset()))
                       is layers.Owner.RUNTIME for attribute in prim.GetAuthoredAttributes()), prim.GetPath()


_FREEZE_SCRIPT = """
import sys
from pathlib import Path
sys.path.insert(0, sys.argv[1])
import freeze_usd_base, usd_layers
asset = next(a for a in usd_layers.ROBOT_ASSETS if str(a.model) == sys.argv[2])
names = usd_layers.UrdfNames(frozenset(sys.argv[5].split(",")), frozenset(sys.argv[6].split(",")))
freeze_usd_base.split(Path(sys.argv[3]), asset, names, Path(sys.argv[4]))
"""


@pytest.mark.parametrize("asset", layers.ROBOT_ASSETS, ids=ASSET_IDS)
def test_freeze_reproduces_the_committed_layers(asset: layers.RobotAsset, frozen_crate, tmp_path: Path) -> None:
    """tools/freeze_usd_base.py made the committed layers; run again on the 4bb8828 crate it makes them again."""
    names = urdf_names(asset)
    environment = {key: value for key, value in os.environ.items() if key != "USD_WRITE_NEW_USDC_FILES_AS_VERSION"}
    subprocess.run([sys.executable, "-c", _FREEZE_SCRIPT, str(REPO_ROOT / "tools"), str(asset.model),
                    str(frozen_crate(asset)), str(tmp_path), ",".join(sorted(names.inertial_links)),
                    ",".join(sorted(names.limited_joints))], check=True, capture_output=True, env=environment)
    for layer in (layers.URDF, layers.PHYSICS, layers.INTERFACE):
        assert (tmp_path / layer).read_bytes() == asset.path(layer).read_bytes(), layer
    assert not (tmp_path / layers.COLLISION).exists()  # tools/build_collision_layer.py is its only writer
    # the crate bytes depend on the usd-core release; the content must not
    rebuilt, committed = Usd.Stage.Open(str(tmp_path / layers.BASE)), Usd.Stage.Open(str(asset.path(layers.BASE)))
    assert layers.composed_differences(committed, rebuilt) == []


# ------------------------------------------------------------------
# The URDF sync on a small layered robot
# ------------------------------------------------------------------

TINY_URDF = """<robot name="tiny">
  <link name="base"><inertial><origin xyz="0 0 0.1"/><mass value="2.0"/>
    <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.03" iyz="0" izz="0.04"/></inertial></link>
  <link name="link_1"><inertial><origin xyz="0.01 0 0.05"/><mass value="1.25"/>
    <inertia ixx="0.011" ixy="0.001" ixz="0" iyy="0.012" iyz="0" izz="0.013"/></inertial></link>
  <joint name="joint_1" type="revolute"><parent link="base"/><child link="link_1"/><origin xyz="0 0 0.5"/>
    <axis xyz="0 0 1"/><limit lower="-1.0" upper="2.0" effort="10" velocity="1"/></joint>
</robot>
"""
TINY_ASSET = layers.RobotAsset(registry.A_1_2, "tiny.urdf", frozen_blob="")


def _header(layer: Sdf.Layer) -> None:
    layer.timeCodesPerSecond = layers.TIME_CODES_PER_SECOND


@pytest.fixture
def tiny(tmp_path: Path) -> tuple[Path, Path, sync.Target]:
    """A layered two-body robot whose urdf.usda is still empty; returns (assets dir, sdk dir, sync target)."""
    sdk = tmp_path / "sdk"
    sdk.mkdir()
    (sdk / "tiny.urdf").write_text(TINY_URDF, encoding="utf-8")
    assets = tmp_path / "assets"
    directory = assets / TINY_ASSET.directory
    directory.mkdir(parents=True)

    base = Usd.Stage.CreateNew(str(directory / layers.BASE))
    root = UsdGeom.Xform.Define(base, "/Tiny").GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(root)
    for path, height in (("/Tiny/base", 0.0), ("/Tiny/link_1", 0.5)):
        body = UsdGeom.Xform.Define(base, path)
        body.AddTranslateOp().Set(Gf.Vec3d(0, 0, height))
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        UsdPhysics.MassAPI.Apply(body.GetPrim())
    joint = UsdPhysics.RevoluteJoint.Define(base, "/Tiny/joints/joint_1")
    UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
    base.SetDefaultPrim(root)
    _header(base.GetRootLayer())
    base.GetRootLayer().Save()

    physics = Sdf.Layer.CreateNew(str(directory / layers.PHYSICS))
    _header(physics)
    Sdf.CreatePrimInLayer(physics, "/Tiny/joints/joint_1")
    stiffness = Sdf.AttributeSpec(physics.GetPrimAtPath("/Tiny/joints/joint_1"), "drive:angular:physics:stiffness",
                                  Sdf.ValueTypeNames.Float)
    stiffness.default = 0.0
    physics.Save()
    for name in (layers.URDF, layers.COLLISION):
        empty = Sdf.Layer.CreateNew(str(directory / name))
        _header(empty)
        empty.Save()
    interface = Sdf.Layer.CreateNew(str(directory / layers.INTERFACE))
    _header(interface)
    interface.subLayerPaths = list(layers.SUBLAYERS)
    interface.defaultPrim = "Tiny"
    interface.Save()
    return assets, sdk, sync.Target(f"{TINY_ASSET.directory}/{layers.INTERFACE}", "tiny.urdf", "base", TINY_ASSET)


def _digests(directory: Path) -> dict[str, str]:
    return {path.name: hashlib.sha256(path.read_bytes()).hexdigest() for path in sorted(directory.iterdir())}


def _author(path: Path, prim: str, name: str, value_type: Sdf.ValueTypeName, value) -> None:
    """A hand edit of one layer: what the --check must catch."""
    layer = Sdf.Layer.FindOrOpen(str(path))
    spec = layer.GetPrimAtPath(prim) or Sdf.CreatePrimInLayer(layer, prim)
    attribute = spec.attributes.get(name) or Sdf.AttributeSpec(spec, name, value_type)
    attribute.default = value
    layer.Save()


def _check(assets: Path, sdk: Path, target: sync.Target, write: bool = False) -> int:
    Sdf.Layer.ReloadLayers({layer for layer in Sdf.Layer.GetLoadedLayers()
                            if layer.realPath and Path(layer.realPath).is_relative_to(assets)})
    return sync.sync_target(target, assets, sdk, write=write)


def test_sync_writes_only_urdf_usda(tiny) -> None:
    assets, sdk, target = tiny
    directory = assets / TINY_ASSET.directory
    before = _digests(directory)
    assert _check(assets, sdk, target) == 3  # two bodies and one joint have no URDF values yet
    assert _check(assets, sdk, target, write=True) == 0
    after = _digests(directory)
    assert {name for name in before if before[name] != after[name]} == {layers.URDF}
    assert _check(assets, sdk, target) == 0
    stage = Usd.Stage.Open(str(directory / layers.INTERFACE))
    assert UsdPhysics.MassAPI(stage.GetPrimAtPath("/Tiny/link_1")).GetMassAttr().Get() == pytest.approx(1.25)
    assert UsdPhysics.RevoluteJoint(stage.GetPrimAtPath("/Tiny/joints/joint_1")).GetUpperLimitAttr().Get() == \
        pytest.approx(114.59155902616465, abs=1e-4)


def test_check_fails_on_a_mass_injected_into_urdf_usda(tiny) -> None:
    assets, sdk, target = tiny
    assert _check(assets, sdk, target, write=True) == 0
    _author(assets / TINY_ASSET.directory / layers.URDF, "/Tiny/link_1", "physics:mass", Sdf.ValueTypeNames.Float, 1.5)
    assert _check(assets, sdk, target) == 1
    assert _check(assets, sdk, target, write=True) == 0  # the sync puts the URDF value back
    assert _check(assets, sdk, target) == 0


@pytest.mark.parametrize("layer", [layers.BASE, layers.PHYSICS, layers.COLLISION])
def test_check_fails_on_a_mass_injected_into_another_layer(tiny, layer: str, capsys) -> None:
    """The URDF value in urdf.usda still wins, so only the layer check can see the shadowed duplicate."""
    assets, sdk, target = tiny
    assert _check(assets, sdk, target, write=True) == 0
    _author(assets / TINY_ASSET.directory / layer, "/Tiny/link_1", "physics:mass", Sdf.ValueTypeNames.Float, 1.25)
    capsys.readouterr()
    assert _check(assets, sdk, target) == 1
    assert f"layer: {layer}: /Tiny/link_1.physics:mass belongs to urdf.usda" in capsys.readouterr().out
    assert _check(assets, sdk, target, write=True) == 1  # the sync never edits the other layers


def test_check_fails_on_engine_tuning_in_urdf_usda(tiny, capsys) -> None:
    assets, sdk, target = tiny
    assert _check(assets, sdk, target, write=True) == 0
    _author(assets / TINY_ASSET.directory / layers.URDF, "/Tiny/joints/joint_1", "drive:angular:physics:stiffness",
            Sdf.ValueTypeNames.Float, 100.0)
    capsys.readouterr()
    assert _check(assets, sdk, target) == 1
    assert "belongs to physics.usda" in capsys.readouterr().out


def test_layer_check_refuses_structure_in_an_overlay(tiny) -> None:
    assets, sdk, target = tiny
    urdf = Sdf.Layer.FindOrOpen(str(assets / TINY_ASSET.directory / layers.URDF))
    spec = Sdf.CreatePrimInLayer(urdf, "/Tiny/link_1")
    spec.SetInfo("apiSchemas", Sdf.TokenListOp.Create(prependedItems=["PhysicsMassAPI"]))
    urdf.Save()
    problems = layers.ownership_problems(TINY_ASSET, layers.UrdfNames.of(sync.load_urdf("tiny.urdf", sdk)), assets)
    assert problems == ["urdf.usda: /Tiny/link_1 authors apiSchemas"]


def test_a_flat_target_is_checked_but_never_written(tmp_path: Path) -> None:
    sdk = tmp_path / "sdk"
    sdk.mkdir()
    (sdk / "tiny.urdf").write_text(TINY_URDF, encoding="utf-8")
    stage = Usd.Stage.CreateNew(str(tmp_path / "gripper.usd"))
    for path, height in (("/Tiny/base", 0.0), ("/Tiny/link_1", 0.5)):
        body = UsdGeom.Xform.Define(stage, path)
        body.AddTranslateOp().Set(Gf.Vec3d(0, 0, height))
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr().Set(9.0)
    stage.GetRootLayer().Save()
    before = (tmp_path / "gripper.usd").read_bytes()
    assert sync.sync_target(sync.Target("gripper.usd", "tiny.urdf", "base"), tmp_path, sdk, write=True) == 2
    assert (tmp_path / "gripper.usd").read_bytes() == before


def test_check_fails_when_the_urdf_names_record_is_stale(tmp_path: Path, capsys) -> None:
    sdk, assets = tmp_path / "sdk", tmp_path / "assets"
    for asset in layers.ROBOT_ASSETS:
        (sdk / asset.urdf).parent.mkdir(parents=True, exist_ok=True)
        (sdk / asset.urdf).write_text(TINY_URDF, encoding="utf-8")
    (assets / "robots").mkdir(parents=True)
    assert sync.sync_urdf_names(assets, sdk, write=False) == 1
    assert "MISSING" in capsys.readouterr().out
    assert sync.sync_urdf_names(assets, sdk, write=True) == 0
    assert layers.committed_urdf_names(layers.ROBOT_ASSETS[0], assets) == layers.UrdfNames(
        frozenset({"base", "link_1"}), frozenset({"joint_1"}))
    assert sync.sync_urdf_names(assets, sdk, write=False) == 0
    record = layers.read_urdf_names_record(assets)
    record["robots"]["m_1.3"]["inertial_links"].remove("link_1")  # a link the record lost
    layers.write_urdf_names(record, assets)
    assert sync.sync_urdf_names(assets, sdk, write=False) == 1
    assert "DIFFERENT" in capsys.readouterr().out
