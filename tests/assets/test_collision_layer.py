# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""DEC-95: collision.usda of every robot is what tools/build_collision_layer.py makes of the shape table, it changes
nothing else of the robot, and the layer checks refuse a hand edit of it."""
from __future__ import annotations

import json
import math
import re
import shutil
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

import build_collision_layer as build
import collision_shapes as shapes
import numpy as np
import pytest
import usd_layers as layers
from pxr import Sdf, Usd, UsdGeom, UsdPhysics

REPO_ROOT = Path(__file__).resolve().parents[2]
TABLE = shapes.read_table(layers.ASSETS_DIR / shapes.TABLE_FILE)
ASSET_IDS = [str(asset.model) for asset in layers.ROBOT_ASSETS]
MECANUM_ASSETS = [asset for asset in layers.ROBOT_ASSETS if asset.model.robot == "m"]
A_1_2, M_1_2, M_1_3 = layers.ROBOT_ASSETS


def colliders_of(asset: layers.RobotAsset) -> shapes.RobotColliders:
    return TABLE.robots[str(asset.model)]


def open_robot(asset: layers.RobotAsset, collision_layer: bool = True) -> Usd.Stage:
    """The composed robot, or the robot as it is without its collision layer."""
    stage = Usd.Stage.Open(str(asset.path(layers.INTERFACE)))
    if not collision_layer:
        stage.MuteLayer(str(asset.path(layers.COLLISION)))
    return stage


# ------------------------------------------------------------------
# The committed layers
# ------------------------------------------------------------------

def test_committed_layers_are_what_the_tool_writes(capsys) -> None:
    assert build.main(["--check"]) == 0
    assert capsys.readouterr().out.count(": identical (") == len(layers.ROBOT_ASSETS)


@pytest.mark.parametrize("asset", layers.ROBOT_ASSETS, ids=ASSET_IDS)
def test_the_layer_changes_exactly_what_the_table_says(asset: layers.RobotAsset) -> None:
    """Muted against composed: derived from the table and the base, not from the layer itself."""
    without, composed = open_robot(asset, collision_layer=False), open_robot(asset)
    expected: dict[str, object] = {}
    for prim in without.Traverse():
        if layers.ROLLER_SPHERE_PATH.fullmatch(str(prim.GetPath())):
            expected[f"{prim.GetPath()}.radius"] = colliders_of(asset).rollers.radii[prim.GetName()]
    differences = {difference.path: difference.new for difference in layers.composed_differences(without, composed)}
    assert differences == expected


@pytest.mark.parametrize("asset", layers.ROBOT_ASSETS, ids=ASSET_IDS)
def test_bodies_do_not_take_mass_properties_from_their_colliders(asset: layers.RobotAsset) -> None:
    """PhysX computes what a body does not author from its colliders, so a new shape would change the dynamics."""
    stage = open_robot(asset)
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            mass = UsdPhysics.MassAPI(prim)
            assert mass.GetMassAttr().Get() > 0.0, prim.GetPath()
            assert mass.GetCenterOfMassAttr().HasAuthoredValue(), prim.GetPath()
            assert min(mass.GetDiagonalInertiaAttr().Get()) > 0.0, prim.GetPath()


# ------------------------------------------------------------------
# Mecanum rollers
# ------------------------------------------------------------------

def rolling_radii(stage: Usd.Stage, wheel: Usd.Prim) -> np.ndarray:
    """Height of the wheel's axis over flat ground at 0.01 deg steps of one revolution."""
    cache = UsdGeom.XformCache()
    to_wheel = np.linalg.inv(np.array(cache.GetLocalToWorldTransform(wheel)).T)
    spheres = [prim for prim in Usd.PrimRange(wheel) if prim.IsA(UsdGeom.Sphere)]
    assert len(spheres) == 48
    centers = np.array([(to_wheel @ np.array(cache.GetLocalToWorldTransform(prim)).T)[:2, 3] for prim in spheres])
    radii = np.array([UsdGeom.Sphere(prim).GetRadiusAttr().Get() for prim in spheres])
    angles = np.radians(np.arange(0.0, 360.0, 0.01))
    down = np.stack([np.cos(angles), np.sin(angles)])  # the direction to the ground, in the turning wheel's frame
    return np.max(centers @ down + radii[:, None], axis=0)


@pytest.mark.parametrize("asset", MECANUM_ASSETS, ids=str)
def test_the_mecanum_wheels_roll_on_one_radius(asset: layers.RobotAsset) -> None:
    """The robot stands as high as before (the largest radius is the wheel's), and no longer bumps over the rollers."""
    for stage, variation in ((open_robot(asset), 0.16e-3), (open_robot(asset, collision_layer=False), 2.30e-3)):
        wheels = [prim for prim in stage.GetDefaultPrim().GetChildren() if prim.GetName().startswith("wheel_")]
        assert len(wheels) == 4
        for wheel in wheels:
            radii = rolling_radii(stage, wheel)
            assert radii.max() == pytest.approx(0.076, abs=1e-5), wheel.GetPath()
            assert np.ptp(radii) == pytest.approx(variation, abs=0.01e-3), wheel.GetPath()


_PATTERNS_SCRIPT = """
import json, sys
sys.path[:0] = sys.argv[1:]
import isaac_stubs
isaac_stubs.install()
from rby1_sim.isaac import robot
print(json.dumps({"wheels": robot.WHEEL_COLLISION_PRIM_PATH_EXPRS,
                  "casters": robot.MODEL_A_EXTRA_GEOMETRY_PRIM_PATH_EXPR}))
"""


@pytest.fixture(scope="module")
def friction_patterns() -> dict:
    """The prim path patterns the plant gives a friction material to. Its module imports Isaac Sim, and the stand-ins
    for that replace pxr too, so it is read in a process of its own."""
    result = subprocess.run([sys.executable, "-c", _PATTERNS_SCRIPT, str(REPO_ROOT / "tests"), str(REPO_ROOT / "src")],
                            check=True, capture_output=True, text=True)
    return json.loads(result.stdout)


def _matches(stage: Usd.Stage, pattern: str) -> list[Usd.Prim]:
    root = str(stage.GetDefaultPrim().GetPath())
    return [prim for prim in stage.Traverse()
            if re.fullmatch(pattern, str(prim.GetPath()).replace(root, "/World/RBY1", 1))]


@pytest.mark.parametrize("asset", layers.ROBOT_ASSETS, ids=ASSET_IDS)
def test_the_plant_finds_wheels_and_casters_by_path(asset: layers.RobotAsset, friction_patterns: dict) -> None:
    """A prim more or less here would change which colliders get the wheel or the caster friction."""
    stage = open_robot(asset)
    wheels = _matches(stage, friction_patterns["wheels"][asset.model.robot])
    casters = _matches(stage, friction_patterns["casters"])
    kinds = {prim.GetTypeName() for prim in wheels + casters}
    if asset.model.robot == "a":
        assert (len(wheels), len(casters), kinds) == (2, 4, {"Cylinder"})
    else:
        assert (len(wheels), len(casters), kinds) == (192, 0, {"Sphere"})


# ------------------------------------------------------------------
# The checks on an edited layer
# ------------------------------------------------------------------

@pytest.fixture
def assets_copy(tmp_path: Path) -> Path:
    """assets/robots with its text files copied and the large frozen bases linked."""
    source, target = layers.ASSETS_DIR / "robots", tmp_path / "robots"
    for path in source.rglob("*"):
        if path.is_file():
            copied = target / path.relative_to(source)
            copied.parent.mkdir(parents=True, exist_ok=True)
            if path.name == layers.BASE:
                copied.symlink_to(path)
            else:
                shutil.copy(path, copied)
    return tmp_path


def edit_layer(assets: Path, asset: layers.RobotAsset, edit: Callable[[Sdf.Layer, str], None]) -> None:
    path = asset.path(layers.COLLISION, assets)
    layer = Sdf.Layer.OpenAsAnonymous(str(path))
    base = Sdf.Layer.OpenAsAnonymous(str(asset.path(layers.BASE, assets)))
    edit(layer, f"/{base.defaultPrim}")
    layer.Export(str(path))


def _author(path: str, name: str, value_type: Sdf.ValueTypeName, value) -> Callable[[Sdf.Layer, str], None]:
    def edit(layer: Sdf.Layer, root: str) -> None:
        prim = Sdf.CreatePrimInLayer(layer, root + path)
        attribute = prim.attributes.get(name) or Sdf.AttributeSpec(prim, name, value_type)
        attribute.default = value
    return edit


def _activate(path: str, active: bool) -> Callable[[Sdf.Layer, str], None]:
    def edit(layer: Sdf.Layer, root: str) -> None:
        Sdf.CreatePrimInLayer(layer, root + path).active = active
    return edit


def _shape(path: str, type_name: str = "Cube", api: bool = True,
           relationship: str | None = None) -> Callable[[Sdf.Layer, str], None]:
    def edit(layer: Sdf.Layer, root: str) -> None:
        for part, kind in ((Sdf.Path(root + path).GetParentPath(), "Xform"), (root + path, type_name)):
            prim = Sdf.CreatePrimInLayer(layer, part)
            prim.specifier, prim.typeName = Sdf.SpecifierDef, kind
        if api:
            prim.SetInfo("apiSchemas", Sdf.TokenListOp.Create(prependedItems=[layers.COLLISION_API]))
        if relationship:
            Sdf.RelationshipSpec(prim, relationship)
    return edit


def _connect(path: str, name: str, source: str) -> Callable[[Sdf.Layer, str], None]:
    def edit(layer: Sdf.Layer, root: str) -> None:
        layer.GetAttributeAtPath(f"{root}{path}.{name}").connectionPathList.explicitItems = [Sdf.Path(root + source)]
    return edit


def _define(path: str) -> Callable[[Sdf.Layer, str], None]:
    def edit(layer: Sdf.Layer, root: str) -> None:
        Sdf.CreatePrimInLayer(layer, root + path).specifier = Sdf.SpecifierDef
    return edit


SPHERE = "/wheel_fl_link/Roller_00/Sphere_0"
SHAPE = "/link_head_2/collision_shapes/box_0"  # a body the table gives no shapes

# Edits that follow the layer contract: only the comparison with the table can see them.
EDITS_AGAINST_THE_TABLE = {
    "another radius": _author(SPHERE, "radius", Sdf.ValueTypeNames.Double, 0.012),
    "an extra shape": _shape(SHAPE),
    "base colliders off that the table keeps": _activate("/link_torso_1/collisions", False),
}


@pytest.mark.parametrize("edit", EDITS_AGAINST_THE_TABLE.values(), ids=EDITS_AGAINST_THE_TABLE.keys())
def test_check_fails_on_an_edit_that_is_not_in_the_table(assets_copy: Path, edit, capsys) -> None:
    edit_layer(assets_copy, M_1_3, edit)
    assert layers.ownership_problems(M_1_3, layers.committed_urdf_names(M_1_3), assets_copy) == []
    assert build.main(["--check", "--assets-dir", str(assets_copy)]) == 1
    output = capsys.readouterr().out
    assert "robots/m/1.3/isaac/collision.usda <- robots/collision_shapes.json: DIFFERENT" in output
    assert output.count(": identical (") == len(layers.ROBOT_ASSETS) - 1
    assert build.main(["--assets-dir", str(assets_copy)]) == 0  # the tool puts the table's layer back
    assert build.main(["--check", "--assets-dir", str(assets_copy)]) == 0


# Edits that break the layer contract, with what ownership_problems (sync_urdf_to_usd.py --check) says about them.
EDITS_AGAINST_THE_CONTRACT = {
    "a mass": (_author("/link_torso_5", "physics:mass", Sdf.ValueTypeNames.Float, 99.0),
               "/link_torso_5.physics:mass belongs to urdf.usda"),
    "a contact offset": (_author(SPHERE, "physxCollision:contactOffset", Sdf.ValueTypeNames.Float, 0.01),
                         f"{SPHERE}.physxCollision:contactOffset belongs to physics.usda"),
    "a moved roller sphere": (_author(SPHERE, "xformOp:translate", Sdf.ValueTypeNames.Double3, (0.0, 0.0, 0.0)),
                              f"{SPHERE}.xformOp:translate is not an attribute of a roller sphere"),
    "a roller sphere of its own": (_author("/wheel_fl_link/Roller_08/Sphere_0", "radius", Sdf.ValueTypeNames.Double,
                                           0.01), "/wheel_fl_link/Roller_08/Sphere_0 is not in the base"),
    "colliders switched on": (_activate("/link_torso_1/collisions", True),
                              "/link_torso_1/collisions does not switch the base colliders off"),
    "visuals switched off": (_activate("/link_torso_1/visuals", False), "/link_torso_1/visuals authors active"),
    "a shape of another type": (_shape(SHAPE, "Sphere"), f"{SHAPE} is authored as 'def Sphere'"),
    "a shape that collides with nothing": (_shape(SHAPE, api=False), f"{SHAPE} applies []"),
    "a material": (_shape(SHAPE, relationship="material:binding:physics"), f"{SHAPE} authors relationships"),
    "shapes of a prim that is no body": (_shape("/joints/collision_shapes/box_0"),
                                         "/joints/collision_shapes is not in the base"),
    "a sublayer": (lambda layer, root: layer.subLayerPaths.append("./other.usda"), "has subLayers"),
    "a body moved to another path": (lambda layer, root: setattr(layer, "relocates", [
        (f"{root}/link_torso_5", f"{root}/link_torso_9")]), "has layerRelocates"),
    "a body defined again": (_define("/link_torso_5"), "/link_torso_5 is authored as 'def'"),
    "a radius that changes with time": (lambda layer, root: layer.SetTimeSample(f"{root}{SPHERE}.radius", 0.0, 0.5),
                                        f"{SPHERE}.radius is not a plain value"),
    "a blocked radius": (_author(SPHERE, "radius", Sdf.ValueTypeNames.Double, Sdf.ValueBlock()),
                         f"{SPHERE}.radius is not a plain value"),
    "a radius from another attribute": (_connect(SPHERE, "radius", "/wheel_fl_link/Roller_00/Sphere_1.radius"),
                                        f"{SPHERE}.radius is not a plain value"),
}


@pytest.mark.parametrize("edit, message", EDITS_AGAINST_THE_CONTRACT.values(), ids=EDITS_AGAINST_THE_CONTRACT.keys())
def test_both_checks_fail_on_an_edit_that_breaks_the_contract(assets_copy: Path, edit, message: str) -> None:
    edit_layer(assets_copy, M_1_3, edit)
    problems = layers.ownership_problems(M_1_3, layers.committed_urdf_names(M_1_3), assets_copy)
    assert any(problem.startswith("collision.usda: ") and message in problem for problem in problems), problems
    assert build.main(["--check", "--assets-dir", str(assets_copy)]) == 1


def test_check_fails_on_other_line_endings(assets_copy: Path, capsys) -> None:
    path = A_1_2.path(layers.COLLISION, assets_copy)
    path.write_bytes(path.read_bytes().replace(b"\n", b"\r\n"))
    assert build.main(["--check", "--assets-dir", str(assets_copy)]) == 1
    assert "only the line endings differ" in capsys.readouterr().out


def test_check_fails_without_a_layer(assets_copy: Path, capsys) -> None:
    A_1_2.path(layers.COLLISION, assets_copy).unlink()
    assert build.main(["--check", "--assets-dir", str(assets_copy)]) == 1
    assert "robots/a/1.2/isaac/collision.usda <- robots/collision_shapes.json: MISSING" in capsys.readouterr().out
    assert layers.ownership_problems(A_1_2, layers.committed_urdf_names(A_1_2), assets_copy)[0].startswith("missing ")


# ------------------------------------------------------------------
# A table that does not fit the assets
# ------------------------------------------------------------------

def _add_shapes_to(body: str) -> Callable[[dict], None]:
    def edit(document: dict) -> None:
        document["shape_sets"]["extra"] = {"source": "test", "bodies": {body: [
            {"name": "box_0", "type": "box", "center": [0.0, 0.0, 0.0], "size": [0.1, 0.1, 0.1]}]}}
        document["robots"]["a_1.2"]["shape_sets"].append("extra")
    return edit


def _edit_roller_set(**values: object) -> Callable[[dict], None]:
    return lambda document: document["roller_sets"]["mecanum_76"].update(values)


MISFITS = {
    "a body the robot does not have": (_add_shapes_to("link_torso_9"), "no rigid body 'link_torso_9'"),
    "a prim that is no body": (_add_shapes_to("joints"), "no rigid body 'joints'"),
    "a robot without an asset": (lambda d: d["robots"].update({"a_9.9": d["robots"]["a_1.2"]}), "robots .*a_9.9"),
    "rollers on wheels without any": (lambda d: d["robots"]["a_1.2"].update(roller_set="mecanum_76"),
                                      "no mecanum rollers"),
    "rollers at another distance": (_edit_roller_set(roller_center_radius=0.061), "center 0.061160 m"),
    "a radius off the wheel's circle": (_edit_roller_set(wheel_radius=0.0765), "touches the wheel's circle"),
    "radii for other spheres": (lambda d: d["roller_sets"]["mecanum_76"]["radii"].pop("Sphere_5"), "spheres .*Sphere_5"),
}


@pytest.mark.parametrize("edit, message", MISFITS.values(), ids=MISFITS.keys())
def test_a_table_that_does_not_fit_the_base_is_refused(assets_copy: Path, edit, message: str) -> None:
    path = assets_copy / shapes.TABLE_FILE
    document = json.loads(path.read_text(encoding="utf-8"))
    edit(document)
    path.write_text(json.dumps(document), encoding="utf-8")
    with pytest.raises(SystemExit, match=message) as error:
        build.main(["--check", "--assets-dir", str(assets_copy)])
    assert isinstance(error.value.code, str)  # the message: Python prints it and exits with 1


@pytest.mark.parametrize("missing", [shapes.TABLE_FILE, f"{A_1_2.directory}/{layers.BASE}"])
def test_a_missing_source_is_named(assets_copy: Path, missing: str) -> None:
    (assets_copy / missing).unlink()
    with pytest.raises(SystemExit, match=re.escape(missing)) as error:
        build.main(["--assets-dir", str(assets_copy)])
    assert isinstance(error.value.code, str)


def test_the_roller_radii_of_the_table_follow_their_formula() -> None:
    for asset in MECANUM_ASSETS:
        rollers = colliders_of(asset).rollers
        for index, offset in enumerate((-0.03125, -0.01875, -0.00625, 0.00625, 0.01875, 0.03125)):
            assert rollers.radii[f"Sphere_{index}"] == pytest.approx(
                0.076 - math.sqrt(0.06116 ** 2 + offset ** 2 / 2), abs=0.5e-6)
