#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Write the collision shapes of ``assets/robots/collision_shapes.json`` into the USD assets.

Every robot model has a layer ``collision.usda`` (``tools/usd_layers.py``, DEC-95) between the frozen base and the
other overlays, and this tool is the only one that writes it. For each body of the table the layer

  * switches off the base's ``<body>/collisions`` when it holds a collider. Most of these scopes are instances, so
    they can only be switched off as a whole. A robot keeps those of the bodies in its ``keep_base_colliders``;
  * defines ``<body>/collision_shapes`` with one ``Cube`` or ``Capsule`` per shape, invisible in a render
    (``purpose = guide``, as the capsules of the base).

For a robot with mecanum wheels it also overrides the ``radius`` of the roller spheres. It never adds, renames or moves
one: the plant finds the spheres by path. Their places come from the base, so the tool checks that the radii of the
table are those the base's roller geometry asks for.

The shipped gripper gets its shapes the same way. ``grippers/<name>/isaac/<name>_<side>.usd``, the file that
``gripper.json`` names, is a text layer of this tool over the crate ``<name>_<side>_base.usd``, which has no colliders.
A gripper of a user is not touched: it brings its own colliders.

A shape has no mass, material or contact offset: the mass properties are the URDF's (``urdf.usda``), and the engine's
defaults apply otherwise.

Needs only ``pxr`` (usd-core) and ``numpy``; Isaac Sim is not started:

    python tools/build_collision_layer.py            # write the layers of the robots and of the gripper
    python tools/build_collision_layer.py --check    # report layers that are not what the tool writes, exit 1 if any
"""
from __future__ import annotations

import argparse
import difflib
import math
import sys
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, Vt

import collision_shapes as shapes
import usd_layers as layers

# The table rounds the radii to 1e-6 m. Roller centers and axes of the base are exact to float precision.
ROLLER_TOLERANCE = 1e-6
ROLLER_AXIS_COSINE = math.sqrt(0.5)
# Lines of a layer's difference that --check prints; the rest follows from them.
DIFF_LINES = 20


@dataclass(frozen=True)
class CollisionLayer:
    """One layer the tool writes: its path below ``assets/``, its text and what it holds."""

    path: str
    text: str
    summary: str


def robot_layer(asset: layers.RobotAsset, colliders: shapes.RobotColliders, assets_dir: Path) -> CollisionLayer:
    """``collision.usda`` of one robot model; empty but for its header when the table gives the model nothing."""
    base = _open_base(asset.path(layers.BASE, assets_dir))
    layer = Sdf.Layer.CreateAnonymous(".usda")
    layer.documentation = (f"RB-Y1 {asset.model.display_name}: collision shapes of assets/{shapes.TABLE_FILE}. Written "
                           "by tools/build_collision_layer.py; do not edit by hand.")
    layer.timeCodesPerSecond = layers.TIME_CODES_PER_SECOND
    for key in ("upAxis", "metersPerUnit"):
        layer.pseudoRoot.SetInfo(key, base.GetRootLayer().pseudoRoot.GetInfo(key))
    switched_off = _author_bodies(layer, base, colliders.bodies, colliders.keep_base_colliders)
    spheres = _author_roller_radii(layer, base, colliders.rollers) if colliders.rollers else 0
    count = sum(len(body) for body in colliders.bodies.values())
    return CollisionLayer(f"{asset.directory}/{layers.COLLISION}", layer.ExportToString(),
                          f"{count} shapes on {len(colliders.bodies)} bodies, {switched_off} base colliders off, "
                          f"{spheres} roller radii")


def gripper_layer(name: str, side: str, bodies: shapes.Bodies, assets_dir: Path) -> CollisionLayer:
    """The layer of one gripper side to open or reference: its collision shapes over its base crate."""
    directory, base_name = f"grippers/{name}/isaac", f"{name}_{side}_base.usd"
    base = _open_base(assets_dir / directory / base_name)
    layer = Sdf.Layer.CreateAnonymous(".usda")
    layer.documentation = (f"{name}, {side} side: open or reference this layer. It adds the collision shapes of "
                           f"assets/{shapes.TABLE_FILE} to {base_name}. Written by tools/build_collision_layer.py; do "
                           "not edit by hand.")
    for key, value in layers.root_layer_metadata(base.GetRootLayer()).items():
        layer.pseudoRoot.SetInfo(key, value)  # USD reads it from the opened layer only
    layer.subLayerPaths = [f"./{base_name}"]
    switched_off = _author_bodies(layer, base, bodies, keep=frozenset())
    count = sum(len(body) for body in bodies.values())
    return CollisionLayer(f"{directory}/{name}_{side}.usd", layer.ExportToString(),
                          f"{count} shapes on {len(bodies)} bodies, {switched_off} base colliders off")


def _open_base(path: Path) -> Usd.Stage:
    """The base a layer is written for, on its own."""
    if not path.is_file():
        raise shapes.TableError(f"{path}: missing; the shapes of {shapes.TABLE_FILE} are written over it")
    return Usd.Stage.Open(str(path))


def _author_bodies(layer: Sdf.Layer, base: Usd.Stage, bodies: shapes.Bodies, keep: frozenset[str]) -> int:
    """Author the shapes of ``bodies``; returns how many bodies had their base colliders switched off."""
    switched_off = 0
    for name, body_shapes in bodies.items():
        body = base.GetDefaultPrim().GetChild(name)
        if not (body and body.HasAPI(UsdPhysics.RigidBodyAPI)):
            raise shapes.TableError(f"{base.GetRootLayer().identifier}: no rigid body '{name}' for the shapes of the "
                                    "table")
        if name not in keep and _holds_collider(body.GetChild(layers.BASE_COLLIDERS)):
            Sdf.CreatePrimInLayer(layer, body.GetPath().AppendChild(layers.BASE_COLLIDERS)).active = False
            switched_off += 1
        scope = _define(layer, body.GetPath().AppendChild(layers.COLLISION_SHAPES), "Xform")
        for shape in body_shapes:
            _author_shape(layer, scope.path, shape)
    return switched_off


def _holds_collider(scope: Usd.Prim) -> bool:
    return bool(scope) and any(prim.HasAPI(UsdPhysics.CollisionAPI)
                               for prim in Usd.PrimRange(scope, Usd.TraverseInstanceProxies()))


def _define(layer: Sdf.Layer, path: Sdf.Path, type_name: str) -> Sdf.PrimSpec:
    """A ``def`` of ``path``; its missing parents become ``over``, which UsdStage.DefinePrim would make ``def``."""
    prim = Sdf.CreatePrimInLayer(layer, path)
    prim.specifier = Sdf.SpecifierDef
    prim.typeName = type_name
    return prim


def _set(prim: Sdf.PrimSpec, name: str, value_type: Sdf.ValueTypeName, value, uniform: bool = False) -> None:
    variability = Sdf.VariabilityUniform if uniform else Sdf.VariabilityVarying
    Sdf.AttributeSpec(prim, name, value_type, variability).default = value


def _author_shape(layer: Sdf.Layer, scope: Sdf.Path, shape: shapes.Shape) -> None:
    """One collider. The extent is authored because USD would otherwise report that of its default size."""
    types = Sdf.ValueTypeNames
    is_box = isinstance(shape, shapes.Box)
    prim = _define(layer, scope.AppendChild(shape.name), "Cube" if is_box else "Capsule")
    prim.SetInfo("apiSchemas", Sdf.TokenListOp.Create(prependedItems=[layers.COLLISION_API]))
    operations = ["xformOp:translate"]
    if is_box:
        half_extent = np.full(3, 0.5)
        _set(prim, "size", types.Double, 1.0)
    else:
        half_extent = np.full(3, shape.radius)
        half_extent[shapes.AXES.index(shape.axis)] += shape.height / 2.0
        _set(prim, "axis", types.Token, shape.axis, uniform=True)
        _set(prim, "radius", types.Double, shape.radius)
        _set(prim, "height", types.Double, shape.height)
    _set(prim, "extent", types.Float3Array, Vt.Vec3fArray([Gf.Vec3f(*(-half_extent).tolist()),
                                                           Gf.Vec3f(*half_extent.tolist())]))
    _set(prim, "purpose", types.Token, UsdGeom.Tokens.guide, uniform=True)
    _set(prim, "xformOp:translate", types.Double3, Gf.Vec3d(*shape.center))
    if is_box:
        if shape.orientation != shapes.IDENTITY:
            _set(prim, "xformOp:orient", types.Quatd, Gf.Quatd(shape.orientation[0], Gf.Vec3d(*shape.orientation[1:])))
            operations.append("xformOp:orient")
        _set(prim, "xformOp:scale", types.Double3, Gf.Vec3d(*shape.size))
        operations.append("xformOp:scale")
    _set(prim, "xformOpOrder", types.TokenArray, Vt.TokenArray(operations), uniform=True)


def _author_roller_radii(layer: Sdf.Layer, base: Usd.Stage, rollers: shapes.RollerSet) -> int:
    """Override the radius of every roller sphere; returns their number."""
    count = 0
    for roller, spheres in _rollers(base):
        if spheres.keys() != rollers.radii.keys():
            raise shapes.TableError(f"{roller.GetPath()}: spheres {sorted(spheres)}, the table has radii for "
                                    f"{sorted(rollers.radii)}")
        _check_roller_pose(roller, rollers)
        for name, sphere in spheres.items():
            _check_sphere_radius(sphere, rollers, rollers.radii[name])
            _set(Sdf.CreatePrimInLayer(layer, sphere.GetPath()), "radius", Sdf.ValueTypeNames.Double,
                 rollers.radii[name])
            count += 1
    if not count:
        raise shapes.TableError(f"{base.GetRootLayer().identifier}: no mecanum rollers for the radii of the table")
    return count


def _rollers(base: Usd.Stage) -> Iterator[tuple[Usd.Prim, dict[str, Usd.Prim]]]:
    """Every roller of the base with its collision spheres by name."""
    for prim in base.Traverse():
        spheres = {child.GetName(): child for child in prim.GetChildren()
                   if layers.ROLLER_SPHERE_PATH.fullmatch(str(child.GetPath()))}
        if spheres:
            yield prim, spheres


def _local_matrix(prim: Usd.Prim) -> np.ndarray:
    """Transform (4, 4) of a prim in its parent's frame, for column vectors."""
    return np.array(UsdGeom.Xformable(prim).GetLocalTransformation()).T


def _check_roller_pose(roller: Usd.Prim, rollers: shapes.RollerSet) -> None:
    """The formula of the radii holds for a roller whose axis (y) is at 45 deg to the wheel's axis (z)."""
    pose = _local_matrix(roller)
    distance, height, cosine = math.hypot(*pose[:2, 3]), abs(pose[2, 3]), abs(pose[2, 1])
    if (abs(distance - rollers.roller_center_radius) > ROLLER_TOLERANCE or height > ROLLER_TOLERANCE
            or abs(cosine - ROLLER_AXIS_COSINE) > ROLLER_TOLERANCE
            or abs(pose[:3, 1] @ pose[:3, 3]) > ROLLER_TOLERANCE):
        raise shapes.TableError(f"{roller.GetPath()}: center {distance:.6f} m from the wheel axis, axis at "
                                f"{math.degrees(math.acos(min(cosine, 1.0))):.3f} deg to it; the table's radii are for "
                                f"{rollers.roller_center_radius} m and 45 deg")


def _check_sphere_radius(sphere: Usd.Prim, rollers: shapes.RollerSet, radius: float) -> None:
    x, offset, z = _local_matrix(sphere)[:3, 3]
    touching = rollers.touching_radius(offset)
    if max(abs(x), abs(z), abs(radius - touching)) > ROLLER_TOLERANCE:
        raise shapes.TableError(f"{sphere.GetPath()}: radius {radius} m in the table, {touching:.6f} m touches the "
                                f"wheel's circle from ({x:.6f}, {offset:.6f}, {z:.6f})")


def collision_layers(assets_dir: Path) -> list[CollisionLayer]:
    """Every layer the table describes, as it must be on disk."""
    table = shapes.read_table(assets_dir / shapes.TABLE_FILE)
    models = {str(asset.model): asset for asset in layers.ROBOT_ASSETS}
    if models.keys() != table.robots.keys():
        raise shapes.TableError(f"{shapes.TABLE_FILE}: robots {sorted(table.robots)}, the assets are {sorted(models)}")
    return [*(robot_layer(asset, table.robots[model], assets_dir) for model, asset in models.items()),
            *(gripper_layer(name, side, bodies, assets_dir)
              for name, sides in table.grippers.items() for side, bodies in sides.items())]


def compare_layer(layer: CollisionLayer, assets_dir: Path, write: bool) -> bool:
    """Compare one layer with its file and, with ``write``, replace the file; returns whether it still differs.

    They are compared as bytes, which ``release.toml`` pins: the file may have other line endings or be no text at all.
    """
    path, expected = assets_dir / layer.path, layer.text.encode("utf-8")
    current = path.read_bytes() if path.is_file() else None
    if current == expected:
        state = "identical"
    elif write:
        path.write_bytes(expected)
        state = "updated"
    else:
        state = "DIFFERENT" if current is not None else "MISSING"
    print(f"{layer.path} <- {shapes.TABLE_FILE}: {state} ({layer.summary})")
    if state == "DIFFERENT":
        for line in _difference(current, layer.text):
            print(f"  {line}")
    return state in ("DIFFERENT", "MISSING")


def _difference(current: bytes, expected: str) -> list[str]:
    """The first lines of the difference between a layer's file and its text."""
    try:
        lines = current.decode("utf-8").splitlines()
    except UnicodeDecodeError:
        return ["the file on disk is binary, expected a text layer"]
    difference = difflib.unified_diff(lines, expected.splitlines(), "on disk", "expected", lineterm="", n=1)
    return list(difference)[:DIFF_LINES] or ["only the line endings differ"]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true", help="report differences without writing; exit 1 if any")
    parser.add_argument("--assets-dir", type=Path, default=layers.ASSETS_DIR, help="directory of the USD files")
    args = parser.parse_args(argv)
    try:
        expected = collision_layers(args.assets_dir)
    except shapes.TableError as error:
        raise SystemExit(str(error)) from error
    different = [layer.path for layer in expected if compare_layer(layer, args.assets_dir, write=not args.check)]
    if different:
        print(f"{len(different)} collision layers are not what tools/build_collision_layer.py writes")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
