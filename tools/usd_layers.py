# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The layered robot USD (plan task P5.04): which layer owns which attribute, and the checks that keep it so.

Every robot model has one directory ``assets/robots/<robot>/<version>/isaac/`` with five layers:

==================  =====================================================================================
``robot.usd``       Frozen base: the hand-tuned crate of the 4bb8828 assets (geometry, colliders, visuals,
                    mecanum rollers, joint frames), minus every attribute an overlay owns. Never rewritten.
``urdf.usda``       Mass, center of mass, inertia and joint limits of the bodies and joints that the rby1-sdk
                    URDF describes. Written only by ``tools/sync_urdf_to_usd.py``.
``physics.usda``    Engine tuning: drives (stiffness and damping 0, ``maxForce``), joint speed limits,
                    articulation solver settings, collision offsets, physics materials. Reviewed by hand.
``collision.usda``  Collision shapes of ``assets/robots/collision_shapes.json`` that replace or extend those of the
                    base. Written only by ``tools/build_collision_layer.py``.
``interface.usda``  The layer to open or reference: it sublayers the four (strongest first) and carries the
                    root-layer metadata of the 4bb8828 crate (USD reads it from the opened layer only).
==================  =====================================================================================

Armature and joint friction are in no layer: the plant applies them at run time from the control JSON, the single
source of joint physics (DEC-03). The overlays own disjoint attributes, so their order does not matter; the base is
weakest, and :func:`ownership_problems` makes sure it authors nothing ``urdf.usda`` or ``physics.usda`` owns, so a
value of theirs is never shadowed and never only a duplicate.

``collision.usda`` owns prims instead of attribute names (DEC-95). It switches off the ``collisions`` scope of a body
and defines ``collision_shapes`` beside it, which the base does not have. Its only override of a base value is the
``radius`` of the mecanum roller spheres, a deliberate exception: the plant's wheel friction and the wheels'
collision groups find these spheres by path, so they can be neither replaced nor renamed.

Needs ``pxr`` (usd-core) and ``numpy``; Isaac Sim is not started.
"""
from __future__ import annotations

import enum
import json
import math
import re
import sys
from collections.abc import Callable, Iterator
from dataclasses import dataclass
from pathlib import Path
from xml.etree import ElementTree

from pxr import Sdf, Usd

REPO_ROOT = Path(__file__).resolve().parents[1]
ASSETS_DIR = REPO_ROOT / "assets"
sys.path.insert(0, str(REPO_ROOT / "src"))

from rby1_sim.models import registry  # noqa: E402  (tools run from a checkout without an install)

BASE, URDF, PHYSICS, INTERFACE = "robot.usd", "urdf.usda", "physics.usda", "interface.usda"
COLLISION = "collision.usda"
# interface.usda subLayers, strongest first
SUBLAYERS = (f"./{URDF}", f"./{PHYSICS}", f"./{COLLISION}", f"./{BASE}")
# Crate version of the frozen base: the version of the 4bb8828 files, which every Isaac Sim 5.x/6.x reads.
BASE_CRATE_VERSION = "0.9.0"
TIME_CODES_PER_SECOND = 60.0
# The URDF names of every robot asset, written by tools/sync_urdf_to_usd.py from the pinned URDFs and checked
# against them by --check (CI assets job): offline tests and tools use these real names instead of reading them
# back from urdf.usda, which would accept any move of URDF attributes between layers.
URDF_NAMES_FILE = "robots/urdf_names.json"


@dataclass(frozen=True)
class RobotAsset:
    """One robot model's layered USD and the URDF it models."""

    model: registry.ModelId
    urdf: str
    """Path of the URDF below the rby1-sdk repository root."""
    frozen_blob: str
    """Git blob of the 4bb8828 crate the base was frozen from (``tools/golden/golden_provenance.py``)."""
    root_body: str = "base"
    """USD body whose frame the other body frames are compared in (a link of the URDF)."""

    @property
    def config(self) -> registry.RBY1ModelConfig:
        return registry.model_config(self.model)

    @property
    def directory(self) -> str:
        """Below ``assets/``."""
        return str(Path(self.config.usd_relative_path).parent)

    def path(self, layer: str, assets_dir: Path = ASSETS_DIR) -> Path:
        return assets_dir / self.directory / layer

    @property
    def control_joints(self) -> frozenset[str]:
        """The joints the control JSON lists: their drives carry no gains (Core runs the servo)."""
        return frozenset(self.config.cpp_joint_names)


ROBOT_ASSETS = (
    RobotAsset(registry.A_1_2, "models/rby1a/urdf/model_v1.2.urdf", "3c0c198d0b5130ddf8eb4ed995cc70e318e91139"),
    RobotAsset(registry.M_1_2, "models/rby1m/urdf/model_v1.2.urdf", "1da3f206839a6addf67d41c373e5d7b1debc5b63"),
    RobotAsset(registry.M_1_3, "models/rby1m/urdf/model_v1.3.urdf", "f4d35c4e87c359625cf57d83923d4de94696a6d9"),
)


# ------------------------------------------------------------------
# Ownership
# ------------------------------------------------------------------

class Owner(enum.Enum):
    BASE = BASE
    URDF = URDF
    PHYSICS = PHYSICS
    COLLISION = COLLISION
    RUNTIME = "control JSON at run time"


URDF_INERTIAL_ATTRIBUTES = frozenset({"physics:mass", "physics:centerOfMass", "physics:diagonalInertia",
                                      "physics:principalAxes"})
URDF_LIMIT_ATTRIBUTES = frozenset({"physics:lowerLimit", "physics:upperLimit"})
# Engine tuning namespaces; physxJoint: is tuning except the joint physics the control JSON owns (RUNTIME_*).
PHYSICS_PREFIXES = ("drive:", "physxDrivePerformanceEnvelope:", "physxArticulation:", "physxCollision:",
                    "physxMaterial:", "physxJoint:")
PHYSICS_MATERIAL_ATTRIBUTES = frozenset({"physics:staticFriction", "physics:dynamicFriction", "physics:restitution"})
RUNTIME_ATTRIBUTES = frozenset({"physxJoint:armature", "physxJoint:jointFriction"})
RUNTIME_PREFIXES = ("physxJointAxis:",)


@dataclass(frozen=True)
class UrdfNames:
    """The URDF links with an inertial and the URDF joints with limits: the prims ``urdf.usda`` writes."""

    inertial_links: frozenset[str]
    limited_joints: frozenset[str]

    @classmethod
    def of(cls, urdf: ElementTree.Element) -> UrdfNames:
        return cls(
            frozenset(link.get("name") for link in urdf.findall("link") if link.find("inertial") is not None),
            frozenset(joint.get("name") for joint in urdf.findall("joint")
                      if joint.get("type") in ("revolute", "prismatic") and joint.find("limit") is not None),
        )


def urdf_names_record(rby1_sdk_commit: str, names: dict[str, tuple[str, UrdfNames]]) -> dict[str, object]:
    """The content of :data:`URDF_NAMES_FILE`; ``names`` maps a model id to its URDF path and names."""
    return {
        "rby1_sdk_commit": rby1_sdk_commit,
        "robots": {model: {"urdf": urdf, "inertial_links": sorted(found.inertial_links),
                           "limited_joints": sorted(found.limited_joints)}
                   for model, (urdf, found) in sorted(names.items())},
    }


def write_urdf_names(record: dict[str, object], assets_dir: Path = ASSETS_DIR) -> None:
    (assets_dir / URDF_NAMES_FILE).write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")


def read_urdf_names_record(assets_dir: Path = ASSETS_DIR) -> dict[str, object]:
    return json.loads((assets_dir / URDF_NAMES_FILE).read_text(encoding="utf-8"))


def committed_urdf_names(asset: RobotAsset, assets_dir: Path = ASSETS_DIR) -> UrdfNames:
    """The names of ``asset``'s URDF as :data:`URDF_NAMES_FILE` records them."""
    entry = read_urdf_names_record(assets_dir)["robots"][str(asset.model)]
    if entry["urdf"] != asset.urdf:
        raise ValueError(f"{URDF_NAMES_FILE}: {asset.model} records {entry['urdf']}, the asset models {asset.urdf}")
    return UrdfNames(frozenset(entry["inertial_links"]), frozenset(entry["limited_joints"]))


def owner_of(prim_name: str, attribute: str, urdf: UrdfNames) -> Owner:
    """The layer that may author ``attribute`` on a prim named ``prim_name``.

    Never :attr:`Owner.COLLISION`: what ``collision.usda`` may author depends on the prim's path, not on the
    attribute's name (:func:`_collision_problems`).
    """
    if attribute in URDF_INERTIAL_ATTRIBUTES and prim_name in urdf.inertial_links:
        return Owner.URDF
    if attribute in URDF_LIMIT_ATTRIBUTES and prim_name in urdf.limited_joints:
        return Owner.URDF
    if attribute in RUNTIME_ATTRIBUTES or attribute.startswith(RUNTIME_PREFIXES):
        return Owner.RUNTIME
    if attribute.startswith(PHYSICS_PREFIXES) or attribute in PHYSICS_MATERIAL_ATTRIBUTES:
        return Owner.PHYSICS
    return Owner.BASE


def prim_specs(layer: Sdf.Layer) -> Iterator[Sdf.PrimSpec]:
    """Every prim spec of a layer, parents before children (the robot assets have no variants)."""
    stack = list(reversed(layer.rootPrims))
    while stack:
        spec = stack.pop()
        yield spec
        stack.extend(reversed(spec.nameChildren))


def _overlay_problems(layer: Sdf.Layer, owner: Owner, urdf: UrdfNames) -> list[str]:
    """An overlay holds only ``over`` prims with attributes of its own; no schema, reference or relationship."""
    problems = []
    if layer.subLayerPaths:
        problems.append(f"{owner.value}: has subLayers")
    for spec in prim_specs(layer):
        if spec.specifier != Sdf.SpecifierOver or spec.typeName:
            problems.append(f"{owner.value}: {spec.path} is not a typeless 'over'")
        structural = [key for key in ("apiSchemas", "references", "payload", "inheritPaths", "specializes",
                                      "variantSetNames") if spec.HasInfo(key)]
        if structural:
            problems.append(f"{owner.value}: {spec.path} authors {', '.join(structural)}")
        if spec.relationships:
            problems.append(f"{owner.value}: {spec.path} authors relationships")
        for name in spec.attributes.keys():
            found = owner_of(spec.name, name, urdf)
            if found is not owner:
                problems.append(f"{owner.value}: {spec.path}.{name} belongs to {found.value}")
    return problems


# collision.usda: below a rigid body, the scope of the base's colliders and the scope of the table's shapes.
BASE_COLLIDERS, COLLISION_SHAPES = "collisions", "collision_shapes"
COLLISION_API = "PhysicsCollisionAPI"
_PLACEMENT_ATTRIBUTES = frozenset({"extent", "purpose", "xformOp:translate", "xformOpOrder"})
# The attributes of each shape type. A contact offset, a material or a mass is not among them: the first two are
# engine tuning (physics.usda, the plant), and a body's mass properties are the URDF's whatever its colliders are.
SHAPE_ATTRIBUTES = {
    "Cube": _PLACEMENT_ATTRIBUTES | {"size", "xformOp:orient", "xformOp:scale"},
    "Capsule": _PLACEMENT_ATTRIBUTES | {"axis", "radius", "height"},
}
# What the layer may hold beside prims. A sublayer or a relocation would change prims that are not its own.
_HEADER = frozenset({"documentation", "timeCodesPerSecond", "upAxis", "metersPerUnit"})
# An attribute that holds nothing but one value: no time samples, connections or metadata.
_PLAIN_ATTRIBUTE = frozenset({"typeName", "variability", "custom", "default"})
ROLLER_SPHERE_PATH = re.compile(r"/[^/]+/wheel_[a-z]+_link/Roller_\d+/Sphere_[0-5]")


def api_schemas(spec: Sdf.PrimSpec) -> list[str]:
    """The API schemas a prim spec applies."""
    return list(spec.GetInfo("apiSchemas").ApplyOperations([])) if spec.HasInfo("apiSchemas") else []


def _is_body(layer: Sdf.Layer, path: Sdf.Path) -> bool:
    spec = layer.GetPrimAtPath(path)
    return spec is not None and "PhysicsRigidBodyAPI" in api_schemas(spec)


@dataclass(frozen=True)
class _PrimRule:
    """What ``collision.usda`` may author on one prim."""

    role: str
    specifier: Sdf.Specifier = Sdf.SpecifierOver
    type_names: frozenset[str] = frozenset({""})
    metadata: frozenset[str] = frozenset()
    attributes: frozenset[str] = frozenset()
    in_base: bool = True
    """Whether the base has the prim (an override) or must not have it (a prim of the collision layer)."""


def _collision_rule(spec: Sdf.PrimSpec, base: Sdf.Layer) -> _PrimRule:
    path, parent = spec.path, spec.path.GetParentPath()
    if path.name == BASE_COLLIDERS and _is_body(base, parent):
        return _PrimRule("the base colliders of a body", metadata=frozenset({"active"}))
    if path.name == COLLISION_SHAPES and _is_body(base, parent):
        return _PrimRule("the shapes of a body", Sdf.SpecifierDef, frozenset({"Xform"}), in_base=False)
    if parent.name == COLLISION_SHAPES and _is_body(base, parent.GetParentPath()):
        return _PrimRule("a collision shape", Sdf.SpecifierDef, frozenset(SHAPE_ATTRIBUTES), frozenset({"apiSchemas"}),
                         SHAPE_ATTRIBUTES.get(spec.typeName, frozenset()), in_base=False)
    if ROLLER_SPHERE_PATH.fullmatch(str(path)):
        return _PrimRule("a roller sphere", attributes=frozenset({"radius"}))
    return _PrimRule("a parent of the prims above")


def _is_plain_value(attribute: Sdf.AttributeSpec) -> bool:
    return (set(attribute.ListInfoKeys()) == _PLAIN_ATTRIBUTE
            and not isinstance(attribute.default, Sdf.ValueBlock))  # a block hides the base's value


def _collision_problems(layer: Sdf.Layer, base: Sdf.Layer, urdf: UrdfNames) -> list[str]:
    """``collision.usda`` switches base colliders off, defines shapes beside them and sets roller radii; no more.

    Whether the values are those of the shape table is up to ``tools/build_collision_layer.py --check``.
    """
    problems = [f"{COLLISION}: has {key}" for key in sorted(set(layer.pseudoRoot.ListInfoKeys()) - _HEADER)]
    for spec in prim_specs(layer):
        rule = _collision_rule(spec, base)
        where = f"{COLLISION}: {spec.path}"
        if spec.specifier != rule.specifier or spec.typeName not in rule.type_names:
            authored = f"{spec.specifier.displayName.lower()} {spec.typeName}".strip()
            problems.append(f"{where} is authored as '{authored}', which {rule.role} may not be")
        if (base.GetPrimAtPath(spec.path) is not None) is not rule.in_base:
            problems.append(f"{where} is {'not in' if rule.in_base else 'also in'} the base")
        metadata = sorted(set(spec.ListInfoKeys()) - {"specifier", "typeName"} - rule.metadata)
        if metadata:
            problems.append(f"{where} authors {', '.join(metadata)}")
        if "active" in rule.metadata and not (spec.HasInfo("active") and spec.active is False):
            problems.append(f"{where} does not switch the base colliders off (active = false)")
        if "apiSchemas" in rule.metadata and api_schemas(spec) != [COLLISION_API]:
            problems.append(f"{where} applies {api_schemas(spec)}, expected [{COLLISION_API}]")
        if spec.relationships:
            problems.append(f"{where} authors relationships")
        for name in sorted(set(spec.attributes.keys()) - rule.attributes):
            found = owner_of(spec.name, name, urdf)
            problems.append(f"{where}.{name} " + (f"belongs to {found.value}" if found is not Owner.BASE else
                                                  f"is not an attribute of {rule.role}"))
        problems += [f"{where}.{name} is not a plain value" for name, attribute in spec.attributes.items()
                     if name in rule.attributes and not _is_plain_value(attribute)]
    return problems


def ownership_problems(asset: RobotAsset, urdf: UrdfNames, assets_dir: Path = ASSETS_DIR) -> list[str]:
    """Everything that breaks the layer contract of one robot directory (empty when it holds)."""
    paths = {layer: asset.path(layer, assets_dir) for layer in (BASE, URDF, PHYSICS, COLLISION, INTERFACE)}
    missing = [str(path) for path in paths.values() if not path.is_file()]
    if missing:
        return [f"missing {', '.join(missing)}"]
    layers = {name: Sdf.Layer.OpenAsAnonymous(str(path)) for name, path in paths.items()}
    problems = []
    base = layers[BASE]
    for spec in prim_specs(base):
        for name in spec.attributes.keys():
            found = owner_of(spec.name, name, urdf)
            if found is not Owner.BASE:
                problems.append(f"{BASE}: {spec.path}.{name} belongs to {found.value}")
    problems += _overlay_problems(layers[URDF], Owner.URDF, urdf)
    problems += _overlay_problems(layers[PHYSICS], Owner.PHYSICS, urdf)
    problems += _collision_problems(layers[COLLISION], base, urdf)
    interface = layers[INTERFACE]
    if tuple(interface.subLayerPaths) != SUBLAYERS:
        problems.append(f"{INTERFACE}: subLayers {list(interface.subLayerPaths)}, expected {list(SUBLAYERS)}")
    if interface.rootPrims:
        problems.append(f"{INTERFACE}: authors prims; it may only compose the other layers")
    if interface.defaultPrim != base.defaultPrim or not base.defaultPrim:
        problems.append(f"{INTERFACE}: defaultPrim '{interface.defaultPrim}', the base's is '{base.defaultPrim}'")
    for name, layer in layers.items():
        if layer.timeCodesPerSecond != TIME_CODES_PER_SECOND:
            problems.append(f"{name}: timeCodesPerSecond {layer.timeCodesPerSecond}, expected {TIME_CODES_PER_SECOND}")
    return problems


# ------------------------------------------------------------------
# Composed comparison (the P5.04 acceptance: flatten diff)
# ------------------------------------------------------------------

@dataclass(frozen=True)
class Difference:
    path: str
    """Prim path, or ``<prim>.<property>``."""
    old: object
    new: object

    def __str__(self) -> str:
        return f"{self.path}: {self.old!r} -> {self.new!r}"


_ABSENT = "<absent>"


def _equal(old: object, new: object) -> bool:
    if isinstance(old, float) and isinstance(new, float) and math.isnan(old) and math.isnan(new):
        return True
    try:
        return bool(old == new)
    except (TypeError, ValueError):
        return False


def _prim_summary(prim: Usd.Prim) -> dict[str, object]:
    return {
        "type": str(prim.GetTypeName()),
        "apiSchemas": tuple(prim.GetAppliedSchemas()),
        "active": prim.IsActive(),
        "instanceable": prim.IsInstanceable(),
    }


def _properties(prim: Usd.Prim) -> dict[str, object]:
    """Authored value (default time) of each attribute, connection list, and relationship targets."""
    values: dict[str, object] = {}
    for attribute in prim.GetAttributes():
        if attribute.HasAuthoredValue():
            values[attribute.GetName()] = attribute.Get()
        if attribute.HasAuthoredConnections():
            values[f"{attribute.GetName()}.connect"] = tuple(str(p) for p in attribute.GetConnections())
    for relationship in prim.GetRelationships():
        if relationship.HasAuthoredTargets():
            values[f"{relationship.GetName()}.targets"] = tuple(str(p) for p in relationship.GetTargets())
    return values


# Metadata USD and Kit read from the root layer only (a sublayer's is ignored): the layer a user opens must carry
# the old crate's, or the saved stage, camera and render settings are lost.
ROOT_LAYER_METADATA = ("defaultPrim", "upAxis", "metersPerUnit", "timeCodesPerSecond", "startTimeCode",
                       "endTimeCode", "customLayerData")
# customLayerData entry of the authoring tool: the source file's own path and lock state, nothing a stage uses.
AUTHORING_TOOL_LAYER_DATA = "omni_layer"


def root_layer_metadata(layer: Sdf.Layer) -> dict[str, object]:
    """The :data:`ROOT_LAYER_METADATA` that ``layer`` authors, without the authoring tool's entry."""
    root = layer.pseudoRoot
    values = {key: root.GetInfo(key) for key in ROOT_LAYER_METADATA if root.HasInfo(key)}
    custom = {key: value for key, value in dict(values.pop("customLayerData", {})).items()
              if key != AUTHORING_TOOL_LAYER_DATA}
    if custom:
        values["customLayerData"] = custom
    return values


def composed_differences(old: Usd.Stage, new: Usd.Stage) -> list[Difference]:
    """Root-layer metadata, prim and property differences of two composed stages (every prim, also inactive and
    abstract ones). A metadata difference has the path ``@root layer@<key>`` and is never a declared change."""
    def prims(stage: Usd.Stage) -> dict[str, Usd.Prim]:
        return {str(prim.GetPath()): prim for prim in stage.TraverseAll()}

    old_metadata, new_metadata = root_layer_metadata(old.GetRootLayer()), root_layer_metadata(new.GetRootLayer())
    differences = [Difference(f"@root layer@{key}", old_metadata.get(key, _ABSENT), new_metadata.get(key, _ABSENT))
                   for key in ROOT_LAYER_METADATA
                   if not _equal(old_metadata.get(key, _ABSENT), new_metadata.get(key, _ABSENT))]
    old_prims, new_prims = prims(old), prims(new)
    differences += [Difference(path, "prim", _ABSENT) for path in sorted(old_prims.keys() - new_prims.keys())]
    differences += [Difference(path, _ABSENT, "prim") for path in sorted(new_prims.keys() - old_prims.keys())]
    for path in sorted(old_prims.keys() & new_prims.keys()):
        old_summary, new_summary = _prim_summary(old_prims[path]), _prim_summary(new_prims[path])
        differences += [Difference(f"{path}<{key}>", old_summary[key], new_summary[key])
                        for key in old_summary if not _equal(old_summary[key], new_summary[key])]
        old_values, new_values = _properties(old_prims[path]), _properties(new_prims[path])
        for name in sorted(old_values.keys() | new_values.keys()):
            before, after = old_values.get(name, _ABSENT), new_values.get(name, _ABSENT)
            if not _equal(before, after):
                differences.append(Difference(f"{path}.{name}", before, after))
    return differences


# The changes P5.04 declares between the 4bb8828 crate and the layered asset, as (name, rule). A rule takes the
# prim name, the attribute name and the new value and says whether a difference is that change. They do not cover
# collision.usda, which changes the colliders on purpose: the comparison mutes that layer, and the shape table says
# what it changes.
SOLVER_ITERATIONS = {"physxArticulation:solverPositionIterationCount": 4,
                     "physxArticulation:solverVelocityIterationCount": 1}
DRIVE_GAINS = frozenset({"drive:angular:physics:stiffness", "drive:angular:physics:damping"})


def declared_changes(asset: RobotAsset) -> tuple[tuple[str, Callable[[str, str, object], bool]], ...]:
    control_joints = asset.control_joints
    return (
        ("drive stiffness and damping of the control JSON joints are 0 (Core runs the servo)",
         lambda prim, name, new: prim in control_joints and name in DRIVE_GAINS and new == 0.0),
        ("articulation solver iterations as the plant sets them (4 position, 1 velocity)",
         lambda prim, name, new: name in SOLVER_ITERATIONS and new == SOLVER_ITERATIONS[name]),
        ("armature and joint friction are applied from the control JSON at run time, not stored",
         lambda prim, name, new: owner_of(prim, name, UrdfNames(frozenset(), frozenset())) is Owner.RUNTIME
         and new == _ABSENT),
    )


def undeclared_differences(asset: RobotAsset, differences: list[Difference]) -> list[Difference]:
    """The differences that are not one of :func:`declared_changes` (empty when the layering is faithful)."""
    rules = declared_changes(asset)
    undeclared = []
    for difference in differences:
        prim_path, _, name = difference.path.rpartition(".")
        prim = prim_path.rsplit("/", 1)[-1]
        if not (name and any(rule(prim, name, difference.new) for _, rule in rules)):
            undeclared.append(difference)
    return undeclared
