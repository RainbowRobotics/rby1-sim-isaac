# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The collision shape table ``assets/robots/collision_shapes.json``: its data model and its strict reader.

The table is the single source of the shapes that ``tools/build_collision_layer.py`` writes into the USD assets. It
is edited by hand, so the reader refuses everything that would otherwise pass unnoticed into an asset: unknown or
missing keys, a body or key listed twice, a size that is not positive, a quaternion that is not a unit one, a shape
set that no robot or gripper uses.

Lengths are in m and every shape is in the frame of its body. A capsule's height is the length of its cylinder,
without the caps (as in USD and in URDF). Standard library only.
"""
from __future__ import annotations

import json
import math
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

TABLE_FILE = "robots/collision_shapes.json"
"""Path of the table below ``assets/``."""
SCHEMA_VERSION = "1.0"
AXES = ("X", "Y", "Z")
GRIPPER_SIDES = ("left", "right")
IDENTITY = (1.0, 0.0, 0.0, 0.0)
# The table rounds a quaternion to 9 digits; a norm further off than this is a typing error, not rounding.
UNIT_QUATERNION_TOLERANCE = 1e-6


class TableError(ValueError):
    """The table cannot be read, breaks its schema, or does not fit the assets it describes."""


@dataclass(frozen=True)
class Box:
    name: str
    center: tuple[float, float, float]
    size: tuple[float, float, float]
    orientation: tuple[float, float, float, float] = IDENTITY
    """Unit quaternion (w, x, y, z)."""


@dataclass(frozen=True)
class Capsule:
    name: str
    center: tuple[float, float, float]
    axis: str
    radius: float
    height: float


Shape = Box | Capsule
Bodies = Mapping[str, tuple[Shape, ...]]


@dataclass(frozen=True)
class RollerSet:
    """Radii of the collision spheres of a mecanum roller, whose axis is at 45 deg to the wheel's axis."""

    wheel_radius: float
    roller_center_radius: float
    """Distance of the roller centers from the wheel's axis."""
    radii: Mapping[str, float]
    """Radius by sphere prim name."""

    def touching_radius(self, offset: float) -> float:
        """Radius with which a sphere at ``offset`` along the roller axis touches the wheel's circle from inside."""
        return self.wheel_radius - math.sqrt(self.roller_center_radius ** 2 + offset ** 2 / 2.0)


@dataclass(frozen=True)
class RobotColliders:
    bodies: Bodies
    keep_base_colliders: frozenset[str]
    """Bodies whose colliders in the frozen base stay active next to the shapes of the table."""
    rollers: RollerSet | None


@dataclass(frozen=True)
class CollisionTable:
    robots: Mapping[str, RobotColliders]
    """By model id (``a_1.2``)."""
    grippers: Mapping[str, Mapping[str, Bodies]]
    """By gripper name and side."""


def read_table(path: Path) -> CollisionTable:
    """Read and check the table; raises :class:`TableError` with the place of the first problem."""
    try:
        document = json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=_unique_keys)
    except OSError as error:
        raise TableError(f"{path}: {error.strerror}") from error
    except json.JSONDecodeError as error:
        raise TableError(f"{path}: {error}") from error
    return parse_table(document)


def parse_table(document: object) -> CollisionTable:
    version = document.get("schema_version") if isinstance(document, dict) else None
    if version != SCHEMA_VERSION:  # before the keys: another version may have other keys
        raise TableError(f"schema_version {version!r}, this reader knows {SCHEMA_VERSION}")
    fields = _fields(document, "table", "schema_version", "units", "shape_sets", "roller_sets", "robots", "grippers")
    shape_sets = {name: _shape_set(entry, f"shape_sets.{name}")
                  for name, entry in _mapping(fields["shape_sets"], "shape_sets").items()}
    roller_sets = {name: _roller_set(entry, f"roller_sets.{name}")
                   for name, entry in _mapping(fields["roller_sets"], "roller_sets").items()}
    used: set[str] = set()
    robots = {model: _robot(entry, f"robots.{model}", shape_sets, roller_sets, used)
              for model, entry in _mapping(fields["robots"], "robots").items()}
    grippers = {name: {side: _lookup(shape_sets, shape_set, f"grippers.{name}.{side}", used)
                       for side, shape_set in _fields(entry, f"grippers.{name}", *GRIPPER_SIDES).items()}
                for name, entry in _mapping(fields["grippers"], "grippers").items()}
    unused = sorted((shape_sets.keys() | roller_sets.keys()) - used)
    if unused:
        raise TableError(f"no robot or gripper uses {', '.join(unused)}")
    return CollisionTable(robots, grippers)


def _unique_keys(pairs: list[tuple[str, object]]) -> dict[str, object]:
    """A JSON object; the standard reader would keep only the last of two equal keys."""
    result = dict(pairs)
    if len(result) != len(pairs):
        keys = [key for key, _ in pairs]
        raise TableError(f"listed twice: {', '.join(sorted({key for key in keys if keys.count(key) > 1}))}")
    return result


def _robot(entry: object, where: str, shape_sets: Mapping[str, Bodies], roller_sets: Mapping[str, RollerSet],
           used: set[str]) -> RobotColliders:
    fields = _fields(entry, where, "shape_sets", "keep_base_colliders", "roller_set")
    bodies: dict[str, tuple[Shape, ...]] = {}
    for name in _texts(fields["shape_sets"], f"{where}.shape_sets"):
        shapes = _lookup(shape_sets, name, f"{where}.shape_sets", used)
        if repeated := sorted(bodies.keys() & shapes.keys()):
            raise TableError(f"{where}: {name} gives shapes to {', '.join(repeated)} again")
        bodies |= shapes
    keep = frozenset(_texts(fields["keep_base_colliders"], f"{where}.keep_base_colliders"))
    if unknown := sorted(keep - bodies.keys()):
        raise TableError(f"{where}.keep_base_colliders: {', '.join(unknown)} gets no shapes, so nothing replaces its "
                         "base colliders")
    rollers = None if fields["roller_set"] is None else _lookup(roller_sets, fields["roller_set"],
                                                                f"{where}.roller_set", used)
    return RobotColliders(bodies, keep, rollers)


def _shape_set(entry: object, where: str) -> Bodies:
    fields = _fields(entry, where, "source", "bodies")
    _text(fields["source"], f"{where}.source")
    bodies = {}
    for body, entries in _mapping(fields["bodies"], f"{where}.bodies").items():
        shapes = tuple(_shape(shape, f"{where}.{body}[{index}]")
                       for index, shape in enumerate(_list(entries, f"{where}.{body}")))
        names = [shape.name for shape in shapes]
        if not shapes or len(set(names)) != len(names):
            raise TableError(f"{where}.{body}: needs at least one shape and unique shape names, got {names}")
        bodies[body] = shapes
    return bodies


def _shape(entry: object, where: str) -> Shape:
    kind = entry.get("type") if isinstance(entry, dict) else None
    if kind == "box":
        fields = _fields(entry, where, "name", "type", "center", "size", optional=("orientation",))
        orientation = _numbers(fields.get("orientation", list(IDENTITY)), 4, f"{where}.orientation")
        if abs(math.hypot(*orientation) - 1.0) > UNIT_QUATERNION_TOLERANCE:
            raise TableError(f"{where}.orientation: norm {math.hypot(*orientation)}, expected a unit quaternion")
        return Box(_prim_name(fields["name"], where), _numbers(fields["center"], 3, f"{where}.center"),
                   _positive(_numbers(fields["size"], 3, f"{where}.size"), f"{where}.size"), orientation)
    if kind == "capsule":
        fields = _fields(entry, where, "name", "type", "center", "axis", "radius", "height")
        if fields["axis"] not in AXES:
            raise TableError(f"{where}.axis: {fields['axis']!r}, expected one of {', '.join(AXES)}")
        radius, height = _positive(_numbers([fields["radius"], fields["height"]], 2, where), where)
        return Capsule(_prim_name(fields["name"], where), _numbers(fields["center"], 3, f"{where}.center"),
                       fields["axis"], radius, height)
    raise TableError(f"{where}: type {kind!r}, expected box or capsule")


def _roller_set(entry: object, where: str) -> RollerSet:
    fields = _fields(entry, where, "source", "wheel_radius", "roller_center_radius", "radii")
    _text(fields["source"], f"{where}.source")
    radii = _mapping(fields["radii"], f"{where}.radii")
    values = _positive(_numbers(list(radii.values()), len(radii), f"{where}.radii"), f"{where}.radii")
    wheel, center = _positive(_numbers([fields["wheel_radius"], fields["roller_center_radius"]], 2, where), where)
    return RollerSet(wheel, center, dict(zip(radii, values, strict=True)))


def _fields(entry: object, where: str, *required: str, optional: tuple[str, ...] = ()) -> dict[str, object]:
    """The keys of a JSON object, all of ``required`` and nothing but ``required`` and ``optional``."""
    found = _mapping(entry, where)
    missing, unknown = sorted(set(required) - found.keys()), sorted(found.keys() - {*required, *optional})
    if missing or unknown:
        raise TableError(f"{where}: " + "; ".join(f"{label} {', '.join(keys)}" for label, keys in
                                                  (("missing", missing), ("unknown", unknown)) if keys))
    return found


def _lookup(sets: Mapping[str, object], name: object, where: str, used: set[str]):
    if _text(name, where) not in sets:
        raise TableError(f"{where}: no set named {name!r}")
    used.add(name)
    return sets[name]


def _mapping(value: object, where: str) -> dict[str, object]:
    if not isinstance(value, dict):
        raise TableError(f"{where}: expected an object, got {value!r}")
    return value


def _list(value: object, where: str) -> list:
    if not isinstance(value, list):
        raise TableError(f"{where}: expected a list, got {value!r}")
    return value


def _text(value: object, where: str) -> str:
    if not isinstance(value, str) or not value:
        raise TableError(f"{where}: expected a text, got {value!r}")
    return value


def _texts(value: object, where: str) -> list[str]:
    return [_text(item, where) for item in _list(value, where)]


def _prim_name(value: object, where: str) -> str:
    """A name that is also a USD prim name."""
    if not (_text(value, f"{where}.name").isidentifier() and value.isascii()):
        raise TableError(f"{where}.name: {value!r} is not a USD prim name")
    return value


def _numbers(value: object, count: int, where: str) -> tuple[float, ...]:
    values = _list(value, where)
    if len(values) != count or not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                                       for v in values):
        raise TableError(f"{where}: expected {count} finite numbers, got {values}")
    return tuple(float(v) for v in values)


def _positive(values: tuple[float, ...], where: str) -> tuple[float, ...]:
    if min(values, default=1.0) <= 0.0:
        raise TableError(f"{where}: sizes must be positive, got {list(values)}")
    return values
