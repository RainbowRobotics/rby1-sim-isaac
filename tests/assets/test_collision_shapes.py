# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The reader of assets/robots/collision_shapes.json (tools/collision_shapes.py) refuses what would pass unnoticed."""
from __future__ import annotations

import copy
import json
import math
from collections.abc import Callable
from pathlib import Path

import collision_shapes as shapes
import pytest

BOX = {"name": "box_0", "type": "box", "center": [0.0, 0.1, 0.2], "size": [0.3, 0.4, 0.5]}
CAPSULE = {"name": "capsule_0", "type": "capsule", "center": [0.0, 0.0, -0.1], "axis": "Z", "radius": 0.05, "height": 0.2}
DOCUMENT = {
    "schema_version": shapes.SCHEMA_VERSION,
    "units": "m",
    "shape_sets": {
        "arm": {"source": "test", "bodies": {"link_1": [BOX, CAPSULE], "link_2": [BOX]}},
        "hand": {"source": "test", "bodies": {"palm": [BOX]}},
    },
    "roller_sets": {"wheel": {"source": "test", "wheel_radius": 0.076, "roller_center_radius": 0.06,
                              "radii": {"Sphere_0": 0.01, "Sphere_1": 0.016}}},
    "robots": {"m": {"shape_sets": ["arm"], "keep_base_colliders": ["link_2"], "roller_set": "wheel"}},
    "grippers": {"claw": {"left": "hand", "right": "hand"}},
}


def edited(edit: Callable[[dict], None]) -> dict:
    document = copy.deepcopy(DOCUMENT)
    edit(document)
    return document


def test_a_valid_table_is_read() -> None:
    table = shapes.parse_table(DOCUMENT)
    robot = table.robots["m"]
    assert robot.bodies["link_1"] == (
        shapes.Box("box_0", (0.0, 0.1, 0.2), (0.3, 0.4, 0.5)),
        shapes.Capsule("capsule_0", (0.0, 0.0, -0.1), "Z", 0.05, 0.2))
    assert robot.keep_base_colliders == {"link_2"}
    assert robot.rollers is not None and robot.rollers.radii == {"Sphere_0": 0.01, "Sphere_1": 0.016}
    assert table.grippers["claw"]["left"].keys() == {"palm"}


def _link_1(document: dict) -> list[dict]:
    return document["shape_sets"]["arm"]["bodies"]["link_1"]


REFUSED = {
    "another schema version": (lambda d: d.update(schema_version="2.0"), "schema_version '2.0'"),
    "unknown key of the table": (lambda d: d.update(comment="x"), "table: unknown comment"),
    "missing key of the table": (lambda d: d.pop("grippers"), "table: missing grippers"),
    "unknown key of a shape": (lambda d: _link_1(d)[0].update(mass=1.0), r"arm\.link_1\[0\]: unknown mass"),
    "key of the other shape type": (lambda d: _link_1(d)[1].update(size=[1, 1, 1]), "unknown size"),
    "unknown shape type": (lambda d: _link_1(d)[0].update(type="sphere"), "type 'sphere'"),
    "size of zero": (lambda d: _link_1(d)[0].update(size=[0.3, 0.0, 0.5]), "must be positive"),
    "negative radius": (lambda d: _link_1(d)[1].update(radius=-0.05), "must be positive"),
    "two numbers for a center": (lambda d: _link_1(d)[0].update(center=[0.0, 0.1]), "expected 3 finite numbers"),
    "a size that is not finite": (lambda d: _link_1(d)[0].update(size=[1.0, math.nan, 1.0]), "finite numbers"),
    "a quaternion that is not a unit one": (lambda d: _link_1(d)[0].update(orientation=[0.9, 0.1, 0.0, 0.0]),
                                            "expected a unit quaternion"),
    "an axis in lower case": (lambda d: _link_1(d)[1].update(axis="z"), "axis: 'z'"),
    "two shapes of one name": (lambda d: _link_1(d)[1].update(name="box_0"), "unique shape names"),
    "a name USD cannot use": (lambda d: _link_1(d)[0].update(name="box-0"), "not a USD prim name"),
    "a body without shapes": (lambda d: d["shape_sets"]["arm"]["bodies"].update(link_1=[]), "at least one shape"),
    "a body in two sets of a robot": (lambda d: d["shape_sets"]["hand"]["bodies"].update(link_2=[BOX])
                                      or d["robots"]["m"].update(shape_sets=["arm", "hand"]), "link_2 again"),
    "a kept body without shapes": (lambda d: d["robots"]["m"].update(keep_base_colliders=["link_3"]), "link_3"),
    "a shape set that does not exist": (lambda d: d["robots"]["m"].update(shape_sets=["leg"]), "no set named 'leg'"),
    "a set nothing uses": (lambda d: d["robots"]["m"].update(shape_sets=[], keep_base_colliders=[]),
                           "no robot or gripper uses arm"),
    "a gripper without a right side": (lambda d: d["grippers"]["claw"].pop("right"), "missing right"),
}


@pytest.mark.parametrize("edit, message", REFUSED.values(), ids=REFUSED.keys())
def test_a_broken_table_is_refused(edit: Callable[[dict], None], message: str) -> None:
    with pytest.raises(shapes.TableError, match=message):
        shapes.parse_table(edited(edit))


def test_a_body_listed_twice_is_refused(tmp_path: Path) -> None:
    """json.loads alone would keep only the last of the two."""
    path = tmp_path / "table.json"
    path.write_text(json.dumps(DOCUMENT).replace('"link_2": [', '"link_1": [', 1), encoding="utf-8")
    with pytest.raises(shapes.TableError, match="listed twice: link_1"):
        shapes.read_table(path)


def test_touching_radius_puts_every_sphere_on_the_wheel_circle() -> None:
    rollers = shapes.parse_table(DOCUMENT).robots["m"].rollers
    assert rollers.touching_radius(0.0) == pytest.approx(0.016)
    # 20 mm along an axis at 45 deg: 14.14 mm across the wheel's axis and 14.14 mm along it
    assert math.hypot(0.06, 0.02 / math.sqrt(2)) + rollers.touching_radius(0.02) == pytest.approx(0.076)
