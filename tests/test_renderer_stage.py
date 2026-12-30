# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The USD half of the renderer split (P5.03) without Kit: the plant's ``stage_scene`` and the renderer's
``VisualStage``, on stages built with usd-core (``pxr``). Skipped where usd-core is not installed."""
from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

pxr = pytest.importorskip("pxr")
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402

from rby1_sim.common.errors import ConfigError, MismatchError  # noqa: E402
from rby1_sim.common.pose_publisher import PoseStreamPublisher, scene_reference  # noqa: E402
from rby1_sim.common.pose_receiver import PoseLayout, pose_matrices  # noqa: E402
from rby1_sim.isaac.physics_process import stage_scene  # noqa: E402
from rby1_sim.isaac.renderer import VisualStage  # noqa: E402

BASE = "/World/RBY1/base"
TORSO = "/World/RBY1/base/link_torso_1"
RIGHT_ARM_6 = "/World/RBY1/base/link_torso_1/link_right_arm_6"
BODIES = (BASE, TORSO, RIGHT_ARM_6)


def _robot_asset(directory: Path) -> Path:
    """A robot in the shape the plant's assets have: nested rigid bodies with their own offsets and a scale, a joint,
    a physics scene and an articulation root, all of which the visual copy must neutralise."""
    path = directory / "robot.usda"
    stage = Usd.Stage.CreateNew(str(path))
    root = UsdGeom.Xform.Define(stage, "/robot")
    stage.SetDefaultPrim(root.GetPrim())
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    UsdPhysics.Scene.Define(stage, "/robot/physicsScene")
    parent = "/robot"
    for index, name in enumerate(("base", "link_torso_1", "link_right_arm_6")):
        body = UsdGeom.Xform.Define(stage, f"{parent}/{name}")
        body.AddTranslateOp().Set(Gf.Vec3d(0.1 * (index + 1), 0.2, 0.3))
        body.AddRotateZOp().Set(30.0 * index)
        if index == 1:
            body.AddScaleOp().Set(Gf.Vec3f(2.0, 2.0, 2.0))  # a parent's scale must not reach its children's poses
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        UsdPhysics.CollisionAPI.Apply(UsdGeom.Cube.Define(stage, f"{parent}/{name}/collider").GetPrim())
        parent = f"{parent}/{name}"
    UsdPhysics.RevoluteJoint.Define(stage, "/robot/base/torso_1")
    stage.GetRootLayer().Save()
    return path


def _physics_stage(directory: Path) -> tuple[Usd.Stage, Path]:
    """The plant's stage: references authored in its root layer, plus overrides that change no pixel."""
    asset = _robot_asset(directory)
    gripper = directory / "gripper.usda"
    gripper_stage = Usd.Stage.CreateNew(str(gripper))
    UsdGeom.Xform.Define(gripper_stage, "/gripper")
    gripper_stage.GetRootLayer().Save()
    ground = directory / "ground.usda"
    ground_stage = Usd.Stage.CreateNew(str(ground))
    ground_stage.SetDefaultPrim(UsdGeom.Xform.Define(ground_stage, "/ground").GetPrim())
    ground_stage.GetRootLayer().Save()

    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")
    # Authored child first and ground last: the scene must still list parents first, then by path.
    gripper_prim = UsdGeom.Xform.Define(stage, "/World/RBY1/gripper_right").GetPrim()
    gripper_prim.GetReferences().AddReference(str(gripper), Sdf.Path("/gripper"))
    robot = stage.GetPrimAtPath("/World/RBY1")
    robot.GetReferences().AddReference(str(asset))
    UsdGeom.Xformable(robot).AddTranslateOp().Set(Gf.Vec3d(5.0, 5.0, 5.0))
    UsdGeom.Xform.Define(stage, "/World/Mirror").GetPrim().GetReferences().AddInternalReference("/World/RBY1")
    UsdGeom.Xform.Define(stage, "/World/GroundPlane").GetPrim().GetReferences().AddReference(str(ground))
    return stage, asset


def _layout(stage: Usd.Stage, directory: Path, bodies=BODIES) -> PoseLayout:
    """The layout the physics process writes and the renderer reads, through the file."""
    publisher = PoseStreamPublisher(("127.0.0.1", 5010), bodies, scene=stage_scene(stage))
    try:
        publisher.write_layout(directory / "pose_layout.json")
    finally:
        publisher.close()
    return PoseLayout.read(directory / "pose_layout.json")


def _random_poses(count: int, seed: int) -> np.ndarray:
    rng = np.random.default_rng(seed)
    quaternions = rng.normal(size=(count, 4))
    quaternions /= np.linalg.norm(quaternions, axis=1, keepdims=True)
    return np.hstack([rng.uniform(-2.0, 2.0, size=(count, 3)), quaternions])


def _rotate(quaternion: np.ndarray, vector: np.ndarray) -> np.ndarray:
    """``q v q*`` for a unit ``(x, y, z, w)`` quaternion, written apart from pose_matrices' matrix formula."""
    axis, w = quaternion[:3], quaternion[3]
    return vector + 2.0 * w * np.cross(axis, vector) + 2.0 * np.cross(axis, np.cross(axis, vector))


# --- stage_scene (the plant side) -------------------------------------------------------------------------------------

def test_stage_scene_lists_external_references_parents_first_with_their_target_prims(tmp_path) -> None:
    stage, asset = _physics_stage(tmp_path)
    scene = stage_scene(stage)
    assert (scene["up_axis"], scene["meters_per_unit"]) == ("Z", 1.0)
    # The internal reference (/World/Mirror) has no asset to compose from and is left out.
    assert scene["references"] == [
        scene_reference("/World/GroundPlane", str(tmp_path / "ground.usda")),
        scene_reference("/World/RBY1", str(asset)),
        scene_reference("/World/RBY1/gripper_right", str(tmp_path / "gripper.usda"), "/gripper"),
    ]


def test_stage_scene_of_a_stage_without_references_is_empty(tmp_path) -> None:
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, 0.01)
    UsdGeom.Xform.Define(stage, "/World")
    assert stage_scene(stage) == {"up_axis": "Y", "meters_per_unit": 0.01, "references": []}


# --- VisualStage (the renderer side) ----------------------------------------------------------------------------------

def test_visual_stage_puts_nested_bodies_at_their_world_poses(tmp_path) -> None:
    physics, _ = _physics_stage(tmp_path)
    visual_stage = Usd.Stage.CreateInMemory()
    visual = VisualStage(visual_stage, _layout(physics, tmp_path))
    cache = UsdGeom.XformCache()
    for seed in range(3):  # also a second and third apply: each pose replaces the last, nothing accumulates
        poses = _random_poses(len(BODIES), seed)
        visual.apply(poses)
        cache.Clear()
        for path, pose, expected in zip(BODIES, poses, pose_matrices(poses), strict=True):
            world = cache.GetLocalToWorldTransform(visual_stage.GetPrimAtPath(path))
            np.testing.assert_allclose(np.array(world), expected, atol=1e-9)
            # The same in plain terms: the body origin at p, its x axis turned by q.
            np.testing.assert_allclose(np.array(world.Transform(Gf.Vec3d(0, 0, 0))), pose[:3], atol=1e-9)
            np.testing.assert_allclose(np.array(world.TransformDir(Gf.Vec3d(1, 0, 0))),
                                       _rotate(pose[3:], np.array([1.0, 0.0, 0.0])), atol=1e-9)


def test_visual_stage_switches_physics_off_in_the_session_layer_only(tmp_path) -> None:
    physics, _ = _physics_stage(tmp_path)
    visual_stage = Usd.Stage.CreateInMemory()
    VisualStage(visual_stage, _layout(physics, tmp_path))
    assert UsdGeom.GetStageUpAxis(visual_stage) == UsdGeom.Tokens.z
    assert not visual_stage.GetPrimAtPath("/World/RBY1/physicsScene").IsActive()
    assert not visual_stage.GetPrimAtPath("/World/RBY1/base/torso_1").IsActive()
    assert not visual_stage.GetPrimAtPath("/World/RBY1").HasAPI(UsdPhysics.ArticulationRootAPI)
    for path in BODIES:
        prim = visual_stage.GetPrimAtPath(path)
        assert UsdPhysics.RigidBodyAPI(prim).GetRigidBodyEnabledAttr().Get() is False
        assert UsdPhysics.CollisionAPI(prim.GetChild("collider")).GetCollisionEnabledAttr().Get() is False
        assert UsdGeom.Xformable(prim).GetResetXformStack()
        # The pose opinions are session-layer opinions: the root layer only holds the composed references.
        assert visual_stage.GetRootLayer().GetPrimAtPath(path) is None
        assert visual_stage.GetSessionLayer().GetPrimAtPath(path) is not None
    assert visual_stage.GetRootLayer().GetPrimAtPath("/World/GroundPlane").referenceList.GetAddedOrExplicitItems()


def test_visual_stage_refuses_a_layout_without_scene_or_with_a_body_it_cannot_find(tmp_path) -> None:
    physics, _ = _physics_stage(tmp_path)
    layout = _layout(physics, tmp_path)
    without_scene = PoseLayout(layout.session_id, layout.layout_id, layout.bodies, layout.target, None, "0.1")
    with pytest.raises(ConfigError, match="has no scene to draw"):
        VisualStage(Usd.Stage.CreateInMemory(), without_scene)
    with pytest.raises(MismatchError, match="is not in the composed scene"):
        VisualStage(Usd.Stage.CreateInMemory(), _layout(physics, tmp_path, (*BODIES, "/World/RBY1/link_head_0")))
