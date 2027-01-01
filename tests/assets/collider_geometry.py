# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Colliders and visual surfaces of a composed USD asset as numpy geometry, for the asset tests (pxr and numpy only).

Everything is in the frame of the stage, as authored: for a robot the zero pose, standing on the ground z = 0.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics

AXES = {"X": 0, "Y": 1, "Z": 2}


@dataclass(frozen=True)
class Collider:
    """One active collider: a shape centred on its own frame.

    ``half_extents`` are those of a box; for a round shape (``axis`` set) the one along the axis is half the length of
    its straight part, and ``radius`` is the radius.
    """

    path: str
    body: str
    """Name of the rigid body."""
    kind: str
    """USD type name."""
    pose: np.ndarray
    """Transform (4, 4) without scale, for column vectors."""
    half_extents: np.ndarray
    axis: int | None = None
    radius: float = 0.0

    def distance(self, points: np.ndarray) -> np.ndarray:
        """Distance (n,) of each point (n, 3) to the shape; 0 inside."""
        local = np.abs((points - self.pose[:3, 3]) @ self.pose[:3, :3])
        if self.axis is None:
            return np.linalg.norm(np.maximum(local - self.half_extents, 0.0), axis=1)
        along = np.maximum(local[:, self.axis] - self.half_extents[self.axis], 0.0)
        across = np.linalg.norm(np.delete(local, self.axis, axis=1), axis=1)
        if self.kind == "Cylinder":
            return np.hypot(along, np.maximum(across - self.radius, 0.0))
        return np.maximum(np.hypot(along, across) - self.radius, 0.0)  # Capsule, Sphere

    def lowest(self) -> float:
        """Smallest z of the shape."""
        down = np.abs(self.pose[2, :3])
        if self.axis is None:
            return self.pose[2, 3] - down @ self.half_extents
        straight = down[self.axis] * self.half_extents[self.axis]
        rim = np.sqrt(max(1.0 - down[self.axis] ** 2, 0.0)) if self.kind == "Cylinder" else 1.0
        return self.pose[2, 3] - straight - rim * self.radius


def body_poses(stage: Usd.Stage) -> dict[str, np.ndarray]:
    """Pose (4, 4) of every rigid body by name (the rollers of four wheels share their names: the last one counts)."""
    cache = UsdGeom.XformCache()
    return {prim.GetName(): np.array(cache.GetLocalToWorldTransform(prim)).T
            for prim in stage.Traverse() if prim.HasAPI(UsdPhysics.RigidBodyAPI)}


def _body_of(prim: Usd.Prim) -> Usd.Prim:
    while not prim.HasAPI(UsdPhysics.RigidBodyAPI):
        prim = prim.GetParent()
    return prim


def colliders(stage: Usd.Stage) -> list[Collider]:
    """Every active collider of the default prim, inside instances too."""
    cache = UsdGeom.XformCache()
    return [_collider(prim, np.array(cache.GetLocalToWorldTransform(prim)).T)
            for prim in Usd.PrimRange(stage.GetDefaultPrim(), Usd.TraverseInstanceProxies())
            if prim.HasAPI(UsdPhysics.CollisionAPI)]


def _collider(prim: Usd.Prim, matrix: np.ndarray) -> Collider:
    scale = np.linalg.norm(matrix[:3, :3], axis=0)
    pose = matrix.copy()
    pose[:3, :3] /= scale
    kind = str(prim.GetTypeName())
    path, body = str(prim.GetPath()), _body_of(prim).GetName()
    if kind == "Cube":
        return Collider(path, body, kind, pose, UsdGeom.Cube(prim).GetSizeAttr().Get() * scale / 2.0)
    if kind == "Mesh":
        return Collider(path, body, kind, pose, _box_of_hull(prim) * scale)
    assert np.allclose(scale, 1.0, atol=1e-6), f"{path} is scaled"
    half_extents = np.zeros(3)
    if kind == "Sphere":
        return Collider(path, body, kind, pose, half_extents, 2, UsdGeom.Sphere(prim).GetRadiusAttr().Get())
    shape = {"Capsule": UsdGeom.Capsule, "Cylinder": UsdGeom.Cylinder}[kind](prim)
    axis = AXES[shape.GetAxisAttr().Get()]
    half_extents[axis] = shape.GetHeightAttr().Get() / 2.0
    return Collider(path, body, kind, pose, half_extents, axis, shape.GetRadiusAttr().Get())


def _box_of_hull(prim: Usd.Prim) -> np.ndarray:
    """Half extents of a convexHull mesh whose points are the corners of a box centred on its frame."""
    assert UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get() == UsdPhysics.Tokens.convexHull
    points = np.abs(np.array(UsdGeom.Mesh(prim).GetPointsAttr().Get(), dtype=float))
    assert np.allclose(points, points[0]), f"{prim.GetPath()} is not a box"
    return points[0]


def surface_samples(stage: Usd.Stage, body: str, count: int, seed: int = 0) -> np.ndarray:
    """``count`` points (count, 3) spread evenly over the area of the visual meshes of a body of the default prim."""
    cache = UsdGeom.XformCache()
    triangles = []
    scope = stage.GetDefaultPrim().GetChild(body).GetChild("visuals")
    for prim in Usd.PrimRange(scope, Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        mesh = UsdGeom.Mesh(prim)
        matrix = np.array(cache.GetLocalToWorldTransform(prim)).T
        points = np.array(mesh.GetPointsAttr().Get(), dtype=float) @ matrix[:3, :3].T + matrix[:3, 3]
        triangles.append(points[_triangulated(np.array(mesh.GetFaceVertexCountsAttr().Get()),
                                              np.array(mesh.GetFaceVertexIndicesAttr().Get()))])
    corners = np.concatenate(triangles)
    edges = corners[:, 1:] - corners[:, :1]
    areas = np.linalg.norm(np.cross(edges[:, 0], edges[:, 1]), axis=1) / 2.0
    random = np.random.default_rng(seed)
    chosen = random.choice(len(areas), size=count, p=areas / areas.sum())
    u, v = random.random((2, count, 1))
    outside = (u + v) > 1.0
    u, v = np.where(outside, 1.0 - u, u), np.where(outside, 1.0 - v, v)
    return corners[chosen, 0] + u * edges[chosen, 0] + v * edges[chosen, 1]


def _triangulated(counts: np.ndarray, indices: np.ndarray) -> np.ndarray:
    """Point indices (n, 3) of the triangle fans of a mesh's faces."""
    fans = counts - 2
    starts = np.repeat(np.cumsum(counts) - counts, fans)
    second = 1 + np.arange(fans.sum()) - np.repeat(np.cumsum(fans) - fans, fans)
    return indices[np.stack([starts, starts + second, starts + second + 1], axis=1)]


def outside_share(points: np.ndarray, shapes: list[Collider], tolerance: float) -> float:
    """Share of the points that are more than ``tolerance`` away from every shape."""
    nearest = np.full(len(points), np.inf)
    for shape in shapes:
        np.minimum(nearest, shape.distance(points), out=nearest)
    return float(np.mean(nearest > tolerance))
