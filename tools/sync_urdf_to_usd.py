# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Bring the USD assets in line with the rby1-sdk URDF they model.

The robot and gripper USD files under ``assets/`` are hand-tuned files, not converter output, so a
URDF update in rby1-sdk does not reach them on its own. This tool copies the values the rby1 core
computes with from the URDF into the USD files and leaves everything else as it is:

  * mass, center of mass and inertia of every USD rigid body that has a URDF link of the same name
  * lower / upper limit of every USD revolute or prismatic joint that has a URDF joint of the same name

A robot model is a layered asset (``tools/usd_layers.py``, plan task P5.04): the tool writes these values into its
``urdf.usda`` and nothing else. The frozen base ``robot.usd`` and the hand-reviewed ``physics.usda`` are never
written. ``--check`` also checks the layer contract: no other layer may author a value this tool owns, and
``urdf.usda`` may author nothing else, so a mass edited into any layer by hand fails the check.

The gripper USD files are checked, not written: they have no ``urdf.usda``, their URDF values are in the crates
``rb_gripper_{left,right}_base.usd``, and this tool edits no crate.

Not copied: ``drive:*:physics:maxForce`` (the measured servo saturation, kept in ``physics.usda``; the torque
plant sets the engine effort limit from the control JSON at run time; the URDF ``effort`` is the gear's momentary
rating, a different quantity), ``physxJoint:maxJointVelocity``, drive gains, colliders and meshes. Bodies the URDF
does not describe (the mecanum hubs and rollers of Model M) keep their base values.

The core integrates the robot with the URDF of the rby1-sdk commit it is built with, so the USD and
the core image must come from the same rby1-sdk release (``SDK_COMMIT``): with different masses the
core's gravity compensation no longer matches the simulated robot.

Needs only ``pxr`` (usd-core) and ``numpy``; Isaac Sim is not started:

    python tools/sync_urdf_to_usd.py            # write the URDF values into each robot's urdf.usda
                                                # (and the URDF names into assets/robots/urdf_names.json)
    python tools/sync_urdf_to_usd.py --check    # report differences and layer problems, exit 1 if there are any
    python tools/sync_urdf_to_usd.py --sdk-dir ~/rby1-sdk   # read the URDFs from a local checkout
"""

from __future__ import annotations

import argparse
import math
import sys
import urllib.request
from dataclasses import dataclass
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

import usd_layers

SDK_REPO = "RainbowRobotics/rby1-sdk"
SDK_COMMIT = "dc2b2c35cfc41f9dc0a2793540e94ec25566e8a1"
"""rby1-sdk commit the URDFs are read from: v0.10.2, the release rby1 core v0.12.0 is built with."""

REPO_ROOT = Path(__file__).resolve().parents[1]
ASSETS_DIR = REPO_ROOT / "assets"
CACHE_DIR = Path.home() / ".cache" / "rby1-sim-isaac" / "rby1-sdk" / SDK_COMMIT

# Largest position [m] and rotation [rad] difference between a USD body frame and its URDF link
# frame at the zero pose. The URDF inertials are written in the USD body frames, so they must agree.
FRAME_TOLERANCE = (0.5e-3, math.radians(0.05))
# Largest error of a stored inertia tensor, relative to the body's largest principal moment
# (float32 storage gives about 1.4e-7).
INERTIA_TOLERANCE = 1e-5
# Relative slack of the triangle inequality between principal moments: URDF values are rounded.
TRIANGLE_INEQUALITY_SLACK = 1e-3
# Joint limit differences below this are rounding of the authored value [deg or m].
LIMIT_TOLERANCE = 1e-4


@dataclass(frozen=True)
class Target:
    """One USD asset and the URDF it models."""

    usd: str
    """Path below ``assets/``: the interface layer of a layered robot, or the gripper file that ``gripper.json`` names."""
    urdf: str
    """Path of the URDF below the rby1-sdk repository root."""
    root_body: str
    """USD body whose frame the other body frames are compared in (a link of the URDF)."""
    robot: usd_layers.RobotAsset | None = None
    """The layered robot asset; ``None`` for a file that is only checked."""


TARGETS = (
    *(Target(asset.config.usd_relative_path, asset.urdf, asset.root_body, asset) for asset in usd_layers.ROBOT_ASSETS),
    # the modular gripper is the end effector of the v1.2 URDFs (identical in Model A and Model M)
    Target("grippers/rb_gripper/isaac/rb_gripper_left.usd", "models/rby1a/urdf/model_v1.2.urdf", "ee_left"),
    Target("grippers/rb_gripper/isaac/rb_gripper_right.usd", "models/rby1a/urdf/model_v1.2.urdf", "ee_right"),
)


def load_urdf(source: str, sdk_dir: Path | None) -> ElementTree.Element:
    """Parse a URDF of rby1-sdk, from a local checkout or from GitHub at :data:`SDK_COMMIT` (cached)."""
    if sdk_dir is not None:
        return ElementTree.parse(sdk_dir / source).getroot()
    path = CACHE_DIR / source
    if not path.exists():
        url = f"https://raw.githubusercontent.com/{SDK_REPO}/{SDK_COMMIT}/{source}"
        print(f"downloading {url}")
        path.parent.mkdir(parents=True, exist_ok=True)
        with urllib.request.urlopen(url, timeout=60) as response:
            path.write_bytes(response.read())
    return ElementTree.parse(path).getroot()


def origin_transform(element: ElementTree.Element | None) -> np.ndarray:
    """Homogeneous transform (4, 4) of a URDF ``<origin>`` element (fixed-axis roll, pitch, yaw)."""
    transform = np.eye(4)
    if element is None:
        return transform
    roll, pitch, yaw = (float(v) for v in element.get("rpy", "0 0 0").split())
    cr, sr, cp, sp, cy, sy = (
        math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw),
    )
    transform[:3, :3] = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    transform[:3, 3] = [float(v) for v in element.get("xyz", "0 0 0").split()]
    return transform


def urdf_link_poses(urdf: ElementTree.Element) -> dict[str, np.ndarray]:
    """Pose (4, 4) of every URDF link in the frame of the tree's root link, all joints at zero."""
    parents = {
        joint.find("child").get("link"): (joint.find("parent").get("link"), origin_transform(joint.find("origin")))
        for joint in urdf.findall("joint")
    }
    poses: dict[str, np.ndarray] = {}

    def pose(link: str) -> np.ndarray:
        if link not in poses:
            parent, origin = parents.get(link, (None, None))
            poses[link] = np.eye(4) if parent is None else pose(parent) @ origin
        return poses[link]

    for link in urdf.findall("link"):
        pose(link.get("name"))
    return poses


def urdf_inertials(urdf: ElementTree.Element) -> dict[str, tuple[float, np.ndarray, np.ndarray]]:
    """Mass [kg], inertial frame in the link frame (4, 4) and inertia tensor (3, 3) of each URDF link."""
    inertials = {}
    for link in urdf.findall("link"):
        inertial = link.find("inertial")
        if inertial is None:
            continue
        i = {key: float(value) for key, value in inertial.find("inertia").attrib.items()}
        tensor = np.array(
            [[i["ixx"], i["ixy"], i["ixz"]], [i["ixy"], i["iyy"], i["iyz"]], [i["ixz"], i["iyz"], i["izz"]]]
        )
        inertials[link.get("name")] = (
            float(inertial.find("mass").get("value")),
            origin_transform(inertial.find("origin")),
            tensor,
        )
    return inertials


def urdf_joint_limits(urdf: ElementTree.Element) -> dict[str, tuple[str, float, float]]:
    """Type, lower and upper limit of every limited URDF joint, in USD units (deg for revolute, m for prismatic)."""
    limits = {}
    for joint in urdf.findall("joint"):
        kind, limit = joint.get("type"), joint.find("limit")
        if kind not in ("revolute", "prismatic") or limit is None:
            continue
        lower, upper = float(limit.get("lower")), float(limit.get("upper"))
        if kind == "revolute":
            lower, upper = math.degrees(lower), math.degrees(upper)
        limits[joint.get("name")] = (kind, lower, upper)
    return limits


def usd_body_poses(stage: Usd.Stage, root_body: str) -> dict[str, tuple[Usd.Prim, np.ndarray]]:
    """Rigid bodies by name with their pose (4, 4) in the frame of ``root_body``, as authored."""
    cache = UsdGeom.XformCache()
    # Gf matrices act on row vectors: transpose to the column-vector convention of the URDF helpers
    world = {
        prim.GetName(): (prim, np.array(cache.GetLocalToWorldTransform(prim)).T)
        for prim in stage.Traverse()
        if prim.HasAPI(UsdPhysics.RigidBodyAPI)
    }
    if root_body not in world:
        raise RuntimeError(f"no rigid body '{root_body}' in the stage")
    to_root = np.linalg.inv(world[root_body][1])
    return {name: (prim, to_root @ transform) for name, (prim, transform) in world.items()}


def usd_inertia(prim: Usd.Prim) -> tuple[float, np.ndarray, np.ndarray]:
    """Mass [kg], center of mass (3,) [m] and inertia tensor (3, 3) authored on a body, in its frame."""
    api = UsdPhysics.MassAPI(prim)
    quat = api.GetPrincipalAxesAttr().Get()
    axes = np.eye(3)
    if quat is not None:
        rotation = Gf.Rotation(Gf.Quatd(quat.GetReal(), Gf.Vec3d(quat.GetImaginary())))
        axes = np.array(Gf.Matrix3d(rotation.GetQuat())).T
    diagonal = api.GetDiagonalInertiaAttr().Get()
    tensor = axes @ np.diag(np.array(diagonal if diagonal is not None else (0.0, 0.0, 0.0), dtype=float)) @ axes.T
    mass, com = api.GetMassAttr().Get(), api.GetCenterOfMassAttr().Get()
    return float(mass or 0.0), np.array(com if com is not None else (0.0, 0.0, 0.0), dtype=float), tensor


def inertia_differs(
    expected: tuple[float, np.ndarray, np.ndarray], stored: tuple[float, np.ndarray, np.ndarray]
) -> bool:
    """Whether a body's stored mass, center of mass or tensor is not the expected one (NaN counts as different)."""
    (mass, com, tensor), (stored_mass, stored_com, stored_tensor) = expected, stored
    largest = float(np.max(np.linalg.eigvalsh(tensor)))
    return not (
        abs(stored_mass - mass) <= 1e-6 * abs(mass)
        and float(np.max(np.abs(stored_com - com))) <= 1e-6
        and float(np.max(np.abs(stored_tensor - tensor))) <= INERTIA_TOLERANCE * largest
    )


def sync_inertials(stage: Usd.Stage, urdf: ElementTree.Element, root_body: str, write: bool) -> list[str]:
    """Compare, and with ``write`` author, the URDF's mass properties on the USD bodies of the same name.

    Returns:
        One line per body whose values differ (before writing).

    Raises:
        RuntimeError: If a body frame is not its URDF link frame, a URDF inertial is not physical or
            a written value does not read back as the URDF's.
    """
    link_poses, inertials = urdf_link_poses(urdf), urdf_inertials(urdf)
    if root_body not in link_poses:
        raise RuntimeError(f"the URDF has no link '{root_body}'")
    to_root = np.linalg.inv(link_poses[root_body])
    differences, errors = [], []
    for name, (prim, body_pose) in sorted(usd_body_poses(stage, root_body).items()):
        if name not in inertials:
            continue
        link_pose = to_root @ link_poses[name]
        offset = np.linalg.norm(link_pose[:3, 3] - body_pose[:3, 3])
        angle = math.acos(np.clip((np.trace(link_pose[:3, :3].T @ body_pose[:3, :3]) - 1.0) / 2.0, -1.0, 1.0))
        if offset > FRAME_TOLERANCE[0] or angle > FRAME_TOLERANCE[1]:
            errors.append(f"'{name}' is {offset * 1e3:.2f} mm / {math.degrees(angle):.3f} deg off its URDF link frame")
            continue
        mass, frame, tensor = inertials[name]
        com, tensor = frame[:3, 3], frame[:3, :3] @ tensor @ frame[:3, :3].T
        smallest, middle, largest = np.linalg.eigvalsh(tensor)
        if not (mass > 0.0 and smallest > 0.0 and smallest + middle >= largest * (1.0 - TRIANGLE_INEQUALITY_SLACK)):
            errors.append(f"'{name}': the URDF inertial is not physical (mass {mass} kg)")
            continue
        old_mass, old_com, _ = stored = usd_inertia(prim)
        if not inertia_differs((mass, com, tensor), stored):
            continue
        differences.append(
            f"{name}: mass {old_mass:.6g} -> {mass:.6g} kg, center of mass moves"
            f" {np.linalg.norm(com - old_com) * 1e3:.2f} mm"
        )
        if not write:
            continue
        moments, axes = np.linalg.eigh(tensor)
        if np.linalg.det(axes) < 0.0:  # a rotation, not a reflection
            axes[:, 0] = -axes[:, 0]
        if not prim.HasAPI(UsdPhysics.MassAPI):
            # urdf.usda authors attributes only; the API schema belongs to the frozen base
            errors.append(f"'{name}': the base applies no MassAPI, so urdf.usda cannot give it mass properties")
            continue
        api = UsdPhysics.MassAPI(prim)
        api.CreateMassAttr().Set(mass)
        api.CreateCenterOfMassAttr().Set(Gf.Vec3f(*com.tolist()))
        api.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(*moments.tolist()))
        api.CreatePrincipalAxesAttr().Set(Gf.Quatf(Gf.Matrix3d(*axes.T.flatten().tolist()).ExtractRotation().GetQuat()))
        # the values as stored (float32) must still be the URDF's
        if inertia_differs((mass, com, tensor), usd_inertia(prim)):
            errors.append(f"'{name}': the written mass properties do not read back as the URDF's")
    if errors:
        raise RuntimeError("URDF inertials not applied:\n  - " + "\n  - ".join(errors))
    return differences


def sync_joint_limits(stage: Usd.Stage, urdf: ElementTree.Element, write: bool) -> list[str]:
    """Compare, and with ``write`` author, the URDF's limits on the USD joints of the same name.

    Returns:
        One line per joint whose limits differ (before writing).
    """
    limits, differences = urdf_joint_limits(urdf), []
    schemas = {"revolute": (UsdPhysics.RevoluteJoint, "deg"), "prismatic": (UsdPhysics.PrismaticJoint, "m")}
    for prim in stage.Traverse():
        if prim.GetName() not in limits:
            continue
        kind, lower, upper = limits[prim.GetName()]
        schema, unit = schemas[kind]
        if not prim.IsA(schema):
            continue
        joint = schema(prim)
        old_lower, old_upper = joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()
        if (
            old_lower is not None
            and old_upper is not None
            and abs(old_lower - lower) <= LIMIT_TOLERANCE
            and abs(old_upper - upper) <= LIMIT_TOLERANCE
        ):
            continue
        differences.append(f"{prim.GetName()}: [{old_lower:.6g}, {old_upper:.6g}] -> [{lower:.6g}, {upper:.6g}] {unit}")
        if write:
            joint.CreateLowerLimitAttr().Set(lower)
            joint.CreateUpperLimitAttr().Set(upper)
    return sorted(differences)


def total_mass(stage: Usd.Stage) -> float:
    """Sum of the authored body masses [kg]."""
    return sum(
        float(UsdPhysics.MassAPI(prim).GetMassAttr().Get() or 0.0)
        for prim in stage.Traverse()
        if prim.HasAPI(UsdPhysics.RigidBodyAPI)
    )


def _edit_layer(stage: Usd.Stage, path: Path) -> Sdf.Layer:
    """The layer of ``path`` in the stage's layer stack (the one the stage reads, so edits reach it)."""
    wanted = path.resolve()
    for layer in stage.GetLayerStack(includeSessionLayers=False):
        if layer.realPath and Path(layer.realPath).resolve() == wanted:
            return layer
    raise RuntimeError(f"{path} is not in the layer stack of {stage.GetRootLayer().identifier}")


def sync_target(target: Target, assets_dir: Path, sdk_dir: Path | None, write: bool) -> int:
    """Compare one USD asset with its URDF and, with ``write``, save the URDF values into its ``urdf.usda``.

    Returns:
        The number of bodies and joints that differ (before writing) plus the number of layer problems.
    """
    path = assets_dir / target.usd
    stage, urdf = Usd.Stage.Open(str(path)), load_urdf(target.urdf, sdk_dir)
    write = write and target.robot is not None  # without a urdf.usda there is nothing this tool may write
    urdf_layer = None
    if target.robot is not None:
        urdf_layer = _edit_layer(stage, target.robot.path(usd_layers.URDF, assets_dir))
        stage.SetEditTarget(Usd.EditTarget(urdf_layer))
    mass_before = total_mass(stage)
    bodies = sync_inertials(stage, urdf, target.root_body, write)
    joints = sync_joint_limits(stage, urdf, write)
    problems = (usd_layers.ownership_problems(target.robot, usd_layers.UrdfNames.of(urdf), assets_dir)
                if target.robot is not None else [])
    state = "identical" if not bodies and not joints else ("updated" if write else "DIFFERENT")
    if problems:
        state = "LAYER PROBLEMS" if state == "identical" else f"{state}, LAYER PROBLEMS"
    print(f"{target.usd} <- {target.urdf}: {state} ({len(bodies)} bodies, {len(joints)} joints)")
    for line in bodies + joints:
        print(f"  {line}")
    for line in problems:
        print(f"  layer: {line}")
    if bodies:
        mass_after = total_mass(stage) if write else mass_before
        print(f"  total mass {mass_before:.3f}" + (f" -> {mass_after:.3f} kg" if write else " kg"))
    if target.robot is None and (bodies or joints):
        print("  (check only: a gripper has no urdf.usda; fix the values in its base crate by hand)")
        return len(bodies) + len(joints)
    if write and (bodies or joints):
        others = [layer.identifier for layer in stage.GetLayerStack(includeSessionLayers=False)
                  if layer.dirty and layer is not urdf_layer]
        if others:
            raise RuntimeError(f"the sync would write other layers than urdf.usda: {others}")
        urdf_layer.Save()
        return len(problems)
    return len(bodies) + len(joints) + len(problems)


def sync_urdf_names(assets_dir: Path, sdk_dir: Path | None, write: bool) -> int:
    """Compare (and with ``write`` rewrite) the committed URDF names record; returns 1 if it is stale."""
    names = {str(asset.model): (asset.urdf, usd_layers.UrdfNames.of(load_urdf(asset.urdf, sdk_dir)))
             for asset in usd_layers.ROBOT_ASSETS}
    expected = usd_layers.urdf_names_record(SDK_COMMIT, names)
    path = assets_dir / usd_layers.URDF_NAMES_FILE
    current = usd_layers.read_urdf_names_record(assets_dir) if path.is_file() else None
    if current == expected:
        state = "identical"
    elif write:
        usd_layers.write_urdf_names(expected, assets_dir)
        state = "updated"
    else:
        state = "DIFFERENT" if current is not None else "MISSING"
    # no "(" after the state: CI counts only the USD targets' "identical (" lines
    print(f"{usd_layers.URDF_NAMES_FILE} <- URDF names of rby1-sdk {SDK_COMMIT[:7]}: {state}")
    return int(state in ("DIFFERENT", "MISSING"))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true",
                        help="report differences and layer problems without writing; exit 1 if any")
    parser.add_argument("--sdk-dir", type=Path, help=f"local rby1-sdk checkout (default: download {SDK_COMMIT[:7]})")
    parser.add_argument("--assets-dir", type=Path, default=ASSETS_DIR, help="directory of the USD files")
    args = parser.parse_args(argv)

    different = 0
    for target in TARGETS:
        # CI counts the targets reported identical, so a missing asset cannot pass as a skip
        if not (args.assets_dir / target.usd).exists():
            print(f"{target.usd}: not in {args.assets_dir}, skipped")
            continue
        different += sync_target(target, args.assets_dir, args.sdk_dir, write=not args.check)
    different += sync_urdf_names(args.assets_dir, args.sdk_dir, write=not args.check)
    if different:
        print(f"{different} bodies/joints/layer problems remain against the URDF of rby1-sdk {SDK_COMMIT[:7]}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
