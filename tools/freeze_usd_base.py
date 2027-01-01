#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Split a flat robot USD into the layered asset of plan task P5.04 (``tools/usd_layers.py``).

This ran once, on the 4bb8828 crates, to make ``assets/robots/<robot>/<version>/isaac/``. It stays so that the
split can be reviewed and repeated: every attribute moves, by layer spec path, to the layer that owns it, so the
composed robot is the old one except the changes ``usd_layers.declared_changes`` lists. The base is frozen from
the built crates, not regenerated (Model M v1.3 cannot be rebuilt: its build script had machine-specific paths).

    python tools/freeze_usd_base.py --sdk-dir ~/rby1-sdk               # all models, crates from git history
    python tools/freeze_usd_base.py --sdk-dir ~/rby1-sdk --model m_1.3 --source old/model_v_1_3_m.usd

Writes the layers of a model except ``collision.usda``, replacing existing ones: the collision shapes are not in the
4bb8828 crates but in a table of their own (``tools/build_collision_layer.py``). ``interface.usda`` composes that layer
too, so another ``--assets-dir`` also needs a copy of the model's committed ``collision.usda``. Needs ``pxr`` (usd-core).
"""
from __future__ import annotations

import os

# Before pxr loads: write the base in the crate version of the 4bb8828 files, not the newest one usd-core knows.
os.environ.setdefault("USD_WRITE_NEW_USDC_FILES_AS_VERSION", "0.9.0")

import argparse  # noqa: E402
import subprocess  # noqa: E402
import sys  # noqa: E402
import tempfile  # noqa: E402
from dataclasses import dataclass  # noqa: E402
from pathlib import Path  # noqa: E402

from pxr import Sdf  # noqa: E402

import usd_layers as layers  # noqa: E402
from sync_urdf_to_usd import load_urdf  # noqa: E402

if os.environ["USD_WRITE_NEW_USDC_FILES_AS_VERSION"] != layers.BASE_CRATE_VERSION:
    raise SystemExit(f"USD_WRITE_NEW_USDC_FILES_AS_VERSION must be {layers.BASE_CRATE_VERSION} for the frozen base")


@dataclass
class SplitReport:
    moved: dict[layers.Owner, int]

    def __str__(self) -> str:
        return ", ".join(f"{count} to {owner.value}" for owner, count in self.moved.items())


def _documentation(asset: layers.RobotAsset, layer: str) -> str:
    name = asset.model.display_name
    return {
        layers.BASE: f"RB-Y1 {name}: frozen base of the layered asset (geometry, colliders, visuals, joint frames). "
                     "Do not edit; open interface.usda. Mass properties and joint limits are in urdf.usda, engine "
                     "tuning in physics.usda (tools/usd_layers.py).",
        layers.URDF: f"RB-Y1 {name}: mass, center of mass, inertia and joint limits of the rby1-sdk URDF "
                     f"({asset.urdf}). Written by tools/sync_urdf_to_usd.py; do not edit by hand.",
        layers.PHYSICS: f"RB-Y1 {name}: engine tuning (drives, joint speed limits, solver, collision offsets, "
                        "physics materials). Drive gains are 0: rby1 core runs the servo. Armature and joint "
                        "friction come from the control JSON at run time.",
        layers.INTERFACE: f"RB-Y1 {name}: open or reference this layer. It composes urdf.usda, physics.usda, "
                          "collision.usda and the frozen base robot.usd (strongest first).",
    }[layer]


def _new_layer(path: Path, asset: layers.RobotAsset, kind: str, source: Sdf.Layer) -> Sdf.Layer:
    path.unlink(missing_ok=True)
    layer = Sdf.Layer.CreateNew(str(path))
    layer.documentation = _documentation(asset, kind)
    layer.timeCodesPerSecond = layers.TIME_CODES_PER_SECOND
    for key in ("upAxis", "metersPerUnit"):
        if source.pseudoRoot.HasInfo(key):
            layer.pseudoRoot.SetInfo(key, source.pseudoRoot.GetInfo(key))
    return layer


def split(source_path: Path, asset: layers.RobotAsset, urdf: layers.UrdfNames, out_dir: Path) -> SplitReport:
    """Write the layers of ``asset`` but ``collision.usda`` into ``out_dir`` from the flat crate ``source_path``."""
    source = Sdf.Layer.OpenAsAnonymous(str(source_path))
    if source.subLayerPaths:
        raise SystemExit(f"{source_path}: has subLayers; only a flat crate can be split")
    if source.timeCodesPerSecond != layers.TIME_CODES_PER_SECOND:
        raise SystemExit(f"{source_path}: timeCodesPerSecond {source.timeCodesPerSecond}")
    out_dir.mkdir(parents=True, exist_ok=True)

    base = _new_layer(out_dir / layers.BASE, asset, layers.BASE, source)
    base.TransferContent(source)
    base.documentation = _documentation(asset, layers.BASE)
    # Authoring-tool state of the source file: its own path and the tool's lock state, nothing the robot uses.
    custom = dict(base.customLayerData)
    custom.pop(layers.AUTHORING_TOOL_LAYER_DATA, None)
    base.customLayerData = custom
    overlays = {layers.Owner.URDF: _new_layer(out_dir / layers.URDF, asset, layers.URDF, source),
                layers.Owner.PHYSICS: _new_layer(out_dir / layers.PHYSICS, asset, layers.PHYSICS, source)}

    moved = dict.fromkeys(layers.Owner, 0)
    for spec in list(layers.prim_specs(base)):
        for name, attribute in list(spec.attributes.items()):
            owner = layers.owner_of(spec.name, name, urdf)
            if owner is layers.Owner.BASE:
                continue
            if owner in overlays:
                overlay = overlays[owner]
                Sdf.CreatePrimInLayer(overlay, spec.path)
                if not Sdf.CopySpec(base, attribute.path, overlay, attribute.path):
                    raise SystemExit(f"could not copy {attribute.path} to {overlay.identifier}")
            spec.RemoveProperty(attribute)
            moved[owner] += 1
    _apply_declared_physics(base, overlays[layers.Owner.PHYSICS], asset)

    interface = _new_layer(out_dir / layers.INTERFACE, asset, layers.INTERFACE, source)
    interface.subLayerPaths = list(layers.SUBLAYERS)
    copy_root_layer_metadata(source, interface)
    for layer in (base, *overlays.values(), interface):
        if not layer.Save():
            raise SystemExit(f"could not save {layer.identifier}")
    return SplitReport({owner: count for owner, count in moved.items() if count})


def copy_root_layer_metadata(source: Sdf.Layer, root: Sdf.Layer) -> None:
    """Give ``root``, a layer users open, the root-layer metadata of ``source`` (``usd_layers.root_layer_metadata``).

    USD and Kit read it from the opened layer only, so the base sublayer keeping it is not enough.
    """
    for key, value in layers.root_layer_metadata(source).items():
        root.pseudoRoot.SetInfo(key, value)


def _set(layer: Sdf.Layer, prim_path: Sdf.Path, name: str, value_type: Sdf.ValueTypeName, value) -> None:
    prim = Sdf.CreatePrimInLayer(layer, prim_path)
    attribute = prim.attributes.get(name) or Sdf.AttributeSpec(prim, name, value_type)
    attribute.default = value


def _apply_declared_physics(base: Sdf.Layer, physics: Sdf.Layer, asset: layers.RobotAsset) -> None:
    """The physics.usda changes of ``usd_layers.declared_changes``: no drive gains, the plant's solver counts."""
    joints = {spec.name: spec.path for spec in layers.prim_specs(base) if spec.name in asset.control_joints
              and "PhysicsDriveAPI:angular" in _api_schemas(spec)}
    if joints.keys() != asset.control_joints:
        raise SystemExit(f"{asset.model}: no angular drive on {sorted(asset.control_joints - joints.keys())}")
    for path in joints.values():
        for name in sorted(layers.DRIVE_GAINS):
            _set(physics, path, name, Sdf.ValueTypeNames.Float, 0.0)
    roots = [spec.path for spec in layers.prim_specs(base) if "PhysxArticulationAPI" in _api_schemas(spec)]
    if len(roots) != 1:
        raise SystemExit(f"{asset.model}: {len(roots)} articulation roots with PhysxArticulationAPI, expected 1")
    for name, count in layers.SOLVER_ITERATIONS.items():
        _set(physics, roots[0], name, Sdf.ValueTypeNames.Int, count)


def _api_schemas(spec: Sdf.PrimSpec) -> list[str]:
    return list(spec.GetInfo("apiSchemas").ApplyOperations([])) if spec.HasInfo("apiSchemas") else []


def frozen_crate(asset: layers.RobotAsset, work_dir: Path) -> Path:
    """The 4bb8828 crate of ``asset`` from this checkout's git history."""
    data = subprocess.run(["git", "-C", str(layers.REPO_ROOT), "cat-file", "blob", asset.frozen_blob],
                          capture_output=True, check=False)
    if data.returncode != 0:
        raise SystemExit(f"blob {asset.frozen_blob} ({asset.model}) is not in this checkout's history; "
                         "fetch the full history or pass --source")
    path = work_dir / f"{asset.model}.usd"
    path.write_bytes(data.stdout)
    return path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--sdk-dir", type=Path, help="local rby1-sdk checkout (default: download the pinned URDFs)")
    parser.add_argument("--model", choices=[str(asset.model) for asset in layers.ROBOT_ASSETS],
                        help="only this model (default: all)")
    parser.add_argument("--source", type=Path, help="flat crate to split (default: the 4bb8828 blob from git)")
    parser.add_argument("--assets-dir", type=Path, default=layers.ASSETS_DIR)
    args = parser.parse_args(argv)
    if args.source and not args.model:
        parser.error("--source needs --model")
    selected = [asset for asset in layers.ROBOT_ASSETS if args.model in (None, str(asset.model))]
    with tempfile.TemporaryDirectory() as work:
        for asset in selected:
            source = args.source or frozen_crate(asset, Path(work))
            urdf = layers.UrdfNames.of(load_urdf(asset.urdf, args.sdk_dir))
            report = split(source, asset, urdf, args.assets_dir / asset.directory)
            print(f"{asset.model}: {asset.directory}: {report}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
