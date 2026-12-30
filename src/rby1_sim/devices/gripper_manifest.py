# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``gripper.json``: what a gripper folder holds and how it mounts (P5.06, contract ``rby1.sim.gripper`` 1.0).

Standard library only: the host CLI, the plant and the tests read it. Two layouts are read:

- **1.0** (``schema_version = "1.0"``, ``assets/grippers/<name>/``)::

      gripper.json
      isaac/<file>.usd      one per side, named in gripper.json "isaac"
      mujoco/               reserved for the MuJoCo engines (P4); "mujoco" is null until then

  It also describes the finger joints, the finger travel sign that opens the gripper, and the robots whose USD
  already carries this gripper (the M v1.3 built-in gripper), with their own sign. In schema 1.0 these three are
  informational: the gripper's command server (built-in, or a plugin's ``GripperDevice.server``) decides which
  joints it drives and with which sign, and the plant reads neither from here. The plant warns when the server
  drives other joints than ``joints`` (:meth:`GripperManifest.joints_disagreement`); for the shipped
  ``rb_gripper`` the tests keep both signs equal to the model registry, which its server uses.
- **legacy** (no ``schema_version``; the layout before P5.06): ``left``/``right`` mounts at the top level and
  ``<name>_left.usd``/``<name>_right.usd`` next to ``gripper.json``. User grippers made for earlier releases keep
  working (DEC-16 window, docs/deprecations.md).

Parsing is strict (DEC-20): unknown keys and wrong types are errors (exit 3), a newer minor or another major
version is refused (exit 4) with both versions named.
"""
from __future__ import annotations

import json
import math
import re
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path, PurePosixPath
from types import MappingProxyType

from rby1_sim.common.errors import ConfigError, MismatchError

__all__ = [
    "GRIPPER_CONFIG_FILE",
    "GRIPPER_SIDES",
    "LEGACY_VERSION",
    "SCHEMA_VERSION",
    "GripperManifest",
    "GripperMount",
    "IntegratedGripper",
    "load_manifest",
    "usd_paths",
]

GRIPPER_CONFIG_FILE = "gripper.json"
GRIPPER_SIDES = ("left", "right")
SCHEMA_MAJOR, SCHEMA_MINOR = 1, 0
SCHEMA_VERSION = f"{SCHEMA_MAJOR}.{SCHEMA_MINOR}"
LEGACY_VERSION = "legacy"
_VERSION = re.compile(r"(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)")
# Model names as the registry spells them (m_1.3); kept as a pattern so this module needs no registry import.
_MODEL = re.compile(r"[a-z]+_(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)")

_TOP_KEYS_V1 = frozenset({"schema_version", "name", "joints", "open_sign", "left", "right", "isaac", "mujoco",
                          "integrated_in"})
_MOUNT_KEYS = frozenset({"parent_link", "body", "mount_pos", "mount_rot"})
_INTEGRATED_KEYS = frozenset({"open_sign"})


@dataclass(frozen=True)
class GripperMount:
    """Where one side's gripper body attaches: ``body`` of the gripper USD to ``parent_link`` of the robot."""

    body: str
    mount_pos: tuple[float, float, float]
    mount_rot: tuple[float, float, float, float]  # w, x, y, z
    parent_link: str | None = None  # None in legacy files: the arm's last link (link_<side>_arm_6)


@dataclass(frozen=True)
class IntegratedGripper:
    """A robot whose USD carries this gripper's bodies and finger joints itself (no mount, no gripper USD)."""

    open_sign: float


@dataclass(frozen=True)
class GripperManifest:
    name: str
    directory: Path
    schema_version: str                      # "1.0", or LEGACY_VERSION
    mounts: Mapping[str, GripperMount]       # side -> mount
    isaac_usd: Mapping[str, Path]            # side -> absolute USD path
    # Informational in 1.0 (module docstring): the command server decides. Empty / None in legacy files.
    joints: tuple[str, ...] = ()             # the finger joints
    open_sign: float | None = None           # finger-1 travel sign that opens the modular gripper
    integrated_in: Mapping[str, IntegratedGripper] = field(default_factory=dict)

    @property
    def is_legacy(self) -> bool:
        return self.schema_version == LEGACY_VERSION

    def missing_files(self) -> list[Path]:
        return [path for path in self.isaac_usd.values() if not path.is_file()]

    def joints_disagreement(self, driven: Sequence[str]) -> str | None:
        """Why ``joints`` does not describe what the command server drives (``driven``), or None when it does.

        Legacy files and servers that drive nothing (no protocol yet) have nothing to compare.
        """
        driven = tuple(driven)
        if self.is_legacy or not driven or driven == self.joints:
            return None
        return (f"gripper '{self.name}': gripper.json lists the joints {list(self.joints)}, but its command server "
                f"drives {list(driven)}; the server decides (joints and open_sign are informational in schema "
                f"{SCHEMA_VERSION})")

    def open_sign_for(self, model: str | None) -> float | None:
        """The opening sign on ``model`` (registry name, e.g. ``m_1.3``): its built-in variant's, else the modular."""
        integrated = self.integrated_in.get(model) if model is not None else None
        return integrated.open_sign if integrated is not None else self.open_sign


def load_manifest(directory: Path | str, name: str) -> GripperManifest:
    """The manifest of gripper folder ``directory`` for gripper ``name``; see the module docstring for the rules."""
    directory = Path(directory)
    path = directory / GRIPPER_CONFIG_FILE
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        raise ConfigError(f"gripper '{name}': {path} is missing") from None
    except (OSError, ValueError) as error:
        raise ConfigError(f"gripper '{name}': {path} is not readable JSON ({error})") from None
    if not isinstance(document, dict):
        raise ConfigError(f"{path}: the gripper config must be a JSON object")
    if "schema_version" not in document:
        return _legacy(document, directory, name, path)
    return _version_1(document, directory, name, path)


def usd_paths(directory: Path | str, name: str) -> dict[str, Path]:
    """Side -> gripper USD of the folder, without validating a legacy file (its mounts are checked at load).

    A folder that only has to be found and mounted (the host CLI) needs no valid legacy mounts; a 1.0 file names
    its USD files, so it is loaded in full and an invalid one fails here already.
    """
    directory = Path(directory)
    try:
        document = json.loads((directory / GRIPPER_CONFIG_FILE).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        document = None
    if isinstance(document, dict) and "schema_version" in document:
        return dict(load_manifest(directory, name).isaac_usd)
    return {side: directory / f"{name}_{side}.usd" for side in GRIPPER_SIDES}


def _legacy(document: dict, directory: Path, name: str, path: Path) -> GripperManifest:
    errors: list[str] = []
    mounts = {side: _legacy_mount(document.get(side), side, errors) for side in GRIPPER_SIDES}
    _raise(errors, path)
    usd = {side: directory / f"{name}_{side}.usd" for side in GRIPPER_SIDES}  # the names usd_paths() also gives
    return GripperManifest(name, directory, LEGACY_VERSION, MappingProxyType(mounts), MappingProxyType(usd))


def _version_1(document: dict, directory: Path, name: str, path: Path) -> GripperManifest:
    version = document["schema_version"]
    match = _VERSION.fullmatch(version) if isinstance(version, str) else None
    if match is None:
        raise ConfigError(f'{path}: schema_version must be a version string such as "{SCHEMA_VERSION}", not '
                          f"{version!r}")
    if int(match[1]) != SCHEMA_MAJOR or int(match[2]) > SCHEMA_MINOR:
        raise MismatchError(f"{path}: gripper.json schema_version {version!r} is not supported by this release, "
                            f"which reads {SCHEMA_MAJOR}.0 to {SCHEMA_VERSION}; use a newer rby1-sim release")
    errors = [f"unknown key '{key}'" for key in sorted(set(document) - _TOP_KEYS_V1)]
    if document.get("name") != name:
        errors.append(f"name must be the folder's gripper name {name!r}, not {document.get('name')!r}")
    joints = document.get("joints")
    if not (isinstance(joints, list) and joints and all(isinstance(j, str) and j for j in joints)):
        errors.append("joints must be a non-empty array of joint names")
        joints = []
    open_sign = _sign(document.get("open_sign"), "open_sign", errors)
    mounts = {side: _mount(document.get(side), side, errors) for side in GRIPPER_SIDES}
    usd = _isaac_paths(document.get("isaac"), directory, errors)
    if document.get("mujoco") is not None:
        errors.append("mujoco must be null in schema 1.0 (reserved for the MuJoCo engines)")
    integrated = _integrated(document.get("integrated_in", {}), errors)
    _raise(errors, path)
    return GripperManifest(name, directory, str(version), MappingProxyType(mounts), MappingProxyType(usd),
                           tuple(joints), open_sign, MappingProxyType(integrated))


def _legacy_mount(raw: object, side: str, errors: list[str]) -> GripperMount:
    """One side of a legacy file, read as the reader before P5.06 read it (DEC-16): other keys are ignored,
    ``parent_link`` too (the gripper mounts on the arm's last link), and numbers go through ``float()``."""
    body = _body(raw, side, errors)
    if body is None:
        return _EMPTY_MOUNT
    return GripperMount(body, _lenient_floats(raw.get("mount_pos"), 3, f"{side}.mount_pos", errors),
                        _lenient_floats(raw.get("mount_rot"), 4, f"{side}.mount_rot", errors))


def _mount(raw: object, side: str, errors: list[str]) -> GripperMount:
    body = _body(raw, side, errors)
    if body is None:
        return _EMPTY_MOUNT
    errors += [f"{side}: unknown key '{key}'" for key in sorted(set(raw) - _MOUNT_KEYS)]
    parent = raw.get("parent_link")
    if not isinstance(parent, str) or not parent.strip():
        errors.append(f"'{side}.parent_link' is required in schema {SCHEMA_VERSION}: a non-empty robot link name")
        parent = ""
    return GripperMount(body, _floats(raw.get("mount_pos"), 3, f"{side}.mount_pos", errors),
                        _floats(raw.get("mount_rot"), 4, f"{side}.mount_rot", errors), parent.strip() or None)


_EMPTY_MOUNT = GripperMount("", (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))


def _body(raw: object, side: str, errors: list[str]) -> str | None:
    """The side's ``body``; None (and an error) when the side is not an object."""
    if not isinstance(raw, dict):
        errors.append(f"missing object field '{side}'")
        return None
    body = raw.get("body")
    if not isinstance(body, str) or not body.strip():
        errors.append(f"'{side}.body' must be a non-empty string")
        return ""
    return body.strip()


def _lenient_floats(raw: object, length: int, field_name: str, errors: list[str]) -> tuple:
    if isinstance(raw, list) and len(raw) == length:
        try:
            return tuple(float(value) for value in raw)
        except (TypeError, ValueError):
            pass
    errors.append(f"'{field_name}' must be a list of {length} numbers")
    return (0.0,) * length


def _floats(raw: object, length: int, field_name: str, errors: list[str]) -> tuple:
    if (isinstance(raw, list) and len(raw) == length
            and all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in raw)):
        return tuple(float(value) for value in raw)
    errors.append(f"'{field_name}' must be a list of {length} finite numbers")
    return (0.0,) * length


def _sign(raw: object, field_name: str, errors: list[str]) -> float | None:
    if raw in (1, -1) and not isinstance(raw, bool):
        return float(raw)
    errors.append(f"{field_name} must be 1 or -1 (the finger travel that opens the gripper), not {raw!r}")
    return None


def _isaac_paths(raw: object, directory: Path, errors: list[str]) -> dict[str, Path]:
    if not isinstance(raw, dict) or set(raw) != set(GRIPPER_SIDES):
        errors.append("isaac must be an object with exactly the keys 'left' and 'right' (USD paths)")
        return {}
    paths: dict[str, Path] = {}
    for side in GRIPPER_SIDES:
        value = raw[side]
        relative = PurePosixPath(value) if isinstance(value, str) and value else None
        # Inside the folder only: a session mounts just this folder into its container.
        if relative is None or relative.is_absolute() or ".." in relative.parts:
            errors.append(f"isaac.{side} must be a relative path inside the gripper folder, not {value!r}")
            continue
        paths[side] = directory / Path(*relative.parts)
    return paths


def _integrated(raw: object, errors: list[str]) -> dict[str, IntegratedGripper]:
    if not isinstance(raw, dict):
        errors.append("integrated_in must be an object: robot model -> {open_sign}")
        return {}
    variants: dict[str, IntegratedGripper] = {}
    for model, variant in raw.items():
        if _MODEL.fullmatch(model) is None:
            errors.append(f"integrated_in: {model!r} is not a robot model name such as 'm_1.3'")
            continue
        if not isinstance(variant, dict) or set(variant) != _INTEGRATED_KEYS:
            errors.append(f"integrated_in.{model} must be an object with exactly 'open_sign'")
            continue
        sign = _sign(variant["open_sign"], f"integrated_in.{model}.open_sign", errors)
        if sign is not None:
            variants[model] = IntegratedGripper(sign)
    return variants


def _raise(errors: list[str], path: Path) -> None:
    if errors:
        raise ConfigError(f"{path}: invalid gripper config:\n" + "\n".join(f"  {error}" for error in errors))
