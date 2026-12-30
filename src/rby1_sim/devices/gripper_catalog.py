# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Where a gripper named by ``gripper.name`` comes from (P3.12b): a user directory, a plugin, or this release.

A gripper folder holds ``gripper.json`` and the gripper's USD files: schema 1.0 names them (``isaac/`` below the
folder, P5.06), the legacy layout has ``<name>_left.usd`` and ``<name>_right.usd`` next to it
(:mod:`rby1_sim.devices.gripper_manifest`). The first match wins, in this order:

1. ``<gripper.dir>/<name>/`` (``--gripper-dir DIR``);
2. an entry point ``<name>`` in the group ``rby1_sim.devices`` (an installed plugin, see :class:`GripperDevice`);
3. ``assets/grippers/<name>/`` beside this package: the grippers this release ships (``rb_gripper``, P5.06), and
   a user gripper copied there (a checkout run with ``docker/run.sh``); engine images carry only the shipped ones;
4. ``assets/gripper/<name>/``, the layout before P5.06: for any other name a user gripper copied there before
   P3.12b. That fallback is deprecated (DEC-16). ``assets/gripper/rb_gripper/`` itself only forwards to 3.

Both the host CLI (which mounts the folder into the session container) and the plant use this lookup.
"""
from __future__ import annotations

import enum
import importlib.metadata as metadata
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from pathlib import Path

from rby1_sim.common.errors import ConfigError
from rby1_sim.common.paths import repo_assets_dir
from rby1_sim.devices.gripper_manifest import GRIPPER_CONFIG_FILE, GripperManifest, load_manifest, usd_paths

ENTRY_POINT_GROUP = "rby1_sim.devices"
# Grippers the engine images carry under assets/grippers/ (docs/image.md, P5.06).
SHIPPED_GRIPPERS = frozenset({"rb_gripper"})
SHIPPED_DIR_NAME = "grippers"
LEGACY_DIR_NAME = "gripper"  # the layout before P5.06
# DEC-16: a deprecation names the release that removes it; the same release as the flat module names
# (rby1_sim._compat.FLAT_MODULES_REMOVED_IN, spelled out because devices may not import _compat).
LEGACY_LAYOUT_REMOVED_IN = "rby1-sim 2.0.0"


class GripperOrigin(enum.Enum):
    GRIPPER_DIR = "--gripper-dir"
    ENTRY_POINT = f"entry point ({ENTRY_POINT_GROUP})"
    SHIPPED = "shipped with rby1-sim"
    USER_ASSETS = "assets/grippers (user folder)"
    LEGACY_ASSETS = "assets/gripper (deprecated layout)"


@dataclass(frozen=True)
class GripperDevice:
    """What an entry point of the group ``rby1_sim.devices`` provides for one gripper.

    The entry point's name is the gripper name. Its object is a ``GripperDevice`` or a callable that returns one.
    ``server`` builds the plant-side command server with the keyword arguments the plant passes
    (``cmd_bind_port``, ``state_send_host``, ``state_send_port``, ...); without it the gripper is attached but
    receives no commands. A ``rby1-sim run`` session mounts only ``asset_dir`` into its container: the server
    runs where the plugin is installed in the plant's Python (a checkout or an image you build).
    """

    asset_dir: Path
    server: Callable[..., object] | None = None


@dataclass(frozen=True)
class GripperAsset:
    name: str
    directory: Path
    origin: GripperOrigin
    server_factory: Callable[..., object] | None = None
    # Where it came from, for messages: the folder, or the entry point's value.
    detail: str = ""

    @property
    def config_path(self) -> Path:
        return self.directory / GRIPPER_CONFIG_FILE

    def manifest(self) -> GripperManifest:
        """The folder's ``gripper.json`` (schema 1.0 or the legacy layout); ConfigError/MismatchError when invalid."""
        return load_manifest(self.directory, self.name)

    @property
    def left_usd_path(self) -> Path:
        return self._usd_path("left")

    @property
    def right_usd_path(self) -> Path:
        return self._usd_path("right")

    def _usd_path(self, side: str) -> Path:
        return usd_paths(self.directory, self.name)[side]

    def missing_files(self) -> list[Path]:
        """Files the folder lacks; ConfigError/MismatchError when its schema 1.0 ``gripper.json`` is invalid."""
        usd = usd_paths(self.directory, self.name)
        return [path for path in (self.config_path, usd["left"], usd["right"]) if not path.is_file()]

    @property
    def deprecation(self) -> str | None:
        """The DEC-16 warning of the old layout, None for the other origins."""
        if self.origin is not GripperOrigin.LEGACY_ASSETS:
            return None
        return (f"DEPRECATED: user gripper '{self.name}' was found in the old layout {self.directory}; this "
                f"fallback will be removed in {LEGACY_LAYOUT_REMOVED_IN}. Pass --gripper-dir {self.directory.parent} "
                f"(or set gripper.dir in the profile), move it to {self.directory.parent.parent / SHIPPED_DIR_NAME}, "
                f"or install it as an entry point '{self.name}' in the group '{ENTRY_POINT_GROUP}'.")


def check_gripper_dir(path: str | Path | None) -> Path | None:
    """``gripper.dir`` as an absolute directory; ConfigError (exit 3) when it is not one."""
    if path is None:
        return None
    directory = Path(path).expanduser()
    if not directory.is_dir():
        raise ConfigError(f"gripper.dir {str(path)!r} is not a directory")
    return directory.absolute()


def locate_gripper(
    name: str,
    *,
    gripper_dir: str | Path | None = None,
    assets_dir: str | Path | None = None,
    entry_points: Iterable[metadata.EntryPoint] | None = None,
) -> GripperAsset:
    """The folder of gripper ``name`` (see the module docstring for the order); ConfigError when none has it.

    ``assets_dir`` defaults to this checkout's or image's ``assets/``; ``entry_points`` to the installed ones of
    the group (tests pass their own).
    """
    directory = check_gripper_dir(gripper_dir)
    searched: list[str] = []
    if directory is not None:
        candidate = directory / name
        if candidate.is_dir():
            return GripperAsset(name, candidate, GripperOrigin.GRIPPER_DIR, detail=str(candidate))
        searched.append(str(candidate))

    device = _entry_point_device(name, entry_points)
    if device is not None:
        return device
    searched.append(f"entry point '{name}' in the group '{ENTRY_POINT_GROUP}'")

    assets = Path(repo_assets_dir() if assets_dir is None else assets_dir)
    current = assets / SHIPPED_DIR_NAME / name
    if current.is_dir():
        origin = GripperOrigin.SHIPPED if name in SHIPPED_GRIPPERS else GripperOrigin.USER_ASSETS
        return GripperAsset(name, current, origin, detail=str(current))
    candidate = assets / LEGACY_DIR_NAME / name
    if candidate.is_dir():
        # A shipped name here is a checkout or image of a release before P5.06, laid out as it shipped then.
        origin = GripperOrigin.SHIPPED if name in SHIPPED_GRIPPERS else GripperOrigin.LEGACY_ASSETS
        return GripperAsset(name, candidate, origin, detail=str(candidate))
    searched += [str(current), str(candidate)]
    raise ConfigError(f"gripper '{name}' was not found; looked in: " + "; ".join(searched))


def _entry_point_device(name: str, entry_points: Iterable[metadata.EntryPoint] | None) -> GripperAsset | None:
    if entry_points is None:
        entry_points = metadata.entry_points(group=ENTRY_POINT_GROUP)
    matches = [entry for entry in entry_points if entry.name == name]
    if not matches:
        return None
    if len({entry.value for entry in matches}) > 1:
        values = ", ".join(sorted({entry.value for entry in matches}))
        raise ConfigError(f"gripper '{name}' has more than one entry point in the group '{ENTRY_POINT_GROUP}': "
                          f"{values}; uninstall one")
    entry = matches[0]
    try:
        provided = entry.load()
        device = provided() if callable(provided) and not isinstance(provided, GripperDevice) else provided
    except Exception as error:  # a plugin's import error is the user's to fix, said as a configuration error
        raise ConfigError(f"entry point '{name}' ({entry.value}) in the group '{ENTRY_POINT_GROUP}' failed to "
                          f"load: {type(error).__name__}: {error}") from None
    if not isinstance(device, GripperDevice):
        raise ConfigError(f"entry point '{name}' ({entry.value}) must provide a rby1_sim.devices.gripper_catalog."
                          f"GripperDevice or a callable returning one, not {type(device).__name__}")
    asset_dir = Path(device.asset_dir).expanduser().absolute()
    if not asset_dir.is_dir():
        raise ConfigError(f"entry point '{name}' ({entry.value}): asset_dir {str(asset_dir)!r} is not a directory")
    return GripperAsset(name, asset_dir, GripperOrigin.ENTRY_POINT, device.server, detail=entry.value)
