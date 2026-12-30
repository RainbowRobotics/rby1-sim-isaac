# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""MuJoCo version policy of the Python plant (plan task P4.06, DEC-11).

The plant runs the MuJoCo version built into rby1 Core (``libmujoco.so.3.2.0``, ``mjVERSION_HEADER`` 320), pinned
as ``mujoco==3.2.0`` in the ``mujoco`` extra. Core and the plant upgrade together, in one release: the plant's
JSON -> mjModel mapping (P4.02) is compared with Core's MuJoCo, and a model compiled by another MuJoCo version can
step differently (contacts, constraint solver defaults), which a three-plant comparison (P4.07) could not tell
from a mapping defect.

:func:`check_plant_mujoco` is the guard: the plant's ``mujoco`` must equal Core's, else exit 4 (DEC-08). Core's
version comes from its ``build_info.json`` key ``mujoco_version`` (``rby1.core.build_info`` 1.1: the
``mj_versionString()`` of the library ``app_main`` loads), which a renamed or relinked library cannot fake. A 1.0
document has no such key, and a 1.1 one may hold null; then the version is the one of the MuJoCo library installed
next to ``app_main`` (``libmujoco.so.<version>``, an entry of Core's install manifest). Needs no ``mujoco`` import
except to read the plant's own version.
"""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

from rby1_sim.common.errors import ConfigError, MismatchError
from rby1_sim.models.control import IMAGE_EXE_DIR

__all__ = [
    "BUILD_INFO_VERSION_KEY",
    "MUJOCO_VERSION",
    "check_plant_mujoco",
    "check_plant_mujoco_library",
    "core_mujoco_version",
    "plant_mujoco_version",
]

# DEC-11: the version built into Core, and the one the `mujoco` extra pins.
MUJOCO_VERSION = "3.2.0"
# build_info.json key that names Core's MuJoCo version (rby1.core.build_info 1.1, a minor addition to 1.0).
BUILD_INFO_VERSION_KEY = "mujoco_version"
BUILD_INFO_FILE = "build_info.json"

# The supported Pythons (requires-python >= 3.10) that PyPI has mujoco 3.2.0 wheels for; pyproject's extra marker
# stops at the same version.
_WHEEL_PYTHONS = "3.10-3.12"
_FIRST_PYTHON_WITHOUT_WHEELS = (3, 13)

_LIBRARY = re.compile(r"libmujoco\.so\.(\d+\.\d+\.\d+)")
PROC_MAPS = Path("/proc/self/maps")


def core_mujoco_version(exe_dir: Path = IMAGE_EXE_DIR) -> str:
    """The MuJoCo version of the Core installed in ``exe_dir`` (default: the engine image's ``<exe_dir>``).

    Exit 4 when ``exe_dir`` holds no Core build info (no Core, or one older than the simulator images) or no
    single MuJoCo library; exit 3 when the build info cannot be read.
    """
    info_path = Path(exe_dir) / BUILD_INFO_FILE
    try:
        info = json.loads(info_path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        raise MismatchError(f"no {info_path}: no rby1 Core with build info is installed there (Core image older "
                            "than the simulator images, or not an engine image)") from None
    except (OSError, ValueError) as error:
        raise ConfigError(f"cannot read {info_path}: {error}") from None
    declared = info.get(BUILD_INFO_VERSION_KEY) if isinstance(info, dict) else None
    if isinstance(declared, str) and declared:
        return declared
    versions = sorted(match[1] for path in Path(exe_dir).iterdir() if (match := _LIBRARY.fullmatch(path.name)))
    if len(versions) != 1:
        found = ", ".join(versions) or "none"
        raise MismatchError(f"cannot tell the MuJoCo version of the Core in {exe_dir}: {info_path} has no "
                            f"'{BUILD_INFO_VERSION_KEY}' and the directory holds {found} libmujoco.so.<version>")
    return versions[0]


def _install_hint() -> str:
    # The extra's marker skips mujoco on interpreters without 3.2.0 wheels, so there the extra installs nothing and
    # telling the user to install it again would not help.
    running = ".".join(map(str, sys.version_info[:2]))
    if sys.version_info >= _FIRST_PYTHON_WITHOUT_WHEELS:
        return (f"mujoco {MUJOCO_VERSION} has wheels for Python {_WHEEL_PYTHONS} only and this is Python {running}, "
                f"where rby1-sim[mujoco] installs no mujoco: run the plant on Python {_WHEEL_PYTHONS}")
    return f"install rby1-sim[mujoco], which pins mujoco=={MUJOCO_VERSION} (wheels for Python {_WHEEL_PYTHONS})"


def plant_mujoco_version() -> str:
    """The version of the ``mujoco`` package the plant imports; exit 3 when it is not installed."""
    try:
        import mujoco
    except ImportError as error:
        raise ConfigError(f"the MuJoCo plant needs the mujoco package ({error}); {_install_hint()}") from None
    # A directory named mujoco on sys.path imports as an empty namespace package without __version__.
    installed = getattr(mujoco, "__version__", None)
    if not isinstance(installed, str):
        raise ConfigError(f"'import mujoco' found {mujoco!r}, not the MuJoCo package; "
                          f"{_install_hint()}")
    return installed


def check_plant_mujoco(exe_dir: Path = IMAGE_EXE_DIR, plant_version: str | None = None) -> str:
    """Refuse (exit 4) a plant whose MuJoCo is not Core's; returns the common version.

    ``plant_version`` defaults to the installed ``mujoco`` package's.
    """
    core = core_mujoco_version(exe_dir)
    plant = plant_version if plant_version is not None else plant_mujoco_version()
    if plant != core:
        raise MismatchError(f"the MuJoCo plant runs mujoco {plant}, but the rby1 Core in {exe_dir} is built with "
                            f"MuJoCo {core}; Core and the plant use one MuJoCo version (DEC-11): install "
                            f"mujoco=={core} or use the rby1-sim release made for this Core")
    return core


def check_plant_mujoco_library(maps: Path = PROC_MAPS) -> Path:
    """Refuse (exit 4) a plant whose ``mujoco`` runs a libmujoco from outside its own package; returns its path.

    The version check above compares version strings. A ``LD_LIBRARY_PATH`` that names Core's directory would make
    the binding load Core's source-built ``libmujoco.so.<version>`` instead (same name, another binary), which no
    version check can see. Linux only: ``maps`` is the process's memory map.
    """
    import mujoco

    package = Path(mujoco.__file__).resolve().parent
    try:
        lines = maps.read_text(encoding="utf-8").splitlines()
    except OSError as error:
        raise ConfigError(f"cannot read {maps} to find the MuJoCo library this process runs: {error}") from None
    loaded = sorted({Path(fields[-1]) for line in lines
                     if len(fields := line.split()) >= 6 and _LIBRARY.fullmatch(Path(fields[-1]).name)})
    foreign = [path for path in loaded if not path.resolve().is_relative_to(package)]
    if not loaded or foreign:
        found = ", ".join(map(str, loaded)) or "none"
        raise MismatchError(f"the MuJoCo plant must run the libmujoco of its mujoco package ({package}), it runs "
                            f"{found}; unset LD_LIBRARY_PATH for the plant (Core alone needs it)")
    return loaded[0]
