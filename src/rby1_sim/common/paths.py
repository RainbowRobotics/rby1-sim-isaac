# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Locations of the checkout's ``src/`` and ``assets/`` directories.

The simulator runs from a checkout or from the image, which mounts ``src/`` at
``/opt/rby1-sim-isaac/app`` and ``assets/`` next to it at ``/opt/rby1-sim-isaac/assets``.
Both layouts keep ``assets/`` beside ``src/``, so every path is derived from this file's
position inside ``src/rby1_sim/common/``. No other module may assume its own depth.
"""
from __future__ import annotations

import os

# abspath, not realpath: a checkout reached through a symlink resolves its assets/ beside the link,
# as the flat modules did before the package layout.
SRC_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def repo_assets_dir() -> str:
    """``assets/`` of the checkout (or of the image) that this ``src/`` belongs to."""
    return os.path.join(os.path.dirname(SRC_DIR), "assets")


def resolve_usd_path(usd_file_name: str) -> str:
    """Locate the RBY1 USD asset for the selected model.

    Resolution order:
      1. ``RBY1_USD_PATH`` env var pointing to a directory -> ``<dir>/<model usd>``
         (keeps per-model auto-selection when an external asset dir is supplied)
      2. ``RBY1_USD_PATH`` env var pointing to a file -> used as-is
         (single-asset override; bypasses per-model selection)
      3. ``<repo>/assets/<model usd>``
      4. ``<src/>/<model usd>`` (legacy fallback)
    """
    env_path = os.environ.get("RBY1_USD_PATH")
    if env_path:
        if os.path.isdir(env_path):
            return os.path.join(env_path, usd_file_name)
        return env_path
    repo_assets = os.path.join(repo_assets_dir(), usd_file_name)
    if os.path.isfile(repo_assets):
        return repo_assets
    return os.path.join(SRC_DIR, usd_file_name)


def resolve_model_usd_path(usd_relative_path: str, legacy_file_name: str) -> str:
    """Locate a robot model's USD: its layered interface layer (P5.04), or the flat file of an older asset dir.

    ``usd_relative_path`` is the interface layer below ``assets/`` (``robots/m/1.3/isaac/interface.usda``),
    ``legacy_file_name`` the flat file of the releases before (``model_v_1_3_m.usd``). Resolution order:
      1. ``RBY1_USD_PATH`` pointing to a directory -> ``<dir>/<usd_relative_path>`` when it exists, else
         ``<dir>/<legacy_file_name>`` (a directory in the old flat layout keeps working)
      2. ``RBY1_USD_PATH`` pointing to a file -> used as-is
      3. ``<repo>/assets/<usd_relative_path>``

    An empty ``usd_relative_path`` (a model config made before P5.04) is looked up by ``legacy_file_name`` with
    :func:`resolve_usd_path`, as it was then.
    """
    if not usd_relative_path:
        return resolve_usd_path(legacy_file_name)
    env_path = os.environ.get("RBY1_USD_PATH")
    if env_path:
        if not os.path.isdir(env_path):
            return env_path
        layered = os.path.join(env_path, usd_relative_path)
        return layered if os.path.isfile(layered) else os.path.join(env_path, legacy_file_name)
    return os.path.join(repo_assets_dir(), usd_relative_path)
