# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Where a ``rby1-sim run`` session keeps its files on the host, and how a client reads its ``ready.json``.

The CLI writes these files (:mod:`rby1_sim.cli`); host-side clients such as ``SimDynamixelBus`` read them. Both
sides import this module so that the path rule and the document name exist once.
"""
from __future__ import annotations

import json
from collections.abc import Mapping
from pathlib import Path

READY_FORMAT = "rby1.sim.ready"
# 1.1 (P3.10): `headless`; `epoch` follows every new link of the plant (a reset, a Core restart). DEC-20: minor.
# 1.2 (P5.03): `renderer` (null without --split-renderer). DEC-20: minor.
# 1.3 (DEC-23): `physics_dynamics`, the device PhysX runs on as the plant reported it (null: it reported none).
READY_FORMAT_VERSION = "1.3"
READY_FILE_NAME = "ready.json"
# The pose stream of a physics thread (P5.01) goes to this UDP port on the loopback of the plant's network namespace
# (the session container), where the session's renderer listens (P5.03). Nothing binds it before then; not a host port.
POSE_STREAM_PORT = 5010


def _home(environ: Mapping[str, str]) -> Path:
    return Path(environ["HOME"]) if environ.get("HOME") else Path.home()


def _xdg(environ: Mapping[str, str], name: str) -> Path | None:
    # The XDG base directory spec: a relative path in these variables is invalid and ignored. It matters here, as
    # the session directory becomes a docker bind mount source, which must be absolute.
    value = environ.get(name)
    return Path(value) if value and Path(value).is_absolute() else None


def state_dir(environ: Mapping[str, str], session: str) -> Path:
    """``${XDG_STATE_HOME:-$HOME/.local/state}/rby1-sim/<session>``: ready.json, logs and the files the container reads."""
    base = _xdg(environ, "XDG_STATE_HOME") or _home(environ).expanduser().absolute() / ".local" / "state"
    return base / "rby1-sim" / session


def ready_file(environ: Mapping[str, str], session: str) -> Path:
    return state_dir(environ, session) / READY_FILE_NAME


def read_ready(path: Path) -> dict | None:
    """A session's ready.json, None when the session is not ready (missing or half-written file)."""
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
    except (FileNotFoundError, ValueError):
        return None
    return document if isinstance(document, dict) else None
