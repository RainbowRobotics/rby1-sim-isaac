# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The MuJoCo plant's window (plan task P4.04): MuJoCo's passive viewer, refreshed from the physics loop.

The plant keeps stepping in its own loop; the viewer only shows ``mjData`` (``mujoco.viewer.launch_passive``) and
is refreshed every ``period_steps`` physics steps. Closing the window ends the run like SIGINT.

Where the window can open:

- Linux: an X display (``DISPLAY``; under Wayland the desktop's XWayland). In an ``rby1-sim run`` session the
  container gets the host's X socket and a one-display ``xauth`` cookie, never ``xhost +``.
- macOS: MuJoCo runs its window on the main thread there, so the plant must be started with ``mjpython`` (installed
  with the ``mujoco`` package): ``mjpython -m rby1_sim.mujoco --viewer``.
- Windows: the window opens natively.

``launch_passive`` runs one ``mj_forward`` on the live data, which changes the first step's warm start; the runner
resets the plant after opening the window, so a run with the viewer steps the same physics as one without.
"""
from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from typing import TYPE_CHECKING, Any, Protocol

from rby1_sim.common.errors import ConfigError

if TYPE_CHECKING:
    import mujoco

    from rby1_sim.mujoco.plant import MujocoTorquePlant

__all__ = [
    "DEFAULT_RENDER_HZ",
    "PassiveViewer",
    "ViewerSync",
    "open_viewer",
    "render_period_steps",
]

DEFAULT_RENDER_HZ = 60.0
# Where the camera starts: the whole robot from the front left, as the release viewer opened.
_CAMERA = {"lookat": (0.0, 0.0, 0.85), "distance": 3.1, "azimuth": 135.0, "elevation": -22.0}


class PassiveViewer(Protocol):
    """What the plant uses of ``mujoco.viewer.Handle``; tests pass a fake."""

    def is_running(self) -> bool: ...

    def sync(self) -> None: ...

    def close(self) -> None: ...


Launcher = Callable[["mujoco.MjModel", "mujoco.MjData"], Any]


def render_period_steps(render_hz: float, dt: float) -> int:
    """Physics steps between two refreshes for ``render_hz`` (at least one step)."""
    if not (math.isfinite(render_hz) and render_hz > 0.0):
        raise ConfigError(f"--render-hz must be a rate above 0 Hz, not {render_hz}")
    return max(1, round(1.0 / (render_hz * dt)))


def _launch_passive(model: mujoco.MjModel, data: mujoco.MjData) -> Any:
    from mujoco import viewer

    return viewer.launch_passive(model, data)


def open_viewer(model: mujoco.MjModel, data: mujoco.MjData, *, platform: str, environ: Mapping[str, str],
                launch: Launcher = _launch_passive) -> PassiveViewer:
    """Open the window on ``model``/``data`` or explain why it cannot open here (exit 3)."""
    if platform.startswith("linux") and not environ.get("DISPLAY"):
        raise ConfigError("--viewer needs an X display, and DISPLAY is not set (under Wayland the desktop's XWayland "
                          "sets it); run without --viewer, or start the session from a desktop terminal")
    try:
        handle = launch(model, data)
    except RuntimeError as error:
        if "mjpython" in str(error):
            raise ConfigError("on macOS the MuJoCo window runs only under mjpython: start the plant with "
                              "'mjpython -m rby1_sim.mujoco --viewer ...' (mjpython comes with the mujoco package), "
                              "or run without --viewer") from None
        raise ConfigError(f"the MuJoCo window cannot open: {error}; run without --viewer") from None
    camera = getattr(handle, "cam", None)
    if camera is not None:
        with handle.lock():
            camera.lookat[:] = _CAMERA["lookat"]
            camera.distance = _CAMERA["distance"]
            camera.azimuth = _CAMERA["azimuth"]
            camera.elevation = _CAMERA["elevation"]
    return handle


class ViewerSync:
    """Device observer: refresh the window every ``period_steps`` steps; when it is closed, call ``on_close`` once."""

    def __init__(self, viewer: PassiveViewer, period_steps: int, on_close: Callable[[], None]):
        if period_steps < 1:
            raise ValueError(f"period_steps must be at least 1, not {period_steps}")
        self.viewer = viewer
        self.period_steps = period_steps
        self.on_close = on_close
        self.syncs = 0
        self._closed = False

    def __call__(self, plant: MujocoTorquePlant) -> None:
        if self._closed or plant.steps % self.period_steps:
            return
        self._refresh()

    def while_held(self, plant: MujocoTorquePlant) -> None:
        """The FAULT hold's variant: physics no longer steps, so refresh on every call (the hold paces the calls)."""
        if not self._closed:
            self._refresh()

    def _refresh(self) -> None:
        if not self.viewer.is_running():
            self._closed = True
            print("[MuJoCo plant] the viewer window was closed: stopping", flush=True)
            self.on_close()
            return
        self.viewer.sync()
        self.syncs += 1

    def close(self) -> None:
        self.viewer.close()
