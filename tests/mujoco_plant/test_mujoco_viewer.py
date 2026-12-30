# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The MuJoCo plant's window (P4.04), with a fake viewer: CI and this host have no display.

Ported in spirit from the release's ``default_process_opens_viewer_and_advances_physics`` and
``custom_viewer_stiffness`` (P4.10): what the plant decides (when to refresh, when to stop, where the window cannot
open) is checked here; MuJoCo's own window is not.
"""
from __future__ import annotations

import contextlib

import numpy as np
import pytest
from plant_rig import make_plant
from test_mujoco_runner import session

from rby1_sim.common.errors import ConfigError
from rby1_sim.models import registry
from rby1_sim.mujoco.viewer import ViewerSync, open_viewer, render_period_steps


class FakeViewer:
    def __init__(self, close_after_syncs: int | None = None):
        self.close_after_syncs = close_after_syncs
        self.syncs = 0
        self.closed = False
        self.cam = type("Camera", (), {"lookat": np.zeros(3), "distance": 0.0, "azimuth": 0.0, "elevation": 0.0})()

    def is_running(self) -> bool:
        return not self.closed and (self.close_after_syncs is None or self.syncs < self.close_after_syncs)

    def sync(self) -> None:
        self.syncs += 1

    def close(self) -> None:
        self.closed = True

    @contextlib.contextmanager
    def lock(self):
        yield


class FakePlant:
    def __init__(self):
        self.steps = 0


def test_the_refresh_period_follows_the_render_rate() -> None:
    assert render_period_steps(60.0, 0.002) == 8
    assert render_period_steps(500.0, 0.002) == 1
    assert render_period_steps(1000.0, 0.002) == 1
    for bad in (0.0, -1.0, float("nan"), float("inf")):
        with pytest.raises(ConfigError, match="--render-hz"):
            render_period_steps(bad, 0.002)


def test_the_window_is_refreshed_every_period_and_closing_it_stops_once() -> None:
    viewer, stops, plant = FakeViewer(close_after_syncs=3), [], FakePlant()
    sync = ViewerSync(viewer, 4, lambda: stops.append(plant.steps))
    for step in range(1, 41):
        plant.steps = step
        sync(plant)
    assert (viewer.syncs, sync.syncs, stops) == (3, 3, [16])


def test_the_fault_hold_refreshes_on_every_call_and_a_close_stops_once() -> None:
    viewer, stops, plant = FakeViewer(close_after_syncs=2), [], FakePlant()
    sync = ViewerSync(viewer, 4, lambda: stops.append("stop"))
    plant.steps = 3  # FAULT at step 3: steps no longer advance, the period does not apply
    for _ in range(5):
        sync.while_held(plant)
    assert (viewer.syncs, stops) == (2, ["stop"])


def test_linux_without_a_display_is_a_configuration_error() -> None:
    launched = []
    with pytest.raises(ConfigError, match="DISPLAY is not set"):
        open_viewer(None, None, platform="linux", environ={}, launch=lambda *args: launched.append(args))
    assert not launched


def test_macos_without_mjpython_says_how_to_start() -> None:
    def launch(model, data):
        raise RuntimeError("`launch_passive` requires that the Python script be run under `mjpython` on macOS")

    with pytest.raises(ConfigError, match="mjpython -m rby1_sim.mujoco --viewer"):
        open_viewer(None, None, platform="darwin", environ={}, launch=launch)


def test_a_window_that_cannot_open_is_a_configuration_error() -> None:
    def launch(model, data):
        raise RuntimeError("could not initialize GLFW")

    with pytest.raises(ConfigError, match="could not initialize GLFW"):
        open_viewer(None, None, platform="linux", environ={"DISPLAY": ":0"}, launch=launch)


def test_the_window_opens_on_the_live_model_with_the_start_camera() -> None:
    viewer, opened = FakeViewer(), []

    def launch(model, data):
        opened.append((model, data))
        return viewer

    assert open_viewer("model", "data", platform="linux", environ={"DISPLAY": ":1"}, launch=launch) is viewer
    assert opened == [("model", "data")]
    assert viewer.cam.distance == pytest.approx(3.1) and tuple(viewer.cam.lookat) == (0.0, 0.0, 0.85)


def test_closing_the_window_ends_the_run_and_the_steps_before_are_unchanged(mujoco, sdk_root) -> None:
    """A viewer only watches: the trajectory with it equals the one without, and closing it stops the loop."""
    model = registry.M_1_3
    with session(model, sdk_root, max_steps=60) as (runner, _core):
        assert runner.run() == "step_limit"
        reference = runner.plant.position.copy()
    with session(model, sdk_root, max_steps=200) as (runner, _core):
        viewer = FakeViewer(close_after_syncs=6)
        runner.device_observer = ViewerSync(viewer, 10, runner.request_stop)
        assert runner.run() == "stop"
        assert runner.plant.steps == 70  # the seventh refresh (step 70) finds the window closed
    with session(model, sdk_root, max_steps=60) as (runner, _core):
        runner.device_observer = ViewerSync(FakeViewer(), 10, runner.request_stop)
        assert runner.run() == "step_limit"
        np.testing.assert_array_equal(runner.plant.position, reference)


def test_a_reset_after_mj_forward_restores_the_first_step(mujoco, sdk_root) -> None:
    """launch_passive runs mj_forward on the live data; the runner's reset undoes its effect on the first step."""
    import mujoco as mj

    model = registry.A_1_2
    torque = np.full(len(registry.model_config(model).cpp_joint_names), 0.5)
    reference = make_plant(model, sdk_root)
    reference.step(torque)
    viewed = make_plant(model, sdk_root)
    mj.mj_forward(viewed.model, viewed.data)
    mj.mj_forward(viewed.model, viewed.data)
    viewed.reset()
    viewed.step(torque)
    np.testing.assert_array_equal(viewed.data.qpos, reference.data.qpos)
    np.testing.assert_array_equal(viewed.data.qvel, reference.data.qvel)
