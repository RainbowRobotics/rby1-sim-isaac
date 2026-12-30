# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``--physics-thread`` (P5.01) without Isaac Sim: the private-interface adapter and its version check, the main
thread that owns resets (owner stopped before the world reset, a new one after), the step the owner plant takes,
the options, and the app's reset hooks and wheel unwrap (subprocess with the Isaac stubs)."""
from __future__ import annotations

import json
import subprocess
import sys
import textwrap
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from rby1_sim.common.errors import MismatchError, PeerLostError
from rby1_sim.common.physics_owner import PhysicsOwner
from rby1_sim.common.session_files import POSE_STREAM_PORT
from rby1_sim.isaac.physics_interface import CHECKED_ISAAC_SIM_VERSIONS, PhysicsStepInterface, parse_version
from rby1_sim.isaac.physics_process import (
    POSE_CHECK_EVERY_STEPS,
    STEP_PHASES,
    IsaacOwnerPlant,
    IsaacPoseSource,
    PhysicsThreadOptions,
    ThreadedPhysicsLoop,
    physics_thread_options,
)

REPO = Path(__file__).resolve().parents[1]


class FakeInterface:
    def __init__(self) -> None:
        self.calls: list[tuple[float, float]] = []

    def simulate(self, dt: float, current_time: float) -> None:
        self.calls.append((dt, current_time))


# --- adapter ----------------------------------------------------------------------------------------------------------


def test_the_adapter_wraps_the_private_interface_of_a_checked_isaac_sim() -> None:
    interface = FakeInterface()
    manager = SimpleNamespace(_physics_sim_interface=interface)
    adapter = PhysicsStepInterface.from_isaac(manager, read_version=lambda: "6.2.0-rc.14+release.52805.02189a84.gl")
    adapter.simulate(0.002, 1.25)
    assert interface.calls == [(0.002, 1.25)]
    assert adapter.version.startswith("6.2.0")
    assert (6, 2) in CHECKED_ISAAC_SIM_VERSIONS


@pytest.mark.parametrize("version", ["6.3.0", "5.1.0", "", "garbage"])
def test_an_unchecked_isaac_sim_is_refused_with_exit_4(version) -> None:
    manager = SimpleNamespace(_physics_sim_interface=FakeInterface())
    with pytest.raises(MismatchError, match="--physics-thread") as error:
        PhysicsStepInterface.from_isaac(manager, read_version=lambda: version)
    assert error.value.exit_code == 4


def test_a_moved_private_attribute_is_refused() -> None:
    with pytest.raises(MismatchError, match="_physics_sim_interface"):
        PhysicsStepInterface.from_isaac(SimpleNamespace(), read_version=lambda: "6.2.1")


def test_versions_parse_to_major_and_minor() -> None:
    assert parse_version("6.2.0-rc.14+release") == (6, 2)
    assert parse_version("6") is None


# --- options ----------------------------------------------------------------------------------------------------------


def test_options_default_to_the_loopback_pose_stream_and_off_turns_it_off() -> None:
    assert physics_thread_options(False, 0, None) is None
    default = physics_thread_options(True, 0, None)
    assert default.pose_target == ("127.0.0.1", POSE_STREAM_PORT) and default.fifo_priority == 0
    assert physics_thread_options(True, 20, "off").pose_target is None
    assert physics_thread_options(True, 20, "10.0.0.2:7000").pose_target == ("10.0.0.2", 7000)


# --- the owner plant's step -------------------------------------------------------------------------------------------


class FakeWorld:
    def __init__(self, log: list) -> None:
        self.log = log
        self.current_time = 0.5
        self.playing = True

    def is_playing(self) -> bool:
        return self.playing

    def step_async(self) -> None:
        self.log.append(("pre_step", self.current_time))


class FakeTask:
    robot_prim_path = "/World/RBY1"

    def __init__(self, log: list) -> None:
        self.log = log

    def prepare_torque_step(self, t: float) -> bool:
        self.log.append(("prepare", t))
        return True

    def post_physics_step(self, dt: float) -> None:
        self.log.append(("post", dt))


class FakeLink:
    def __init__(self, log: list) -> None:
        self.log = log
        self.epoch = 1

    def resume(self) -> None:
        self.log.append(("resume",))

    def pause(self) -> None:
        self.log.append(("pause",))

    def hold_fault(self) -> None:
        self.log.append(("hold_fault",))


def test_the_owner_plant_steps_like_world_step_without_rendering() -> None:
    log: list = []
    interface = FakeInterface()
    world = FakeWorld(log)
    plant = IsaacOwnerPlant(world, FakeTask(log), FakeLink(log), PhysicsStepInterface(interface, "6.2.0"), 0.002)
    assert plant.prepare()
    plant.step()
    plant.publish(1, 123)  # no pose stream: nothing to send
    assert log == [("resume",), ("prepare", 0.5), ("pre_step", 0.5), ("post", 0.002)]
    assert interface.calls == [(0.002, 0.5)]  # the PhysX step at the time the pre-step saw


@pytest.mark.parametrize("hold", [IsaacOwnerPlant.hold, IsaacOwnerPlant.hold_fault])
def test_each_phase_of_a_step_is_timed_apart_and_a_step_after_a_hold_is_left_out(monkeypatch, hold) -> None:
    now_ms = [0.0]

    def spend(milliseconds: float) -> None:
        now_ms[0] += milliseconds

    from rby1_sim.isaac import physics_process
    monkeypatch.setattr(physics_process, "time", SimpleNamespace(
        monotonic_ns=lambda: round(now_ms[0] * 1e6), sleep=lambda seconds: spend(seconds * 1e3)))
    waits_ms = iter([500.0, 0.2, 0.4, 500.0, 0.6])  # the first step and the one after the hold wait for the link
    interface, task, world = FakeInterface(), FakeTask([]), FakeWorld([])
    task.prepare_torque_step = lambda t: spend(next(waits_ms)) or True
    world.step_async = lambda: spend(0.1)
    interface.simulate = lambda dt, t: spend(1.0)
    task.post_physics_step = lambda dt: spend(0.15)
    publisher = SimpleNamespace(send=lambda *args: spend(0.05), encoded_poses=None)
    poses = SimpleNamespace(read=lambda: None, check=lambda published: None)
    plant = IsaacOwnerPlant(world, task, FakeLink([]), PhysicsStepInterface(interface, "6.2.0"), 0.002, poses,
                            publisher)

    def step(sequence: int) -> None:
        assert plant.prepare()
        plant.step()
        plant.publish(sequence, 0)

    for sequence in (1, 2, 3):
        step(sequence)
    hold(plant)
    for sequence in (4, 5):
        step(sequence)
    phases = plant.phases.document()
    assert tuple(phases) == STEP_PHASES
    assert {phase["count"] for phase in phases.values()} == {3}  # steps 2, 3 and 5
    assert {name: phase["mean_ms"] for name, phase in phases.items()} == pytest.approx(
        {"prepare": 0.4, "step_async": 0.1, "simulate": 1.0, "post": 0.15, "publish": 0.05})


# --- the pose source on GPU physics: the copy is waited for, and frames are checked ---------------------------------


class AsyncWarp:
    """warp's d2h copy into pinned memory as CUDA does it: queued on a stream, done at the stream's sync."""

    def __init__(self) -> None:
        self.pending: list = []
        self.calls: list = []

    def copy(self, dest, src, stream=None) -> None:
        self.calls.append(("copy", stream))
        if stream is None:  # host to host: a plain synchronous memcpy
            dest.array[...] = src.numpy_now()
        else:
            self.pending.append((dest, src.numpy_now().copy()))

    def synchronize_stream(self, stream) -> None:
        self.calls.append(("sync", stream))
        for dest, data in self.pending:
            dest.array[...] = data
        self.pending.clear()


class DeviceTransforms:
    def __init__(self, data: np.ndarray) -> None:
        self.data = data

    def numpy_now(self) -> np.ndarray:
        return self.data


class FakeRigidView:
    def __init__(self, data: np.ndarray) -> None:
        self.transforms = DeviceTransforms(data)

    def get_transforms(self):
        return self.transforms


def _gpu_pose_source(monkeypatch, bodies: int = 3):
    warp = AsyncWarp()
    monkeypatch.setitem(sys.modules, "warp", warp)
    source = IsaacPoseSource("/World/RBY1", "cuda:0")
    data = np.zeros((bodies, 7), dtype=np.float32)
    source._rigid = FakeRigidView(data)
    source._view = SimpleNamespace(update_articulations_kinematic=lambda: None)
    source._stream = "physx-stream"
    source._host = SimpleNamespace(array=np.zeros((bodies, 7), dtype=np.float32))
    source._host_np = source._host.array
    source._check_host = SimpleNamespace(array=np.zeros((bodies, 7), dtype=np.float32))
    source._check_np = source._check_host.array
    source._check_ordered = np.empty((bodies, 7), dtype=np.float32)
    source._diff = np.empty((bodies, 7), dtype=np.float32)
    return source, data, warp


def test_a_gpu_read_waits_for_its_copy_and_returns_this_steps_poses(monkeypatch) -> None:
    source, data, warp = _gpu_pose_source(monkeypatch)
    for step in range(1, 4):
        data[:] = step  # the poses of this step on the device
        poses = source.read()
        assert np.all(poses == step), "a frame must not carry the previous step's poses"
    assert warp.calls[:2] == [("copy", "physx-stream"), ("sync", "physx-stream")]
    assert source.check(source.read()) and (source.checks, source.mismatches) == (1, 0)


def test_a_view_on_the_host_is_copied_without_a_stream(monkeypatch) -> None:
    """Isaac Sim 6.2 hands out host arrays even with GPU dynamics: no stream, no sync, still this step's poses."""
    source, data, warp = _gpu_pose_source(monkeypatch)
    source._stream = None
    data[:] = 7.0
    assert np.all(source.read() == 7.0)
    assert warp.calls == [("copy", None)]


def test_the_check_counts_a_frame_that_differs_from_its_step(monkeypatch) -> None:
    source, data, _ = _gpu_pose_source(monkeypatch)
    data[:] = 1.0
    stale = source.read().copy()
    data[1, 2] = 1.5  # what a lagging frame looks like: the step moved on
    assert not source.check(stale)
    assert (source.checks, source.mismatches, source.max_abs_diff) == (1, 1, pytest.approx(0.5))


def test_the_plant_checks_the_first_frame_of_an_epoch_and_then_once_per_interval() -> None:
    log: list = []
    checked: list = []
    poses = SimpleNamespace(read=lambda: np.zeros((2, 7), np.float32), check=lambda published: checked.append(1))
    publisher = SimpleNamespace(send=lambda *args: True, encoded_poses=np.zeros((2, 7), np.float32))
    plant = IsaacOwnerPlant(FakeWorld(log), FakeTask(log), FakeLink(log), PhysicsStepInterface(FakeInterface(), "6.2.0"),
                            0.002, poses, publisher)
    for sequence in range(1, 2 * POSE_CHECK_EVERY_STEPS + 1):
        plant.publish(sequence, sequence)
    assert len(checked) == 3  # sequence 1, 500 and 1000


# --- main thread ------------------------------------------------------------------------------------------------------


class FakeApp:
    def __init__(self, passes: int) -> None:
        self.passes = passes

    def is_running(self) -> bool:
        self.passes -= 1
        return self.passes >= 0


class FakeSimulation:
    """What ThreadedPhysicsLoop uses of the app's Simulation; a reset is requested on the given main-loop passes."""

    def __init__(self, log: list, passes: int, reset_on: set[int]) -> None:
        self.log = log
        self.world = FakeWorld(log)
        self.task = FakeTask(log)
        self.core_link = FakeLink(log)
        self.simulator = FakeApp(passes)
        self.physics_device = "gpu"
        self.physics_dynamics = "cpu"
        self._physics_dt = 0.002
        self._realtime = False
        self._rendering_dt = None
        self._pass = 0
        self._reset_on = reset_on

    def advance_reset(self, before_world_reset, after_world_reset) -> None:
        self._pass += 1
        if self._pass in self._reset_on:
            before_world_reset()
            self.log.append(("world_reset", [owner.is_alive() for owner in RecordingOwner.instances]))
            after_world_reset()

    def _render_if_due(self) -> None:
        pass


class RecordingOwner(PhysicsOwner):
    """A real owner that records which epoch each step belongs to and lets every epoch take a few steps."""

    instances: list["RecordingOwner"] = []

    def __init__(self, plant, settings, **kwargs):
        super().__init__(plant, settings, **kwargs)
        RecordingOwner.instances.append(self)

    def start(self) -> None:
        super().start()
        deadline = time.monotonic() + 5.0
        while self.is_alive() and self.stats.work.count < 3 and time.monotonic() < deadline:
            time.sleep(0.001)


def _loop(tmp_path, passes: int, reset_on: set[int]):
    log: list = []
    simulation = FakeSimulation(log, passes, reset_on)
    options = PhysicsThreadOptions(pose_target=None, status_file=tmp_path / "physics.json", status_interval_s=0.0)
    RecordingOwner.instances = []
    loop = ThreadedPhysicsLoop(simulation, options, PhysicsStepInterface(FakeInterface(), "6.2.0"),
                               owner_factory=RecordingOwner)
    return loop, simulation, log


def test_a_reset_stops_the_owner_before_the_world_reset_and_starts_a_new_one(tmp_path) -> None:
    loop, simulation, log = _loop(tmp_path, passes=3, reset_on={2})
    loop.run()
    assert loop.close() is None
    first, second = RecordingOwner.instances
    assert not first.is_alive() and not second.is_alive()
    # The world reset ran with the first owner stopped and before the second existed.
    assert [entry for entry in log if entry[0] == "world_reset"] == [("world_reset", [False])]
    assert first.stats.work.count >= 3 and second.stats.work.count >= 3
    status = json.loads((tmp_path / "physics.json").read_text())
    assert status["format"] == "rby1.sim.physics-status"
    # The setting and what it really selects, apart (DEC-23).
    assert (status["physics_device"], status["physics_dynamics"]) == ("gpu", "cpu")
    assert status["epochs"] == 2
    assert status["total_stats"]["steps"] == first.stats.work.count + second.stats.work.count
    # The phases cover the steps the periods cover, over both epochs in the total.
    assert tuple(status["total_stats"]["phases"]) == STEP_PHASES
    assert {phase["count"] for phase in status["total_stats"]["phases"].values()} == {
        status["total_stats"]["period"]["count"]}
    assert status["epoch_stats"] is None  # written after the last owner stopped
    assert status["gc"]["collections"] >= 1 and status["gc"]["full_collections"] == 2
    assert status["stall_scope"] == "within-epoch"
    # The gap across the reset is measured apart from the owners' periods: one reset, one gap.
    assert status["reset_gaps"]["count"] == 1
    gap_ms = (second.first_step_ns - first.last_step_ns) / 1e6
    assert status["reset_gaps"]["max_ms"] == pytest.approx(gap_ms)
    assert status["memory"]["rss_mb"] > 0 and status["memory"]["max_rss_mb"] >= status["memory"]["rss_mb"] * 0.5
    import gc
    assert gc.isenabled() and gc.get_freeze_count() == 0


def test_run_ends_when_its_condition_holds_and_the_owner_then_stops(tmp_path) -> None:
    loop, _, _ = _loop(tmp_path, passes=10**6, reset_on=set())
    checks = []
    loop.run(until=lambda: checks.append(1) or len(checks) > 3)
    assert len(checks) == 4
    assert loop.close() is None
    assert not RecordingOwner.instances[0].is_alive() and RecordingOwner.instances[0].stats.work.count >= 3


def test_an_owner_error_reaches_the_main_thread(tmp_path) -> None:
    loop, simulation, _ = _loop(tmp_path, passes=1000, reset_on=set())

    def lost(t: float) -> bool:
        raise PeerLostError("rby1 core stopped answering")

    simulation.task.prepare_torque_step = lost
    with pytest.raises(PeerLostError):
        loop.run()
    assert loop.close() is None  # already raised: not reported twice
    import gc
    gc.unfreeze()


# --- app: reset hooks and the wheel unwrap (Isaac stubs: subprocess) -------------------------------------------------

_APP_SCRIPT = textwrap.dedent(
    """
    import json, sys
    import numpy as np
    sys.path[:0] = [sys.argv[1], sys.argv[2]]
    import isaac_stubs
    isaac_stubs.install()
    from rby1_sim.isaac import app, task as task_module

    report = {}
    sim = object.__new__(app.Simulation)
    log = []
    sim.force_ui = None
    sim.core_resetter = None
    sim._pending_core_reset = None
    sim.reset_needed, sim.reset_marker = True, None
    sim.reset_world = lambda: log.append("world_reset")
    sim.advance_reset(before_world_reset=lambda: log.append("before"), after_world_reset=lambda: log.append("after"))
    sim.reset_needed = True
    sim.advance_reset()  # the default loop: no hooks
    report["order"] = log

    # The wheel unwrap with out= buffers gives the values of the formula it replaced, bit for bit.
    task = object.__new__(task_module.RBY1Task)
    task.model_config = task_module.RBY1_MODEL_CONFIGS["m"]
    task._wheel_raw_position_prev = task._wheel_multiturn_position = task._wheel_delta = task._unwrapped_q = None
    rng = np.random.default_rng(7)
    m = task.model_config.mobility_dof
    prev = multiturn = None
    mismatches = 0
    for _ in range(2000):
        raw = rng.uniform(-np.pi, np.pi, size=26)
        got = task._update_wheel_multiturn_position(raw).copy()
        q = raw.copy()
        if prev is None:
            prev, multiturn = q[:m].copy(), q[:m].copy()
        else:
            multiturn += (q[:m] - prev + np.pi) % (2.0 * np.pi) - np.pi
            prev = q[:m].copy()
            q[:m] = multiturn
        mismatches += int(not np.array_equal(got, q))
    report["unwrap_mismatches"], report["mobility_dof"] = mismatches, m
    print("RESULT " + json.dumps(report))
    """
)


def test_the_app_reset_hooks_and_the_unwrap_buffers() -> None:
    completed = subprocess.run([sys.executable, "-c", _APP_SCRIPT, str(REPO / "src"), str(REPO / "tests")],
                               capture_output=True, text=True, timeout=120)
    assert completed.returncode == 0, completed.stderr
    line = next(line for line in completed.stdout.splitlines() if line.startswith("RESULT "))
    report = json.loads(line[len("RESULT "):])
    assert report["order"] == ["before", "world_reset", "after", "world_reset"]
    assert report["mobility_dof"] > 0
    assert report["unwrap_mismatches"] == 0


def test_np_remainder_in_place_matches_the_operator() -> None:
    values = np.linspace(-20.0, 20.0, 4001)
    expected = (values + np.pi) % (2.0 * np.pi) - np.pi
    out = values.copy()
    out += np.pi
    np.remainder(out, 2.0 * np.pi, out=out)
    out -= np.pi
    np.testing.assert_array_equal(out, expected)
