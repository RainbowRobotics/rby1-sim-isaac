# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``--physics-thread`` (P5.01): physics in its own 2 ms owner thread, Kit and resets in the main thread.

The default loop (``Simulation.simulation_loop``) steps physics, renders and handles resets in Kit's main thread, so
a slow frame or a garbage collection delays the next physics step. With ``--physics-thread`` the work splits:

- the owner thread (:class:`~rby1_sim.common.physics_owner.PhysicsOwner` driving :class:`IsaacOwnerPlant`) waits for
  Core's command, applies it, steps PhysX through :class:`~rby1_sim.isaac.physics_interface.PhysicsStepInterface`,
  sends the state and publishes the body poses (:class:`IsaacPoseSource`, pose stream contract v1);
- the main thread (:class:`ThreadedPhysicsLoop`) keeps Kit: resets, rendering at ``engine.render_hz``, the young
  garbage collections the owner thread switched off, and a status file.

An epoch runs from startup or a reset to the next reset or stop. A reset stops the owner after Core's part of the
reset, resets the world with no physics thread running, and starts a new owner: the world is never reset under a
running step.

Rendering (``app.update()``) next to a running step is the open risk of the plan (P5.01, risk column): Kit does not
step physics then (``/app/player/playSimulations`` is off during ``World.render``), but its Fabric and UI work run
concurrently with the step. The renderer split (P5.03) removes that; until then this mode is opt-in.
"""
from __future__ import annotations

import json
import os
import sys
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from rby1_sim.common.errors import SimError
from rby1_sim.common.physics_owner import OwnerSettings, PhysicsOwner
from rby1_sim.common.pose_publisher import PoseStreamPublisher, parse_target, scene_reference
from rby1_sim.common.session_files import POSE_STREAM_PORT
from rby1_sim.common.step_stats import DurationHistogram, PhaseStats, StepStats
from rby1_sim.isaac.physics_interface import PhysicsStepInterface

__all__ = [
    "DEFAULT_POSE_LAYOUT",
    "DEFAULT_STATUS_FILE",
    "STEP_PHASES",
    "IsaacOwnerPlant",
    "IsaacPoseSource",
    "PhysicsThreadOptions",
    "ThreadedPhysicsLoop",
    "physics_thread_options",
    "stage_scene",
]

# Next to the reset marker (rby1_sim.common.reset_marker): inside the plant's container in a session.
DEFAULT_STATUS_FILE = Path("/tmp/rby1-sim/physics.json")
DEFAULT_POSE_LAYOUT = Path("/tmp/rby1-sim/pose_layout.json")
STATUS_FORMAT = "rby1.sim.physics-status"
STATUS_FORMAT_VERSION = "0.1"  # draft: the session tools of P5.03/P5.08 settle it

# A paused pass (GUI) waits this long, so a paused owner neither spins nor delays Play by more than a frame.
_PAUSED_POLL_S = 0.01
# Every this many steps (and on each epoch's first) a published frame is compared with a blocking re-read of the
# same step: once a second at 500 Hz keeps the extra device sync out of almost every step.
POSE_CHECK_EVERY_STEPS = 500
# The parts of one step in the order they run (physics.json `phases`): waiting for Core's command and checking it,
# applying it with the gripper targets, PhysX, reading and sending the state, publishing the body poses.
STEP_PHASES = ("prepare", "step_async", "simulate", "post", "publish")
# Reset gaps last about core.reset_settle_s (0.5 s by default): 1 ms bins up to 10 s, the maximum stays exact.
_RESET_GAP_BIN_NS = 1_000_000
_RESET_GAP_RANGE_NS = 10_000_000_000


@dataclass(frozen=True)
class PhysicsThreadOptions:
    """The physics thread's settings, from the run options (``--physics-thread``, ``--fifo-priority``,
    ``--pose-stream``)."""

    fifo_priority: int = 0
    pose_target: tuple[str, int] | None = ("127.0.0.1", POSE_STREAM_PORT)
    pose_layout: Path = DEFAULT_POSE_LAYOUT
    status_file: Path = DEFAULT_STATUS_FILE
    status_interval_s: float = 10.0
    gc_interval_s: float = 1.0
    stop_timeout_s: float = 5.0


def physics_thread_options(physics_thread: bool, fifo_priority: int, pose_stream: str | None,
                           run_dir: Path | None = None) -> PhysicsThreadOptions | None:
    """The options of a run, None for the default loop; ``pose_stream`` is HOST:PORT, ``off`` or None (default).
    ``run_dir`` replaces /tmp/rby1-sim for the status and layout files (a host plant, P5.07)."""
    if not physics_thread:
        return None
    if pose_stream is None:
        target: tuple[str, int] | None = ("127.0.0.1", POSE_STREAM_PORT)
    elif pose_stream == "off":
        target = None
    else:
        target = parse_target(pose_stream)
    files = {} if run_dir is None else {"status_file": run_dir / DEFAULT_STATUS_FILE.name,
                                        "pose_layout": run_dir / DEFAULT_POSE_LAYOUT.name}
    return PhysicsThreadOptions(fifo_priority=fifo_priority, pose_target=target, **files)


def stage_scene(stage) -> dict[str, object]:
    """The layout file's ``scene`` (P5.03): what a renderer needs to compose a visual copy of ``stage``.

    Every reference authored in the root layer, parents first, with the asset path as authored: the robot, its
    grippers and the ground are references, and everything else a renderer draws is either inside those assets or
    moved by the pose stream. Overrides the plant authors on top (drives, contact offsets, mount joints) change no
    pixel, so they are left out.
    """
    from pxr import Sdf, UsdGeom

    layer = stage.GetRootLayer()
    references: list[dict[str, str | None]] = []

    def visit(path) -> None:
        if not path.IsPrimPath():
            return
        spec = layer.GetPrimAtPath(path)
        for item in spec.referenceList.GetAddedOrExplicitItems() if spec else ():
            if item.assetPath:  # an internal reference has nothing to compose from
                references.append(scene_reference(str(path), item.assetPath,
                                                  None if item.primPath.isEmpty else str(item.primPath)))

    layer.Traverse(Sdf.Path.absoluteRootPath, visit)
    references.sort(key=lambda reference: (str(reference["prim"]).count("/"), str(reference["prim"])))
    return {"up_axis": str(UsdGeom.GetStageUpAxis(stage)), "meters_per_unit": UsdGeom.GetStageMetersPerUnit(stage),
            "references": references}


class IsaacPoseSource:
    """World poses of every rigid body of the robot, read each step from a PhysX tensor view (P5.02 rows).

    The view is built per epoch (:meth:`bind`), after the world reset, and the body list must stay the same across
    resets: the pose stream's layout is fixed for a sender's life. CPU physics reads into the view's own cached
    array; GPU physics copies the view into one pinned host array and waits for that copy (it is asynchronous to
    the host). Rows keep the sorted body path order of the layout, also when PhysX enumerates the view differently.

    :meth:`check` compares the poses a frame carried with a second, blocking read of the same step: a frame that
    held the previous step's poses, or a partly copied array, counts as a mismatch (``checks``, ``mismatches``).
    """

    def __init__(self, robot_prim_path: str, device: str):
        self._prefix = robot_prim_path.rstrip("/") + "/"
        self._gpu = device != "cpu"
        self.paths: tuple[str, ...] | None = None
        self._view = self._rigid = None
        self._host = self._host_np = None
        self._stream = None  # set for a CUDA view only
        self.source_device = "cpu"  # where the view's pose array lives (status file)
        self._check_host = self._check_np = None
        self._rows: np.ndarray | None = None
        self._ordered = np.empty((0, 7), dtype=np.float32)
        self._check_ordered = np.empty((0, 7), dtype=np.float32)
        self._diff = np.empty((0, 7), dtype=np.float32)
        self._reorder = False
        self.checks = 0
        self.mismatches = 0
        self.max_abs_diff = 0.0

    def bind(self, stage, stage_id: int) -> tuple[str, ...]:
        import omni.physics.tensors as tensors
        from pxr import UsdPhysics

        paths = tuple(sorted(str(prim.GetPath()) for prim in stage.Traverse()
                             if str(prim.GetPath()).startswith(self._prefix) and prim.HasAPI(UsdPhysics.RigidBodyAPI)))
        if not paths:
            raise RuntimeError(f"no rigid body under {self._prefix}: nothing to publish in the pose stream")
        if self.paths is not None and paths != self.paths:
            raise RuntimeError("the robot's rigid bodies changed across a reset; the pose stream layout cannot change")
        self._view = tensors.create_simulation_view("warp" if self._gpu else "numpy", stage_id=stage_id)
        self._rigid = self._view.create_rigid_body_view(list(paths))
        native = list(self._rigid.prim_paths)
        if sorted(native) != list(paths):
            raise RuntimeError("the PhysX rigid body view does not hold exactly the robot's rigid bodies")
        self._reorder = native != list(paths)
        row_of = {path: row for row, path in enumerate(native)}
        self._rows = np.asarray([row_of[path] for path in paths], dtype=np.intp)
        self._ordered = np.empty((len(paths), 7), dtype=np.float32)
        self._check_ordered = np.empty((len(paths), 7), dtype=np.float32)
        self._diff = np.empty((len(paths), 7), dtype=np.float32)
        if self._gpu:
            import warp as wp

            # The view's arrays may live on the host even with GPU dynamics (seen on Isaac Sim 6.2); only a CUDA
            # array needs a stream. The copies run on that stream and the host waits on it, whatever stream is
            # current later on.
            device = self._rigid.get_transforms().device
            self.source_device = str(device)
            self._stream = device.stream if device.is_cuda else None
            self._host = wp.empty((len(paths), 7), dtype=wp.float32, device="cpu", pinned=True)
            self._host_np = self._host.numpy()  # a view of the pinned array, refreshed by every copy
            self._check_host = wp.empty((len(paths), 7), dtype=wp.float32, device="cpu", pinned=True)
            self._check_np = self._check_host.numpy()
        self.paths = paths
        return paths

    def read(self) -> np.ndarray:
        """This step's ``(N, 7)`` float32 poses in layout order; the array is reused by the next call."""
        if self._gpu:
            # Articulation link poses are written back from the GPU solver only on request.
            self._view.update_articulations_kinematic()
            poses = self._copy_to_host(self._host, self._host_np)
        else:
            poses = self._rigid.get_transforms()
        return self._in_layout_order(poses, self._ordered)

    def check(self, published: np.ndarray) -> bool:
        """Compare ``published`` (the poses a frame carried) with a blocking re-read of the same step; True if equal.

        Call it after :meth:`read` and before the next physics step. Both reads take the same PhysX data, so they
        must agree bit for bit.
        """
        reference = (self._copy_to_host(self._check_host, self._check_np) if self._gpu
                     else self._rigid.get_transforms())
        reference = self._in_layout_order(reference, self._check_ordered)
        np.subtract(published, reference, out=self._diff)
        np.abs(self._diff, out=self._diff)
        worst = float(self._diff.max())
        self.checks += 1
        equal = worst == 0.0  # NaN is not equal either
        if not equal:
            self.mismatches += 1
            self.max_abs_diff = max(self.max_abs_diff, worst) if worst == worst else float("nan")
        return equal

    def _copy_to_host(self, host, host_np: np.ndarray) -> np.ndarray:
        import warp as wp

        # A device-to-host copy into pinned memory is asynchronous (cudaMemcpyAsync): wait for it before the host
        # reads the array, or a frame may carry the previous step's poses or a half-written mix. A host-to-host
        # copy (no stream) is synchronous already.
        wp.copy(host, self._rigid.get_transforms(), stream=self._stream)
        if self._stream is not None:
            wp.synchronize_stream(self._stream)
        return host_np

    def _in_layout_order(self, poses: np.ndarray, out: np.ndarray) -> np.ndarray:
        if not self._reorder:
            return poses
        np.take(poses, self._rows, axis=0, out=out)
        return out

    def release(self) -> None:
        """Drop the views before a world reset invalidates them."""
        self._rigid = self._view = None


class IsaacOwnerPlant:
    """:class:`~rby1_sim.common.physics_owner.OwnerPlant` over the Isaac ``World``, the torque task and the link.

    ``step`` does what ``World.step(render=False)`` does (the task's pre-step, one PhysX step at the world's current
    time) with the step itself through :class:`PhysicsStepInterface`, then sends the state like the default loop.

    ``phases`` times the parts of each step (:data:`STEP_PHASES`). Like the owner's step period it leaves out the
    first step after a start, a pause or a FAULT hold, whose ``prepare`` waits for the link rather than for a tick.
    """

    def __init__(self, world, task, core_link, physics: PhysicsStepInterface, physics_dt: float,
                 poses: IsaacPoseSource | None = None, publisher: PoseStreamPublisher | None = None):
        self._world = world
        self._task = task
        self._link = core_link
        self._physics = physics
        self._dt = physics_dt
        self._poses = poses
        self._publisher = publisher
        self._state_time = 0.0
        self.phases = PhaseStats(STEP_PHASES)
        self._resumed = False  # a step was taken since the start or the last hold
        # Clock reads of the step under way: prepare called, prepared, applied, simulated, sent.
        self._marks = [0] * 5

    def playing(self) -> bool:
        return self._world.is_playing()

    def hold(self) -> None:
        self._resumed = False
        self._link.pause()  # PAUSE keeps Core's plant-lost timer stopped while the GUI waits (spec 9.1)
        time.sleep(_PAUSED_POLL_S)

    def prepare(self) -> bool:
        self._marks[0] = time.monotonic_ns()
        self._link.resume()  # no-op unless a pause was announced
        prepared = self._task.prepare_torque_step(self._world.current_time)
        self._marks[1] = time.monotonic_ns()
        return prepared

    def hold_fault(self) -> None:
        self._resumed = False
        self._link.hold_fault()

    def step(self) -> None:
        marks, clock = self._marks, time.monotonic_ns
        current_time = self._world.current_time
        self._world.step_async()  # the task's pre_step: the checked torque, gripper targets
        marks[2] = clock()
        self._physics.simulate(self._dt, current_time)
        marks[3] = clock()
        self._task.post_physics_step(self._dt)
        marks[4] = clock()
        self._state_time = current_time + self._dt

    def publish(self, sequence: int, completed_ns: int) -> None:
        if self._publisher is not None:
            self._publisher.send(self._link.epoch, sequence, completed_ns, self._state_time, self._poses.read())
            if sequence == 1 or sequence % POSE_CHECK_EVERY_STEPS == 0:
                self._poses.check(self._publisher.encoded_poses)
        if self._resumed:
            called, prepared, applied, simulated, sent = self._marks
            self.phases.record(prepared - called, applied - prepared, simulated - applied, sent - simulated,
                               time.monotonic_ns() - sent)
        self._resumed = True


class ThreadedPhysicsLoop:
    """The main thread of ``--physics-thread``; see the module docstring. ``simulation`` is the app's Simulation."""

    def __init__(self, simulation, options: PhysicsThreadOptions, physics: PhysicsStepInterface | None = None,
                 *, owner_factory=PhysicsOwner):
        self._sim = simulation
        self._options = options
        self._physics = physics if physics is not None else PhysicsStepInterface.from_isaac()
        self._owner_factory = owner_factory
        self._settings = OwnerSettings(period_s=simulation._physics_dt, realtime=simulation._realtime,
                                       fifo_priority=options.fifo_priority)
        self._poses: IsaacPoseSource | None = None
        self._publisher: PoseStreamPublisher | None = None
        if options.pose_target is not None:
            self._poses = IsaacPoseSource(simulation.task.robot_prim_path, simulation.physics_device)
        self._owner: PhysicsOwner | None = None
        self._epochs = 0
        self._total = StepStats(stall_ns=self._settings.stall_ns)
        self._phases: PhaseStats | None = None  # of the epoch under way
        self._total_phases = PhaseStats(STEP_PHASES)
        # The step gap across each reset: outside the owners' own statistics (physics_owner, "Stall scope").
        self._reset_gaps = DurationHistogram(_RESET_GAP_BIN_NS, _RESET_GAP_RANGE_NS)
        self._previous_last_step_ns = -1
        self._gap_noted_for: PhysicsOwner | None = None
        self._gc_runs = 0
        self._gc_max_s = 0.0
        self._full_gc_max_s = 0.0
        self._next_status = 0.0
        self._next_gc = 0.0

    # --- lifecycle --------------------------------------------------------------------------------------------------

    def run(self, until: Callable[[], bool] | None = None) -> None:
        """Until the app stops, or ``until()`` is true (tools that replay a fixed sequence, P5.11): raises the owner
        thread's error, so the caller's exit code handling applies."""
        sim = self._sim
        print(f"[Simulation] physics thread: Isaac Sim {self._physics.version}, "
              f"dynamics on {sim.physics_dynamics or 'an unknown device'}, "
              f"realtime {'on' if self._settings.realtime else 'off'}, "
              f"FIFO {self._options.fifo_priority or 'off'}, pose stream "
              f"{'off' if self._options.pose_target is None else '%s:%d' % self._options.pose_target}", flush=True)
        self._start_epoch()
        tick = self._tick_seconds()
        while sim.simulator.is_running() and not (until is not None and until()):
            self._raise_if_owner_ended()
            sim.advance_reset(before_world_reset=self._end_epoch, after_world_reset=self._start_epoch)
            sim._render_if_due()
            self._housekeeping()
            time.sleep(tick)

    def close(self) -> BaseException | None:
        """Stop the owner (before the caller closes the link) and print the run's step statistics.

        Never raises: returns what ended the owner thread, or what kept it from stopping, for the caller's exit code.
        """
        late: BaseException | None = None
        try:
            self._end_epoch()
        except BaseException as error:  # noqa: BLE001 - handed to the caller, which owns the exit code
            late = error
        if self._publisher is not None:
            self._publisher.close()
        if self._total.work.count:
            print(f"[Simulation] physics thread total over {self._epochs} epoch(s): {self._total.describe()}",
                  flush=True)
            self._write_status()
        return late

    def _tick_seconds(self) -> float:
        """Main-thread pass: the render period when rendering, else 30 Hz (the reset marker's poll rate)."""
        rendering_dt = self._sim._rendering_dt
        return min(rendering_dt, 1.0 / 30.0) / 2.0 if rendering_dt else 1.0 / 30.0

    def _start_epoch(self) -> None:
        sim = self._sim
        if self._poses is not None:
            import omni.usd

            paths = self._poses.bind(sim.world.stage, omni.usd.get_context().get_stage_id())
            if self._publisher is None:
                self._publisher = PoseStreamPublisher(self._options.pose_target, paths,
                                                      scene=stage_scene(sim.world.stage))
                self._publisher.write_layout(self._options.pose_layout)
                print(f"[Simulation] pose stream: {len(paths)} bodies -> {self._publisher.layout_document()['target']}"
                      f" (layout {self._publisher.layout_id.hex()} in {self._options.pose_layout})", flush=True)
        plant = IsaacOwnerPlant(sim.world, sim.task, sim.core_link, self._physics, sim._physics_dt,
                                self._poses, self._publisher)
        self._phases = plant.phases
        self._owner = self._owner_factory(plant, self._settings,
                                          warn=lambda line: print(f"[Simulation] {line}", file=sys.stderr, flush=True))
        self._epochs += 1
        self._owner.start()
        self._full_gc_max_s = max(self._full_gc_max_s, self._owner.full_collect_s)

    def _end_epoch(self) -> None:
        owner, self._owner = self._owner, None
        if owner is None:
            return
        if not owner.stop(self._options.stop_timeout_s):
            raise SimError(f"the physics thread did not stop within {self._options.stop_timeout_s:g} s (it waits "
                           "for rby1 core); the world cannot be reset under it")
        self._add_to_total(owner)
        self._note_reset_gap(owner)
        if owner.last_step_ns >= 0:
            self._previous_last_step_ns = owner.last_step_ns
        print(f"[Simulation] physics thread epoch {self._epochs}: {owner.stats.describe()} "
              f"(scheduler {owner.scheduling})", flush=True)
        if self._poses is not None:
            self._poses.release()
        if owner.error is not None:
            raise owner.error

    def _note_reset_gap(self, owner: PhysicsOwner | None) -> None:
        """Record once per owner the time from the previous owner's last step to this owner's first."""
        if owner is None or owner is self._gap_noted_for or owner.first_step_ns < 0:
            return
        self._gap_noted_for = owner
        if self._previous_last_step_ns >= 0:
            self._reset_gaps.record(owner.first_step_ns - self._previous_last_step_ns)

    def _raise_if_owner_ended(self) -> None:
        owner = self._owner
        if owner is not None and not owner.is_alive() and owner.error is not None:
            self._owner = None
            self._add_to_total(owner)
            raise owner.error

    def _add_to_total(self, owner: PhysicsOwner) -> None:
        """Move an ended epoch's statistics into the run's; its phases go with it."""
        self._total.merge(owner.stats)
        phases, self._phases = self._phases, None
        if phases is not None:
            self._total_phases.merge(phases)

    # --- main-thread chores -----------------------------------------------------------------------------------------

    def _housekeeping(self) -> None:
        now = time.monotonic()
        if now >= self._next_gc:
            self._next_gc = now + self._options.gc_interval_s
            spent = PhysicsOwner.collect_garbage()
            self._gc_runs += 1
            self._gc_max_s = max(self._gc_max_s, spent)
            self._note_reset_gap(self._owner)
        if now >= self._next_status:
            self._next_status = now + self._options.status_interval_s
            self._write_status()

    def status_document(self) -> dict[str, object]:
        owner = self._owner
        epoch_stats = owner.stats if owner is not None else None
        total = StepStats(stall_ns=self._settings.stall_ns)
        total.merge(self._total)
        if epoch_stats is not None:
            total.merge(epoch_stats)  # a torn read of a running epoch is fine for a status file
        phases, total_phases = self._phases, PhaseStats(STEP_PHASES)
        total_phases.merge(self._total_phases)
        if phases is not None:
            total_phases.merge(phases)
        publisher = self._publisher
        return {
            "format": STATUS_FORMAT,
            "format_version": STATUS_FORMAT_VERSION,
            "pid": os.getpid(),
            "monotonic_ns": time.monotonic_ns(),
            "isaac_sim": self._physics.version,
            # The setting; `physics_dynamics` is where PhysX really runs (null: not read).
            "physics_device": self._sim.physics_device,
            "physics_dynamics": self._sim.physics_dynamics,
            "realtime": self._settings.realtime,
            "fifo_priority": self._settings.fifo_priority,
            "scheduler": None if owner is None else owner.scheduling,
            "epochs": self._epochs,
            "link_epoch": self._sim.core_link.epoch,
            "load_average": list(os.getloadavg()) if hasattr(os, "getloadavg") else None,
            # No gc.get_freeze_count(): it walks the frozen list (about 580k objects on M v1.3) under the GIL and
            # stalled the physics thread by about 60 ms at every status write. Resident memory shows growth instead.
            "gc": {"collections": self._gc_runs, "max_ms": self._gc_max_s * 1e3,
                   "full_collections": self._epochs, "full_max_ms": self._full_gc_max_s * 1e3},
            "memory": _memory_document(),
            "pose_stream": None if publisher is None else {
                **{key: publisher.layout_document()[key] for key in ("target", "layout_id", "body_count")},
                "frames": publisher.frames, "send_errors": publisher.send_errors,
                "source_device": self._poses.source_device,
                "check": {"every_steps": POSE_CHECK_EVERY_STEPS, "checks": self._poses.checks,
                          "mismatches": self._poses.mismatches, "max_abs_diff": self._poses.max_abs_diff}},
            # Stalls count periods between two steps of one epoch; the gap across a reset is reset_gaps and no
            # stall, because a reset stops physics on purpose (DEC-77, tools/acceptance/physics_stall.py).
            "stall_scope": "within-epoch",
            "epoch_stats": None if epoch_stats is None else {
                **epoch_stats.document(), "phases": None if phases is None else phases.document()},
            "total_stats": {**total.document(), "phases": total_phases.document()},
            "reset_gaps": {**self._reset_gaps.summary().document(),
                           "at_least_stall": self._reset_gaps.count_at_least(self._settings.stall_ns)},
        }

    def _write_status(self) -> None:
        path = self._options.status_file
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            partial = path.with_name(f".{path.name}.tmp")
            partial.write_text(json.dumps(self.status_document(), indent=1) + "\n", encoding="utf-8")
            os.replace(partial, path)
        except OSError as error:  # a status file is a convenience; the run goes on without it
            print(f"[Simulation] cannot write {path}: {error}", file=sys.stderr, flush=True)


def _memory_document() -> dict[str, float | None]:
    """The process's resident memory [MiB] now and at its peak, for soak runs to show growth."""
    try:
        with open("/proc/self/statm", encoding="ascii") as statm:
            rss_mb: float | None = int(statm.read().split()[1]) * os.sysconf("SC_PAGE_SIZE") / 2**20
    except (OSError, ValueError, IndexError):
        rss_mb = None  # not Linux
    try:
        import resource  # POSIX only

        max_rss_mb: float | None = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024  # KiB on Linux
    except ImportError:
        max_rss_mb = None
    return {"rss_mb": rss_mb, "max_rss_mb": max_rss_mb}
