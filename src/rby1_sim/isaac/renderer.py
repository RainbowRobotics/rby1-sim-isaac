# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``python -m rby1_sim.isaac renderer``: the renderer of a session, in its own container (P5.03).

The physics process (``--physics-thread``, P5.01) steps physics and publishes every body pose (pose stream contract
v1) on the loopback of the session's network namespace. The renderer joins that namespace (``docker run --network
container:<session>``) and shares the session's run directory, where the physics process writes the layout file. It
then draws a visual copy of the scene and moves its bodies to the newest pose, and never touches physics: closing
it, or a stall in it, leaves the physics step and Core alone.

One pass of the frame loop: drain the pose stream, keep the newest frame (contract order rules), write its body
transforms into the stage, render one frame, pace to ``--render-hz``. With a window the user closes it to end the
renderer (exit 0); ``--headless`` renders off screen (CI, captures, hosts without a display).

Exit codes (DEC-08): 0 the window closed, 3 a bad layout file or option, 4 the physics process changed its body
list, 5 the pose stream stopped for ``--watchdog-s`` or never started within ``--wait-s``, 70 internal, 130 INT
(Ctrl-C) and 143 TERM (``docker stop``). INT and TERM end through the close path (status file, socket, Kit) as the
plant's do (``rby1_sim.common.stop_request``), not through Kit's own SIGINT handler, which exits 0.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
import traceback
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from rby1_sim.common import usage_data
from rby1_sim.common.constants import RENDER_DT
from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError, PeerLostError, SimError, UsageError
from rby1_sim.common.pose_receiver import PoseLayout, PoseReceiver, StreamWatchdog, pose_matrices
from rby1_sim.common.stop_request import StopRequest

__all__ = ["CaptureHandoff", "RendererOptions", "RendererProcess", "VisualStage", "build_argparser", "main", "parse_options"]

# The session's run directory: the physics thread writes its layout and status files there (physics_process).
DEFAULT_RUN_DIR = Path("/tmp/rby1-sim")
LAYOUT_FILE = "pose_layout.json"
STATUS_FILE = "renderer.json"
STATUS_FORMAT = "rby1.sim.renderer-status"
STATUS_FORMAT_VERSION = "1.0"
# Touching this file in the run directory asks for one picture of the viewport in CAPTURE_FILE (headless checks).
CAPTURE_REQUEST = "renderer.capture"
CAPTURE_FILE = "renderer.png"
CAPTURE_PARTIAL = ".renderer.partial.png"  # the extension picks Kit's image format
CAPTURE_TIMEOUT_S = 10.0
DEFAULT_WATCHDOG_S = 10.0
DEFAULT_WAIT_S = 900.0  # a first start of the physics process fills its Isaac Sim caches, which takes minutes
_STATUS_INTERVAL_S = 1.0
_LAYOUT_RETRY_S = 1.0
_WAIT_POLL_S = 0.1
# The view the release renderer opened with: the whole robot, slightly from above and the front right.
CAMERA_EYE = (2.3, -2.2, 1.55)
CAMERA_TARGET = (0.0, 0.0, 0.77)


@dataclass(frozen=True)
class RendererOptions:
    run_dir: Path = DEFAULT_RUN_DIR
    headless: bool = False
    render_hz: float = 1.0 / RENDER_DT
    watchdog_s: float = DEFAULT_WATCHDOG_S
    wait_s: float = DEFAULT_WAIT_S

    @property
    def layout_file(self) -> Path:
        return self.run_dir / LAYOUT_FILE

    @property
    def status_file(self) -> Path:
        return self.run_dir / STATUS_FILE


def _non_negative_seconds(text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        value = -1.0
    if not value >= 0.0:
        raise argparse.ArgumentTypeError(f"{text!r} is not a number of seconds >= 0")
    return value


def _positive_rate(text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        value = 0.0
    if not 0.0 < value <= 1000.0:
        raise argparse.ArgumentTypeError(f"{text!r} is not a frame rate in (0, 1000] Hz")
    return value


class _StrictParser(argparse.ArgumentParser):
    def error(self, message: str):  # DEC-08: a usage error is exit 2 with the message, as argparse does
        raise UsageError(message)


def build_argparser() -> argparse.ArgumentParser:
    parser = _StrictParser(prog="python -m rby1_sim.isaac renderer", allow_abbrev=False,
                           description="Draw a session's scene from its pose stream (P5.03)")
    parser.add_argument("--run-dir", type=Path, default=DEFAULT_RUN_DIR, metavar="DIR",
                        help=f"The session's run directory with {LAYOUT_FILE} (default {DEFAULT_RUN_DIR})")
    parser.add_argument("--headless", action="store_true", help="Render off screen instead of opening a window")
    parser.add_argument("--render-hz", type=_positive_rate, default=1.0 / RENDER_DT, metavar="HZ",
                        help=f"Frames per second (default {1.0 / RENDER_DT:g})")
    parser.add_argument("--watchdog-s", type=_non_negative_seconds, default=DEFAULT_WATCHDOG_S, metavar="SECONDS",
                        help=f"Exit 5 when the pose stream stops for this long (default {DEFAULT_WATCHDOG_S:g}, "
                             "0 = never); a reset stops it for core.reset_settle_s and the world reset, so allow "
                             "for both (rby1-sim run does)")
    parser.add_argument("--wait-s", type=_non_negative_seconds, default=DEFAULT_WAIT_S, metavar="SECONDS",
                        help=f"Exit 5 when no pose arrives within this long of the start (default {DEFAULT_WAIT_S:g}, "
                             "0 = wait for ever)")
    return parser


def parse_options(argv: list[str] | None) -> RendererOptions:
    args = build_argparser().parse_args(argv)
    return RendererOptions(run_dir=args.run_dir, headless=args.headless, render_hz=args.render_hz,
                           watchdog_s=args.watchdog_s, wait_s=args.wait_s)


class VisualStage:
    """A visual copy of the physics stage in ``stage``: its references, no physics, every body moved by poses.

    Each body of the layout gets one ``xformOp:transform`` with ``!resetXformStack!``, so a pose (a world transform)
    places it whatever its parents do. The opinions live in the session layer, above the referenced assets.
    """

    def __init__(self, stage, layout: PoseLayout):
        from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux

        self._Gf, self._Sdf, self._Usd = Gf, Sdf, Usd
        self._stage = stage
        scene = layout.scene
        if not scene or not scene.get("references"):
            raise ConfigError(f"layout {layout.layout_id.hex()} (format {layout.format_version}) has no scene to "
                              "draw: the physics process predates the renderer split (P5.03)")
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z if scene.get("up_axis", "Z") == "Z" else UsdGeom.Tokens.y)
        UsdGeom.SetStageMetersPerUnit(stage, float(scene.get("meters_per_unit", 1.0)))
        world = UsdGeom.Xform.Define(stage, "/World")
        stage.SetDefaultPrim(world.GetPrim())
        for reference in scene["references"]:
            prim = UsdGeom.Xform.Define(stage, str(reference["prim"])).GetPrim()
            target = reference.get("target_prim")
            prim.GetReferences().AddReference(str(reference["asset"]), Sdf.Path(target) if target else Sdf.Path())
        UsdLux.DomeLight.Define(stage, "/World/RendererDome").CreateIntensityAttr(380.0)
        key = UsdLux.DistantLight.Define(stage, "/World/RendererKey")
        key.CreateIntensityAttr(1250.0)
        UsdGeom.Xformable(key).AddRotateXYZOp().Set(Gf.Vec3f(32, -28, -20))
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            self._switch_off_physics()
            self._ops = self._body_ops(layout.bodies)
        self._matrices = np.zeros((len(self._ops), 4, 4))

    def _switch_off_physics(self) -> None:
        """No PhysicsScene, joint or articulation: nothing here may simulate, even if a timeline plays."""
        from pxr import UsdPhysics

        for prim in list(self._stage.Traverse()):
            if prim.IsA(UsdPhysics.Scene) or prim.IsA(UsdPhysics.Joint):
                prim.SetActive(False)
                continue
            if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
                prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False).Set(False)
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False).Set(False)

    def _body_ops(self, bodies: tuple[str, ...]) -> list:
        from pxr import UsdGeom

        ops = []
        for path in bodies:
            prim = self._stage.GetPrimAtPath(path)
            if not prim:
                raise MismatchError(f"body {path} of the pose stream is not in the composed scene")
            if prim.IsInstanceProxy():
                raise MismatchError(f"body {path} is inside an instance and cannot be moved")
            xformable = UsdGeom.Xformable(prim)
            xformable.ClearXformOpOrder()
            ops.append(xformable.AddTransformOp(opSuffix="poseStream"))
            xformable.SetResetXformStack(True)
        return ops

    def apply(self, poses: np.ndarray) -> None:
        """Move every body to its row of ``poses`` (layout order); one change notice for all of them."""
        Gf, Sdf, Usd = self._Gf, self._Sdf, self._Usd
        matrices = pose_matrices(poses, self._matrices)
        with Usd.EditContext(self._stage, self._stage.GetSessionLayer()), Sdf.ChangeBlock():
            for op, matrix in zip(self._ops, matrices, strict=True):
                op.Set(Gf.Matrix4d(*matrix.ravel()))


class CaptureHandoff:
    """One viewport picture per request file, handed over whole (engine-free, so it is tested without Kit).

    Kit writes a capture a few frames after it is asked, from its own callback. The picture therefore goes to a
    hidden partial file and is renamed to the result once its size held for one frame, so a reader never sees half a
    PNG; the next request is taken once the previous picture is handed over, or given up after ``timeout_s``.
    """

    def __init__(self, run_dir: Path, timeout_s: float = CAPTURE_TIMEOUT_S, clock=time.monotonic):
        self.request = run_dir / CAPTURE_REQUEST
        self.partial = run_dir / CAPTURE_PARTIAL
        self.result = run_dir / CAPTURE_FILE
        self._timeout_s = timeout_s
        self._clock = clock
        self._pending_since: float | None = None
        self._last_size = -1
        self.requested = self.written = self.given_up = 0

    def take_request(self) -> Path | None:
        """The path to capture into when a request waits and no capture is under way, else None."""
        if self._pending_since is not None or not self.request.exists():
            return None
        self.request.unlink(missing_ok=True)
        self.partial.unlink(missing_ok=True)  # a late write of a capture that was given up
        self._pending_since, self._last_size = self._clock(), -1
        self.requested += 1
        return self.partial

    def poll(self) -> None:
        """Once per frame: hand a finished picture over, or give up on one that never came."""
        if self._pending_since is None:
            return
        try:
            size = self.partial.stat().st_size
        except FileNotFoundError:
            size = -1
        if size > 0 and size == self._last_size:
            os.replace(self.partial, self.result)
            self.written += 1
            self._pending_since = None
        elif self._clock() - self._pending_since > self._timeout_s:
            self.given_up += 1
            self._pending_since = None
        else:
            self._last_size = size


class RendererProcess:
    """Kit, the visual stage and the frame loop; ``run`` reads top to bottom (see the module docstring)."""

    def __init__(self, options: RendererOptions, stop_request: StopRequest | None = None):
        self.options = options
        self.stop_request = stop_request or StopRequest(prefix="[Renderer]", closing="the renderer closes Kit first")
        self.app = None
        self.layout: PoseLayout | None = None
        self.receiver: PoseReceiver | None = None
        self.visual: VisualStage | None = None
        self._watchdog = StreamWatchdog(options.watchdog_s)
        self._started_ns = time.monotonic_ns()
        self.frames = self.applied = self.skipped_slots = 0
        self.age_sum_ns = self.age_max_ns = 0
        self.last_frame = None
        self.capture = CaptureHandoff(options.run_dir)

    # --- startup ---------------------------------------------------------------------------------------------------

    def boot_kit(self) -> None:
        from isaacsim import SimulationApp

        usage_data_args = usage_data.keep_off_without_opt_in(os.environ)
        saved, sys.argv = sys.argv, sys.argv[:1]  # SimulationApp forwards sys.argv to Kit (see isaac.app)
        try:
            # No physics in this process: the timeline never plays, and Kit must not step a stage it opens.
            self.app = SimulationApp({"headless": self.options.headless,
                                      "extra_args": ["--/app/player/playSimulations=false", *usage_data_args]})
        finally:
            sys.argv = saved
        # Once Kit runs, which installs its own SIGINT handler: from here INT and TERM end through close().
        self.stop_request.install()

    def wait_for_layout(self) -> PoseLayout:
        """The layout file of the physics process, once it is there; exit 5 after ``--wait-s``."""
        path, deadline = self.options.layout_file, self._deadline()
        announced = False
        while True:
            try:
                return PoseLayout.read(path)
            except FileNotFoundError:
                pass
            if not announced:
                print(f"[Renderer] waiting for the physics process to write {path}", flush=True)
                announced = True
            self._check_wait(deadline, f"no layout file {path}")
            self._idle(_WAIT_POLL_S)

    def compose(self) -> None:
        import omni.usd

        layout = self.layout
        self.visual = VisualStage(omni.usd.get_context().get_stage(), layout)
        self._set_camera()
        self.receiver = PoseReceiver(layout)
        print(f"[Renderer] drawing {layout.body_count} bodies of layout {layout.layout_id.hex()} from "
              f"{layout.target[0]}:{layout.target[1]} at {self.options.render_hz:g} Hz "
              f"({'off screen' if self.options.headless else 'window'})", flush=True)

    @staticmethod
    def _set_camera() -> None:
        from isaacsim.core.utils.viewports import set_camera_view

        set_camera_view(eye=list(CAMERA_EYE), target=list(CAMERA_TARGET))

    # --- frame loop ------------------------------------------------------------------------------------------------

    def frame_loop(self) -> None:
        app, period = self.app, 1.0 / self.options.render_hz
        first_deadline = self._deadline()
        next_status = due = time.monotonic()
        while app.is_running():
            self._check_stop()
            frame = self.receiver.poll()
            now_ns = time.monotonic_ns()
            if frame is not None:
                self.visual.apply(frame.poses)
                self._note_applied(frame, now_ns)
            elif self.receiver.foreign_layout_seen:
                self._follow_layout()
            if self.last_frame is None:
                self._check_wait(first_deadline, "no pose frame")
            elif self._watchdog.expired(self.receiver.last_accepted_ns, now_ns):
                raise PeerLostError(f"the pose stream stopped: no frame for {self.options.watchdog_s:g} s "
                                    "(--watchdog-s); the physics process is gone or stalled")
            self._serve_capture()
            app.update()
            self.frames += 1
            now = time.monotonic()
            if now >= next_status:
                next_status = now + _STATUS_INTERVAL_S
                self.write_status()
            due += period
            if due < now:  # a slow frame: skip the slots it overran instead of rendering a burst
                missed = int((now - due) / period) + 1
                self.skipped_slots += missed
                due += missed * period
            time.sleep(max(0.0, due - time.monotonic()))

    def _note_applied(self, frame, now_ns: int) -> None:
        self.last_frame = frame
        self.applied += 1
        age = now_ns - frame.monotonic_ns  # CLOCK_MONOTONIC is one clock for every container of the host
        self.age_sum_ns += age
        self.age_max_ns = max(self.age_max_ns, age)

    def _follow_layout(self) -> None:
        """Frames of another layout arrived: the physics process restarted its publisher; take its new layout."""
        try:
            layout = PoseLayout.read(self.options.layout_file)
        except (OSError, ConfigError):
            return  # being rewritten; the next foreign frame asks again
        if layout.layout_id == self.layout.layout_id:
            self.receiver.foreign_layout_seen = False
            return
        if layout.bodies != self.layout.bodies:
            raise MismatchError("the physics process changed its body list; start the renderer again")
        print(f"[Renderer] new layout {layout.layout_id.hex()} (the physics process restarted)", flush=True)
        self.layout = layout
        self.receiver.use_layout(layout)

    def _serve_capture(self) -> None:
        self.capture.poll()
        target = self.capture.take_request()
        if target is not None:
            from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport

            capture_viewport_to_file(get_active_viewport(), str(target))  # asynchronous: written frames later

    # --- status ----------------------------------------------------------------------------------------------------

    def status_document(self) -> dict[str, object]:
        frame, receiver = self.last_frame, self.receiver
        return {
            "format": STATUS_FORMAT,
            "format_version": STATUS_FORMAT_VERSION,
            "pid": os.getpid(),
            "monotonic_ns": time.monotonic_ns(),
            "started_ns": self._started_ns,
            "headless": self.options.headless,
            "render_hz": self.options.render_hz,
            "layout_id": None if self.layout is None else self.layout.layout_id.hex(),
            "frames_rendered": self.frames,
            "skipped_slots": self.skipped_slots,
            "poses_applied": self.applied,
            "pose_age_ms": {"mean": self.age_sum_ns / self.applied / 1e6 if self.applied else None,
                            "max": self.age_max_ns / 1e6 if self.applied else None},
            "last_pose": None if frame is None else {"epoch": frame.epoch, "sequence": frame.sequence,
                                                      "sim_time": frame.sim_time},
            "stream": None if receiver is None else receiver.counters(),
            "captures": {"requested": self.capture.requested, "written": self.capture.written,
                         "given_up": self.capture.given_up},
        }

    def write_status(self) -> None:
        path = self.options.status_file
        try:
            partial = path.with_name(f".{path.name}.tmp")
            partial.write_text(json.dumps(self.status_document(), indent=1) + "\n", encoding="utf-8")
            os.replace(partial, path)
        except OSError as error:  # a status file is a convenience; drawing goes on without it
            print(f"[Renderer] cannot write {path}: {error}", file=sys.stderr, flush=True)

    # --- helpers ---------------------------------------------------------------------------------------------------

    def _deadline(self) -> float | None:
        return time.monotonic() + self.options.wait_s if self.options.wait_s > 0 else None

    def _check_wait(self, deadline: float | None, what: str) -> None:
        if deadline is not None and time.monotonic() > deadline:
            raise PeerLostError(f"{what} within {self.options.wait_s:g} s (--wait-s): is the session's physics "
                                "process running with --physics-thread and the pose stream on?")

    def _check_stop(self) -> None:
        """Leave through run()'s close path with 128 + the signal number once INT or TERM asked to stop."""
        code = self.stop_request.exit_code
        if code is not None:
            raise SystemExit(code)

    def _idle(self, seconds: float) -> None:
        """Keep the window responsive while waiting (a closed window ends the wait with exit 0)."""
        self._check_stop()
        if not self.app.is_running():
            raise SystemExit(int(ExitCode.OK))
        self.app.update()
        time.sleep(seconds)

    # --- process ---------------------------------------------------------------------------------------------------

    def run(self) -> int:
        """Boot, wait, compose, draw; returns the DEC-08 exit code (the window closed: 0)."""
        exit_code = ExitCode.OK
        try:
            self.boot_kit()
            self.layout = self.wait_for_layout()
            self.compose()
            self.frame_loop()
            print("[Renderer] the window was closed", flush=True)
        except SystemExit as stop:
            exit_code = int(stop.code or 0)
        except SimError as error:
            print(f"[Renderer] ERROR: {error}", file=sys.stderr, flush=True)
            exit_code = error.exit_code
        except Exception:  # noqa: BLE001 - a bug: exit 70 with the traceback (DEC-08)
            traceback.print_exc()
            exit_code = ExitCode.INTERNAL
        finally:
            self.close(int(exit_code))
            self.stop_request.cancel()  # close() returned (an application without fast shutdown): nothing hangs
        return int(exit_code)

    def close(self, exit_code: int) -> None:
        if self.receiver is not None:
            self.write_status()
            self.receiver.close()
        if self.app is not None:
            from rby1_sim.isaac.app import close_simulation_app

            close_simulation_app(self.app, exit_code)


def main(argv: list[str] | None = None) -> int:
    """Entry point; options are checked before Kit starts (a usage error costs no Isaac startup)."""
    try:
        options = parse_options(argv)
    except SimError as error:
        print(f"[Renderer] ERROR: {error}", file=sys.stderr)
        return int(error.exit_code)
    return RendererProcess(options).run()
