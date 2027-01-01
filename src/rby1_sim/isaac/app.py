# SPDX-FileCopyrightText: Copyright (c) 2020-2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Isaac Sim application of the RBY1 simulator (the image runs it through ``src/simulation.py``)."""
from __future__ import annotations

import contextlib
import faulthandler
import inspect
import os
import signal
import sys
import time
import traceback
import warnings
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import TYPE_CHECKING

from rby1_sim.common import physics_dynamics, usage_data
from rby1_sim.common.constants import (
    GRIPPER_CMD_PORT,
    GRIPPER_HOST,
    GRIPPER_STATE_PORT,
    PHYSICS_DT,
    RENDER_DT,
    ROBOT_CMD_PORT,
    ROBOT_STATE_HOST,
    ROBOT_STATE_PORT,
    STAGE_UNITS_IN_METERS,
)
from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError, SimError, UsageError, exit_on_sim_error
from rby1_sim.common.grpc_address import GrpcAddress
from rby1_sim.common.link_status import LinkStatusFile, is_supervised
from rby1_sim.common.reset_marker import DEFAULT_RESET_MARKER, ResetMarker
from rby1_sim.common.stop_request import StopRequest
from rby1_sim.config import core_command
from rby1_sim.config import flags as run_flags
from rby1_sim.config import profile as run_profile
from rby1_sim.config import schema as profile_schema
from rby1_sim.config.legacy_env import read_legacy_setting
from rby1_sim.core.ownership import CoreIdentity, LocalCoreProbe
from rby1_sim.core.reset import BackgroundCoreReset, CoreResetReport, CoreResetter
from rby1_sim.devices import gripper_catalog
from rby1_sim.isaac.compile_settle import GpuCompileSettleGate
from rby1_sim.isaac.force_ui import ExternalForceUI
from rby1_sim.models import control as control_json
from rby1_sim.models import registry as model_registry

if TYPE_CHECKING:  # annotations only: the physics thread module is imported when it runs
    from rby1_sim.isaac.physics_process import PhysicsThreadOptions

# DEC-22: what replaces the built-in trajectory of the removed standalone mode.
STANDALONE_REMOVED = ("standalone mode (no rby1 core, the built-in PD trajectory) was removed (DEC-22): the joint "
                      "servo runs in rby1 core. Start the simulator with rby1 core (rby1-sim run), "
                      "then drive the former trajectory with examples/demo_trajectory.py")
# Printed with the PID once SIGUSR1 dumps the threads; rby1-sim reset and core restart look for it in plant.log
# (rby1_sim.cli.diagnostics.THREAD_DUMP_MARKER, kept equal by the tests) before they send the signal.
THREAD_DUMP_MARKER = "[Simulation] thread dump on request: SIGUSR1 to pid"
# DEC-05: the legacy plant protocol needs the plant's Python servo, which the torque plant no longer has.
LEGACY_PROTOCOL_REMOVED = ("--plant-protocol legacy needs a plant with the Python servo, which this torque plant "
                           "no longer has (P3.03): use the repository tag of a rby1-sim release before the torque "
                           "plant (docs/ROLLBACK.md), or drop --plant-protocol legacy with a Core image that "
                           "speaks plant protocol v1")


def _nothing() -> None:
    """The default reset hook: the default loop has nothing to stop around a world reset."""


def _setting(value, key: str, default):
    """An explicit value, else the legacy environment variable of ``key``, else ``default``."""
    if value is not None:
        return value
    from_env = read_legacy_setting(os.environ, key)
    return default if from_env is None else from_env


def _profile_default(value, key: str):
    """An explicit value, else the profile default of ``key`` (keys added after 4bb8828 have no legacy variable)."""
    return profile_schema.KEY_BY_NAME[key].default if value is None else value


def sdk_client_factory(base_model: str):
    """``address -> unconnected rby1_sdk robot``; rby1_sdk takes the base model name ("a", "m"), not "m_v1.3"."""
    def create(address: str):
        from rby1_sdk import create_robot

        return create_robot(address, base_model)

    return create


def build_core_resetter(robot_model: str, grpc_address: str, allow_shared_host: bool, *,
                        client_factory=None, probe: LocalCoreProbe | None = None) -> CoreResetter:
    """The Core reset of a simulator reset (P1.08): the Core must report the model this plant simulates."""
    model = model_registry.parse_model(robot_model)
    config = model_registry.model_config(model)
    expected = CoreIdentity(model=model.robot, version=model.version, dof=len(config.cpp_joint_names))
    return CoreResetter(GrpcAddress.parse(grpc_address), expected,
                        client_factory or sdk_client_factory(config.base_model),
                        allow_shared_host=allow_shared_host, probe=probe)


def friction_model_check(control: control_json.EffectiveControl):
    """The link's ``configure_friction``: Core's friction model must be the one the plant applied (spec 5.3).

    The torque plant applies the engine friction of its control JSON when it builds the scene and cannot switch
    it while it runs, so an ACK with another friction model ends the run with exit 4 (DEC-69 proposal): Core and
    the plant were given different control JSON documents.
    """
    def check(friction) -> None:
        core_model = friction.name.lower()
        if core_model != control.friction_model:
            raise MismatchError(
                f"rby1 core runs friction model '{core_model}', but this plant applied '{control.friction_model}' "
                f"from {control.source} (effective sha256 {control.sha256}) and cannot change it while it runs: "
                "give Core and the plant the same control JSON and overrides")

    return check


def build_core_link(robot_model: str, state_ip: str, state_port: int, cmd_port: int, core_restart_ok: bool,
                    control: control_json.EffectiveControl | None = None, cmd_bind: str | None = None,
                    on_phase: Callable[..., None] | None = None):
    """The torque-mode link (plant protocol v1, P3.01) of a plant that simulates ``robot_model``.

    With ``control`` (the torque plant, P3.02) HELLO carries its effective sha256, the plant claims engine
    friction exactly when the document's friction model is ``engine``, and the ACK must name that model.
    Without it (tools, tests) the plant claims engine friction, the default friction model, with no digest and no
    friction check. The command socket binds 127.0.0.1 when Core is on this host (spec 3, mirrors DEC-57), and
    every address only when Core sends from elsewhere. ``cmd_bind`` names the address instead: a host plant whose
    Core runs in a container binds only the bridge address Core sends to (P5.07).
    """
    import ipaddress

    from rby1_sim.common.core_link import CoreLink, PlantIdentity

    try:
        core_is_local = state_ip == "localhost" or ipaddress.ip_address(state_ip).is_loopback
    except ValueError:  # a host name: Core is reached over a network
        core_is_local = False

    model = model_registry.parse_model(robot_model)
    config = model_registry.model_config(model)
    major, minor = (int(part) for part in model.version.split("."))
    if control is None:
        engine_friction, digest, configure_friction = True, bytes(32), None
    else:
        engine_friction = control.friction_model == "engine"
        digest, configure_friction = bytes.fromhex(control.sha256), friction_model_check(control)
    identity = PlantIdentity(
        robot=model.robot.upper(), model_version=(major, minor), joint_names=tuple(config.cpp_joint_names),
        dt_ns=round(PHYSICS_DT * 1e9), engine_friction=engine_friction, control_json_sha256=digest,
        plant_kind="isaac")
    if cmd_bind is None:
        cmd_bind = "127.0.0.1" if core_is_local else "0.0.0.0"
    return CoreLink(identity, state_ip, state_port, cmd_port, cmd_recv_ip=cmd_bind,
                    core_restart_ok=core_restart_ok, configure_friction=configure_friction, on_phase=on_phase)


def load_torque_plant_control(robot_model: str,
                              overrides: tuple[control_json.ControlOverride, ...] = (),
                              core_dir: os.PathLike | str | None = None) -> control_json.EffectiveControl:
    """The effective control JSON of the torque plant (P3.05): the image's document with the overrides, or the one
    of the Core install copied to ``core_dir`` (a host plant, P5.07).

    An image without control files is an older Core image than torque mode needs (exit 4, from load_control).
    """
    control_dir = None if core_dir is None else control_json.image_control_dir(Path(core_dir))
    return control_json.load_control(model_registry.parse_model(robot_model), overrides=overrides,
                                     control_dir=control_dir)


def describe_torque_plant_control(control: control_json.EffectiveControl, work_dir: str) -> str:
    """The start-up line on the control JSON; with overrides, also the file Core must be started with."""
    line = (f"control JSON {control.source} (effective sha256 {control.sha256}, friction model "
            f"'{control.friction_model}')")
    if control.overrides:
        arguments = " ".join(control.core_arguments(Path(work_dir)))
        line += f"; overrides applied: start rby1 core with {arguments}, or HELLO and ACK digests differ"
    return line


def needs_gripper_asset(robot_model: str, gripper_enabled: bool) -> bool:
    """Whether the gripper is a separate asset to locate: a modular gripper; a built-in one is in the robot USD."""
    config = model_registry.MODEL_CONFIGS_BY_LEGACY_KEY[robot_model]
    return gripper_enabled and config.modular_gripper_supported and not config.integrated_gripper


def locate_plant_gripper(gripper_name: str, gripper_dir: os.PathLike | str | None) -> gripper_catalog.GripperAsset:
    """The gripper folder the plant loads (P3.12b); says where a user gripper came from, and the DEC-16 warning."""
    asset = gripper_catalog.locate_gripper(gripper_name, gripper_dir=gripper_dir)
    if asset.origin is not gripper_catalog.GripperOrigin.SHIPPED:
        server = "its own server" if asset.server_factory is not None else "no command server"
        print(f"[Simulation] gripper '{gripper_name}' from {asset.origin.value}: {asset.detail} ({server})")
    if asset.deprecation is not None:
        print(f"[Simulation] {asset.deprecation}", file=sys.stderr)
    return asset


def host_plant_options(run: run_profile.RunOptions) -> dict[str, object]:
    """Simulation keyword arguments of the host plant options (P5.07); none when they are not given, so a plant in
    the image is built exactly as before."""
    options: dict[str, object] = {}
    if run.cmd_bind is not None:
        options["udp_cmd_bind"] = run.cmd_bind
    if run.core_dir is not None:
        options["core_dir"] = run.core_dir
    if run.run_dir is not None:
        options["reset_marker_path"] = run.run_dir / DEFAULT_RESET_MARKER.name
    return options


def install_thread_dump() -> bool:
    """SIGUSR1 prints the Python stack of every thread on stderr (the session's plant.log), so a plant that stops
    answering can be looked at while it hangs, without a debugger in the image. False where there is no SIGUSR1.

    Called once Kit runs, so that no handler Kit installs at startup replaces it. ``chain=False``: the default
    action of SIGUSR1 is to end the process.
    """
    if not hasattr(faulthandler, "register") or not hasattr(signal, "SIGUSR1"):
        return False
    faulthandler.register(signal.SIGUSR1, file=sys.__stderr__, all_threads=True, chain=False)
    print(f"{THREAD_DUMP_MARKER} {os.getpid()} (in the session container: docker exec <container> kill -USR1 "
          f"{os.getpid()})", flush=True)
    return True


def close_simulation_app(sim_app, exit_code: int) -> None:
    """Close Kit and keep ``exit_code``: SimulationApp.close() ends the process itself under fast shutdown (the
    default), with status 0 unless it is given another, so an error raised in the loop would otherwise exit 0.
    Isaac Sim 6.2 has ``exit_code``; an application without it is closed as before."""
    if "exit_code" in inspect.signature(sim_app.close).parameters:
        sim_app.close(exit_code=int(exit_code))
    else:
        sim_app.close()


@contextlib.contextmanager
def _kit_closed_on_error(sim_app):
    """Report an error of the start here and close Kit with its code (DEC-08), as the loop does for its own errors.

    Left to Python, the error would reach SimulationApp's exit hook, which closes Kit with status 0: a start that
    failed (no asset server, a gripper without the joints it names, a port in use) would look like a success.
    """
    try:
        yield
        return
    except SimError as error:
        print(f"[Simulation] ERROR: {error}", file=sys.stderr, flush=True)
        code = error.exit_code
    except Exception:  # noqa: BLE001 - DEC-08: 70 for everything unexpected
        traceback.print_exc()
        code = ExitCode.INTERNAL
    close_simulation_app(sim_app, code)
    raise SystemExit(int(code))


class Simulation:
    """Owns the Isaac Sim ``World``, the link to the rby1 core and the optional gripper bridge."""

    # Class-level default: tools and tests that build a Simulation without __init__ keep the default loop.
    physics_thread: PhysicsThreadOptions | None = None
    # INT/TERM as a request to leave through simulation_loop's close path (main() installs it); None: tools.
    stop_request: StopRequest | None = None

    def __init__(
        self,
        sim_app,
        use_udp: bool = True,
        udp_state_send_ip: str = ROBOT_STATE_HOST,
        udp_state_send_port: int = ROBOT_STATE_PORT,
        udp_cmd_recv_port: int = ROBOT_CMD_PORT,
        use_sim_gripper: bool = False,
        sim_gripper_cmd_port: int = GRIPPER_CMD_PORT,
        sim_gripper_state_host: str = GRIPPER_HOST,
        sim_gripper_state_port: int = GRIPPER_STATE_PORT,
        robot_model: str = "m",
        gripper_enabled: bool = False,
        gripper_name: str = "rb_gripper",
        headless: bool = False,
        physics_device: str = "gpu",
        render_hz: float | None = None,
        realtime: bool | None = None,
        timing_log: bool | None = None,
        grpc_reset_settle_seconds: float | None = None,
        udp_inline_recv: bool | None = None,
        core_grpc_address: str | None = None,
        core_allow_shared_host: bool | None = None,
        reset_marker_path: os.PathLike | str | None = None,
        plant_protocol: str | None = None,
        core_restart_ok: bool | None = None,
        control: control_json.EffectiveControl | None = None,
        gripper_dir: os.PathLike | str | None = None,
        physics_thread: PhysicsThreadOptions | None = None,
        udp_cmd_bind: str | None = None,
        core_dir: os.PathLike | str | None = None,
        link_status: LinkStatusFile | None = None,
    ):
        """The entry point passes every setting from the resolved profile (rby1_sim.config). ``None`` keeps
        the earlier defaults for code that builds a Simulation itself: the legacy environment variable, parsed
        strictly, else the built-in default. ``control`` is the torque plant's effective control JSON; a
        Simulation built without it reads the image's document without overrides.

        The plant always runs with the rby1 core (plant protocol v1, torque mode): ``use_udp=False`` (standalone
        mode, DEC-22) and ``plant_protocol="legacy"`` (P3.03) are refused. ``auto`` means torque here.

        ``physics_thread`` (``--physics-thread``, P5.01) steps physics in its own thread (rby1_sim.isaac.
        physics_process); None keeps the default loop, in which Kit's main thread steps, renders and resets.

        ``udp_cmd_bind`` and ``core_dir`` serve a plant outside the engine image (P5.07): the command port's bind
        address, and a copy of Core's install that replaces the image's for the control JSON and the URDF.

        ``link_status`` publishes the link's state to the other processes of an engine image (DEC-93).
        """
        if not use_udp:
            raise UsageError(STANDALONE_REMOVED)
        self._plant_protocol = _profile_default(plant_protocol, "link.plant_protocol")
        if self._plant_protocol == "legacy":
            raise MismatchError(LEGACY_PROTOCOL_REMOVED)
        # Imports kept lazy: many of these depend on SimulationApp being initialised.
        from isaacsim.core.api import World

        # The module, not its names: tools replace ``rby1_task.RBY1Task`` before the Simulation is built.
        from rby1_sim.isaac import task as task_module

        self.simulator = sim_app
        self.physics_device = physics_device
        # The device PhysX dynamics run on ("cpu", "gpu"), read when the world is set up; None: not read.
        self.physics_dynamics: str | None = None
        self.physics_thread = physics_thread
        self.robot_model = task_module.normalize_robot_model(robot_model)
        self.gripper_name = gripper_name
        self._physics_dt = PHYSICS_DT
        # Headless runs do not render at all unless render_hz asks for it (rendering costs lockstep time).
        self._headless = headless
        if render_hz is None:
            render_hz = 0.0 if headless else 1.0 / RENDER_DT
        self._rendering_dt = (1.0 / render_hz) if render_hz > 0.0 else None
        # debug.timing_log: print where each lockstep step spends its time, every 500 steps.
        self._timing_log = _setting(timing_log, "debug.timing_log", False)
        # Real-time pacing: one physics step per PHYSICS_DT of wall-clock time. A step that ends early waits for its
        # slot; a late step does not wait, so the loop catches up instead of losing time. Default on (SDK clients run
        # in wall-clock time); engine.realtime turns it off.
        self._realtime = _setting(realtime, "engine.realtime", True)
        self._next_step_wall_time: float | None = None
        self._timing = {"step": 0.0, "post": 0.0, "render": 0.0, "steps": 0}
        self._last_render_wall_time = 0.0
        self._grpc_reset_settle_seconds = _setting(grpc_reset_settle_seconds, "core.reset_settle_s", 0.5)

        # Plant protocol v1 in torque mode (P3.01): Core runs the servo, the plant applies its torque (P3.02).
        # link.inline_recv (udp_inline_recv) belonged to the legacy link; the torque link always receives inline.
        self.control = (control if control is not None
                        else load_torque_plant_control(self.robot_model, core_dir=core_dir))
        self.core_link = build_core_link(self.robot_model, udp_state_send_ip, udp_state_send_port,
                                         udp_cmd_recv_port, _profile_default(core_restart_ok, "link.core_restart_ok"),
                                         control=self.control, cmd_bind=udp_cmd_bind,
                                         **({"on_phase": link_status.publish} if link_status is not None else {}))
        # The task reads the image's URDF itself; another Core install hands its limits in (kwarg only then: tools
        # replace RBY1Task with classes that may not take it).
        task_extra = {}
        if core_dir is not None:
            from rby1_sim.models import torque_plant

            task_extra["urdf_velocity_limits"] = torque_plant.core_urdf_velocity_limits(self.control, Path(core_dir))

        # A reset also resets Core (cancel, disable the control manager, power off), but only a Core shown to be
        # this plant's; the client connects at reset time, since Core starts after the plant (P1.08).
        self._pending_core_reset: BackgroundCoreReset | None = None
        self.core_resetter = build_core_resetter(
            self.robot_model,
            _profile_default(core_grpc_address, "core.grpc_address"),
            _profile_default(core_allow_shared_host, "core.allow_shared_host"),
        )

        self.gripper_enabled = gripper_enabled
        model_config = task_module.RBY1_MODEL_CONFIGS[self.robot_model]
        # The modular gripper's folder (P3.12b): --gripper-dir, a plugin, or assets/gripper. A built-in gripper
        # is part of the robot USD and needs none.
        self.gripper_asset = None
        if needs_gripper_asset(self.robot_model, self.gripper_enabled):
            self.gripper_asset = locate_plant_gripper(gripper_name, gripper_dir)

        # Gripper command/state server (optional).
        self.gripper_server = None
        if self.gripper_enabled:
            from rby1_sim.devices.gripper_servers import create_gripper_server
            server_kwargs = {}
            if self.gripper_name == "rb_gripper":
                # The registry is the runtime source of the sign; gripper.json only describes it (schema 1.0).
                server_kwargs["open_sign"] = model_config.finger_open_sign
            if self.gripper_asset is not None and self.gripper_asset.server_factory is not None:
                server_kwargs["factory"] = self.gripper_asset.server_factory
            self.gripper_server = create_gripper_server(
                self.gripper_name,
                cmd_bind_port=sim_gripper_cmd_port,
                state_send_host=sim_gripper_state_host,
                state_send_port=sim_gripper_state_port,
                **server_kwargs,
            )
            if self.gripper_asset is not None:
                # Duck-typed: tools and tests hand in servers that need not derive from BaseGripperServer.
                driven = getattr(self.gripper_server, "controlled_joint_names", tuple)()
                disagreement = self.gripper_asset.manifest().joints_disagreement(driven)
                if disagreement is not None:
                    print(f"[Simulation] WARNING: {disagreement}", file=sys.stderr, flush=True)
            if use_sim_gripper:
                self.gripper_server.start()

        self.world = World(
            physics_dt=PHYSICS_DT,
            rendering_dt=RENDER_DT,
            stage_units_in_meters=STAGE_UNITS_IN_METERS,
            sim_params={
                "solver_type": 0,
                # Isaac Sim 6.2 keeps the dynamics on the CPU either way; this only turns the USD readback off
                # (rby1_sim.common.physics_dynamics). CPU dynamics also need no GPU->CPU sync in the 2 ms loop.
                "use_gpu_pipeline": physics_device == "gpu",
                "enable_scene_query_support": False,
                "use_fabric": True,
            },
            **({"device": "cpu"} if physics_device == "cpu" else {}),
        )
        self.task = task_module.RBY1Task(
            core_link=self.core_link,
            control=self.control,
            robot_model=self.robot_model,
            gripper_enabled=self.gripper_enabled,
            gripper_name=self.gripper_name,
            gripper_server=self.gripper_server,
            **({"gripper_asset": self.gripper_asset} if self.gripper_asset is not None else {}),
            **task_extra,
        )
        self.world.add_task(self.task)
        self.robot = None
        self.reset_needed = False
        # Headless reset trigger; Backspace below needs a window.
        self.reset_marker = ResetMarker(DEFAULT_RESET_MARKER if reset_marker_path is None else reset_marker_path)
        self.reset_marker.prepare()

        self._carb_input = None
        self._input = None
        self._keyboard = None
        self._keyboard_sub = None
        try:
            self._register_keyboard_callbacks()
        except Exception as exc:  # headless runs may have no app window/keyboard
            print(f"[Simulation] keyboard callbacks unavailable: {exc}")

        # GUI external-force controller (best-effort — skipped if the UI is unavailable). Not with the physics
        # thread: the panel's values would be read and applied from that thread, off Kit's UI thread (P5.03 moves the
        # panel to the renderer).
        self.force_ui = None
        if physics_thread is not None:
            print("[Simulation] external-force panel off with --physics-thread (it returns with the renderer split)")
        else:
            try:
                self.force_ui = ExternalForceUI()
                self.task.force_ui = self.force_ui
            except Exception as exc:
                print(f"[Simulation] ExternalForceUI unavailable: {exc}")

    # ------------------------------------------------------------------
    # Keyboard handling (Backspace = request reset)
    # ------------------------------------------------------------------

    def _register_keyboard_callbacks(self) -> None:
        import carb.input as carb_input
        import omni.appwindow

        self._carb_input = carb_input
        self._input = carb_input.acquire_input_interface()
        self._keyboard = omni.appwindow.get_default_app_window().get_keyboard()
        self._keyboard_sub = self._input.subscribe_to_keyboard_events(
            self._keyboard, self._on_keyboard_event
        )

    def _cleanup_keyboard_callbacks(self) -> None:
        if self._keyboard_sub is not None:
            self._input.unsubscribe_to_keyboard_events(self._keyboard, self._keyboard_sub)
            self._keyboard_sub = None
        self._keyboard = None
        self._input = None

    def _on_keyboard_event(self, event) -> bool:
        if event.type != self._carb_input.KeyboardEventType.KEY_PRESS:
            return False
        if event.input == self._carb_input.KeyboardInput.BACKSPACE:
            self.reset_needed = True
            return True
        return False

    # ------------------------------------------------------------------
    # World lifecycle
    # ------------------------------------------------------------------

    def initial_reset(self) -> None:
        self._next_step_wall_time = None
        self.world.reset()
        self.world.initialize_physics()
        self.robot = self.world.scene.get_object("RBY1")
        self._last_render_wall_time = 0.0
        self.world.pause()
        # From the scene itself, not from the setting, whose name says otherwise.
        self.physics_dynamics = scene_dynamics_device(self.world)
        print(physics_dynamics.dynamics_line(self.physics_dynamics, self.physics_device), flush=True)

    @staticmethod
    def wait_for_background_compile(gate: GpuCompileSettleGate) -> None:
        """Before the first link: let Isaac Sim finish compiling GPU code in the background
        (rby1_sim.isaac.compile_settle), so that the compile cannot stall lockstep steps while Core runs.

        The main thread only sleeps meanwhile, also with a window: rendering would keep the background busy.
        """
        def report(line: str) -> None:
            warning = line.startswith("WARNING")
            print(f"[Simulation] {line}", file=sys.stderr if warning else sys.stdout, flush=True)

        gate.wait(report)

    def reset_requested(self) -> bool:
        """Backspace (sets ``reset_needed``) or the headless marker file, polled at 30 Hz."""
        return self.reset_needed or (self.reset_marker is not None and self.reset_marker.poll())

    def advance_reset(self, before_world_reset: Callable[[], None] = _nothing,
                      after_world_reset: Callable[[], None] = _nothing) -> None:
        """One look at the reset per loop pass, in the order of P1.08: Core first, settle, then the world.

        The Core reset runs in the background (BackgroundCoreReset) while the loop keeps stepping: Core winds a
        cancelled command down only as physics steps, and only an Idle control manager may be powered off
        without a fault. The settle and the world reset then happen here, with physics held as before: the
        physics thread (P5.01) stops in ``before_world_reset`` and starts again in ``after_world_reset``.
        """
        if self._pending_core_reset is None:
            if not self.reset_requested():
                return
            if self.force_ui is not None:
                self.force_ui._reset_all()
            if self.core_resetter is None:
                before_world_reset()
                self.reset_world()
                after_world_reset()
                return
            print("[Simulation] Reset requested; resetting Core first, physics steps until it is done", flush=True)
            self._pending_core_reset = BackgroundCoreReset(self.core_resetter)
            return
        report = self._pending_core_reset.poll()
        if report is None:
            return
        self._pending_core_reset = None
        # The physics thread (P5.01) stops first: it owns Core's link. Then PAUSE on that link before the settle and
        # the world reset (spec 10.2), which may take longer than Core's T_PLANT_LOST (a first reset on fresh caches
        # compiles) and would end Core.
        before_world_reset()
        self.core_link.reset()
        self.settle_core_reset(report)
        self.reset_world()
        after_world_reset()

    def settle_core_reset(self, report: CoreResetReport) -> None:
        """Print what the Core reset did; after a power-off, give Core ``core.reset_settle_s`` to take it."""
        if report.is_warning:
            print(f"[Simulation] WARNING: {report.detail}", file=sys.stderr, flush=True)
        else:
            print(f"[Simulation] {report.detail}", flush=True)
        if report.powered_off and self._grpc_reset_settle_seconds > 0.0:
            print(f"[Simulation] Waiting {self._grpc_reset_settle_seconds:.3f}s for the Core reset to settle.")
            # No state goes out meanwhile: the PAUSE that advance_reset sent is kept alive, so a settle longer than
            # Core's T_PLANT_LOST does not end Core.
            self.core_link.wait_paused(self._grpc_reset_settle_seconds)

    def reset_world(self) -> None:
        """Put the robot back at its start pose. RBY1Task.post_reset re-runs the ready handshake (P1.07): state 0
        of the new world, then physics holds until Core answers it."""
        # Before world.reset, not only in post_reset at its end: Core's link is paused while the world resets,
        # however long that takes. A second call in post_reset changes nothing.
        self.core_link.reset()
        self.world.reset()
        self.world.initialize_physics()
        self.robot = self.world.scene.get_object("RBY1")
        self._last_render_wall_time = 0.0
        self.reset_needed = False
        self._next_step_wall_time = None
        if self._headless:
            # No Play button without a window: resume now. The handshake holds physics until Core answers state 0.
            self.world.play()
            print("[Simulation] Reset; physics resumes with the next command from Core")
        else:
            self.world.pause()
            print("[Simulation] Reset; press Play to resume")

    def simulation_loop(self) -> None:
        """Step until the app stops. Exits with the DEC-08 code of an error raised in the loop (5 when Core is lost)."""
        self.world.play()
        exit_code = ExitCode.OK
        failure: Exception | None = None
        threaded = None
        stop = self.stop_request
        stopping = (lambda: False) if stop is None else (lambda: stop.requested)
        try:
            if self.physics_thread is None:
                while self.simulator.is_running() and not stopping():
                    self.advance_reset()
                    self.simulation_step()
            else:
                from rby1_sim.isaac.physics_process import ThreadedPhysicsLoop

                threaded = ThreadedPhysicsLoop(self, self.physics_thread)
                threaded.run(until=stopping)
        except SimError as error:
            # Reported here, not by main(): closing Kit below may end the process before the exception gets there.
            print(f"[Simulation] ERROR: {error}", file=sys.stderr, flush=True)
            exit_code, failure = error.exit_code, error
        except Exception as error:  # noqa: BLE001
            # A bug: printed now for the same reason. Not swallowed: it leaves as SystemExit(70) below instead of
            # being re-raised, so an application whose close() returns still exits 70 (DEC-08) and the traceback
            # is not printed twice.
            traceback.print_exc()
            exit_code, failure = ExitCode.INTERNAL, error
        finally:
            if threaded is not None:
                late = threaded.close()  # the physics thread stops before the link it uses closes
                if late is not None and failure is None:
                    if isinstance(late, SimError):
                        print(f"[Simulation] ERROR: {late}", file=sys.stderr, flush=True)
                        exit_code = late.exit_code
                    else:
                        traceback.print_exception(late)
                        exit_code = ExitCode.INTERNAL
                    failure = late
            self._cleanup_keyboard_callbacks()
            report = self.core_link.describe_drops()
            if report is not None:
                print(f"[Simulation] {report}")
            self.core_link.close()
            if self.gripper_server is not None:
                self.gripper_server.close()
            if failure is None and stop is not None and stop.requested:
                print(f"[Simulation] closed after {stop.signal_name}; exit {stop.exit_code}", flush=True)
                exit_code = stop.exit_code
            close_simulation_app(self.simulator, exit_code)
        if failure is not None:
            raise SystemExit(int(exit_code)) from failure
        if exit_code != ExitCode.OK:
            # An application whose close() returns (no fast shutdown) must still end with the signal's code.
            raise SystemExit(int(exit_code))

    def simulation_step(self) -> None:
        """Run one physics step and decouple rendering from the physics rate."""
        if self.world.is_playing():
            self.core_link.resume()  # no-op unless a GUI pause was announced to Core
            if not self.task.prepare_torque_step(self.world.current_time):
                # FAULT (spec 11): no step until a reset; state k is resent with the fault bits.
                self.core_link.hold_fault()
                self._next_step_wall_time = None
                self._render_if_due()
                return
            # Isaac lockstep: World.step(render=False) drives one physics step and the task pre_step.
            if not self._timing_log:
                self.world.step(render=False)
                self.task.post_physics_step(self._physics_dt)
                self._render_if_due()
                self._pace_realtime()
                return
            t0 = time.perf_counter()
            self.world.step(render=False)
            t1 = time.perf_counter()
            self.task.post_physics_step(self._physics_dt)
            t2 = time.perf_counter()
            self._render_if_due()
            t3 = time.perf_counter()
            timing = self._timing
            timing["step"] += t1 - t0
            timing["post"] += t2 - t1
            timing["render"] += t3 - t2
            timing["steps"] += 1
            if timing["steps"] == 500:
                per = {k: 1e3 * v / 500 for k, v in timing.items() if k != "steps"}
                task_timing = self.task.consume_timing() if hasattr(self.task, "consume_timing") else {}
                print(
                    "[timing] ms/step: world.step {step:.3f} (of which ".format(**per)
                    + ", ".join(f"{k} {v:.3f}" for k, v in task_timing.items())
                    + "), post {post:.3f}, render {render:.3f}".format(**per)
                )
                for k in timing:
                    timing[k] = 0.0 if k != "steps" else 0
            self._pace_realtime()
        else:
            self._next_step_wall_time = None
            # GUI pause: PAUSE stops Core's plant-lost timer, resent every second (spec 9.1 PAUSED, DEC-07).
            self.core_link.pause()
            if self._rendering_dt is None:
                time.sleep(0.01)  # paused and headless: nothing to draw
            self._render_if_due()

    # Wall-clock lag after which the pacing schedule restarts instead of catching up (e.g. after a stall).
    _MAX_PACING_LAG = 0.05

    def _pace_realtime(self) -> None:
        """Hold the step rate at real time with catch-up (see RBY1_REALTIME)."""
        if not self._realtime:
            return
        now = time.perf_counter()
        if self._next_step_wall_time is None or now - self._next_step_wall_time > self._MAX_PACING_LAG:
            self._next_step_wall_time = now
        self._next_step_wall_time += self._physics_dt
        remaining = self._next_step_wall_time - time.perf_counter()
        if remaining > 0.0003:
            time.sleep(remaining - 0.0002)
        while time.perf_counter() < self._next_step_wall_time:
            pass

    def _render_if_due(self) -> None:
        """Render at most once per ``rendering_dt`` (wall-clock based); never when headless without render_hz."""
        if self._rendering_dt is None:
            return
        now = time.monotonic()
        if now - self._last_render_wall_time >= self._rendering_dt:
            self.world.render()
            self._last_render_wall_time = now


# Where the effective control JSON with overrides is written for Core (inside the plant container).
CONTROL_WORK_DIR = str(control_json.IMAGE_CONTROL_WORK_DIR)

# Legacy model keys (rby1_sim.isaac.task.RBY1_MODEL_CONFIGS); --model also takes the canonical names (m_1.3).
MODEL_CHOICES = tuple(model_registry.LEGACY_KEYS)


def build_argparser():
    """Strict command line of the image's entry point: an unknown flag is a usage error (exit 2).

    Kit (Isaac Sim) arguments go through --kit-args. At 4bb8828 the parser ignored flags it did not know,
    and SimulationApp passed them on to Kit with everything else in ``sys.argv``.
    """
    return run_profile.build_entry_parser("RBY1 Isaac Sim Simulation")


def main(argv: list[str] | None = None) -> None:
    with exit_on_sim_error("[Simulation]"):
        _run(argv)


def plant_honoured_needs(exe_dir: Path = control_json.IMAGE_EXE_DIR) -> frozenset[profile_schema.Needs]:
    """The keys this entry point honours: the P1 keys, and the Core keys (``--control-override``, which
    ``rby1-sim run`` also uses for ``--no-protection``) when the Core installed beside it reads control JSON, as its
    build_info.json says (F1 of P3.16: not the Core version string)."""
    if control_json.image_core_has_control_json(exe_dir):
        return profile_schema.P1_HONOURED | {profile_schema.Needs.CORE}
    return profile_schema.P1_HONOURED


def scene_dynamics_device(world) -> str | None:
    """Where the physics scene of ``world`` runs its dynamics: GPU needs the GPU solver and the GPU broadphase.

    None when it cannot be read: a line in the log is not worth a failed start.
    """
    try:
        context = world.get_physics_context()
        on_gpu = context.is_gpu_dynamics_enabled() and context.get_broadphase_type() == "GPU"
    except Exception:  # noqa: BLE001 - whatever another Isaac Sim version raises here
        return None
    return physics_dynamics.GPU if on_gpu else physics_dynamics.CPU


def simulation_app_config(config: run_profile.ResolvedConfig, own_kit_args: Sequence[str] = ()) -> dict:
    """SimulationApp launch config: the user's Kit arguments, then ``own_kit_args``, which so win over them."""
    launch = {"headless": config.profile.engine.headless}
    if kit_args := [*config.profile.engine.kit_args, *own_kit_args]:
        launch["extra_args"] = kit_args
    return launch


@contextlib.contextmanager
def _argv_hidden_from_kit():
    """SimulationApp (Isaac Sim 6.2) forwards every argument of ``sys.argv`` to Kit. Hide this entry point's
    own flags while it starts, so that Kit gets exactly ``extra_args``: the ``--kit-args`` value would otherwise
    reach Kit a second time as one token, which Kit reads as a setting that overrides the first Kit argument."""
    saved = sys.argv
    sys.argv = saved[:1]
    try:
        yield
    finally:
        sys.argv = saved


def _run(argv: list[str] | None = None) -> None:
    args = build_argparser().parse_args(argv)
    # Before SimulationApp: an invalid setting or a model mismatch should cost no Isaac startup.
    config = run_profile.resolve_config(args, os.environ, honoured=plant_honoured_needs())
    if args.print_config:
        sys.stdout.write(run_profile.render_toml(config))
        print(f"[Simulation] {run_profile.describe_run_options(config)}", file=sys.stderr)
        return

    profile, run = config.profile, config.run
    if profile.engine.physics_device == physics_dynamics.GPU:
        warnings.warn(physics_dynamics.GPU_SETTING_WARNING, FutureWarning, stacklevel=2)
    if not run.udp:
        raise UsageError(STANDALONE_REMOVED)
    if profile.link.plant_protocol == "legacy":
        raise MismatchError(LEGACY_PROTOCOL_REMOVED)
    # The compile caches before Isaac Sim starts, to tell whether its startup compiled; the link deadline starts now.
    compile_gate = GpuCompileSettleGate.from_environ(os.environ)
    # The control JSON is read before Isaac starts: an image without it costs no Isaac startup.
    # core_dir only when given: tools and tests replace load_torque_plant_control with the two-argument form.
    control = load_torque_plant_control(profile.robot.legacy_key, config.control_overrides,
                                        **({"core_dir": run.core_dir} if run.core_dir is not None else {}))
    print(f"[Simulation] {describe_torque_plant_control(control, CONTROL_WORK_DIR)}")
    link_status = core_command.link_status_file(
        os.environ, control=control, work_dir=Path(CONTROL_WORK_DIR), reset_settle_s=profile.core.reset_settle_s,
        reset_marker=host_plant_options(run).get("reset_marker_path", DEFAULT_RESET_MARKER),
        headless=profile.engine.headless, state_host=run.state_ip,
        endpoints={"link.state_port": profile.link.state_port, "link.cmd_port": profile.link.cmd_port,
                   "core.grpc_address": str(profile.core.grpc_address)})
    if is_supervised(os.environ) and not profile.engine.headless and not os.environ.get("DISPLAY"):
        # Kit would fail minutes later, without naming the reason.
        raise ConfigError("a window needs an X display, and DISPLAY is not set in the container: remove "
                          "--no-headless, or start a session with a window through rby1-sim run")
    # As at 4bb8828: --sim-gripper on the command line without a loaded gripper, whatever --no-sim-gripper says.
    if run_flags.flag_given(args, "gripper.bridge") and not profile.gripper.enabled:
        print("[Simulation] --sim-gripper ignored because --no-gripper is set.")
    if needs_gripper_asset(profile.robot.legacy_key, profile.gripper.enabled):
        # Before Isaac starts: a gripper that is not there costs no Isaac startup (exit 3).
        gripper_catalog.locate_gripper(profile.gripper.name, gripper_dir=profile.gripper.dir)
    # Also before Isaac starts: a bad --pose-stream is exit 3 at once (the module needs numpy only).
    from rby1_sim.isaac.physics_process import physics_thread_options

    physics_thread = physics_thread_options(run.physics_thread, run.fifo_priority, run.pose_stream, run.run_dir)

    # Isaac modules may be imported only after SimulationApp exists; tools also replace it before main() runs.
    from isaacsim import SimulationApp

    kit_args = usage_data.keep_off_without_opt_in(os.environ)
    with _argv_hidden_from_kit():
        simulation_app = SimulationApp(simulation_app_config(config, kit_args))
    install_thread_dump()
    # Also once Kit runs: from here INT/TERM end through the plant's close path, not Kit's immediate shutdown.
    stop_request = StopRequest()
    stop_request.install()

    robot_model = profile.robot.legacy_key
    with _kit_closed_on_error(simulation_app):
        simulation = Simulation(
            simulation_app,
            use_udp=run.udp,
            udp_state_send_ip=run.state_ip,
            udp_state_send_port=profile.link.state_port,
            udp_cmd_recv_port=profile.link.cmd_port,
            gripper_enabled=profile.gripper.enabled,
            use_sim_gripper=config.sim_gripper_enabled,
            sim_gripper_cmd_port=profile.gripper.cmd_port,
            sim_gripper_state_host=run.gripper_state_host,
            sim_gripper_state_port=profile.gripper.state_port,
            robot_model=robot_model,
            gripper_name=profile.gripper.name,
            headless=profile.engine.headless,
            physics_device=profile.engine.physics_device,
            render_hz=profile.engine.render_hz,
            realtime=profile.engine.realtime,
            timing_log=profile.debug.timing_log,
            grpc_reset_settle_seconds=profile.core.reset_settle_s,
            udp_inline_recv=profile.link.inline_recv,
            core_grpc_address=profile.core.grpc_address,
            core_allow_shared_host=profile.core.allow_shared_host,
            plant_protocol=profile.link.plant_protocol,
            core_restart_ok=profile.link.core_restart_ok,
            control=control,
            **({"gripper_dir": profile.gripper.dir} if profile.gripper.dir is not None else {}),
            **({"physics_thread": physics_thread} if physics_thread is not None else {}),
            **({"link_status": link_status} if link_status is not None else {}),
            **host_plant_options(run),
        )
        simulation.initial_reset()
        simulation.wait_for_background_compile(compile_gate)

    gripper = profile.gripper
    mode = (f"model={robot_model}, UDP(-> {run.state_ip}:{profile.link.state_port}, "
            f"<- :{profile.link.cmd_port}, plant protocol v1 torque)")
    mode += f", Gripper({gripper.name if gripper.enabled else 'off'})"
    if config.sim_gripper_enabled:
        mode += (f" + SimGripper(cmd←:{gripper.cmd_port}, "
                 f"state→{run.gripper_state_host}:{gripper.state_port})")
    elif not gripper.enabled:
        mode += " + SimGripper(off: no gripper)"
    else:
        mode += " + SimGripper(off)"
    print(f"[Simulation] Starting... [{mode}]")

    simulation.stop_request = stop_request
    simulation.simulation_loop()



if __name__ == "__main__":
    main()
