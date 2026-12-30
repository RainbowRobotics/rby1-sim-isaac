# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Run the pinned simulator unchanged and record its UDP traffic as raw bytes (P0.02).

Usage, inside a 0.12.0 image (tools/golden/harness.sh does this; ``kit_python.sh`` is
``docker/isaac/kit_python.sh``, Isaac Sim's ``python.sh`` without its mapping of every failure to exit 1)::

    kit_python.sh record_entry.py [recorder options] -- <simulation.py arguments>

The simulator sources stay untouched. This entry point puts the app directory on
``sys.path``, wraps two module globals of ``rby1_udp_bridge`` (the state packet
builder and the command parser, which ``RBY1UdpBridge`` looks up on every call),
wraps the gripper server the task creates, and then runs ``simulation.py`` with
``runpy.run_path(..., run_name="__main__")``. Wrapping the globals, not the
socket, keeps the plant's own codec and its own drain loop in the recorded path.

``--strict-start`` emulates the P1 ready handshake (DEC-07): once the first
state is out, no physics step runs until a command arrives, and the last state is
resent every ``--resend-ms`` meanwhile. Every recorded tick is then answered by
exactly one applied command, so the log can be replayed by replay_core.py.
A plant with the handshake built in (P1.07) never reaches the emulation after
tick 0; its own resends (``RBY1UdpBridge.resend_state``) are recorded instead.

A simulator reset (P1.08 plants: Backspace or the reset marker) is noted in the
header as ``resets``: the tick of the first state of the new world and the time.
State time restarts there, which ``decode.py`` accepts at exactly those ticks.

``--physx-enhanced-determinism`` and ``--physx-threads N`` pin the PhysX scene
for determinism replays (P0.07, L2): the scene flag
``physxScene:enableEnhancedDeterminism`` and the CPU worker count
(``/persistent/physics/numThreads``, the key Isaac's own ``worker_thread_count``
writes). Both are set from outside, by wrapping ``SimulationApp`` and ``World``,
before the first play creates the PhysX scene. The header keeps what was asked
(``physx``) and what the engine reports back (``physx_applied``); without the
options neither knob is touched, as in every P0.06 master.

The window holds ``--record-ticks`` state ticks: from tick 0 with
``--strict-start``, otherwise from the first state Core answers. Records stay in
memory and the file is written once, when the next state would leave the window.
With ``--stop-on-signal`` the window also ends at the first state after SIGUSR1,
so a closed-loop scenario (P0.06) of unknown length needs no padding; the tick
count is then only the cap. The header says which of the two ended it
(``window_end``).

Exit codes (DEC-08): 0 the window is complete, 2 usage, 3 no simulation.py,
5 the simulation ended before the window was complete (the log is still written,
with ``complete: false``), 70 internal error, 130 Ctrl-C and 143 TERM. On Ctrl-C
and TERM the log so far is written, with ``complete: false``, only for a plant
that installs no INT/TERM handler of its own: the 0.12.0 (4bb8828) sources of the
P0 masters. P1 and later sources (``P0_SRC_DIR``, a replay with
``--allow-plant-change``) install theirs after Kit starts, which replaces this
one: the plant then ends through its own close path with 130 or 143, and no log
is written.
"""
from __future__ import annotations

import argparse
import hashlib
import inspect
import json
import os
import platform
import runpy
import signal
import sys
import time
from collections.abc import Callable
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent))
import kit_signals  # noqa: E402
import rbylog  # noqa: E402
from rbylog import NO_TICK, Direction  # noqa: E402

DEFAULT_APP_DIR = "/opt/rby1-sim-isaac/app"
PHYSICS_DT = 0.002  # config.PHYSICS_DT at 4bb8828; the header keeps it so readers need no simulator import

# Only these variables go into the header: they change the plant's behaviour, and nothing private hides in them.
ENV_ALLOWLIST = (
    "ROBOT_MODEL_NAME",
    "ROBOT_MODEL_VERSION",
    "RBY1_FF_DELAY",
    "RBY1_FRICTION_MODEL",
    "RBY1_FRICTION_VELOCITY_EPS",
    "RBY1_GRPC_RESET_SETTLE_SECONDS",
    "RBY1_HEADLESS",
    "RBY1_PD_VELOCITY_WINDOW",
    "RBY1_PHYSICS_DEVICE",
    "RBY1_REALTIME",
    "RBY1_SERVO_PROFILE",
    "RBY1_SIM_GRIPPER_CMD_PORT",
    "RBY1_SIM_GRIPPER_HOST",
    "RBY1_SIM_GRIPPER_STATE_PORT",
    "RBY1_SKIP_CONTROL_TIMEOUT",
    "RBY1_SKIP_RT_LOOP_TIMEOUT",
    "RBY1_TIMING_LOG",
    "RBY1_UDP_INLINE_RECV",
    "RBY1_USD_PATH",
)

MARKER = "[p0-record]"

NUM_THREADS_SETTING = "/persistent/physics/numThreads"  # omni.physx SETTING_NUM_THREADS


@dataclass(frozen=True)
class PhysxProfile:
    """PhysX knobs a replay pins. ``None`` leaves the engine default, which is how every P0.06 master ran."""

    enhanced_determinism: bool | None = None
    num_threads: int | None = None

    @property
    def is_default(self) -> bool:
        return self.enhanced_determinism is None and self.num_threads is None

    def as_header(self) -> dict[str, Any]:
        return asdict(self)


def log(message: str) -> None:
    print(f"{MARKER} {message}", flush=True)


class TickRecorder:
    """Assigns plant ticks to datagrams and keeps the records of one window.

    Every hook runs on the simulation thread (inline UDP receive, the 4bb8828
    default), so no lock is needed.
    """

    def __init__(
        self,
        writer: rbylog.RbylogWriter,
        out_path: Path,
        ticks: int,
        strict_start: bool,
        clock: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        if ticks < 1:
            raise ValueError("the window needs at least one tick")
        self.writer = writer
        self.out_path = out_path
        self.ticks = ticks
        self.clock = clock
        self.states_sent = 0
        self.last_state: bytes | None = None
        self._last_state_ns = 0
        self.window_start: int | None = 0 if strict_start else None
        self.done = False
        self.complete = False
        self.prestart_ticks = 0
        # Set from a signal handler; read once per state, so the tick itself does no I/O.
        self.stop_requested = False
        self.window_end: str | None = None
        # Simulator resets: the tick of the first state after each one (header "resets", rbylog 1.2).
        self.resets: list[dict[str, int]] = []
        writer.header["resets"] = self.resets

    @property
    def answer_tick(self) -> int:
        """Tick of the latest state sent: the one a command or gripper target received now answers."""
        return self.states_sent - 1 if self.states_sent else NO_TICK

    @property
    def window_open(self) -> bool:
        return self.window_start is not None and not self.done

    def request_stop(self) -> None:
        """End the window at the next state (SIGUSR1 with --stop-on-signal)."""
        self.stop_requested = True

    def on_state(self, packet: bytes) -> None:
        tick = self.states_sent
        ns = self.clock()
        if self.window_open:
            if tick >= self.window_start + self.ticks:
                self.finish(complete=True, window_end="ticks")
            elif self.stop_requested and tick > self.window_start:
                self.finish(complete=True, window_end="signal")
        if self.window_open:
            self.writer.append(Direction.STATE, tick, ns, packet)
        self.last_state = packet
        self._last_state_ns = ns
        self.states_sent += 1
        if tick == 0:
            # N byte of the first state: what the plant really sends, kept so readers can check it per model.
            self.writer.header["dof"] = packet[4] if len(packet) > 4 else None
            log("first state sent")

    def on_command(self, datagram: bytes, accepted: bool) -> None:
        ns = self.clock()
        tick = self.answer_tick
        if self.window_start is None and accepted and tick != NO_TICK and not self.done:
            # Free-running start: lockstep begins with the first state Core answers.
            self.window_start = tick
            self.prestart_ticks = tick
            self.writer.append(Direction.STATE, tick, self._last_state_ns, self.last_state)
        if self.window_open:
            self.writer.append(Direction.COMMAND if accepted else Direction.COMMAND_REJECTED, tick, ns, datagram)

    def on_resend(self) -> None:
        if self.window_open and self.last_state is not None:
            self.writer.append(Direction.STATE_RESEND, self.answer_tick, self.clock(), self.last_state)

    def on_reset(self) -> None:
        """The plant starts a reset; its next state is state 0 of a new world (time restarts)."""
        if not self.done:
            self.resets.append({"tick": self.states_sent, "ns": self.clock()})

    def on_gripper_target(self, payload: bytes) -> None:
        if self.window_open:
            self.writer.append(Direction.GRIPPER_TARGET, self.answer_tick, self.clock(), payload)

    def finish(self, complete: bool, window_end: str | None = None) -> None:
        if self.done:
            return
        self.done = True
        self.complete = complete
        self.window_end = window_end
        self.writer.header.update(
            complete=complete,
            window_start_tick=self.window_start,
            prestart_ticks=self.prestart_ticks,
            window_end=window_end,
        )
        path = self.writer.write(self.out_path)
        counts = self.writer.counts
        log(
            f"{'complete' if complete else 'incomplete'} path={path} states={counts[Direction.STATE]} "
            f"commands={counts[Direction.COMMAND]} rejected={counts[Direction.COMMAND_REJECTED]} "
            f"resends={counts[Direction.STATE_RESEND]} gripper={counts[Direction.GRIPPER_TARGET]} end={window_end}"
        )


# ---------------------------------------------------------------------------
# Patches (Decorator pattern on module globals and two methods: the simulator code stays byte-identical)
# ---------------------------------------------------------------------------


def wrap_state_builder(build: Callable[..., bytes], recorder: TickRecorder) -> Callable[..., bytes]:
    def build_robot_state_packet(*args: Any, **kwargs: Any) -> bytes:
        packet = build(*args, **kwargs)
        recorder.on_state(bytes(packet))
        return packet

    return build_robot_state_packet


def wrap_command_parser(parse: Callable[..., Any], recorder: TickRecorder) -> Callable[..., Any]:
    # Extra arguments pass through: the P1.03 link also passes expected_dof, the 4bb8828 bridge only the datagram.
    def parse_robot_command_packet(datagram: bytes, *args: Any, **kwargs: Any) -> Any:
        result = parse(datagram, *args, **kwargs)
        recorder.on_command(bytes(datagram), accepted=result is not None)
        return result

    parse_robot_command_packet.__wrapped__ = parse  # codec_module_file() looks through the wrapper
    return parse_robot_command_packet


def install_strict_start(bridge_cls: type, recorder: TickRecorder, resend_s: float) -> None:
    """Block the free-running start: after the first state, a step waits for a command (ready emulation)."""
    original = bridge_cls.get_latest_command_with_status

    def get_latest_command_with_status(self, last_seq: int = 0):
        result = original(self, last_seq)
        if result[1] or recorder.states_sent == 0:
            return result
        while True:
            result = self.wait_for_command_after(last_seq, timeout=resend_s)
            if result[1] or not self._running:
                return result
            # The first state can be lost while Core is not bound yet; resend it, as the P1 plant will.
            try:
                self._send_sock.sendto(recorder.last_state, self.state_send_addr)
            except OSError:
                pass
            recorder.on_resend()

    bridge_cls.get_latest_command_with_status = get_latest_command_with_status


def install_resend_recording(bridge_cls: type, recorder: TickRecorder) -> bool:
    """Record the link's own state resends (P1.07 plants resend the cached bytes, not through the builder)."""
    original = getattr(bridge_cls, "resend_state", None)
    if original is None:  # 4bb8828 has no handshake; only --strict-start resends there
        return False

    def resend_state(self) -> bool:
        sent = original(self)
        if sent:
            recorder.on_resend()
        return sent

    bridge_cls.resend_state = resend_state
    return True


def install_reset_recording(recorder: TickRecorder) -> bool:
    """Note every simulator reset (P1.08 package layout; the 4bb8828 plant cannot reset headless)."""
    try:
        from rby1_sim.isaac import app
    except ImportError:
        return False
    original = getattr(app.Simulation, "reset_world", None)
    if original is None:  # a package layout from before P1.08
        return False

    def reset_world(self) -> None:
        recorder.on_reset()
        original(self)

    app.Simulation.reset_world = reset_world
    return True


def gripper_target_payload(targets: Any) -> bytes:
    if targets is None:
        return b""
    import numpy as np

    return np.asarray(targets, dtype="<f8").tobytes()


def wrap_gripper_factory(
    create: Callable[..., Any], recorder: TickRecorder, replay_targets: dict[int, bytes] | None
) -> Callable[..., Any]:
    """Wrap the server the task gets, so every tick's applied gripper target is recorded (or replayed)."""

    def create_gripper_server(gripper_name: str, **kwargs: Any) -> Any:
        server = create(gripper_name, **kwargs)
        original = server.get_target_positions

        def get_target_positions(current_positions, simulation_time):
            if replay_targets is None:
                targets = original(current_positions, simulation_time)
            else:
                import numpy as np

                payload = replay_targets.get(recorder.answer_tick, b"")
                targets = np.frombuffer(payload, dtype="<f8").copy() if payload else None
            recorder.on_gripper_target(gripper_target_payload(targets))
            return targets

        server.get_target_positions = get_target_positions
        return server

    return create_gripper_server


def install_recording_hooks(
    recorder: TickRecorder, replay_targets: dict[int, bytes] | None, strict_start: bool, resend_s: float
) -> None:
    """Patch the bridge and gripper factory of the simulator on ``sys.path`` (either source layout).

    The flat names are the 4bb8828 modules or, since P1.01, shims that alias the ``rby1_sim`` package
    modules themselves, so a patch made here is what ``rby1_sim.isaac`` calls in both layouts.
    """
    import gripper_servers
    import rby1_udp_bridge

    rby1_udp_bridge.build_robot_state_packet = wrap_state_builder(rby1_udp_bridge.build_robot_state_packet, recorder)
    rby1_udp_bridge.parse_robot_command_packet = wrap_command_parser(
        rby1_udp_bridge.parse_robot_command_packet, recorder
    )
    install_resend_recording(rby1_udp_bridge.RBY1UdpBridge, recorder)
    install_reset_recording(recorder)
    if strict_start:
        install_strict_start(rby1_udp_bridge.RBY1UdpBridge, recorder, resend_s)
    gripper_servers.create_gripper_server = wrap_gripper_factory(
        gripper_servers.create_gripper_server, recorder, replay_targets
    )


def install_physx_profile(profile: PhysxProfile, applied: dict[str, Any]) -> None:
    """Pin the PhysX scene of the simulator about to run (Decorator pattern on ``SimulationApp`` and ``World``).

    ``World`` can only be imported once Kit runs, so the ``SimulationApp`` subclass installs the ``World`` one
    right after Kit starts. Both layouts look the names up at call time (``from isaacsim import SimulationApp``,
    ``from isaacsim.core.api import World``), and the subclasses keep ``isinstance`` true. ``applied`` receives
    what the engine reports back once the scene prim exists.
    """
    if profile.is_default:
        return
    import isaacsim

    base_app = isaacsim.SimulationApp

    class ProfiledSimulationApp(base_app):  # type: ignore[misc, valid-type]
        def __init__(self, *args: Any, **kwargs: Any) -> None:
            super().__init__(*args, **kwargs)
            _install_world_profile(profile, applied)

    isaacsim.SimulationApp = ProfiledSimulationApp


def _install_world_profile(profile: PhysxProfile, applied: dict[str, Any]) -> None:
    import carb.settings
    import isaacsim.core.api as core_api
    from pxr import PhysxSchema

    base_world = core_api.World

    class ProfiledWorld(base_world):  # type: ignore[misc, valid-type]
        def __init__(self, *args: Any, **kwargs: Any) -> None:
            settings = carb.settings.get_settings()
            if profile.num_threads is not None:
                # Before the scene exists, as Isaac's sim_params["worker_thread_count"] does it.
                settings.set_int(NUM_THREADS_SETTING, profile.num_threads)
            super().__init__(*args, **kwargs)
            # The flag is read when the first play creates the PhysX scene (World.reset), which comes later.
            scene_prim = self.get_physics_context().get_current_physics_scene_prim()
            scene_api = PhysxSchema.PhysxSceneAPI.Apply(scene_prim)
            if profile.enhanced_determinism is not None:
                scene_api.CreateEnableEnhancedDeterminismAttr().Set(profile.enhanced_determinism)
            applied.update(
                enhanced_determinism=bool(scene_api.GetEnableEnhancedDeterminismAttr().Get()),
                num_threads=settings.get_as_int(NUM_THREADS_SETTING),
            )
            log(f"physx applied {json.dumps(applied, sort_keys=True)}")

    core_api.World = ProfiledWorld


# ---------------------------------------------------------------------------
# Header
# ---------------------------------------------------------------------------


def codec_module_file(bridge_module: Any) -> str | None:
    """File of the codec the plant really uses: the module that defines the bridge's command parser.

    At 4bb8828 that is the image's private ``udp_protocol``; since P1.03 it is ``rby1_sim.common.rt_protocol``.
    Looks through recorder wrappers (``__wrapped__``). Falls back to ``udp_protocol`` when the parser names no module.
    """
    parser = inspect.unwrap(getattr(bridge_module, "parse_robot_command_packet", None))
    module = sys.modules.get(getattr(parser, "__module__", None) or "")
    if module is None:
        import udp_protocol as module
    return getattr(module, "__file__", None)


def git_blob_sha(path: Path) -> str:
    data = path.read_bytes()
    return hashlib.sha1(b"blob %d\0" % len(data) + data).hexdigest()


def tree_blob_shas(root: Path, prefix: str, pattern: str) -> dict[str, str]:
    return {
        f"{prefix}/{path.relative_to(root).as_posix()}": git_blob_sha(path)
        for path in sorted(root.rglob(pattern))
        if path.is_file() and "__pycache__" not in path.parts
    }


def allowlisted_env(environ: dict[str, str]) -> dict[str, str]:
    return {name: environ[name] for name in ENV_ALLOWLIST if name in environ}


def default_model(environ: dict[str, str]) -> str:
    """Same rule as simulation._default_model_from_env (not imported: it imports isaacsim)."""
    name = environ.get("ROBOT_MODEL_NAME", "m").strip().lower() or "m"
    version = environ.get("ROBOT_MODEL_VERSION", "").strip()
    versioned = f"{name}_v{version}" if version else ""
    return versioned if versioned in ("m", "a", "m_v1.3") else name


def sim_options(sim_args: list[str], environ: dict[str, str]) -> argparse.Namespace:
    """The simulation.py options the header needs, parsed with the simulator's own defaults."""
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument("--model", type=str.lower, default=default_model(environ))
    p.add_argument("--udp", action="store_true")
    p.add_argument("--gripper", dest="gripper_enabled", action="store_true", default=False)
    p.add_argument("--no-gripper", dest="gripper_enabled", action="store_false")
    p.add_argument("--gripper-name", default="rb_gripper")
    p.add_argument("--headless", action="store_true")
    p.add_argument("--physics-device", default=environ.get("RBY1_PHYSICS_DEVICE", "gpu"))
    return p.parse_known_args(sim_args)[0]


def physx_profile(args: argparse.Namespace) -> PhysxProfile:
    return PhysxProfile(
        enhanced_determinism=True if args.physx_enhanced_determinism else None, num_threads=args.physx_threads
    )


def build_header(
    kind: str, args: argparse.Namespace, sim_args: list[str], app_dir: Path, codec_file: str | None
) -> dict[str, Any]:
    environ = dict(os.environ)
    opts = sim_options(sim_args, environ)
    master_device = args.replay_master_device
    # Recorded so a replay on another device is a stated intent, not a silent difference (replay_config.py check).
    cross_device = (
        {"master": master_device, "replay": opts.physics_device}
        if master_device and master_device != opts.physics_device
        else None
    )
    physx = physx_profile(args).as_header()
    master_physx = json.loads(args.replay_master_physx) if args.replay_master_physx else None
    # Like the device: a replay that pins PhysX differently from its master says so (replay_config.py check).
    physx_override = (
        {"master": master_physx, "replay": physx}
        if master_physx is not None and master_physx != physx
        else None
    )
    assets_dir = Path(environ.get("RBY1_USD_PATH", app_dir.parent / "assets"))
    isaac_version_file = Path("/isaac-sim/VERSION")
    codec: dict[str, str] = {}
    if codec_file:
        codec = {"file": Path(codec_file).name, "sha256": hashlib.sha256(Path(codec_file).read_bytes()).hexdigest()}
    try:
        import numpy

        numpy_version = numpy.__version__
    except ImportError:
        numpy_version = None
    return rbylog.base_header(
        kind,
        created_utc=datetime.now(timezone.utc).isoformat(timespec="seconds"),
        model=opts.model,
        physics_device=opts.physics_device,
        headless=opts.headless,
        gripper={"enabled": opts.gripper_enabled, "name": opts.gripper_name if opts.gripper_enabled else None},
        strict_start=args.strict_start,
        resend_ms=args.resend_ms if args.strict_start else None,
        ticks_requested=args.record_ticks,
        dt=PHYSICS_DT,
        tick_rules="rbylog.py module docstring",
        image={"ref": environ.get("P0_IMAGE_REF"), "digest": environ.get("P0_IMAGE_DIGEST")},
        source_commit=environ.get("P0_SOURCE_COMMIT"),
        sources=tree_blob_shas(app_dir, "src", "*.py"),
        assets=tree_blob_shas(assets_dir, "assets", "*") if assets_dir.is_dir() else {},
        codec=codec,
        env=allowlisted_env(environ),
        sim_args=sim_args,
        replay_of=args.replay_of,
        cross_device_replay=cross_device,
        physx=physx,
        physx_applied=None,
        physx_override=physx_override,
        stop_on_signal=args.stop_on_signal,
        scenario={"name": args.scenario, "sha256": args.scenario_sha256} if args.scenario else None,
        versions={
            "python": platform.python_version(),
            "numpy": numpy_version,
            "isaac_sim": isaac_version_file.read_text().strip() if isaac_version_file.is_file() else None,
        },
    )


# ---------------------------------------------------------------------------
# Entry
# ---------------------------------------------------------------------------


def build_argparser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--app-dir", default=DEFAULT_APP_DIR, help="simulator src/ directory (default: %(default)s)")
    p.add_argument("--out", required=True, help="log path to write (.rbylog)")
    window = p.add_mutually_exclusive_group(required=True)
    window.add_argument("--record-ticks", type=int, help="window length in plant ticks")
    window.add_argument("--record-seconds", type=float, help=f"window length in simulated seconds (dt {PHYSICS_DT})")
    p.add_argument("--strict-start", action="store_true", help="hold every step after tick 0 until a command arrives")
    p.add_argument("--resend-ms", type=float, default=20.0, help="state resend period while held (default 20)")
    p.add_argument("--replay-gripper", help="apply the gripper targets of this log instead of the gripper server's")
    p.add_argument("--replay-of", help="sha256 of the master log being replayed (header only)")
    p.add_argument("--replay-master-device", help="physics device of the master being replayed (header only)")
    p.add_argument("--replay-master-physx",
                   help="PhysX profile of the master being replayed, as JSON (header only; see replay_config.py)")
    p.add_argument("--physx-enhanced-determinism", action="store_true",
                   help="raise physxScene:enableEnhancedDeterminism before the first play (P0.07)")
    p.add_argument("--physx-threads", type=int, help="PhysX CPU worker threads (/persistent/physics/numThreads)")
    p.add_argument("--stop-on-signal", action="store_true",
                   help="SIGUSR1 ends the window at the next state; the tick count becomes a cap")
    p.add_argument("--pid-file", help="write this process id here (the harness signals it)")
    p.add_argument("--scenario", help="closed-loop scenario that drives Core during the window (header only)")
    p.add_argument("--scenario-sha256", help="sha256 of the scenario definition (header only)")
    return p


def split_argv(argv: list[str]) -> tuple[list[str], list[str]]:
    if "--" in argv:
        i = argv.index("--")
        return argv[:i], argv[i + 1 :]
    return argv, []


def main(argv: list[str] | None = None) -> int:
    own_argv, sim_args = split_argv(sys.argv[1:] if argv is None else argv)
    args = build_argparser().parse_args(own_argv)
    if args.record_ticks is None:
        args.record_ticks = max(1, round(args.record_seconds / PHYSICS_DT))
    if args.record_ticks < 1:
        print("record_entry: --record-ticks must be >= 1", file=sys.stderr)
        return 2
    if args.physx_threads is not None and args.physx_threads < 0:
        print("record_entry: --physx-threads must be >= 0", file=sys.stderr)
        return 2
    if args.replay_master_physx is not None:
        try:
            if not isinstance(json.loads(args.replay_master_physx), dict):
                raise ValueError("not an object")
        except ValueError as exc:
            print(f"record_entry: --replay-master-physx is not a JSON object: {exc}", file=sys.stderr)
            return 2
    if "--udp" not in sim_args:
        print("record_entry: the simulation must run with --udp (nothing to record otherwise)", file=sys.stderr)
        return 2

    app_dir = Path(args.app_dir).resolve()
    sim_path = app_dir / "simulation.py"
    if not sim_path.is_file():
        print(f"record_entry: {sim_path} not found", file=sys.stderr)
        return 3
    sys.path.insert(0, str(app_dir))

    replay_targets = None
    if args.replay_gripper:
        master = rbylog.read(args.replay_gripper)
        replay_targets = {
            r.tick: r.payload for r in master.records() if r.direction == Direction.GRIPPER_TARGET
        }

    import rby1_udp_bridge

    header = build_header(
        "replay-plant" if args.replay_of else "record", args, sim_args, app_dir, codec_module_file(rby1_udp_bridge)
    )
    writer = rbylog.RbylogWriter(header)
    recorder = TickRecorder(writer, Path(args.out), args.record_ticks, args.strict_start)
    install_recording_hooks(recorder, replay_targets, args.strict_start, args.resend_ms / 1000.0)
    profile = physx_profile(args)
    if not profile.is_default:
        applied: dict[str, Any] = {}
        writer.header["physx_applied"] = applied  # filled in when World is built, long before the log is written
        install_physx_profile(profile, applied)

    # Best effort: keep what was recorded if the container is stopped early, and end with the signal's code.
    def on_stop_signal(signum, _frame):
        recorder.finish(complete=False)
        os._exit(128 + signum)

    signal.signal(signal.SIGTERM, on_stop_signal)
    # Ctrl-C too, once Kit runs: SimulationApp's own SIGINT handler would end the process with 0 and no log. The
    # plant's loop is the image's, so there is no flag to poll: the handler writes the log itself. A plant that
    # installs INT and TERM handlers of its own after Kit starts (P1 and later sources, StopRequest) replaces both
    # of these and ends through its close path, where Kit's close() ends the process before the log is written.
    kit_signals.after_kit_starts(lambda: signal.signal(signal.SIGINT, on_stop_signal))
    if args.stop_on_signal:
        signal.signal(signal.SIGUSR1, lambda _signum, _frame: recorder.request_stop())
    if args.pid_file:
        Path(args.pid_file).parent.mkdir(parents=True, exist_ok=True)
        Path(args.pid_file).write_text(f"{os.getpid()}\n")

    log(
        f"window={args.record_ticks} ticks strict_start={args.strict_start} stop_on_signal={args.stop_on_signal} "
        f"out={args.out}"
    )
    log("header " + json.dumps({k: header[k] for k in ("model", "physics_device", "gripper", "image", "physx")}))
    sys.argv = [str(sim_path), *sim_args]
    runpy.run_path(str(sim_path), run_name="__main__")
    recorder.finish(complete=False)
    if not recorder.complete:
        # DEC-08: the plant stopped before the window was full; a caller must not take the log as a golden.
        print("record_entry: the simulation ended before the window was complete", file=sys.stderr)
        return 5
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except SystemExit:
        raise
    except Exception as exc:  # DEC-08: an unexpected failure is an internal error, not exit 1
        import traceback

        traceback.print_exc()
        print(f"record_entry: internal error: {exc!r}", file=sys.stderr)
        sys.exit(70)
