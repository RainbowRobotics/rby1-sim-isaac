# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The resolved run configuration: defaults < profile < legacy environment < command line.

:func:`resolve_config` runs once at the entry point, before ``SimulationApp``, and returns a frozen
:class:`ResolvedConfig` that is passed down; nothing below the entry point reads the environment
for these settings. Every value remembers its source, which ``--print-config`` writes next to it.

Exit codes (DEC-08) follow the reader steps of docs/profile-schema.md: an unreadable or invalid
profile or environment value exits 3, an invalid flag 2, a setting this release cannot honour or
a robot other than the image's 4.
"""
from __future__ import annotations

import argparse
import enum
import os
import sys
from collections.abc import Callable, Collection, Iterable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from types import MappingProxyType

from rby1_sim.common.errors import ConfigError, UsageError
from rby1_sim.common.sdk_address import DEFAULT_SDK_HOST, parse_sdk_host
from rby1_sim.common.session_files import POSE_STREAM_PORT
from rby1_sim.config import flags, legacy_env, schema
from rby1_sim.models import control as control_json
from rby1_sim.models import registry

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10
    import tomli as tomllib

# Run option defaults (not profile keys); the same values as rby1_sim.common.constants.
DEFAULT_STATE_IP = "127.0.0.1"
DEFAULT_GRIPPER_STATE_HOST = "127.0.0.1"
# Render rate with the GUI when engine.render_hz is not set (headless: 0, never).
GUI_RENDER_HZ = 30.0


class SourceKind(enum.Enum):
    DEFAULT = "default"
    IMAGE = "default (image)"
    PROFILE = "profile"
    ENV = "env"
    CLI = "cli"
    # The rby1-sim command: the robot of release.toml's default image, and settings the host forces.
    RELEASE = "default (release.toml)"
    HOST = "forced by the host"


@dataclass(frozen=True)
class Source:
    kind: SourceKind
    detail: str = ""

    @property
    def label(self) -> str:
        """``default``, ``profile``, ``env RBY1_REALTIME``, ``cli --headless`` (the --print-config comment)."""
        with_detail = (SourceKind.ENV, SourceKind.CLI, SourceKind.HOST)
        return f"{self.kind.value} {self.detail}" if self.kind in with_detail and self.detail else self.kind.value


_DEFAULT = Source(SourceKind.DEFAULT)


@dataclass(frozen=True)
class RobotSettings:
    model: registry.ModelId

    @property
    def legacy_key(self) -> str:
        """The model key the Isaac task takes (``a``, ``m``, ``m_v1.3``)."""
        return registry.legacy_key(self.model)


@dataclass(frozen=True)
class EngineSettings:
    name: str
    physics_device: str
    headless: bool
    render_hz: float
    realtime: bool
    kit_args: tuple[str, ...]


@dataclass(frozen=True)
class LinkSettings:
    state_port: int
    cmd_port: int
    inline_recv: bool
    plant_protocol: str = "auto"  # "auto"/"torque": plant protocol v1 (P3.01); "legacy" is refused (P3.03)
    core_restart_ok: bool = True  # torque mode: wait for a new Core when Core is lost instead of exiting 5


@dataclass(frozen=True)
class CoreSettings:
    grpc_address: str
    reset_settle_s: float
    allow_shared_host: bool
    sdk_port: int = 50051
    # Canonical form (rby1_sim.common.sdk_address).
    sdk_host: str = DEFAULT_SDK_HOST


@dataclass(frozen=True)
class GripperSettings:
    enabled: bool
    name: str
    bridge: bool
    cmd_port: int
    state_port: int
    # gripper.dir (P3.12b): an extra directory of user gripper folders; None searches only the other places.
    dir: str | None = None


@dataclass(frozen=True)
class DebugSettings:
    timing_log: bool


@dataclass(frozen=True)
class Profile:
    """The resolved profile; keys the entry point cannot honour were checked to be unset (availability)."""

    robot: RobotSettings
    engine: EngineSettings
    link: LinkSettings
    core: CoreSettings
    gripper: GripperSettings
    debug: DebugSettings


@dataclass(frozen=True)
class RunOptions:
    """Settings of the P1 entry point that are not profile keys (docs/profile-schema.md, Command-line flags)."""

    udp: bool
    state_ip: str
    gripper_state_host: str
    # P5.01, experimental until the renderer split (P5.03) settles the physics process: step physics in its own
    # 2 ms owner thread, optionally on SCHED_FIFO, and publish the pose stream ("off", or HOST:PORT; None: default).
    physics_thread: bool = False
    fifo_priority: int = 0
    pose_stream: str | None = None
    # P5.03, options of `rby1-sim run` only: draw the scene in a renderer container of the session (implies
    # physics_thread), and keep the session when that renderer ends.
    split_renderer: bool = False
    keep_running_without_viewer: bool = False
    # P5.07, experimental host-engine path (Isaac Sim from pip, Core in a container): the plant then runs outside
    # the engine image, so the image's fixed locations become options. None keeps the image behaviour.
    # cmd_bind: the address the command port binds (None: 127.0.0.1 when state_ip is loopback, else 0.0.0.0).
    cmd_bind: str | None = None
    # core_dir: a copy of Core's install (sim/control, models/) instead of the image's /opt/rby1/core/app.
    core_dir: Path | None = None
    # run_dir: where the plant writes its run files (reset marker, physics.json, pose layout) instead of
    # /tmp/rby1-sim, which on a host other plants may share.
    run_dir: Path | None = None


@dataclass(frozen=True)
class ResolvedConfig:
    profile: Profile
    run: RunOptions
    # Dotted key (profile keys, and "run.<option>") -> where its value came from.
    sources: Mapping[str, Source]
    profile_path: Path | None = None
    # Merge patches over the image's control JSON, in precedence order (docs/profile-schema.md, Precedence);
    # checked by step 9. Pass them to control.load_control, which applies them and hashes the result.
    control_overrides: tuple[control_json.ControlOverride, ...] = ()

    @property
    def sim_gripper_enabled(self) -> bool:
        """The gripper bridge runs only for a loaded gripper."""
        return self.profile.gripper.enabled and self.profile.gripper.bridge


def add_entry_flags(parser: argparse.ArgumentParser) -> None:
    """The profile flags plus the entry point's own options (``--udp``, ``--state-ip``, ``--gripper-state-ip`` and
    the physics thread options of :func:`add_physics_thread_flags`)."""
    flags.add_profile_flags(parser)
    parser.add_argument("--udp", action="store_true", help="Enable the rby1-sdk UDP bridge (run with a Core)")
    parser.add_argument("--state-ip", default=None, metavar="IP",
                        help="Target IP for RobotState transmission (default 127.0.0.1)")
    parser.add_argument("--gripper-state-ip", default=None, metavar="IP",
                        help="IP for sending gripper state (default 127.0.0.1, or RBY1_SIM_GRIPPER_HOST)")
    add_physics_thread_flags(parser)
    parser.add_argument("--pose-stream", default=None, metavar="HOST:PORT",
                        help="With --physics-thread: where to send the pose stream (default "
                             f"127.0.0.1:{POSE_STREAM_PORT}), or 'off'")
    add_host_plant_flags(parser)


def add_host_plant_flags(parser: argparse.ArgumentParser) -> None:
    """``--cmd-bind``, ``--core-dir`` and ``--run-dir``: a plant outside the engine image (P5.07, experimental)."""
    parser.add_argument("--cmd-bind", default=None, metavar="IP", type=_ipv4_address,
                        help="Address the command port binds (default 127.0.0.1 when --state-ip is a loopback "
                             "address, else 0.0.0.0); a host plant binds its Docker bridge address")
    parser.add_argument("--core-dir", default=None, metavar="DIR", type=_existing_directory,
                        help=f"Core's install directory with sim/control and models/ (default "
                             f"{control_json.IMAGE_EXE_DIR}, the engine image's)")
    parser.add_argument("--run-dir", default=None, metavar="DIR", type=Path,
                        help="Directory of the plant's run files: reset marker, physics.json, pose layout "
                             "(default /tmp/rby1-sim)")


def add_physics_thread_flags(parser: argparse.ArgumentParser) -> None:
    """``--physics-thread`` and ``--fifo-priority``: shared by the entry point and ``rby1-sim run`` (P5.01)."""
    parser.add_argument("--physics-thread", action="store_true", default=False,
                        help="Experimental: step physics in a dedicated 2 ms thread instead of the Isaac Sim main "
                             "loop (the renderer split of a later release builds on it)")
    parser.add_argument("--fifo-priority", type=_fifo_priority, default=0, metavar="N",
                        help="Not recommended (DEC-92): with --physics-thread, run that thread on SCHED_FIFO "
                             "priority N (1-99). It can keep the CPU from the PhysX worker it waits for: stalls "
                             "of up to 282 ms were measured, and none on the normal scheduler. When the host refuses "
                             "the priority, a warning is printed and the thread runs without it (default 0 = off)")


def add_renderer_flags(parser: argparse.ArgumentParser) -> None:
    """``--split-renderer`` and ``--keep-running-without-viewer``: options of ``rby1-sim run`` (P5.03)."""
    parser.add_argument("--split-renderer", action="store_true", default=False,
                        help="Experimental: draw the scene in a renderer container of the session, apart from "
                             "physics (implies --physics-thread); with --headless it renders off screen")
    parser.add_argument("--keep-running-without-viewer", action="store_true", default=False,
                        help="With --split-renderer: keep the session (physics and Core) running when the renderer "
                             "ends, for example when its window is closed (default: the session ends with it)")


def _ipv4_address(text: str) -> str:
    import ipaddress

    try:
        return str(ipaddress.IPv4Address(text))
    except ValueError:
        raise argparse.ArgumentTypeError(f"{text!r} is not an IPv4 address") from None


def _existing_directory(text: str) -> Path:
    path = Path(text).expanduser()
    if not path.is_dir():
        raise argparse.ArgumentTypeError(f"{text!r} is not a directory")
    return path.absolute()


def _fifo_priority(text: str) -> int:
    try:
        value = int(text)
    except ValueError:
        value = -1
    if not 0 <= value <= 99:
        raise argparse.ArgumentTypeError(f"{text!r} is not a FIFO priority from 0 (off) to 99")
    return value


def build_entry_parser(description: str) -> argparse.ArgumentParser:
    parser = flags.strict_parser(description)
    add_entry_flags(parser)
    return parser


def _stderr_warn(message: str) -> None:
    print(f"[Simulation] {message}", file=sys.stderr)


def profile_path(reference: str, environ: Mapping[str, str]) -> Path:
    """``--profile`` value -> file. A bare name (no '/', no '.toml') is a profile in the user config directory."""
    if "/" not in reference and not reference.endswith(".toml"):
        config_home = environ.get("XDG_CONFIG_HOME") or os.path.join(environ.get("HOME", "~"), ".config")
        return Path(config_home).expanduser() / "rby1-sim" / "profiles" / f"{reference}.toml"
    return Path(reference).expanduser()


def load_profile(path: Path) -> dict[str, object]:
    """Steps 1 to 4: read and validate a profile file; its values as ``{dotted key: value}``."""
    try:
        text = path.read_bytes().decode("utf-8")
    except FileNotFoundError:
        raise ConfigError(f"profile {path} not found") from None
    except (OSError, UnicodeDecodeError) as error:
        raise ConfigError(f"profile {path} cannot be read: {error}") from None
    try:
        document = tomllib.loads(text)
    except tomllib.TOMLDecodeError as error:
        raise ConfigError(f"profile {path} is not valid TOML: {error}") from None
    return schema.validate_document(document, str(path))


def resolve_config(
    namespace: argparse.Namespace,
    environ: Mapping[str, str],
    *,
    warn: Callable[[str], None] = _stderr_warn,
    honoured: Collection[schema.Needs] = schema.P1_HONOURED,
) -> ResolvedConfig:
    """The effective settings of a run from the parsed flags (a parser with :func:`add_entry_flags`) and env.

    ``honoured`` is what the entry point and its Core image implement (step 7); a key that needs more
    exits 4 unless it keeps its default.
    """
    explicit: dict[str, object] = {}
    sources: dict[str, Source] = {}

    path = profile_path(namespace.profile, environ) if namespace.profile else None
    profile_values = load_profile(path) if path is not None else {}
    robot_of_profile = profile_robot(profile_values)
    for key, value in profile_values.items():
        if not key.startswith("robot."):
            explicit[key], sources[key] = value, Source(SourceKind.PROFILE, str(path))

    run_values: dict[str, object] = {}
    for key, (value, variable) in legacy_env.read_legacy_env(environ, warn).items():
        target = run_values if key == legacy_env.GRIPPER_STATE_HOST else explicit
        target[key], sources[_source_key(key)] = value, Source(SourceKind.ENV, variable)

    cli = flags.cli_values(namespace)
    cli_robot = cli.pop(flags.ROBOT, None)
    cli_overrides: list[control_json.ControlOverride] = []
    if flags.CONTROL_OVERRIDES in cli:
        raw, flag = cli.pop(flags.CONTROL_OVERRIDES)
        cli_overrides = _parse_control_overrides(raw, cli.get("protection.enabled"))
        cli[schema.CONTROL_OVERRIDE] = ([layer.patch for layer in cli_overrides], flag)
    for key, (value, flag) in cli.items():
        explicit[key], sources[key] = value, Source(SourceKind.CLI, flag)

    _check_ports(explicit, sources)
    schema.check_availability(explicit, lambda key: sources[key].label, honoured)

    robot, robot_source = _select_robot(cli_robot, robot_of_profile, path, environ)
    sources["robot.model"] = sources["robot.version"] = robot_source

    no_protection = sources.get("protection.enabled", _DEFAULT).kind is SourceKind.CLI
    control_overrides = _control_layers(profile_values, path, cli_overrides, no_protection)
    check_control_overrides(control_overrides, robot)

    def setting(key: str, derived: object = None) -> object:
        if key in explicit:
            return explicit[key]
        sources[key] = _DEFAULT
        default = schema.KEY_BY_NAME[key].default
        return derived if default is schema.DERIVED else default

    headless = bool(setting("engine.headless"))
    engine = EngineSettings(
        name=str(setting("engine.name")),
        physics_device=str(setting("engine.physics_device")),
        headless=headless,
        render_hz=float(setting("engine.render_hz", 0.0 if headless else GUI_RENDER_HZ)),
        realtime=bool(setting("engine.realtime", namespace.udp)),
        kit_args=tuple(setting("engine.kit_args")),
    )
    profile = Profile(
        robot=RobotSettings(robot),
        engine=engine,
        link=LinkSettings(
            state_port=int(setting("link.state_port")),
            cmd_port=int(setting("link.cmd_port")),
            inline_recv=bool(setting("link.inline_recv")),
            plant_protocol=str(setting("link.plant_protocol")),
            core_restart_ok=bool(setting("link.core_restart_ok")),
        ),
        core=CoreSettings(
            grpc_address=str(setting("core.grpc_address")),
            reset_settle_s=float(setting("core.reset_settle_s")),
            allow_shared_host=bool(setting("core.allow_shared_host")),
            sdk_port=int(setting("core.sdk_port")),
            sdk_host=parse_sdk_host(str(setting("core.sdk_host"))),
        ),
        gripper=GripperSettings(
            enabled=bool(setting("gripper.enabled")),
            name=str(setting("gripper.name")),
            bridge=bool(setting("gripper.bridge")),
            cmd_port=int(setting("gripper.cmd_port")),
            state_port=int(setting("gripper.state_port")),
            dir=_gripper_dir(setting("gripper.dir"), sources.get("gripper.dir", _DEFAULT), path),
        ),
        debug=DebugSettings(timing_log=bool(setting("debug.timing_log"))),
    )
    run = _run_options(namespace, run_values, sources)
    return ResolvedConfig(profile=profile, run=run, sources=MappingProxyType(sources), profile_path=path,
                          control_overrides=control_overrides)


def _optional_text(value: object) -> str | None:
    return None if value is None else str(value)


def _gripper_dir(value: object, source: Source, profile_file: Path | None) -> str | None:
    """A relative ``gripper.dir`` of a profile names a folder next to the profile, not one under the caller's cwd,
    so a profile and its grippers can be moved together (profile-schema.md)."""
    if value is None:
        return None
    directory = Path(str(value)).expanduser()
    if source.kind is SourceKind.PROFILE and profile_file is not None and not directory.is_absolute():
        directory = profile_file.expanduser().absolute().parent / directory
    return str(directory)


def _source_key(key: str) -> str:
    return f"run.{key}" if key == legacy_env.GRIPPER_STATE_HOST else key


def profile_robot(values: Mapping[str, object]) -> str | None:
    """The profile's robot as a model name for the registry (``m`` or ``m_1.3``)."""
    model = values.get("robot.model")
    if model is None:
        return None
    version = values.get("robot.version")
    return f"{model}_{version}" if version is not None else str(model)


def _select_robot(
    cli_robot: tuple[object, str] | None, robot_of_profile: str | None, path: Path | None, environ: Mapping[str, str]
) -> tuple[registry.ModelId, Source]:
    """Step 8: --model over the profile over the image's model; a robot other than the image's exits 4."""
    if cli_robot is not None:
        name, flag = cli_robot
        return registry.select_model(str(name), environ), Source(SourceKind.CLI, flag)
    if robot_of_profile is not None:
        model = registry.select_model(robot_of_profile, environ, requested_by=f"{path}: robot", remedy="change [robot]")
        return model, Source(SourceKind.PROFILE, str(path))
    image_model = registry.model_from_image_env(environ)
    if image_model is not None:
        return image_model, Source(SourceKind.IMAGE)
    return registry.DEFAULT_MODEL, _DEFAULT


def _parse_control_overrides(
    raw: list[str], no_protection: tuple[object, str] | None
) -> list[control_json.ControlOverride]:
    """Each --control-override is a JSON object, parsed by Core's strict rules (else exit 3); it may not switch
    protection back on with --no-protection (exit 2)."""
    layers = []
    for index, text in enumerate(raw, start=1):
        source = "--control-override" + (f" #{index}" if len(raw) > 1 else "")
        try:
            patch = control_json.loads_strict(text, source)
        except control_json.ControlJsonError as error:
            raise ConfigError(f"--control-override {text!r}: not valid JSON: {error.finding.message}") from None
        if not isinstance(patch, dict):
            raise ConfigError(f"--control-override {text!r}: must be a JSON object")
        layers.append(control_json.ControlOverride(source=source, patch=patch, text=text))
    if no_protection is not None and any(
        isinstance(layer.patch.get("protection"), dict) and layer.patch["protection"].get("enabled") is True
        for layer in layers
    ):
        raise UsageError("--no-protection and a --control-override that sets protection.enabled = true contradict")
    return layers


def _control_layers(
    profile_values: Mapping[str, object],
    path: Path | None,
    cli_overrides: list[control_json.ControlOverride],
    no_protection: bool,
) -> tuple[control_json.ControlOverride, ...]:
    """The control JSON merge patches in precedence order: profile [control_override], profile [protection],
    each --control-override, --no-protection (docs/profile-schema.md). The PROTECTION wrapper variable (P3.13)
    joins after the profile once the wrappers pass it."""
    layers = []
    if schema.CONTROL_OVERRIDE in profile_values:
        layers.append(control_json.ControlOverride(source=f"{path}: [control_override]",
                                                   patch=profile_values[schema.CONTROL_OVERRIDE], public_only=True))
    protection: dict[str, object] = {}
    if "protection.enabled" in profile_values:
        protection["protection"] = {"enabled": profile_values["protection.enabled"]}
    joints = profile_values.get(schema.PROTECTION_JOINTS)
    if joints:
        protection["joints"] = {joint: {"protection": {"enabled": enabled}} for joint, enabled in joints.items()}
    if protection:
        layers.append(control_json.ControlOverride(source=f"{path}: [protection]", patch=protection))
    layers.extend(cli_overrides)
    if no_protection:
        layers.append(control_json.ControlOverride(source="--no-protection", patch={"protection": {"enabled": False}}))
    return tuple(layers)


def check_control_overrides(
    layers: tuple[control_json.ControlOverride, ...],
    model: registry.ModelId,
    control_dir: Path | None = None,
) -> None:
    """Step 9: each layer against the control JSON schema, on the patch alone (exit 3, every error at once).

    Profile ``[control_override]`` may set public keys only (DEC-40); ``--control-override`` follows Core, which
    accepts any schema key (P6.03 restarts Core with identified overrides that carry ``provenance``).

    Uses the schema installed in the image (``control_dir``, default the image's) and otherwise the vendored
    snapshot, so a host without an image checks too. Whatever needs the image's document (deleted required
    keys, protection of joints without a protection model) is checked when the document is loaded.
    """
    if not layers:
        return
    directory = control_dir if control_dir is not None else control_json.image_control_dir()
    contract = control_json.ControlSchema.for_control_dir(directory)
    joint_names = control_json.ControlModel.of(model).joint_names
    errors = [f"{layer.source}: {_dotted(finding.pointer)}: {finding.message}"
              for layer in layers
              for finding in contract.patch_findings(layer.patch, joint_names, public_only=layer.public_only)]
    if errors:
        count = f"{len(errors)} error{'s' if len(errors) != 1 else ''}"
        raise ConfigError(f"invalid control JSON override ({count}):\n" + "\n".join(f"  {e}" for e in errors))


def _dotted(pointer: str) -> str:
    """``/observation/current`` -> ``observation.current`` (profile key spelling)."""
    return ".".join(part.replace("~1", "/").replace("~0", "~") for part in pointer.split("/")[1:]) or "(the patch)"



def _check_ports(explicit: Mapping[str, object], sources: Mapping[str, Source]) -> None:
    """Rules outside the schema on the merged values: each port pair must differ.

    A conflict that a flag takes part in is a usage error (2), else a configuration error (3).
    """
    merged = {first: explicit.get(first, schema.KEY_BY_NAME[first].default) for pair in schema.PORT_PAIRS
              for first in pair}
    for first, second in schema.port_conflicts(merged):
        if first not in explicit and second not in explicit:
            continue
        labels = [sources[key].label if key in sources else "default" for key in (first, second)]
        message = f"{first} ({labels[0]}) and {second} ({labels[1]}) are both {merged[first]}; they must differ"
        involved = [sources.get(key) for key in (first, second)]
        if any(source is not None and source.kind is SourceKind.CLI for source in involved):
            raise UsageError(message)
        raise ConfigError(message)


def _run_options(
    namespace: argparse.Namespace, env_run: Mapping[str, object], sources: dict[str, Source]
) -> RunOptions:
    sources["run.udp"] = Source(SourceKind.CLI, "--udp") if namespace.udp else _DEFAULT
    if namespace.state_ip is not None:
        sources["run.state_ip"] = Source(SourceKind.CLI, "--state-ip")
    else:
        sources["run.state_ip"] = _DEFAULT
    if namespace.gripper_state_ip is not None:
        gripper_state_host = namespace.gripper_state_ip
        sources["run.gripper_state_host"] = Source(SourceKind.CLI, "--gripper-state-ip")
    elif legacy_env.GRIPPER_STATE_HOST in env_run:
        gripper_state_host = str(env_run[legacy_env.GRIPPER_STATE_HOST])
    else:
        gripper_state_host = DEFAULT_GRIPPER_STATE_HOST
        sources["run.gripper_state_host"] = _DEFAULT
    split_renderer = bool(getattr(namespace, "split_renderer", False))
    keep_running = bool(getattr(namespace, "keep_running_without_viewer", False))
    if keep_running and not split_renderer:
        raise UsageError("--keep-running-without-viewer needs --split-renderer: without a renderer container the "
                         "window belongs to the physics process, and closing it ends the session")
    asked_for_thread = bool(getattr(namespace, "physics_thread", False))
    # The renderer draws from the physics thread's pose stream, so it brings the thread along.
    physics_thread = asked_for_thread or split_renderer
    fifo_priority = int(getattr(namespace, "fifo_priority", 0) or 0)
    pose_stream = getattr(namespace, "pose_stream", None)
    if (fifo_priority or pose_stream is not None) and not physics_thread:
        given = "--fifo-priority" if fifo_priority else "--pose-stream"
        raise UsageError(f"{given} needs --physics-thread: the default loop has no physics thread")
    for option, given in (("fifo_priority", bool(fifo_priority)), ("pose_stream", pose_stream is not None),
                          ("split_renderer", split_renderer), ("keep_running_without_viewer", keep_running)):
        flag = "--" + option.replace("_", "-")
        sources[f"run.{option}"] = Source(SourceKind.CLI, flag) if given else _DEFAULT
    sources["run.physics_thread"] = (Source(SourceKind.CLI, "--physics-thread") if asked_for_thread else
                                     Source(SourceKind.CLI, "--split-renderer") if split_renderer else _DEFAULT)
    # getattr: the rby1-sim command's parsers have no host plant flags; its sessions run the plant in the image.
    host_plant = {option: getattr(namespace, option, None) for option in ("cmd_bind", "core_dir", "run_dir")}
    for option, value in host_plant.items():
        sources[f"run.{option}"] = (Source(SourceKind.CLI, "--" + option.replace("_", "-")) if value is not None
                                    else _DEFAULT)
    return RunOptions(
        udp=bool(namespace.udp),
        state_ip=namespace.state_ip if namespace.state_ip is not None else DEFAULT_STATE_IP,
        gripper_state_host=gripper_state_host,
        physics_thread=physics_thread,
        fifo_priority=fifo_priority,
        pose_stream=pose_stream,
        split_renderer=split_renderer,
        keep_running_without_viewer=keep_running,
        **host_plant,
    )


# --- --print-config ------------------------------------------------------------------------------------------------


def _toml_value(value: object) -> str:
    match value:
        case bool():
            return "true" if value else "false"
        case int():
            return str(value)
        case float():
            return repr(value)
        case str():
            return _toml_string(value)
        case tuple() | list():
            return "[" + ", ".join(_toml_value(item) for item in value) + "]"
    raise TypeError(f"no TOML form for {value!r}")


# Escapes of a TOML basic string; other control characters (and DEL) become \\uXXXX. Everything else is written
# as is: TOML files are UTF-8, and json.dumps would write characters above U+FFFF as surrogate pairs, which
# TOML forbids.
_TOML_ESCAPES = {'"': '\\"', "\\": "\\\\", "\b": "\\b", "\t": "\\t", "\n": "\\n", "\f": "\\f", "\r": "\\r"}


def _toml_string(text: str) -> str:
    def escaped(char: str) -> str:
        if char in _TOML_ESCAPES:
            return _TOML_ESCAPES[char]
        return f"\\u{ord(char):04X}" if ord(char) < 0x20 or char == "\x7f" else char

    return '"' + "".join(escaped(char) for char in text) + '"'


def _profile_value(profile: Profile, key: str) -> object:
    section, name = key.split(".")
    if section == "robot":
        return profile.robot.model.robot if name == "model" else profile.robot.model.version
    return getattr(getattr(profile, section), name)


def render_toml(config: ResolvedConfig) -> str:
    """The effective profile as TOML, each value with its source; a valid profile that reproduces the settings.

    Only keys this release honours are written, so the output passes the availability rules. A key whose
    value is a derived default (render_hz from headless, realtime from --udp, the robot from the image) is
    written as a comment: as a value it would stop following its rule when the output is reused, for
    example 30 Hz rendering in a later headless run.
    """
    lines = [
        "# Effective settings (--print-config). Use this file as a profile: --profile FILE.",
        f'schema_version = "{schema.version_for(spec.key for spec in schema.available_keys())}"',
    ]
    section = None
    for spec in schema.available_keys():
        raw = _profile_value(config.profile, spec.key)
        if raw is None:  # TOML has no null: an unset optional key (gripper.dir) is simply absent
            continue
        if spec.section != section:
            section = spec.section
            lines += ["", f"[{section}]"]
        value = _toml_value(raw)
        source = config.sources[spec.key]
        if spec.default is schema.DERIVED and source.kind in (SourceKind.DEFAULT, SourceKind.IMAGE):
            lines.append(f"# {spec.name} = {value}  # {source.label}: {spec.derivation}")
        else:
            lines.append(f"{spec.name} = {value}  # {source.label}")
    return "\n".join(lines) + "\n"


def render_profile_values(config: ResolvedConfig, keys: Iterable[str], header: Sequence[str],
                          replace: Mapping[str, object] | None = None) -> str:
    """A profile (TOML) that sets every key of ``keys`` explicitly, in schema order; ``replace`` changes values.

    Unlike :func:`render_toml` it writes derived defaults as values too: the file hands a resolved setting to
    another process (the plant in a session container), which must not derive it again under other rules.
    """
    wanted, replace = set(keys), replace or {}
    lines = [*(f"# {line}" for line in header), f'schema_version = "{schema.version_for(wanted)}"']
    section = None
    for spec in schema.KEYS:
        if spec.key not in wanted:
            continue
        if spec.section != section:
            section = spec.section
            lines += ["", f"[{section}]"]
        value = replace[spec.key] if spec.key in replace else _profile_value(config.profile, spec.key)
        lines.append(f"{spec.name} = {_toml_value(value)}")
    return "\n".join(lines) + "\n"


def describe_run_options(config: ResolvedConfig) -> str:
    """The non-profile settings for --print-config's stderr report."""
    run, sources = config.run, config.sources
    return (f"not in the profile: udp = {str(run.udp).lower()} ({sources['run.udp'].label}), "
            f"state_ip = {run.state_ip} ({sources['run.state_ip'].label}), "
            f"gripper_state_host = {run.gripper_state_host} ({sources['run.gripper_state_host'].label})"
            + (f", physics_thread = true, fifo_priority = {run.fifo_priority}, "
               f"pose_stream = {run.pose_stream or 'default'}" if run.physics_thread else "")
            + "".join(f", {option} = {value}" for option in ("cmd_bind", "core_dir", "run_dir")
                      if (value := getattr(run, option)) is not None))

