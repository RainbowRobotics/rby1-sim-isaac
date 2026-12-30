# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``rby1-sim``: the host command that starts, checks and stops simulator sessions (docs/cli.md).

This module is the argument contract and the dispatch; :mod:`rby1_sim.cli.session` resolves the settings,
:mod:`rby1_sim.cli.isolation` turns them into an isolated session, :mod:`rby1_sim.cli.runner` runs it and
:mod:`rby1_sim.cli.docker` is the only subprocess (besides ``xauth``). Commands whose behaviour belongs to a later
plan stage parse their final arguments now and exit 4 naming that stage, the availability rule of
docs/profile-schema.md applied to whole commands.
"""
from __future__ import annotations

import argparse
import dataclasses
import difflib
import json
import os
import sys
import traceback
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import TextIO

import rby1_sim
from rby1_sim import release as release_pins
from rby1_sim.cli import core_restart, docker, doctor, host, image_check, isolation, reset, runner, session, sessions
from rby1_sim.common.compile_wait import MAX_READY_WAIT_S
from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError, SimError
from rby1_sim.common.paths import SRC_DIR
from rby1_sim.config import flags
from rby1_sim.config import profile as run_profile
from rby1_sim.image import labels as L
from rby1_sim.image.docker import DockerCommandLine, DockerImages

PROG = "rby1-sim"
MESSAGE_PREFIX = f"[{PROG}]"
RELEASE_DEFAULT_HELP = "the default image of release.toml"


class NotInThisRelease(MismatchError):
    """A command or option whose behaviour a later plan stage brings (exit 4, like a profile key of a later stage)."""

    def __init__(self, what: str, stage: str, hint: str = ""):
        super().__init__(f"{what} is not in this release yet (plan stage {stage}){f'; {hint}' if hint else ''}")
        self.stage = stage


@dataclass(frozen=True)
class Context:
    """What a command may touch on the host; tests replace every part."""

    environ: Mapping[str, str]
    platform: str
    stdout: TextIO
    stderr: TextIO
    load_release: Callable[[], release_pins.Release]
    docker: docker.DockerCli = field(default_factory=docker.DockerCli)
    images: DockerImages = field(default_factory=DockerCommandLine)
    # The host parts of a session other than docker (signals, clock, /proc, xauth); None = the real host.
    machine: runner.Machine | None = None
    # What stop, status and reset touch besides docker (process checks, signals, clock); None = the real host.
    ops: sessions.OpsHost | None = None
    # What doctor reads (host programs, disk, /proc, files); None = the real host.
    doctor_host: doctor.DoctorHost | None = None
    # What `run` starts in the session once it is ready (docker/run.sh: the demo trajectory); None = nothing.
    companion: runner.Companion | None = None

    def notice(self, message: str) -> None:
        print(f"{MESSAGE_PREFIX} NOTICE: {message}", file=self.stderr)

    def warn(self, message: str) -> None:
        print(f"{MESSAGE_PREFIX} {message}", file=self.stderr)

    def print_json(self, document: object) -> None:
        json.dump(document, self.stdout, indent=2)
        self.stdout.write("\n")

    def session_ops(self) -> sessions.OpsHost:
        return self.ops or sessions.OpsHost(environ=self.environ, docker=self.docker)


def host_context() -> Context:
    """The context of the real host, for the entry points."""
    return Context(environ=os.environ, platform=sys.platform, stdout=sys.stdout, stderr=sys.stderr,
                   load_release=checkout_release)


def checkout_release() -> release_pins.Release:
    """The pins of the checkout this package runs from (``pip install -e``); a wheel carries none yet (P3.15)."""
    root = Path(SRC_DIR).parent
    try:
        return release_pins.load(root)
    except ConfigError as error:
        raise ConfigError(f"{error}; {PROG} reads release.toml of the checkout it is installed from "
                          "(pip install -e <checkout>)") from None


# --- commands ------------------------------------------------------------------------------------------------------


def _ignore(_: str) -> None:
    pass


def _plan(args: argparse.Namespace, context: Context, release: release_pins.Release | None = None,
          capability: session.CoreCapability | None = None) -> session.SessionPlan:
    """The session plan; ``capability`` is the started image's Core (None: release.toml's Core decides)."""
    release = release or context.load_release()
    plan = session.plan_session(args.command, args, context.environ, release, context.platform, warn=context.warn,
                                honoured=session.honoured_needs(release, capability))
    notice = None if capability is None else session.capability_notice(release, capability)
    return plan if notice is None else dataclasses.replace(plan, notices=(*plan.notices, notice))


def _session_image(args: argparse.Namespace, context: Context,
                   release: release_pins.Release) -> tuple[str | None, Mapping[str, str] | None]:
    """The image the session would start and its labels (None when it is not on this host), for F1 of P3.16: the
    Core keys are judged by that image's Core, not by release.toml's version string.

    The image follows from the robot, never from a Core key, so a first pass that honours every key finds it
    without refusing anything; its warnings are printed only if it fails, the real pass prints them otherwise.
    """
    held: list[str] = []
    try:
        probe = session.plan_session(args.command, args, context.environ, release, context.platform,
                                     warn=held.append, honoured=session.PULL_HONOURED)
    except SimError:
        for message in held:
            context.warn(message)
        raise
    try:
        reference = image_check.run_image_ref(probe, args.image)
    except MismatchError:
        # No image to ask (MuJoCo without --image): the command refuses that at its own step.
        return None, None
    return reference, image_check.local_labels(context.images, reference)


def run_command(args: argparse.Namespace, context: Context) -> int:
    release = context.load_release()
    reference, labels = _session_image(args, context, release)
    # An image that is not here yet is pulled after the license question; until then the Core keys pass, and the
    # pulled image's labels judge them below.
    pending = not args.dry_run and reference is not None and labels is None
    capability = session.PENDING_IMAGE_CORE if pending else session.core_capability(release, reference, labels)
    plan = _plan(args, context, release, capability)
    for notice in plan.notices:
        context.notice(notice)
    consent_file = host.consent_file(context.environ)
    isaac = plan.engine == session.ISAAC_ENGINE
    if args.dry_run:
        launch = isolation.plan_launch(plan, context.environ, image_check.run_image_ref(plan, args.image),
                                       privacy_consent=args.privacy_consent, fault_hold_s=args.fault_hold_s,
                                       ready_timeout=args.ready_timeout,
                                       debug_fault_trigger=args.debug_fault_trigger,
                                       isaac_version=(labels or {}).get(L.ISAAC_VERSION),
                                       session_caches=args.session_caches, cpuset_cpus=args.cpuset_cpus)
        for notice in launch.notices:
            context.notice(notice)
        warned = launch.notices
        if launch.exposure_warning is not None:
            # A run says it itself, once it has checked the address and taken the port.
            context.warn(f"WARNING: {launch.exposure_warning}")
            warned = (*warned, launch.exposure_warning)
        # Only Isaac Sim has the NVIDIA license (DEC-45); null for the other engines.
        eula = ({"accepted": host.eula_accepted(consent_file), "consent_file": str(consent_file)} if isaac
                else None)
        fields = {**launch.plan_fields(), "nvidia_eula": eula}
        planned = dataclasses.replace(plan, notices=(*plan.notices, *warned))
        context.print_json(session.plan_document(planned, rby1_sim.__version__, fields))
        return ExitCode.OK
    # Before the license question: a MuJoCo option on an Isaac session is refused without asking for consent.
    isolation.check_engine_settings(plan, args.fault_hold_s, args.debug_fault_trigger)
    if isaac:
        _require_eula_consent(args.accept_nvidia_eula, consent_file, context)
    checked = image_check.check_run_image(plan, args.image, allow_mismatch=args.allow_mismatch, images=context.images,
                                          docker=context.docker, warn=context.warn)
    if pending:
        plan = _rejudge_core_keys(args, context, release, plan, checked)
    launch = isolation.plan_launch(plan, context.environ, checked.ref, privacy_consent=args.privacy_consent,
                                   fault_hold_s=args.fault_hold_s, ready_timeout=args.ready_timeout,
                                   debug_fault_trigger=args.debug_fault_trigger,
                                   isaac_version=checked.labels.get(L.ISAAC_VERSION),
                                   session_caches=args.session_caches, cpuset_cpus=args.cpuset_cpus)
    for notice in launch.notices:
        context.notice(notice)
    machine = context.machine or runner.Machine(environ=context.environ)
    return runner.SessionRunner(launch, context.docker, machine, out=context.stdout, err=context.stderr,
                                image_info=checked.info, ready_timeout=args.ready_timeout,
                                companion=context.companion).run()


def _rejudge_core_keys(args: argparse.Namespace, context: Context, release: release_pins.Release,
                       plan: session.SessionPlan, checked: image_check.CheckedImage) -> session.SessionPlan:
    """The plan judged again with the labels of the image the check just pulled (exit 4 for a Core key it cannot
    honour); its warnings and notices were printed by the first plan, so only a new notice is."""
    capability = session.core_capability(release, checked.ref, checked.labels)
    final = session.plan_session(args.command, args, context.environ, release, context.platform, warn=_ignore,
                                 honoured=session.honoured_needs(release, capability))
    notice = session.capability_notice(release, capability)
    if notice is not None:
        context.notice(notice)
    return dataclasses.replace(final, notices=plan.notices if notice is None else (*plan.notices, notice))


def _require_eula_consent(accept: bool, consent_file: Path, context: Context) -> None:
    """DEC-45: Isaac Sim starts only after the one-time consent; ACCEPT_EULA in the shell is not consent."""
    if accept:
        host.store_eula_consent(consent_file)
        context.warn(f"stored your acceptance of the {host.EULA_NAME} in {consent_file}")
        return
    if host.eula_accepted(consent_file):
        return
    context.warn(f"Isaac Sim starts only after you accept the {host.EULA_NAME}:")
    context.warn(f"  {host.EULA_URL}")
    context.warn(f"If you accept it, run once with --accept-nvidia-eula (stored in {consent_file}).")
    if context.environ.get("ACCEPT_EULA"):
        context.warn("ACCEPT_EULA in your environment is not taken as consent here (DEC-45).")
    raise ConfigError("no consent to the NVIDIA Isaac Sim license")


def pull_command(args: argparse.Namespace, context: Context) -> int:
    if args.build_local:
        raise NotInThisRelease(f"{PROG} pull --build-local", "P3.06, local overlay build",
                               "pull the published image instead")
    # Only the image matters here: the legacy RBY1_* variables configure a run, not what to pull, and a
    # profile key that this release's run would refuse does not change the image (session.PULL_HONOURED).
    environ = {key: context.environ[key] for key in ("HOME", "XDG_CONFIG_HOME") if key in context.environ}
    plan = session.plan_session(args.command, args, environ, context.load_release(), context.platform,
                                honoured=session.PULL_HONOURED)
    if plan.image is None:
        raise MismatchError(f"release.toml pins no {plan.engine} engine images to pull: {session.MUJOCO_BUILD_HINT}")
    argv = context.docker.pull_argv(plan.image.pinned_ref)
    if args.dry_run:
        context.print_json({
            "format": session.PLAN_FORMAT,
            "format_version": session.PLAN_FORMAT_VERSION,
            "command": "pull",
            "rby1_sim_version": rby1_sim.__version__,
            "robot": {"model": plan.image.robot, "version": plan.image.version},
            "image": session.image_document(plan),
            "docker": argv,
        })
        return ExitCode.OK
    context.docker.pull(plan.image.pinned_ref)
    return ExitCode.OK


def doctor_command(args: argparse.Namespace, context: Context) -> int:
    release = context.load_release()
    plan = _plan(args, context, release, session.core_capability(release, *_session_image(args, context, release)))
    for notice in plan.notices:
        context.notice(notice)
    target = doctor.Target(plan, image_check.run_image_ref(plan, args.image), local_image=args.image is not None,
                           fifo=args.fifo)
    machine = context.doctor_host or doctor.DoctorHost(environ=context.environ, platform=context.platform,
                                                       docker=context.docker, images=context.images)
    checks = doctor.run_checks(machine, target)
    if args.json:
        context.print_json(doctor.document(checks, target, rby1_sim.__version__, context.platform))
    else:
        print(f"{PROG} doctor: can this host run session {plan.session!r} "
              f"({plan.config.profile.robot.model.display_name}, {target.image_ref})?", file=context.stdout)
        for line in doctor.report_lines(checks):
            print(line, file=context.stdout)
    # DEC-08: what doctor finds missing is the host's environment.
    return int(ExitCode.CONFIG if doctor.failed(checks) else ExitCode.OK)


def status_command(args: argparse.Namespace, context: Context) -> int:
    views = sessions.status(context.session_ops(), None if args.session is None else [args.session])
    if args.json:
        context.print_json(sessions.status_document(views))
    elif not views:
        print("no rby1-sim session on this host", file=context.stdout)
    else:
        for line in sessions.status_lines(views):
            print(line, file=context.stdout)
    return ExitCode.OK


def stop_command(args: argparse.Namespace, context: Context) -> int:
    report = sessions.stop_session(context.session_ops(), args.session, say=context.warn)
    if report.before is sessions.SessionState.STOPPED:
        context.warn(f"session {args.session!r} is not running: nothing to stop")
    else:
        context.warn(f"session {args.session!r} stopped ({report.before.value} before: {'; '.join(report.actions)})")
    return ExitCode.OK


def reset_command(args: argparse.Namespace, context: Context) -> int:
    result = reset.reset_session(context.session_ops(), args.session, power_on=args.power_on, timeout_s=args.timeout,
                                 err=context.stderr, say=context.warn)
    for line in reset.describe(result, args.power_on):
        context.warn(line)
    return result.exit_code


def core_restart_command(args: argparse.Namespace, context: Context) -> int:
    overrides = core_restart.parse_overrides(args.control_override or [])
    result = core_restart.restart_core(context.session_ops(), args.session, overrides, timeout_s=args.timeout,
                                       err=context.stderr, say=context.warn)
    # On stdout: a sweep tool (P6.03) reads which control JSON the new Core runs from it.
    print(result.control_line, file=context.stdout, flush=True)
    for line in core_restart.describe(result):
        context.warn(line)
    return ExitCode.OK


# --- argument contract ---------------------------------------------------------------------------------------------


def _session_name(text: str) -> str:
    if session.SESSION_NAME_PATTERN.fullmatch(text) is None:
        raise argparse.ArgumentTypeError(
            f"{text!r} is not a session name: letters, digits, '_', '.', '-', starting with a letter or digit, "
            f"at most {session.SESSION_NAME_MAX_LENGTH} characters")
    return text


def _hold_seconds(text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        value = float("nan")
    if not 0.0 <= value < float("inf"):
        raise argparse.ArgumentTypeError(f"{text!r} is not a time >= 0 s")
    return value


def _cpuset(text: str) -> str:
    try:
        return isolation.cpuset(text)
    except ValueError as error:
        raise argparse.ArgumentTypeError(str(error)) from None


def new_session_name(text: str) -> str:
    """A name ``run`` may create: none that ends in a suffix a renderer session derives its own names with (P5.03)."""
    name = _session_name(text)
    reserved = next((suffix for suffix in isolation.RESERVED_SESSION_SUFFIXES if name.endswith(suffix)), None)
    if reserved is not None:
        raise argparse.ArgumentTypeError(
            f"{text!r} ends in {reserved!r}, which names the renderer container and run volume of a "
            "--split-renderer session; choose another session name")
    return name


def _positive_seconds(text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        value = float("nan")
    if not 0.0 < value < float("inf"):
        raise argparse.ArgumentTypeError(f"{text!r} is not a positive number of seconds")
    return value


class _RefuseFlag(argparse.Action):
    """A flag of another entry point that has a replacement here: exit 2 with the replacement."""

    def __init__(self, option_strings, dest, replacement: str, **kwargs):
        super().__init__(option_strings, dest, nargs=0, help=argparse.SUPPRESS, **kwargs)
        self.replacement = replacement

    def __call__(self, parser, namespace, values, option_string=None):
        parser.error(f"{option_string} is not a {PROG} flag; {self.replacement}")


def _add_session_flag(parser: argparse.ArgumentParser, *, creates: bool = False) -> None:
    # Only the commands that start a session refuse the reserved suffixes: stop, reset and status still reach a
    # session that some earlier version started under such a name.
    parser.add_argument("--session", type=new_session_name if creates else _session_name,
                        default=session.DEFAULT_SESSION, metavar="NAME",
                        help=f"Session name (default {session.DEFAULT_SESSION!r}); its container is "
                             f"{session.SESSION_PREFIX}NAME")


def _add_command(commands, name: str, help_text: str, handler) -> argparse.ArgumentParser:
    parser = commands.add_parser(name, help=help_text, description=help_text, allow_abbrev=False)
    parser.set_defaults(handler=handler)
    return parser


def build_parser() -> argparse.ArgumentParser:
    parser = flags.strict_parser("Start, check and stop RB-Y1 simulator sessions (docs/cli.md).")
    parser.prog = PROG
    parser.add_argument("--version", action="version", version=f"{PROG} {rby1_sim.__version__}")
    commands = parser.add_subparsers(dest="command", metavar="COMMAND", required=True)

    run = _add_command(commands, "run", "Start a simulator session (Core and engine in one container; --engine isaac "
                       "or mujoco)", run_command)
    flags.add_profile_flags(run, print_config=False, model_default=RELEASE_DEFAULT_HELP)
    _add_session_flag(run, creates=True)
    run.add_argument("--dry-run", action="store_true",
                     help="Print the resolved session as JSON (rby1.sim.session-plan) and exit without starting it")
    run.add_argument("--image", metavar="REF", default=None,
                     help="Start this local engine image instead of the one release.toml pins (a build of "
                          "python -m rby1_sim.image build); it must be built for the robot and pass the label check")
    run.add_argument("--allow-mismatch", action="store_true",
                     help="Start the image even when the label check finds problems (for developers)")
    run.add_argument("--accept-nvidia-eula", action="store_true",
                     help=f"Accept the {host.EULA_NAME} and store that, so later runs need no flag")
    run.add_argument("--privacy-consent", action="store_true",
                     help="Opt in to NVIDIA's anonymous usage data collection for this run (off by default; "
                          "PRIVACY_CONSENT in the environment is not consent)")
    run.add_argument("--ready-timeout", type=_positive_seconds, default=runner.DEFAULT_READY_TIMEOUT_S,
                     metavar="SECONDS", help=f"How long the session may take to get ready (default "
                                             f"{runner.DEFAULT_READY_TIMEOUT_S:g}). A first start that compiles GPU "
                                             f"code gets longer while it makes progress, at most "
                                             f"{MAX_READY_WAIT_S:g} s in all")
    run.add_argument("--session-caches", action="store_true",
                     help="Keep the compiled GPU code of Isaac Sim in volumes of this session, instead of the ones "
                          "all sessions of this host share")
    run.add_argument("--cpuset-cpus", type=_cpuset, default=None, metavar="CPUS",
                     help="Pin the session to these CPUs, as docker run --cpuset-cpus does (0-15 or 0,2,4). Isaac Sim "
                          "runs a task thread per CPU: give it 16 or more")
    run.add_argument("--fault-hold-s", type=_hold_seconds, default=None, metavar="SECONDS",
                     help="MuJoCo engine: end the session with exit 5 when a plant FAULT was not reset (rby1-sim "
                          "reset) within this time (default: the FAULT holds until a reset or a stop, as with Isaac)")
    # TEST ONLY, hidden: arm the MuJoCo plant's deterministic FAULT trigger (docker exec <container> touch
    # /tmp/rby1-sim/debug-fault), for session-level FAULT-hold and exit-5 checks. A default run never has it.
    run.add_argument("--debug-fault-trigger", action="store_true", help=argparse.SUPPRESS)
    run_profile.add_physics_thread_flags(run)
    run_profile.add_renderer_flags(run)
    run.add_argument("--print-config", action=_RefuseFlag,
                     replacement=f"{PROG} run --dry-run prints the resolved settings with their sources")
    # rby1-sim always runs with a Core: the P1 entry point's --udp is implied (realtime defaults on).
    run.set_defaults(udp=True, state_ip=None, gripper_state_ip=None)

    doctor_parser = _add_command(commands, "doctor", "Check this host for the session run would start with the "
                                 "same flags", doctor_command)
    flags.add_profile_flags(doctor_parser, print_config=False, model_default=RELEASE_DEFAULT_HELP)
    _add_session_flag(doctor_parser, creates=True)
    doctor_parser.add_argument("--image", metavar="REF", default=None,
                               help="Check this local engine image instead of the one release.toml pins")
    doctor_parser.add_argument("--fifo", action="store_true",
                               help="Also check that a container may use real-time priority (SCHED_FIFO)")
    doctor_parser.add_argument("--json", action="store_true", help="Print the checks as JSON (rby1.sim.doctor)")
    doctor_parser.set_defaults(udp=True, state_ip=None, gripper_state_ip=None)

    pull = _add_command(commands, "pull", "Pull the engine image release.toml pins for the robot, by digest",
                        pull_command)
    flags.add_target_flags(pull, model_default=RELEASE_DEFAULT_HELP)
    pull.add_argument("--dry-run", action="store_true", help="Print the image and the docker command and exit")
    pull.add_argument("--build-local", action="store_true",
                      help="Build the engine image locally instead of pulling it (later release)")
    pull.set_defaults(udp=True, state_ip=None, gripper_state_ip=None)

    stop = _add_command(commands, "stop", "Stop a session and remove its container and network", stop_command)
    _add_session_flag(stop)

    reset_parser = _add_command(commands, "reset", "Reset a session: power-cycle its own Core and reset the world",
                                reset_command)
    _add_session_flag(reset_parser)
    reset_parser.add_argument("--no-power-on", dest="power_on", action="store_false",
                              help="Leave the robot powered off after the reset (the plant's reset alone)")
    reset_parser.add_argument("--timeout", type=_positive_seconds, default=reset.DEFAULT_TIMEOUT_S, metavar="SECONDS",
                              help=f"How long the plant may take to link again (default {reset.DEFAULT_TIMEOUT_S:g}; "
                                   "a GUI session waits for Play)")

    status = _add_command(commands, "status", "Show the sessions of this host: state, endpoint, epoch, images",
                          status_command)
    status.add_argument("--session", type=_session_name, default=None, metavar="NAME",
                        help="Only this session (default: every session of this host)")
    status.add_argument("--json", action="store_true", help="Print the status as JSON (rby1.sim.status)")

    core = commands.add_parser("core", help="Act on the Core of a session", description="Act on the Core of a session",
                               allow_abbrev=False)
    core_commands = core.add_subparsers(dest="core_command", metavar="ACTION", required=True)
    restart = _add_command(core_commands, "restart", "Restart the session's Core; the engine waits for it",
                           core_restart_command)
    _add_session_flag(restart)
    restart.add_argument("--control-override", action="append", default=None, metavar="JSON|FILE",
                         help="Merge patch over the image's control JSON for the new Core, as JSON or a file; "
                              "repeatable. Replaces the overrides the session started with; without it Core keeps "
                              "the control JSON it runs")
    restart.add_argument("--timeout", type=_positive_seconds, default=core_restart.DEFAULT_TIMEOUT_S,
                         metavar="SECONDS", help=f"How long the new Core and the plant may take to link (default "
                                                 f"{core_restart.DEFAULT_TIMEOUT_S:g}; a GUI session waits for Play)")
    return parser


def _subcommands(parser: argparse.ArgumentParser) -> Mapping[str, argparse.ArgumentParser]:
    actions = [action for action in parser._actions if isinstance(action, argparse._SubParsersAction)]
    return actions[0].choices if actions else {}


def _command_names(parser: argparse.ArgumentParser) -> list[str]:
    return list(_subcommands(parser))


def _innermost_parser(parser: argparse.ArgumentParser, args: argparse.Namespace) -> argparse.ArgumentParser:
    """The parser of the (sub)command that was given, for its usage line and its option names."""
    for dest in ("command", "core_command"):
        name = getattr(args, dest, None)
        commands = _subcommands(parser)
        if name is None or name not in commands:
            break
        parser = commands[name]
    return parser


def _refuse_unknown_flags(parser: argparse.ArgumentParser, args: argparse.Namespace, extras: list[str]) -> None:
    """Unknown arguments exit 2 with the command's own usage and the closest flag, not the top-level usage."""
    command_parser = _innermost_parser(parser, args)
    options = [option for action in command_parser._actions
               if action.help is not argparse.SUPPRESS and not isinstance(action, argparse._HelpAction)
               for option in action.option_strings]
    first = extras[0].partition("=")[0]
    close = difflib.get_close_matches(first, options, n=1) if first.startswith("-") else []
    suggestion = f' (did you mean "{close[0]}"?)' if close else ""
    command_parser.error(f"unrecognized arguments: {' '.join(extras)}{suggestion}")


def _check_command_name(parser: argparse.ArgumentParser, argv: Sequence[str]) -> None:
    """A misspelled command exits 2 with the closest name (argparse only lists them all)."""
    name = next((token for token in argv if not token.startswith("-")), None)
    names = _command_names(parser)
    if name is not None and name not in names:
        close = difflib.get_close_matches(name, names, n=1)
        suggestion = f' (did you mean "{close[0]}"?)' if close else ""
        parser.error(f"unknown command {name!r}{suggestion}; commands: {', '.join(names)}")


def report_errors(action: Callable[[], int], stderr: TextIO, prefix: str = MESSAGE_PREFIX) -> int:
    """The DEC-08 exit code of ``action``, its error printed on ``stderr``."""
    try:
        return int(action())
    except SimError as error:
        print(f"{prefix} ERROR: {error}", file=stderr)
        return int(error.exit_code)
    except KeyboardInterrupt:
        return 128 + 2
    except Exception:  # noqa: BLE001 - DEC-08: an unexpected exception is a bug, reported as 70, not 1
        traceback.print_exc(file=stderr)
        return int(ExitCode.INTERNAL)


def main(argv: Sequence[str] | None = None, context: Context | None = None) -> int:
    """Run one command; returns its DEC-08 exit code (argparse exits 2 itself on a usage error)."""
    argv = list(sys.argv[1:] if argv is None else argv)
    context = context or host_context()
    parser = build_parser()
    _check_command_name(parser, argv)
    # parse_known_args only to word the error: every unknown argument still exits 2.
    args, extras = parser.parse_known_args(argv)
    if extras:
        _refuse_unknown_flags(parser, args, extras)
    return report_errors(lambda: args.handler(args, context), context.stderr)


def console_main() -> None:
    """The ``rby1-sim`` console script."""
    sys.exit(main())
