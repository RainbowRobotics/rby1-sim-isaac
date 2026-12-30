# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``docker/run.sh`` and ``docker/run_sdk.sh``: the flags and variables they had, as ``rby1-sim run`` (P3.13).

Adapter pattern: both scripts keep their old interface until :data:`REMOVED_IN` (DEC-16), and this module turns it
into the command line of ``rby1-sim run``, so there is one place that starts a session and no second set of rules
for ports, licenses, images and exit codes. :func:`translate` is pure apart from asking for the labels of a local
image; :func:`main` prints what it found and runs the command.

What a session cannot do as the scripts did is refused by name instead of being dropped: a servo variable of the
removed Python servo and a mounted checkout exit 3, a Core on another machine exits 2, and an image of an earlier
release exits 4 with the repository tag whose scripts start it (the exit codes of DEC-08).

:data:`VARIABLES` and :data:`FLAGS` are the whole mapping; ``--help``, the tests and docs/migration_p3.md follow it.
"""
from __future__ import annotations

import argparse
import dataclasses
import enum
import ipaddress
import json
import shlex
import sys
import warnings
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path

from rby1_sim.cli import image_check, isolation, session
from rby1_sim.cli import main as cli
from rby1_sim.cli.runner import Companion
from rby1_sim.common import env_values
from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError, UsageError
from rby1_sim.common.paths import SRC_DIR
from rby1_sim.config import flags, legacy_env
from rby1_sim.config import profile as run_profile
from rby1_sim.image import labels as L
from rby1_sim.image.build import LOCAL_REPOSITORY
from rby1_sim.image.docker import DockerImages
from rby1_sim.models import registry
from rby1_sim.release import PinnedImage, Release, image_model

# DEC-16: a deprecation names the release that removes the item.
REMOVED_IN = "rby1-sim 2.0.0"
MIGRATION_PAGE = "docs/migration_p3.md"
DEMO_SCRIPT = Path("examples") / "demo_trajectory.py"
# The scripts' containers were called rby1-sim-isaac, and session NAME runs in the container rby1-sim-NAME: this
# session keeps `docker exec rby1-sim-isaac ...` and `docker stop rby1-sim-isaac` working.
DEFAULT_SESSION = "isaac"
HUB_REPOSITORY = "rainbowroboticsofficial/rby1-sim-isaac"
# Where app_main was in the older images, and where the engine images have it (DEC-10).
IMAGE_APP_MAIN = frozenset({"/opt/rby1-sim-isaac/sdk/app/app_main", f"{L.CORE_APP_DIR}/app_main"})


class Script(enum.Enum):
    """The two scripts; ``run.sh`` without ``--udp`` was the standalone mode, now the demo example (DEC-22)."""

    RUN = "run.sh"
    RUN_SDK = "run_sdk.sh"


@dataclass(frozen=True)
class Host:
    """What the translation may read of the host; tests give their own."""

    environ: Mapping[str, str]
    release: Release
    images: DockerImages
    checkout: Path


@dataclass(frozen=True)
class Translation:
    """One run of a script as ``rby1-sim`` arguments."""

    argv: tuple[str, ...]
    demo: bool
    notices: tuple[str, ...]

    @property
    def command(self) -> str:
        return shlex.join([cli.PROG, *self.argv])


@dataclass
class _Arguments:
    """The command line while it is built. What the variables add goes before the user's own flags, which therefore
    win, as they did in the scripts."""

    host: Host
    given: list[str]
    added: list[str] = field(default_factory=list)
    notices: list[str] = field(default_factory=list)

    def has(self, *names: str) -> bool:
        return any(token == name or token.startswith(f"{name}=")
                   for token in (*self.added, *self.given) for name in names)

    def value(self, name: str) -> str | None:
        """The value of the last ``NAME VALUE`` or ``NAME=VALUE`` (argparse keeps the last one too)."""
        value, tokens = None, [*self.added, *self.given]
        for index, token in enumerate(tokens):
            if token == name and index + 1 < len(tokens):
                value = tokens[index + 1]
            elif token.startswith(f"{name}="):
                value = token.partition("=")[2]
        return value

    def add(self, *tokens: str) -> None:
        self.added += tokens

    def note(self, message: str) -> None:
        self.notices.append(message)


# --- environment variables --------------------------------------------------------------------------------------------


def _headless(args: _Arguments, text: str) -> None:
    if env_values.parse_bool("HEADLESS", text):
        args.add("--headless")


def _sim_gripper(args: _Arguments, text: str) -> None:
    # 1 is passed on too: it is the default of rby1-sim run, but a profile may say gripper.bridge = false.
    bridge = env_values.parse_bool("SIM_GRIPPER", text)
    if not args.has("--sim-gripper", "--no-sim-gripper"):
        args.add("--sim-gripper" if bridge else "--no-sim-gripper")


def _gripper_name(args: _Arguments, text: str) -> None:
    if not args.has("--gripper-name", "--no-gripper"):
        args.add("--gripper-name", text)


def _profile(args: _Arguments, text: str) -> None:
    if args.has("--profile"):
        raise UsageError(f"give the profile either as PROFILE={text} or as --profile, not both")
    args.add("--profile", text)


def _container_name(args: _Arguments, text: str) -> None:
    if args.has("--session"):
        return
    name = text.removeprefix(session.SESSION_PREFIX)
    try:
        name = cli.new_session_name(name)
    except argparse.ArgumentTypeError as error:
        raise ConfigError(f"CONTAINER_NAME={text}: {error}") from None
    if name == text:
        args.note(f"CONTAINER_NAME={text}: the container is called {session.SESSION_PREFIX}{name}")
    args.add("--session", name)


def _ready_timeout(args: _Arguments, text: str) -> None:
    seconds = env_values.parse_int_at_least("READY_TIMEOUT", text, 1)
    args.add("--ready-timeout", str(seconds))


def _image_check(args: _Arguments, text: str) -> None:
    if not env_values.parse_bool("IMAGE_CHECK", text):
        args.add("--allow-mismatch")


def _protection(args: _Arguments, text: str) -> None:
    # An override, not --no-protection: the merge order puts PROTECTION before every --control-override flag
    # (docs/profile-schema.md, "Precedence"), and --no-protection comes last.
    patch = {"protection": {"enabled": env_values.parse_bool("PROTECTION", text)}}
    args.add("--control-override", json.dumps(patch, separators=(",", ":")))


def _cpuset(args: _Arguments, text: str) -> None:
    try:
        args.add("--cpuset-cpus", isolation.cpuset(text))
    except ValueError as error:
        raise ConfigError(f"CPUSET: {error}") from None


def _source_checkout(args: _Arguments, text: str) -> None:
    if Path(text).resolve() != args.host.checkout.resolve():
        raise ConfigError(f"RBY1_ISAAC_DIR={text}: a session runs the simulator inside the image and mounts no "
                          "checkout. Build an image of that checkout there (python -m rby1_sim.image build) and pass "
                          "it with --image, or use the docker/ scripts of that checkout")


def _app_main(args: _Arguments, text: str) -> None:
    if text not in IMAGE_APP_MAIN:
        raise ConfigError(f"APP_MAIN_IN_CONTAINER={text}: a session starts the rby1 core of its image "
                          f"({L.CORE_APP_DIR}/app_main). To run another core, build an engine image from it "
                          "(python -m rby1_sim.image build --core-image ...) and pass it with --image")


def _cache_directory(args: _Arguments, text: str) -> None:
    args.note(f"ISAAC_HOST_DIR={text} has no effect: the caches are Docker volumes now. The old directory is no "
              "longer used; delete it when you no longer run an older release")


def _cache_owner(args: _Arguments, text: str) -> None:
    args.note(f"CACHE_CHOWN={text} has no effect: the caches are Docker volumes, which need no chown and no sudo")


def _terminal(args: _Arguments, text: str) -> None:
    """A session needs no terminal, so there is nothing to turn off or on."""


def _gripper_state_host(args: _Arguments, text: str) -> None:
    if not _is_loopback(text):
        raise ConfigError(f"RBY1_SIM_GRIPPER_HOST={text}: {_THIS_HOST_ONLY}")


_THIS_HOST_ONLY = ("the gripper ports of a session serve this host only (127.0.0.1); the gripper state goes back to "
                   "the program that sent the command. Leave it out")


@dataclass(frozen=True)
class Variable:
    """An environment variable of the scripts and what becomes of it."""

    name: str
    becomes: str
    apply: Callable[[_Arguments, str], None]


def _read_by_the_cli(args: _Arguments, text: str) -> None:
    """``rby1-sim run`` reads the variable itself and says what it is worth (rby1_sim.config.legacy_env,
    rby1_sim.cli.host.usage_data_notices)."""


# In the order they are applied: a variable that looks at another one's flag comes after it.
VARIABLES: tuple[Variable, ...] = (
    Variable("HEADLESS", "--headless", _headless),
    Variable("PROFILE", "--profile", _profile),
    Variable("GRIPPER_NAME", "--gripper --gripper-name NAME", _gripper_name),
    Variable("SIM_GRIPPER", "1: --sim-gripper, 0: --no-sim-gripper", _sim_gripper),
    Variable("PROTECTION", "0: --control-override '{\"protection\":{\"enabled\":false}}'", _protection),
    Variable("CONTAINER_NAME", "--session NAME (container rby1-sim-NAME)", _container_name),
    Variable("CPUSET", "--cpuset-cpus CPUS", _cpuset),
    Variable("READY_TIMEOUT", "--ready-timeout SECONDS", _ready_timeout),
    Variable("PRIVACY_CONSENT", "nothing: not a consent; add --privacy-consent", _read_by_the_cli),
    Variable("IMAGE_CHECK", "0: --allow-mismatch", _image_check),
    Variable("RBY1_ISAAC_DIR", "refused (exit 3) unless it is this checkout", _source_checkout),
    Variable("APP_MAIN_IN_CONTAINER", "refused (exit 3) unless it is the image's own app_main", _app_main),
    Variable("RBY1_SIM_GRIPPER_HOST", "nothing; refused (exit 3) unless it is this host", _gripper_state_host),
    Variable("ISAAC_HOST_DIR", "nothing: the caches are Docker volumes", _cache_directory),
    Variable("CACHE_CHOWN", "nothing: no cache directory to chown", _cache_owner),
    Variable("DOCKER_TTY", "nothing: a session needs no terminal", _terminal),
    *(Variable(var.name, "read by rby1-sim run", _read_by_the_cli) for var in legacy_env.LEGACY_ENV_VARS
      if var.key != legacy_env.GRIPPER_STATE_HOST),
)
# IMAGE_NAME is --image, which has its own rules (_apply_image).
IMAGE_VARIABLE = "IMAGE_NAME"


# --- flags ------------------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Flag:
    """A flag of the scripts that ``rby1-sim run`` does not have; every other one is passed on as it is."""

    name: str
    takes_value: bool
    becomes: str


FLAGS: tuple[Flag, ...] = (
    Flag("--image", True, "--model of the pinned image, or --image and --model of a local one"),
    Flag("--udp", False, "nothing: a session always runs with rby1 core"),
    Flag("--state-ip", True, "nothing; refused (exit 2) unless it is this host"),
    Flag("--gripper-state-ip", True, "nothing; refused (exit 2) unless it is this host"),
)
_FLAG_BY_NAME = {flag.name: flag for flag in FLAGS}


def _split_flags(argv: Sequence[str]) -> tuple[list[str], dict[str, str]]:
    """The arguments ``rby1-sim run`` takes as they are, and the values of the :data:`FLAGS` (the last one wins)."""
    passed, own = [], {}
    tokens = iter(flags.bind_option_values(argv))
    for token in tokens:
        name, equals, value = token.partition("=")
        flag = _FLAG_BY_NAME.get(name)
        if flag is None or (equals and not flag.takes_value):
            passed.append(token)
        elif not flag.takes_value or equals:
            own[name] = value
        else:
            value = next(tokens, None)
            if value is None or value.startswith("-"):
                raise UsageError(f"{name} needs a value")
            own[name] = value
    return passed, own


def _is_loopback(address: str) -> bool:
    try:
        return address == "localhost" or ipaddress.ip_address(address).is_loopback
    except ValueError:
        return False


# --- image ------------------------------------------------------------------------------------------------------------


def _apply_image(args: _Arguments, requested: str | None) -> None:
    """The image chooses the robot, as it did in the scripts; an image that carries no simulator is refused."""
    release = args.host.release
    if requested is None:
        pinned = _pinned_image_of_robot(args)
        if pinned is not None and not pinned.labelled:
            raise image_check.earlier_release_error(release, pinned.tag, pinned.tag)
        return
    reference = requested
    if not any(mark in reference for mark in "/:@"):
        reference = f"{HUB_REPOSITORY}:{reference}"
    repository, tag, digest = _split_reference(reference)
    pinned = next((image for image in release.images if _is_pinned(image, repository, tag, digest)), None)
    if pinned is not None and pinned.labelled:
        # By the pin, so that rby1-sim pulls it by digest and checks it against release.toml. The command line then
        # names no image, so rby1-sim cannot notice that the run asks for another robot: that is refused here.
        _require_robot_of_pin(args, pinned)
        _add_model(args, f"{pinned.robot}_v{pinned.version}")
        return
    image_labels = image_check.local_labels(args.host.images, reference)
    if not (image_labels or {}).get(L.ENGINE):
        _refuse_without_simulator(release, reference, tag if pinned is None else pinned.tag,
                                  local=image_labels is not None, local_build=repository == LOCAL_REPOSITORY)
    args.add("--image", reference)
    model = image_model(tag)
    if image_labels and image_labels.get(L.ROBOT) and image_labels.get(L.MODEL_VERSION):
        model = f"{image_labels[L.ROBOT]}_v{image_labels[L.MODEL_VERSION]}"
    _add_model(args, model)


def _split_reference(reference: str) -> tuple[str, str, str]:
    """``(repository, tag, digest)`` of an image reference; a registry port is always before a ``/``."""
    name, _, digest = reference.partition("@")
    path, slash, last = name.rpartition("/")
    base, _, tag = last.partition(":")
    return f"{path}{slash}{base}".removeprefix("docker.io/"), tag, digest


def _is_pinned(image: PinnedImage, repository: str, tag: str, digest: str) -> bool:
    """By digest when there is one (a re-pushed tag is another build), else by the pinned name itself."""
    return digest == image.digest if digest else f"{repository}:{tag}" == image.ref


def _refuse_without_simulator(release: Release, reference: str, tag: str, *, local: bool, local_build: bool) -> None:
    """Raise for an image that a session cannot start: up to 0.12.0 the images hold rby1 core only."""
    if local_build and not local:
        return  # named like an earlier release's tag, but not built yet: rby1-sim says so
    if image_check.is_earlier_release(release, tag):
        raise image_check.earlier_release_error(release, tag, reference)
    if local:
        raise MismatchError(f"{reference} is not an engine image: it does not carry the simulator, which a session no "
                            "longer mounts from the checkout. Build one from its rby1 core (python -m "
                            "rby1_sim.image build --core-image ...), or use the checkout it was made for")
    if image_model(tag) is not None and not local_build:
        raise MismatchError(f"{reference} is not an image of this checkout (release.toml pins "
                            f"{', '.join(image.tag for image in release.images)}). Check out the repository tag "
                            "that pins it, or pull it first to start it anyway")


def _pinned_image_of_robot(args: _Arguments) -> PinnedImage | None:
    """The image release.toml pins for the robot of this run; None when it is not known here (rby1-sim says why)."""
    release = args.host.release
    engine = args.value("--engine") or _profile_values(args).get("engine.name")
    if engine not in (None, session.ISAAC_ENGINE):
        return None
    name = _requested_robot(args)
    if name is None:
        return release.default_image
    model = _parse_robot(name)
    if model is None:
        return None
    return next((image for image in release.images if (image.robot, image.version) == (model.robot, model.version)),
                None)


def _require_robot_of_pin(args: _Arguments, pinned: PinnedImage) -> None:
    name = _requested_robot(args)
    model = None if name is None else _parse_robot(name)
    if model is not None and (model.robot, model.version) != (pinned.robot, pinned.version):
        source = "--model" if args.value("--model") else f"the profile {args.value('--profile')}"
        raise MismatchError(f"{pinned.tag} is built for robot {pinned.robot} v{pinned.version}, but {source} asks for "
                            f"{model.robot} v{model.version}. Leave the image out to start the one of that robot, or "
                            "name the robot of the image")


def _parse_robot(name: str) -> registry.ModelId | None:
    """None for a name the registry does not know: rby1-sim refuses it and lists the valid ones."""
    try:
        return registry.parse_model(name)
    except registry.UnsupportedModelError:
        return None


def _requested_robot(args: _Arguments) -> str | None:
    """The robot of the command line, else of the profile: the order of rby1-sim run."""
    return args.value("--model") or run_profile.profile_robot(_profile_values(args))


def _profile_values(args: _Arguments) -> Mapping[str, object]:
    reference = args.value("--profile")
    if reference is None:
        return {}
    return run_profile.load_profile(run_profile.profile_path(reference, args.host.environ))


def _add_model(args: _Arguments, model: str | None) -> None:
    """The robot of the image, unless the user or the profile names one, which is checked against the image."""
    if model is not None and _requested_robot(args) is None:
        args.add("--model", model)


# --- translation --------------------------------------------------------------------------------------------------------


def translate(script: Script, argv: Sequence[str], host: Host) -> Translation:
    """``docker/<script> ARGV`` with the host's environment as an ``rby1-sim run`` command line.

    Raises the DEC-08 error of whatever a session cannot do.
    """
    removed = legacy_env.removed_servo_env_errors(host.environ)
    if removed:
        raise ConfigError("invalid environment:\n" + "\n".join(f"  {error}" for error in removed))
    passed, own = _split_flags(argv)
    for name in ("--state-ip", "--gripper-state-ip"):
        if name in own and not _is_loopback(own[name]):
            raise UsageError(f"{name} {own[name]}: {_THIS_HOST_ONLY if 'gripper' in name else _CORE_IN_SESSION}")
    if script is Script.RUN and own.get("--image") == "":
        raise UsageError("--image needs a value")  # run_sdk.sh always took an empty one as the default image
    args = _Arguments(host, passed)
    for variable in VARIABLES:
        text = env_values.env_text(host.environ, variable.name)
        if text is not None:
            variable.apply(args, text)
    if args.has("--gripper-name") and not args.has("--gripper", "--no-gripper"):
        args.add("--gripper")  # a gripper name was always a request to load it
    if not args.has("--session"):
        args.add("--session", DEFAULT_SESSION)
    _apply_image(args, own.get("--image") or env_values.env_text(host.environ, IMAGE_VARIABLE))
    demo = script is Script.RUN and "--udp" not in own
    if script is Script.RUN and not demo:
        args.note("run.sh --udp used to start the simulator alone: rby1 core now runs in the same session, so do not "
                  "start app_main yourself")
    return Translation(("run", *args.added, *args.given), demo, tuple(args.notices))


_CORE_IN_SESSION = ("a session runs rby1 core next to the simulator, on its own network, and cannot use a core on "
                    "another machine. Leave the flag out")


# --- demo trajectory ----------------------------------------------------------------------------------------------------

# Runs the example from an argument, as rby1-sim reset sends its helper: the container needs no mount and no copy,
# and the image's Python has rby1_sdk, numpy and rby1_sim, so the host needs none of them.
_RUN_SOURCE = f"import sys; __file__ = {DEMO_SCRIPT.name!r}; exec(compile(sys.argv.pop(1), __file__, 'exec'))"


def demo_companion(source: str) -> Companion:
    """The former standalone trajectory, played through rby1 core once the session is ready (DEC-22)."""

    def arguments(launch: isolation.SessionLaunch) -> list[str]:
        model = launch.plan.config.profile.robot.model
        return ["exec", launch.container, launch.runtime.image_python, "-c", _RUN_SOURCE, source,
                "--model", f"{model.robot}_{model.version}"]

    return Companion("the demo trajectory", arguments)


# --- entry --------------------------------------------------------------------------------------------------------------


def help_text(script: Script) -> str:
    variables = {IMAGE_VARIABLE: "the same as --image",
                 **{variable.name: variable.becomes for variable in VARIABLES},
                 **{variable.name: "refused (exit 3): use --control-override"
                    for variable in legacy_env.REMOVED_SERVO_ENV_VARS}}
    own_flags = {flag.name + (" VALUE" if flag.takes_value else ""): flag.becomes for flag in FLAGS}
    width = max(map(len, (*variables, *own_flags)))
    lines = [f"usage: docker/{script.value} [flags of rby1-sim run]", "",
             f"Deprecated, removed in {REMOVED_IN}: starts `rby1-sim run` ({MIGRATION_PAGE})."]
    if script is Script.RUN:
        lines += ["Without --udp it also plays examples/demo_trajectory.py once the session is ready."]
    lines += ["", "Flags that rby1-sim run does not have:"]
    lines += [f"  {name:<{width}}  {becomes}" for name, becomes in own_flags.items()]
    lines += ["", "Environment variables (a flag wins over its variable):"]
    lines += [f"  {name:<{width}}  {becomes}" for name, becomes in variables.items()]
    lines += ["", "Every other flag goes to `rby1-sim run` as it is (rby1-sim run --help, docs/cli.md)."]
    return "\n".join(lines)


def deprecation_message(script: Script, command: str) -> str:
    return (f"docker/{script.value} is deprecated and will be removed in {REMOVED_IN}; use rby1-sim run instead "
            f"({MIGRATION_PAGE}). This run is: {command}")


def main(argv: Sequence[str] | None = None, context: cli.Context | None = None) -> int:
    """Run ``docker/<script>``: the script's name, then its arguments. Returns the exit code of the session."""
    name, *args = sys.argv[1:] if argv is None else argv
    script = Script(name)
    context = context or cli.host_context()
    prefix = f"[{script.value}]"
    if {"-h", "--help"} & set(args):
        print(help_text(script), file=context.stdout)
        return ExitCode.OK

    def start() -> int:
        checkout = Path(SRC_DIR).parent
        translation = translate(script, args, Host(context.environ, context.load_release(), context.images, checkout))
        # The script as the location (it has no line of its own): Python's filters then work as for any other
        # deprecated name, for example PYTHONWARNINGS=ignore::FutureWarning.
        warnings.warn_explicit(deprecation_message(script, translation.command), FutureWarning,
                               filename=f"docker/{script.value}", lineno=0)
        for notice in translation.notices:
            print(f"{prefix} NOTICE: {notice}", file=context.stderr)
        companion = None
        if translation.demo:
            print(f"{prefix} NOTICE: the simulator no longer moves the robot on its own (DEC-22). Once the session is "
                  f"ready, this script plays the same trajectory through rby1 core with {DEMO_SCRIPT.as_posix()}; "
                  "docker/run_sdk.sh starts the session without it", file=context.stderr)
            companion = demo_companion((checkout / DEMO_SCRIPT).read_text(encoding="utf-8"))
        return cli.main(translation.argv, dataclasses.replace(context, companion=companion))

    return cli.report_errors(start, context.stderr, prefix)


if __name__ == "__main__":
    sys.exit(main())
