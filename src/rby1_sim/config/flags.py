# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Command-line flags of the profile keys: precedence layer 4 (docs/profile-schema.md, "Command-line flags").

The flags are defined once here so that every entry point (the image's ``simulation.py`` now, the
``rby1-sim`` command later) spells them the same. A flag that is not given leaves its key to the
lower layers, so every flag defaults to None and records the option string that set it, which
``--print-config`` shows as the source.
"""
from __future__ import annotations

import argparse
import math
import shlex
import sys
from collections.abc import Sequence

from rby1_sim.common.physics_dynamics import DEFAULT_CHANGES_IN
from rby1_sim.common.sdk_address import DEFAULT_SDK_HOST, parse_sdk_host
from rby1_sim.config import schema
from rby1_sim.models import registry

# Pseudo keys of the CLI layer that are not one profile key.
ROBOT = "robot"
CONTROL_OVERRIDES = "control_override"
_NO_SIM_GRIPPER = "_no_sim_gripper"
_SOURCES = "_flag_sources"
KIT_ARGS_FLAG = "--kit-args"
# Flags whose value normally starts with "--": the next token is always their value (see bind_option_values).
_VALUE_FLAGS_STARTING_WITH_DASHES = (KIT_ARGS_FLAG,)


class _RecordingAction(argparse.Action):
    """Stores the value under the key and remembers which option string set it (the last one wins)."""

    def _record(self, namespace: argparse.Namespace, value: object, option_string: str | None) -> None:
        setattr(namespace, self.dest, value)
        sources = getattr(namespace, _SOURCES, None)
        if sources is None:
            sources = {}
            setattr(namespace, _SOURCES, sources)
        sources[self.dest] = option_string


class _StoreValue(_RecordingAction):
    def __call__(self, parser, namespace, values, option_string=None):
        self._record(namespace, values, option_string)


class _StoreConst(_RecordingAction):
    def __init__(self, option_strings, dest, const, **kwargs):
        super().__init__(option_strings, dest, nargs=0, const=const, **kwargs)

    def __call__(self, parser, namespace, values, option_string=None):
        self._record(namespace, self.const, option_string)


class _Append(_RecordingAction):
    def __call__(self, parser, namespace, values, option_string=None):
        self._record(namespace, [*(getattr(namespace, self.dest, None) or []), values], option_string)


def _port(text: str) -> int:
    try:
        port = int(text)
    except ValueError:
        port = 0
    if not 1 <= port <= 65535:
        raise argparse.ArgumentTypeError(f"{text!r} is not a port number (an integer from 1 to 65535)")
    return port


def _sdk_host(text: str) -> str:
    try:
        return parse_sdk_host(text)
    except ValueError as error:
        raise argparse.ArgumentTypeError(str(error)) from None


def _number_type(key: str):
    spec = schema.KEY_BY_NAME[key]

    def parse(text: str) -> float:
        try:
            value = float(text)
        except ValueError:
            raise argparse.ArgumentTypeError(f"{text!r} is not a number") from None
        if not math.isfinite(value) or not spec.minimum <= value <= spec.maximum:
            raise argparse.ArgumentTypeError(f"{text!r} is not a number from {spec.minimum:g} to {spec.maximum:g}")
        return value

    return parse


def _gripper_name(text: str) -> str:
    problem = schema.check_value(schema.KEY_BY_NAME["gripper.name"], text)
    if problem is not None:
        raise argparse.ArgumentTypeError(problem)
    return text


def _kit_args(text: str) -> tuple[str, ...]:
    """One string split with shell rules, so several Kit arguments fit into one flag value."""
    try:
        args = tuple(shlex.split(text))
    except ValueError as error:
        raise argparse.ArgumentTypeError(f"{text!r}: {error}") from None
    if any(not arg for arg in args):
        raise argparse.ArgumentTypeError(f"{text!r}: contains an empty argument")
    try:
        # Undecodable command-line bytes arrive as lone surrogates, which no profile (UTF-8 TOML) can hold.
        text.encode("utf-8")
    except UnicodeEncodeError:
        raise argparse.ArgumentTypeError(f"{text!r}: not valid UTF-8") from None
    return args


def _model(text: str) -> str:
    """An unknown model name is a usage error (exit 2), checked before Isaac starts."""
    try:
        registry.parse_model(text)
    except registry.UnsupportedModelError as error:
        raise argparse.ArgumentTypeError(str(error)) from None
    return text


def _pair(parser: argparse.ArgumentParser, key: str, on: str, off: str, on_help: str, off_help: str) -> None:
    parser.add_argument(on, dest=key, action=_StoreConst, const=True, default=None, help=on_help)
    parser.add_argument(off, dest=key, action=_StoreConst, const=False, default=None, help=off_help)


def add_target_flags(parser: argparse.ArgumentParser, *, model_default: str | None = None) -> None:
    """``--profile``, ``--model`` and ``--engine``: what selects the image (``rby1-sim pull`` needs only these).

    ``model_default`` describes the default robot in --help (the P1 entry point takes the image's).
    """
    model_default = model_default or "the image's model from ROBOT_MODEL_NAME/ROBOT_MODEL_VERSION, else m"
    parser.add_argument("--profile", metavar="PATH", default=None,
                        help="Typed profile (TOML, docs/profile-schema.md). A bare name without '/' and '.toml' "
                             "is looked up in ${XDG_CONFIG_HOME:-~/.config}/rby1-sim/profiles/")
    parser.add_argument("--model", dest=ROBOT, action=_StoreValue, type=_model, default=None, metavar="MODEL",
                        help=f"RBY1 model: {registry.model_names()} (default: {model_default})")
    parser.add_argument("--engine", dest="engine.name", action=_StoreValue, choices=schema.ENGINE_NAMES, default=None,
                        help="Plant host (this release: isaac)")


def add_profile_flags(
    parser: argparse.ArgumentParser, *, print_config: bool = True, model_default: str | None = None
) -> None:
    """:func:`add_target_flags`, ``--print-config`` and one flag (or flag pair) per profile key that has one.

    ``print_config=False`` leaves ``--print-config`` out, for an entry point with its own report (``--dry-run``).
    """
    add_target_flags(parser, model_default=model_default)
    if print_config:
        parser.add_argument("--print-config", action="store_true",
                            help="Print the effective settings as a profile (TOML) with their sources and exit")
    parser.add_argument("--physics-device", dest="engine.physics_device", action=_StoreValue, choices=("gpu", "cpu"),
                        default=None,
                        help="USD readback of the physics state: 'cpu' keeps it, 'gpu' (default) turns it off. The "
                             f"dynamics run on the CPU with both; the default becomes cpu in {DEFAULT_CHANGES_IN}")
    _pair(parser, "engine.headless", "--headless", "--no-headless",
          "Run without the GUI window (no rendering unless --render-hz is given)", "Run with the GUI window (default)")
    parser.add_argument("--render-hz", dest="engine.render_hz", action=_StoreValue,
                        type=_number_type("engine.render_hz"), default=None, metavar="HZ",
                        help="Render rate [Hz] (default 30 with the GUI, 0 = never when headless)")
    _pair(parser, "engine.realtime", "--realtime", "--no-realtime",
          "Pace physics steps to wall-clock time (default with --udp)",
          "Step as fast as possible (default without --udp)")
    parser.add_argument(KIT_ARGS_FLAG, dest="engine.kit_args", action=_StoreValue, type=_kit_args, default=None,
                        metavar="'ARGS'", help="Extra Isaac Sim (Kit) arguments, one string split with shell rules; "
                                               "the next argument is always its value, e.g. --kit-args --no-window "
                                               "or --kit-args '--/app/window/width=1280 --/app/window/height=720'")

    parser.add_argument("--state-port", dest="link.state_port", action=_StoreValue, type=_port, default=None,
                        metavar="PORT", help="Port Core receives RobotState on (default 5005)")
    parser.add_argument("--cmd-port", dest="link.cmd_port", action=_StoreValue, type=_port, default=None,
                        metavar="PORT", help="Port for receiving RobotCommand (default 5006)")
    parser.add_argument("--plant-protocol", dest="link.plant_protocol", action=_StoreValue,
                        choices=("auto", "legacy", "torque"), default=None,
                        help="Plant protocol: torque = plant protocol v1, Core runs the servo (needs a P2 Core "
                             "image); auto and legacy = the legacy link with the servo in the plant (default auto)")
    _pair(parser, "link.core_restart_ok", "--core-restart-ok", "--no-core-restart-ok",
          "Torque mode: when Core is lost, hold physics and wait for a new Core (default)",
          "Torque mode: exit 5 when Core is lost")
    parser.add_argument("--sdk-port", dest="core.sdk_port", action=_StoreValue, type=_port, default=None,
                        metavar="PORT", help="Host port of the SDK gRPC endpoint (rby1-sim run only; default 50051)")
    parser.add_argument("--sdk-host", dest="core.sdk_host", action=_StoreValue, type=_sdk_host, default=None,
                        metavar="ADDRESS",
                        help="Address of this host the SDK port is published on, IPv4 or IPv6 (rby1-sim run only; "
                             f"default {DEFAULT_SDK_HOST}, this host only). gRPC has no authentication: anyone who "
                             "reaches another address can command the simulator")

    _pair(parser, "gripper.enabled", "--gripper", "--no-gripper",
          "Load the selected gripper asset and allow gripper control",
          "Load only the no-gripper robot USD and disable all gripper control (default)")
    parser.add_argument("--gripper-name", dest="gripper.name", action=_StoreValue, type=_gripper_name, default=None,
                        metavar="NAME",
                        help="Gripper name: a folder under --gripper-dir, a rby1_sim.devices plugin or a folder under "
                             "assets/grippers (default: rb_gripper)")
    parser.add_argument("--sim-gripper", dest="gripper.bridge", action=_StoreConst, const=True, default=None,
                        help="Serve gripper commands from SimDynamixelBus (default when a gripper is loaded)")
    parser.add_argument("--no-sim-gripper", dest=_NO_SIM_GRIPPER, action=_StoreConst, const=True, default=None,
                        help="Do not serve gripper commands; wins over --sim-gripper in any order")
    parser.add_argument("--gripper-cmd-port", dest="gripper.cmd_port", action=_StoreValue, type=_port, default=None,
                        metavar="PORT",
                        help="Port for receiving gripper commands (default 5007)")
    parser.add_argument("--gripper-state-port", dest="gripper.state_port", action=_StoreValue, type=_port,
                        default=None, metavar="PORT", help="Port for sending gripper state (default 5008)")
    parser.add_argument("--gripper-dir", dest="gripper.dir", action=_StoreValue, default=None, metavar="DIR",
                        help="Directory with user gripper folders, searched first")

    parser.add_argument("--no-protection", dest="protection.enabled", action=_StoreConst, const=False, default=None,
                        help="Turn simulated joint protection off (needs a P2 Core image)")
    parser.add_argument("--control-override", dest=CONTROL_OVERRIDES, action=_Append, default=None, metavar="JSON",
                        help="Merge patch over the Core image's control JSON, repeatable (needs a P2 Core image)")


def cli_values(namespace: argparse.Namespace) -> dict[str, tuple[object, str]]:
    """``{key: (value, option string)}`` of the profile flags that were given."""
    sources: dict[str, str] = getattr(namespace, _SOURCES, None) or {}
    values = {key: (getattr(namespace, key), flag) for key, flag in sources.items() if key != _NO_SIM_GRIPPER}
    if _NO_SIM_GRIPPER in sources:
        values["gripper.bridge"] = (False, sources[_NO_SIM_GRIPPER])
    return values


def flag_given(namespace: argparse.Namespace, key: str) -> bool:
    """Whether a flag that stores into ``key`` appeared on the command line (``--no-sim-gripper`` aside)."""
    return key in (getattr(namespace, _SOURCES, None) or {})


def bind_option_values(argv: Sequence[str]) -> list[str]:
    """``--kit-args VALUE`` -> ``--kit-args=VALUE``.

    argparse treats a lone token that starts with "--" and has no space (``--no-window``,
    ``--/app/window/width=1280``) as an option, so ``--kit-args`` would get no value. A Kit argument
    always starts with "--", so the token after ``--kit-args`` is bound to it whatever it looks like.
    A trailing ``--kit-args`` is left alone, and argparse reports its missing value.
    """
    bound: list[str] = []
    tokens = iter(argv)
    for token in tokens:
        if token in _VALUE_FLAGS_STARTING_WITH_DASHES:
            value = next(tokens, None)
            bound.append(token if value is None else f"{token}={value}")
        else:
            bound.append(token)
    return bound


class _StrictParser(argparse.ArgumentParser):
    """Binds the values of ``--kit-args`` before parsing (:func:`bind_option_values`)."""

    def parse_known_args(self, args=None, namespace=None):
        argv = sys.argv[1:] if args is None else args
        return super().parse_known_args(bind_option_values(argv), namespace)


def strict_parser(description: str) -> argparse.ArgumentParser:
    """A parser for ``parse_args`` that also rejects abbreviations (unknown flags exit 2).

    Abbreviations are off because a prefix such as ``--gripper-n`` would silently match, and a flag
    added later could turn an abbreviation that worked into an ambiguous one.
    """
    return _StrictParser(description=description, allow_abbrev=False)
