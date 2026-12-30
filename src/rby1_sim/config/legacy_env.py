# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Legacy ``RBY1_*`` environment variables: precedence layer 3 of the profile (docs/profile-schema.md).

Each variable maps to one profile key (or, for ``RBY1_SIM_GRIPPER_HOST``, to a run option that is not
a profile key), is parsed strictly (an invalid value exits 3, where 4bb8828 fell back or read any
value as true) and prints one deprecation line that names its replacement and the release that
removes it (DEC-16).

Wrapper variables (``HEADLESS``, ``GRIPPER_NAME``, ``SIM_GRIPPER``, ``PROTECTION``, ``PROFILE``) are
not read here: ``docker/run.sh`` and ``run_sdk.sh`` turn them into flags (rby1_sim.cli.launch_scripts).

The servo selection variables (``RBY1_SERVO_PROFILE`` and four more) left with the plant's Python servo in
P3.03 (DEC-64: an announced break, no deprecation window): the servo runs in rby1 core and reads the control
JSON. Setting one exits 3 with the control JSON key to give ``--control-override`` instead, so a run never
uses another servo than the one asked for without saying so.
"""
from __future__ import annotations

import json
import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from functools import partial

from rby1_sim.common import env_values
from rby1_sim.common.errors import ConfigError

# DEC-16: a deprecation names the release that removes the item (the same release as the flat modules).
LEGACY_ENV_REMOVED_IN = "rby1-sim 2.0.0"

# Run option key of RBY1_SIM_GRIPPER_HOST (not a profile key: P3.12 replies to the sender instead).
GRIPPER_STATE_HOST = "gripper_state_host"


@dataclass(frozen=True)
class LegacyEnvVar:
    name: str
    key: str
    parse: Callable[[str, str], object]
    # What to do instead, for a variable without a profile key.
    advice: str = ""

    @property
    def instead(self) -> str:
        return self.advice or f"use {self.key} in a profile (--profile) instead"


def _parse_host(name: str, text: str) -> str:
    return text.strip()


LEGACY_ENV_VARS: tuple[LegacyEnvVar, ...] = (
    LegacyEnvVar("RBY1_PHYSICS_DEVICE", "engine.physics_device",
                 partial(env_values.parse_choice, choices=("gpu", "cpu"))),
    LegacyEnvVar("RBY1_REALTIME", "engine.realtime", env_values.parse_bool),
    LegacyEnvVar("RBY1_UDP_INLINE_RECV", "link.inline_recv", env_values.parse_bool),
    LegacyEnvVar("RBY1_TIMING_LOG", "debug.timing_log", env_values.parse_bool),
    LegacyEnvVar("RBY1_GRPC_RESET_SETTLE_SECONDS", "core.reset_settle_s",
                 partial(env_values.parse_finite_number, minimum=0.0, maximum=60.0)),
    LegacyEnvVar("RBY1_SIM_GRIPPER_CMD_PORT", "gripper.cmd_port", env_values.parse_port),
    LegacyEnvVar("RBY1_SIM_GRIPPER_STATE_PORT", "gripper.state_port", env_values.parse_port),
    LegacyEnvVar("RBY1_SIM_GRIPPER_HOST", GRIPPER_STATE_HOST, _parse_host,
                 advice="unset it: the gripper state goes back to the program that sent the command (P3.12). Only "
                        "the simulator's own entry point, not rby1-sim run, still has --gripper-state-ip"),
)
LEGACY_ENV_BY_KEY: Mapping[str, LegacyEnvVar] = {var.key: var for var in LEGACY_ENV_VARS}


@dataclass(frozen=True)
class ServoAdvice:
    """What replaces one value of a removed servo variable: nothing, a ``--control-override`` example, or a note."""

    example: dict | None = None
    note: str = ""


@dataclass(frozen=True)
class RemovedServoEnvVar:
    """A servo selection variable of the Python servo (removed in P3.03) and its control JSON replacement."""

    name: str
    keys: str
    advise: Callable[[str], ServoAdvice]

    def error(self, text: str) -> str:
        advice = self.advise(text.strip().lower())
        message = (f"{self.name}={text!r}: the variable was removed with the simulator's Python servo (P3.03); the "
                   f"joint servo runs in rby1 core. Set {self.keys} in the control JSON instead")
        if advice.example is not None:
            override = json.dumps(advice.example, separators=(",", ":"))
            message += (f", for example --control-override '{override}' (the simulator prints the arguments rby1 "
                        f"core needs for it)")
        return message + (f". {advice.note}" if advice.note else "")


# The old default values: the control JSON installed with rby1 core describes that servo (servo model v1).
_DEFAULT_SERVO = ServoAdvice(note="This value was the default, which the control JSON installed with rby1 core "
                                  "already describes: no override is needed, unset the variable.")
_EVERY_JOINT = ("The example shows right_arm_6 only: the variable applied to every joint, so give the same keys for "
                "each joint in joint_order (docs/control-json.md).")


def _joint_servo(**servo: int) -> dict:
    return {"joints": {"right_arm_6": {"servo": servo}}}


def _servo_profile(text: str) -> ServoAdvice:
    if text == "delayed":
        return _DEFAULT_SERVO
    if text == "no_delay":
        return ServoAdvice(_joint_servo(command_delay_ticks=0, feedforward_delay_ticks=0), _EVERY_JOINT)
    return ServoAdvice(note="Its values were 'delayed' (the default) and 'no_delay' (both delays 0 for every joint).")


def _feedforward_delay(text: str) -> ServoAdvice:
    if text == "fitted":
        return _DEFAULT_SERVO
    per_joint = {
        "equal": "'equal' set each joint's feedforward delay to its command delay: give every joint a "
                 "feedforward_delay_ticks equal to its command_delay_ticks in the control JSON.",
        "measured": "'measured' used the drivers' measured delay of each joint, which differs per joint: give "
                    "every joint its own feedforward_delay_ticks.",
    }
    return ServoAdvice(note=per_joint.get(text, "Its values were 'fitted' (the default), 'equal' and 'measured'."))


def _friction_model(text: str) -> ServoAdvice:
    # DEC-03: the legacy value "physx" (and anything unknown) is shown as "engine"; the JSON has no "physx" alias.
    return ServoAdvice({"friction": {"model": text if text in ("torque", "none") else "engine"}})


def _positive_number_or(text: str, default: float) -> float:
    try:
        value = float(text)
    except ValueError:
        return default
    return value if math.isfinite(value) and value > 0.0 else default


REMOVED_SERVO_ENV_VARS: tuple[RemovedServoEnvVar, ...] = (
    RemovedServoEnvVar("RBY1_SERVO_PROFILE",
                       "joints.<joint>.servo.command_delay_ticks and feedforward_delay_ticks (0 for no_delay)",
                       _servo_profile),
    RemovedServoEnvVar("RBY1_FF_DELAY", "joints.<joint>.servo.feedforward_delay_ticks", _feedforward_delay),
    RemovedServoEnvVar("RBY1_PD_VELOCITY_WINDOW", "pd_velocity_window",
                       lambda text: ServoAdvice(
                           {"pd_velocity_window": int(text) if text.isdigit() and int(text) >= 1 else 1})),
    RemovedServoEnvVar("RBY1_FRICTION_MODEL", "friction.model (engine, torque or none)", _friction_model),
    RemovedServoEnvVar("RBY1_FRICTION_VELOCITY_EPS", "friction.velocity_eps",
                       lambda text: ServoAdvice({"friction": {"velocity_eps": _positive_number_or(text, 0.03)}})),
)


def removed_servo_env_errors(environ: Mapping[str, str]) -> list[str]:
    """One error per removed servo variable that is set (an empty value counts as unset, as for the others)."""
    errors = []
    for var in REMOVED_SERVO_ENV_VARS:
        text = env_values.env_text(environ, var.name)
        if text is not None:
            errors.append(var.error(text))
    return errors


def deprecation_line(var: LegacyEnvVar) -> str:
    return (f"DEPRECATED: environment variable {var.name} will be removed in {LEGACY_ENV_REMOVED_IN}; "
            f"{var.instead}.")


def read_legacy_env(environ: Mapping[str, str], warn: Callable[[str], None]) -> dict[str, tuple[object, str]]:
    """``{key: (value, variable name)}`` of every legacy variable that is set; ``warn`` gets one line per variable.

    Raises ConfigError (exit 3) with every invalid value and every removed servo variable at once.
    """
    values: dict[str, tuple[object, str]] = {}
    errors: list[str] = removed_servo_env_errors(environ)
    for var in LEGACY_ENV_VARS:
        text = env_values.env_text(environ, var.name)
        if text is None:
            continue
        try:
            values[var.key] = (var.parse(var.name, text), var.name)
        except ConfigError as error:
            errors.append(str(error))
            continue
        warn(deprecation_line(var))
    if errors:
        raise ConfigError("invalid environment:\n" + "\n".join(f"  {error}" for error in errors))
    return values


def read_legacy_setting(environ: Mapping[str, str], key: str) -> object | None:
    """The value one legacy variable sets for ``key`` (None when unset), parsed strictly, without a warning.

    For code that is constructed without a resolved profile (tools that build ``Simulation`` themselves).
    """
    var = LEGACY_ENV_BY_KEY[key]
    text = env_values.env_text(environ, var.name)
    return None if text is None else var.parse(var.name, text)
