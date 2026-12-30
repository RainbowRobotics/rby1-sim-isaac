# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Typed profile 1.1 (contract ``rby1.sim.profile``): the keys, their checks and their availability.

``docs/schemas/profile.schema.json`` is the contract for CI and editors; this module is the reader's
hand-written validator of the same schema (the host install has only the standard library and
``tomli``), plus the rules the schema cannot express and the availability rules of this release
(``docs/profile-schema.md``). A test checks that both give the same verdict on every fixture.

Every check collects all errors of its step and raises them together, so a user fixes a profile in
one round instead of one error per run.
"""
from __future__ import annotations

import difflib
import enum
import math
import re
from collections.abc import Callable, Collection, Iterable, Mapping
from dataclasses import dataclass, field
from types import MappingProxyType

from rby1_sim.common.errors import ConfigError, MismatchError
from rby1_sim.common.grpc_address import GrpcAddress
from rby1_sim.common.sdk_address import DEFAULT_SDK_HOST, parse_sdk_host

SCHEMA_VERSION_MAJOR = 1
# 1.1 added core.sdk_host.
SCHEMA_VERSION_MINOR = 1
SCHEMA_VERSION = f"{SCHEMA_VERSION_MAJOR}.{SCHEMA_VERSION_MINOR}"


class Needs(enum.Enum):
    """What a key needs before a value other than its default can be honoured (profile-schema.md, Availability)."""

    P1 = "this release"
    P3 = "the rby1-sim release with the torque plant, the rby1-sim command and sessions (plan stage P3)"
    P3_12B = "the rby1-sim release with user gripper directories (plan stage P3.12b)"
    P4 = "the rby1-sim release with the MuJoCo engines (plan stage P4)"
    # The P1 plant runs only the published Core images, 0.12.0 and older, which have neither.
    CORE = "a Core image with control JSON and plant protocol v1 (P2 or later); this release runs Core 0.12.0 or older"


# What the plant entry point (src/simulation.py, python -m rby1_sim.isaac) honours: the P1 keys and, since P3.12b,
# the user gripper directory. The rby1-sim command honours more (rby1_sim.cli.session).
P1_HONOURED: frozenset[Needs] = frozenset({Needs.P1, Needs.P3_12B})


class Kind(enum.Enum):
    BOOL = "a boolean"
    PORT = "a port number (an integer from 1 to 65535)"
    NUMBER = "a number"
    CHOICE = "one of"
    NAME = "a name"
    STRINGS = "an array of non-empty strings"
    PATH = "a non-empty path"
    ADDRESS = "a host:port address"
    HOST_ADDRESS = "an IPv4 or IPv6 address"


class _Derived:
    """Default that depends on other settings (render_hz on headless, realtime on --udp, robot on the image)."""

    def __repr__(self) -> str:
        return "DERIVED"


DERIVED = _Derived()
NO_DEFAULT = None


@dataclass(frozen=True)
class KeySpec:
    key: str
    kind: Kind
    default: object
    needs: Needs
    choices: tuple[str, ...] = ()
    minimum: float | None = None
    maximum: float | None = None
    # Values of a CHOICE key that need more than ``needs`` (engine.name = "mujoco" needs P4).
    value_needs: Mapping[str, Needs] = field(default_factory=dict)
    # The rule of a DERIVED default, for --print-config.
    derivation: str = ""
    # The minor of the profile contract that added the key.
    since_minor: int = 0

    @property
    def section(self) -> str:
        return self.key.partition(".")[0]

    @property
    def name(self) -> str:
        return self.key.partition(".")[2]

    def needs_for(self, value: object) -> Needs:
        return self.value_needs.get(value, self.needs) if isinstance(value, str) else self.needs


GRIPPER_NAME_PATTERN = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]*")
GRIPPER_NAME_MAX_LENGTH = 64
ENGINE_NAMES = ("isaac", "mujoco", "core_mujoco")
_NON_ISAAC_ENGINES = frozenset({"mujoco", "core_mujoco"})
_ISAAC_ONLY_KEYS = ("physics_device", "kit_args")

# Order = docs/profile-schema.md; --print-config writes the keys in this order.
KEYS: tuple[KeySpec, ...] = (
    KeySpec("robot.model", Kind.CHOICE, DERIVED, Needs.P1, choices=("a", "m", "ub"),
            derivation="the image's model, else m"),
    KeySpec("robot.version", Kind.CHOICE, DERIVED, Needs.P1, choices=("1.0", "1.1", "1.2", "1.3"),
            derivation="the image's model, else m"),
    KeySpec("engine.name", Kind.CHOICE, "isaac", Needs.P1, choices=ENGINE_NAMES,
            value_needs={"mujoco": Needs.P4, "core_mujoco": Needs.P4}),
    KeySpec("engine.physics_device", Kind.CHOICE, "gpu", Needs.P1, choices=("gpu", "cpu")),
    KeySpec("engine.headless", Kind.BOOL, False, Needs.P1),
    KeySpec("engine.render_hz", Kind.NUMBER, DERIVED, Needs.P1, minimum=0.0, maximum=500.0,
            derivation="30 with the GUI, 0 headless"),
    KeySpec("engine.realtime", Kind.BOOL, DERIVED, Needs.P1, derivation="on with --udp"),
    KeySpec("engine.kit_args", Kind.STRINGS, (), Needs.P1),
    KeySpec("link.state_port", Kind.PORT, 5005, Needs.P1),
    KeySpec("link.cmd_port", Kind.PORT, 5006, Needs.P1),
    KeySpec("link.inline_recv", Kind.BOOL, True, Needs.P1),
    # The plant reads both from P3.01 on: "torque" selects plant protocol v1, which needs a P2 Core; with an older
    # Core the plant waits for an ACK and says why (an older Core cannot be detected before it answers).
    KeySpec("link.plant_protocol", Kind.CHOICE, "auto", Needs.P1, choices=("auto", "legacy", "torque")),
    KeySpec("link.core_restart_ok", Kind.BOOL, True, Needs.P1),
    KeySpec("core.sdk_port", Kind.PORT, 50051, Needs.P3),
    KeySpec("core.sdk_host", Kind.HOST_ADDRESS, DEFAULT_SDK_HOST, Needs.P3, since_minor=1),
    KeySpec("core.grpc_address", Kind.ADDRESS, "127.0.0.1:50051", Needs.P1),
    KeySpec("core.reset_settle_s", Kind.NUMBER, 0.5, Needs.P1, minimum=0.0, maximum=60.0),
    KeySpec("core.allow_shared_host", Kind.BOOL, False, Needs.P1),
    KeySpec("gripper.enabled", Kind.BOOL, False, Needs.P1),
    KeySpec("gripper.name", Kind.NAME, "rb_gripper", Needs.P1),
    KeySpec("gripper.bridge", Kind.BOOL, True, Needs.P1),
    KeySpec("gripper.cmd_port", Kind.PORT, 5007, Needs.P1),
    KeySpec("gripper.state_port", Kind.PORT, 5008, Needs.P1),
    KeySpec("gripper.dir", Kind.PATH, NO_DEFAULT, Needs.P3_12B),
    KeySpec("debug.timing_log", Kind.BOOL, False, Needs.P1),
    KeySpec("protection.enabled", Kind.BOOL, True, Needs.CORE),
)
KEY_BY_NAME: Mapping[str, KeySpec] = MappingProxyType({spec.key: spec for spec in KEYS})

# Sections whose content is not a fixed key set; a value of these keys is the whole table.
PROTECTION_JOINTS = "protection.joints"
CONTROL_OVERRIDE = "control_override"
_TABLE_KEYS = MappingProxyType({PROTECTION_JOINTS: Needs.CORE, CONTROL_OVERRIDE: Needs.CORE})

SECTIONS: tuple[str, ...] = (*dict.fromkeys(spec.section for spec in KEYS), CONTROL_OVERRIDE)

# Union of the joint names of all supported models ($defs.joint_name of the JSON schema).
JOINT_NAMES: frozenset[str] = frozenset({
    "right_wheel", "left_wheel",
    "wheel_fr", "wheel_fl", "wheel_rr", "wheel_rl",
    "torso_hp", "torso_0", "torso_1", "torso_2", "torso_3", "torso_4", "torso_5",
    *(f"{side}_arm_{index}" for side in ("right", "left") for index in range(7)),
    "head_0", "head_1",
})
_CONTROL_OVERRIDE_KEY = re.compile(r"[a-z][a-z0-9_]*")
# Canonical spelling only (ASCII digits, no leading zeros), the strings the JSON schema's enum lists:
# "1.00" or "01.0" would pass a looser reader and fail the schema (DEC-20 keeps both in step).
_VERSION = re.compile(r"(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)")

PORT_PAIRS: tuple[tuple[str, str], ...] = (
    ("link.state_port", "link.cmd_port"),
    ("gripper.cmd_port", "gripper.state_port"),
)


class ProfileError(ConfigError):
    """All errors of one validation step, one per line."""

    def __init__(self, origin: str, errors: Iterable[str]):
        self.errors = tuple(errors)
        lines = "\n".join(f"  {origin}: {error}" for error in self.errors)
        super().__init__(f"invalid profile ({len(self.errors)} error{'s' if len(self.errors) != 1 else ''}):\n{lines}")


def _suggest(name: str, candidates: Iterable[str]) -> str:
    close = difflib.get_close_matches(name, list(candidates), n=1)
    return f' (did you mean "{close[0]}"?)' if close else ""


def _is_number(value: object) -> bool:
    # bool is an int in Python, but true is not a number in TOML or JSON.
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def check_value(spec: KeySpec, value: object) -> str | None:
    """Why ``value`` is not a valid value of ``spec`` (JSON schema types, enums and ranges), or None."""
    match spec.kind:
        case Kind.BOOL:
            ok = isinstance(value, bool)
        case Kind.PORT:
            # A float port (5005.0) passes JSON Schema "integer" but not this reader (rules outside the schema).
            ok = isinstance(value, int) and not isinstance(value, bool) and 1 <= value <= 65535
        case Kind.NUMBER:
            if not _is_number(value):
                return f"must be {Kind.NUMBER.value}, not {_type_name(value)}"
            if not math.isfinite(value):
                return "must be a finite number"
            if spec.minimum is not None and value < spec.minimum or spec.maximum is not None and value > spec.maximum:
                return f"must be from {spec.minimum:g} to {spec.maximum:g}"
            return None
        case Kind.CHOICE:
            if isinstance(value, str) and value in spec.choices:
                return None
            return f"must be one of {', '.join(repr(choice) for choice in spec.choices)}, not {value!r}"
        case Kind.NAME:
            ok = (isinstance(value, str) and len(value) <= GRIPPER_NAME_MAX_LENGTH
                  and GRIPPER_NAME_PATTERN.fullmatch(value) is not None)
            if not ok:
                return (f"must be a name of letters, digits, '_', '.', '-' that starts with a letter or digit, "
                        f"at most {GRIPPER_NAME_MAX_LENGTH} characters, not {value!r}")
            return None
        case Kind.STRINGS:
            ok = isinstance(value, list) and all(isinstance(item, str) and item for item in value)
        case Kind.PATH:
            ok = isinstance(value, str) and bool(value)
        case Kind.ADDRESS | Kind.HOST_ADDRESS:
            if not isinstance(value, str):
                return f"must be {spec.kind.value}, not {_type_name(value)} {value!r}"
            try:
                GrpcAddress.parse(value) if spec.kind is Kind.ADDRESS else parse_sdk_host(value)
            except ValueError as error:
                return str(error)
            return None
    return None if ok else f"must be {spec.kind.value}, not {_type_name(value)} {value!r}"


def _type_name(value: object) -> str:
    match value:
        case bool():
            return "a boolean"
        case int():
            return "an integer"
        case float():
            return "a float"
        case str():
            return "a string"
        case list():
            return "an array"
        case dict():
            return "a table"
    return type(value).__name__


def version_for(keys: Iterable[str]) -> str:
    """The lowest ``schema_version`` that has every key of ``keys``.

    For a profile another release reads (the plant of an older engine image): that reader refuses a newer minor
    even when the file uses nothing of it.
    """
    return f"{SCHEMA_VERSION_MAJOR}.{max((KEY_BY_NAME[key].since_minor for key in keys), default=0)}"


def check_schema_version(document: Mapping[str, object], origin: str) -> None:
    """Step 2: present and a string (exit 3); major 1 and a minor this reader knows (else exit 4)."""
    if "schema_version" not in document:
        raise ProfileError(origin, [f'schema_version: missing (add schema_version = "{SCHEMA_VERSION}")'])
    version = document["schema_version"]
    match = _VERSION.fullmatch(version) if isinstance(version, str) else None
    if match is None:
        problem = f'schema_version: must be a version string such as "{SCHEMA_VERSION}", not {version!r}'
        raise ProfileError(origin, [problem])
    major, minor = int(match[1]), int(match[2])
    if major != SCHEMA_VERSION_MAJOR or minor > SCHEMA_VERSION_MINOR:
        raise MismatchError(f"{origin}: schema_version {version!r} is not supported by this release, which reads "
                            f"profile {SCHEMA_VERSION_MAJOR}.0 to {SCHEMA_VERSION}; use a newer rby1-sim release "
                            "or a profile written for this one")


def validate_document(document: Mapping[str, object], origin: str) -> dict[str, object]:
    """Steps 2 to 4 of the reader: the profile's values as a flat ``{dotted key: value}`` map.

    ``protection.joints`` and ``control_override`` map to their whole table.
    """
    check_schema_version(document, origin)
    errors: list[str] = []
    values: dict[str, object] = {}
    for section, table in document.items():
        if section == "schema_version":
            continue
        if section not in SECTIONS:
            errors.append(f"{section}: unknown section{_suggest(section, SECTIONS)}")
            continue
        if not isinstance(table, dict):
            errors.append(f"{section}: must be a table, not {_type_name(table)}")
            continue
        if section == CONTROL_OVERRIDE:
            errors.extend(_check_control_override(table))
            values[CONTROL_OVERRIDE] = table
            continue
        names = [spec.name for spec in KEYS if spec.section == section]
        for name, value in table.items():
            key = f"{section}.{name}"
            if key == PROTECTION_JOINTS:
                errors.extend(_check_protection_joints(value))
                values[key] = value
                continue
            spec = KEY_BY_NAME.get(key)
            if spec is None:
                extra = ["joints"] if section == "protection" else []
                errors.append(f"{key}: unknown key{_suggest(name, [*names, *extra])}")
                continue
            problem = check_value(spec, value)
            if problem is not None:
                errors.append(f"{key}: {problem}")
                continue
            values[key] = value
    errors.extend(_document_rules(document, values))
    errors.extend(_newer_keys(values, str(document["schema_version"])))
    if errors:
        raise ProfileError(origin, errors)
    return values


def _check_protection_joints(table: object) -> list[str]:
    if not isinstance(table, dict):
        return [f"{PROTECTION_JOINTS}: must be a table of joint name = true/false, not {_type_name(table)}"]
    errors = []
    for joint, enabled in table.items():
        if joint not in JOINT_NAMES:
            errors.append(f"{PROTECTION_JOINTS}.{joint}: unknown joint{_suggest(joint, JOINT_NAMES)}")
        elif not isinstance(enabled, bool):
            errors.append(f"{PROTECTION_JOINTS}.{joint}: must be true or false, not {_type_name(enabled)}")
    return errors


def _check_control_override(table: Mapping[str, object]) -> list[str]:
    errors = []
    for name in table:
        if name == "protection":
            errors.append(f"{CONTROL_OVERRIDE}.protection: not allowed here; use the [protection] section")
        elif not _CONTROL_OVERRIDE_KEY.fullmatch(name):
            errors.append(f"{CONTROL_OVERRIDE}.{name}: not a control JSON key (lower case letters, digits, '_')")
    return errors


def _document_rules(document: Mapping[str, object], values: Mapping[str, object]) -> list[str]:
    """Rules of the JSON schema that are not per key (dependentRequired, if/then), and the port pairs of
    step 4 where the document sets both ports: a shared profile must be valid on its own, even when a
    run overrides one of the two (the merged values are checked again by the resolver)."""
    errors = [f"{first} and {second} are both {values[first]}; they must differ"
              for first, second in port_conflicts(values)]
    robot = document.get("robot")
    if isinstance(robot, dict) and "version" in robot and "model" not in robot:
        errors.append("robot.version: needs robot.model")
    if values.get("engine.name") in _NON_ISAAC_ENGINES:
        errors.extend(f"engine.{name}: Isaac only, not allowed with engine.name = {values['engine.name']!r}"
                      for name in _ISAAC_ONLY_KEYS if f"engine.{name}" in values)
    return errors


def _newer_keys(values: Mapping[str, object], version: str) -> list[str]:
    """Keys the file's own ``schema_version`` does not have yet.

    A release that reads only that minor would call such a key unknown; with the right version it says that it is
    too old for the file.
    """
    minor = int(version.partition(".")[2])
    return [f'{key}: needs schema_version = "{version_for([key])}" (the file says "{version}")'
            for key in values if key in KEY_BY_NAME and KEY_BY_NAME[key].since_minor > minor]


def port_conflicts(values: Mapping[str, object]) -> list[tuple[str, str]]:
    """Port pairs that must differ but do not (rules outside the schema)."""
    return [(first, second) for first, second in PORT_PAIRS
            if first in values and second in values and values[first] == values[second]]


def check_availability(
    values: Mapping[str, object], describe: Callable[[str], str], honoured: Collection[Needs] = P1_HONOURED
) -> None:
    """Step 7: every key the entry point cannot honour has its default value (Core keys: is absent).

    ``values`` holds the explicitly set keys of all layers; ``describe(key)`` names where a value came
    from, for the message; ``honoured`` is what the entry point and its Core image implement. Raises
    MismatchError (exit 4) with one line per key.
    """
    errors = []
    for key, value in values.items():
        if key in _TABLE_KEYS:
            if _TABLE_KEYS[key] not in honoured:
                errors.append(f"{key} ({describe(key)}): needs {_TABLE_KEYS[key].value}")
            continue
        spec = KEY_BY_NAME[key]
        needs = spec.needs_for(value)
        if needs in honoured:
            continue
        if needs is Needs.CORE or value != spec.default:
            shown = "" if needs is Needs.CORE else f" = {value!r}"
            errors.append(f"{key}{shown} ({describe(key)}): needs {needs.value}")
    if errors:
        raise MismatchError("settings this release cannot honour:\n" + "\n".join(f"  {error}" for error in errors))


def available_keys() -> tuple[KeySpec, ...]:
    """Keys the plant entry point honours, the ones --print-config writes (a key without a value is left out)."""
    return tuple(spec for spec in KEYS if spec.needs in P1_HONOURED)
