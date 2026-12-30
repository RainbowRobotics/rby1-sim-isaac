# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The plant side of the simulator control JSON (contract ``rby1.sim.control`` 1.x, plan task P3.05).

rby1 Core ships one control JSON per robot model in its image, ``<exe_dir>/sim/control/<robot>_<version>.json``
(DEC-10, ``<exe_dir>`` = ``/opt/rby1/core/app`` in engine images). Core drives its virtual joint drivers with
it; the plant reads the joint physics (armature, friction, torque limits) from the same file, so both sides
run one set of numbers. This module:

- reads the image's document and checks it with the rules of the Core loader, in the Core loader's order:
  strict parse, contract version, schema, robot model and joint order, control period, each override, the
  merged document, protection of joints without a protection model; then the one start-up policy of Core's
  that needs no build constants (``servo_model``);
- applies the overrides (profile ``[control_override]`` and ``[protection]``, ``--control-override``,
  ``--no-protection``) as RFC 7386 merge patches, in that order;
- fills the defaults and computes the effective sha256 over the canonical form, which is the hash Core logs
  (``[App] Control JSON: ... (effective sha256 ...)``), so a run can prove both sides use one document;
- writes the effective document for ``app_main --control-json`` (Core takes a single override, the plant may
  have several layers);
- gives the plant typed joint physics.

The schema comes from the image (``<exe_dir>/sim/control/schema/``) when there is one, else from the copy
vendored into this package (a byte-identical snapshot listed in ``tools/ci/control_snapshot.json``). The validator is
:mod:`rby1_sim.models.json_schema_subset`, so the image needs no ``jsonschema``.

Exit codes (DEC-08): an unreadable or invalid document or override exits 3; another contract version, a
document for another robot model, a servo model Core does not implement, or an image without control files
(an older Core image) exits 4.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
import tempfile
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
from functools import lru_cache
from importlib import resources
from pathlib import Path
from typing import Any

from rby1_sim.common.errors import ConfigError, MismatchError
from rby1_sim.models import registry
from rby1_sim.models.json_schema_subset import (
    Finding,
    JsonSchemaSubset,
    UnsupportedSchemaError,
    is_number,
    pointer_append,
)

CONTRACT_NAME = "rby1.sim.control"
SCHEMA_FILE_NAME = "rby1.sim.control.v1.schema.json"
# DEC-10: Core's executable directory in the engine images; Core resolves its data files relative to it.
IMAGE_EXE_DIR = Path("/opt/rby1/core/app")
# Where the plant in an engine container writes the effective document for Core (EffectiveControl.core_arguments);
# the session launcher starts Core with that path, so both sides name one place.
IMAGE_CONTROL_WORK_DIR = Path("/tmp/rby1-sim/control")
# Core's control period (RobotModel::kControlPeriod), also the plant's physics step.
CONTROL_PERIOD_S = 0.002
# P3.02 safety bound: commanded torques are checked against the friction at 1.5x the URDF velocity limit.
SAFETY_VELOCITY_FACTOR = 1.5

PUBLIC_KEYWORD = "x-rby1-public"
OVERRIDE_KEYWORD = "x-rby1-override"
# Rules whose finding is a mismatch (exit 4) rather than an invalid document (exit 3), as in Core's ExitCodeOf.
_MISMATCH_RULES = frozenset({"version", "model", "joints", "servo_model"})

# Core's start-up (ToVirtualJointDriverParams) refuses every other servo law with exit 4 until P2.32 brings
# "firmware"; the plant refuses it too, so it never hashes or hands over a document Core will not run.
CORE_SERVO_MODELS = frozenset({"v1"})

_VENDORED_PACKAGE = "rby1_sim.models"
_VENDORED_DIR = "control_contract"


# --------------------------------------------------------------------------------------------------------------------
# Errors
# --------------------------------------------------------------------------------------------------------------------


class ControlJsonError(ConfigError):
    """A control JSON or override is unreadable or invalid (exit 3)."""

    def __init__(self, finding: Finding, source: str):
        self.finding, self.source = finding, source
        super().__init__(f"{source}: {finding}")


class ControlJsonMismatchError(MismatchError):
    """A control JSON of another contract version or another robot model (exit 4)."""

    def __init__(self, finding: Finding, source: str):
        self.finding, self.source = finding, source
        super().__init__(f"{source}: {finding}")


def _refuse_if_any(findings: Sequence[Finding], source: str) -> None:
    """One reason per defect: the first finding, with the exit code of the whole list (Core's Refuse)."""
    if not findings:
        return
    if any(finding.rule in _MISMATCH_RULES for finding in findings):
        raise ControlJsonMismatchError(findings[0], source)
    raise ControlJsonError(findings[0], source)


# --------------------------------------------------------------------------------------------------------------------
# Strict parsing, merge patch, canonical form
# --------------------------------------------------------------------------------------------------------------------


class _StrictJsonError(ValueError):
    pass


def _reject_duplicate_keys(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise _StrictJsonError(f"duplicate key '{key}'")
        result[key] = value
    return result


def _reject_constant(token: str) -> float:
    raise _StrictJsonError(f"'{token}' is not JSON (NaN and Infinity are not allowed)")


def _finite_float(token: str) -> float:
    value = float(token)
    if not math.isfinite(value):
        raise _StrictJsonError(f"number '{token[:32]}' overflows binary64")
    return value


def _finite_int(token: str) -> int:
    # Core holds every number as an integer or a binary64; an integer literal beyond binary64 is refused there.
    value = int(token)
    if abs(value) > 1.7976931348623157e308:
        raise _StrictJsonError(f"number '{token[:32]}...' overflows binary64")
    return value


def _reject_lone_surrogates(value: Any) -> None:
    # json.loads accepts an unpaired "\ud800" escape; Core refuses it, and such a string has no UTF-8 form to hash.
    stack = [value]
    while stack:
        item = stack.pop()
        if isinstance(item, dict):
            stack.extend(item)
            stack.extend(item.values())
        elif isinstance(item, list):
            stack.extend(item)
        elif isinstance(item, str):
            try:
                item.encode("utf-8")
            except UnicodeEncodeError:
                raise _StrictJsonError(f"invalid JSON: unpaired surrogate in string {item[:32]!r}") from None


def loads_strict(text: str | bytes, source: str) -> Any:
    """Parse JSON as Core's loader does: UTF-8 without byte order mark, no duplicate keys, no NaN/Infinity, finite
    numbers, no unpaired surrogates, nothing after the value. Raises ControlJsonError (exit 3, rule ``parse``)."""
    try:
        if isinstance(text, bytes):
            text = text.decode("utf-8")  # strict; a byte order mark stays and json refuses it below
        document = json.loads(text, object_pairs_hook=_reject_duplicate_keys, parse_constant=_reject_constant,
                              parse_float=_finite_float, parse_int=_finite_int)
        _reject_lone_surrogates(document)
    except UnicodeDecodeError as error:
        raise ControlJsonError(Finding("", "parse", f"invalid JSON: not UTF-8: {error}"), source) from None
    except json.JSONDecodeError as error:
        raise ControlJsonError(Finding("", "parse", f"invalid JSON: {error}"), source) from None
    except ValueError as error:  # the hooks above, and int() of an over-long digit string
        raise ControlJsonError(Finding("", "parse", str(error)), source) from None
    return document


def merge_patch(target: Any, patch: Any) -> Any:
    """RFC 7386 JSON Merge Patch; returns a new value and leaves the inputs unchanged."""
    if not isinstance(patch, dict):
        return copy.deepcopy(patch)
    result = copy.deepcopy(target) if isinstance(target, dict) else {}
    for key, value in patch.items():
        if value is None:
            result.pop(key, None)
        else:
            result[key] = merge_patch(result.get(key), value)
    return result


def _canonical_number(value: int | float) -> str:
    # printf("%.17g") of the binary64 value: round-trip exact, identical in C and Python, independent of how the
    # literal was written (2000, 2000.0 and 2e3 are one value). Zero drops its sign.
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{value!r} has no canonical form")
    return "0" if number == 0 else "%.17g" % number


def canonical_text(value: Any) -> str:
    """The canonical serialization the effective sha256 covers (Core control README, "Canonical form").

    Object keys sorted by code point, no whitespace, minimal string escapes with non-ASCII kept, every number
    as ``%.17g`` of its binary64 value.
    """
    if isinstance(value, dict):
        members = (f"{json.dumps(key, ensure_ascii=False)}:{canonical_text(value[key])}" for key in sorted(value))
        return "{" + ",".join(members) + "}"
    if isinstance(value, list):
        return "[" + ",".join(canonical_text(item) for item in value) + "]"
    if isinstance(value, bool) or value is None:
        return json.dumps(value)
    if is_number(value):
        return _canonical_number(value)
    if isinstance(value, str):
        return json.dumps(value, ensure_ascii=False)
    raise ValueError(f"{type(value).__name__} is not a JSON value")


def canonical_sha256(value: Any) -> str:
    """sha256 of the UTF-8 canonical text: stable under key order, whitespace and number spelling."""
    return hashlib.sha256(canonical_text(value).encode("utf-8")).hexdigest()


# --------------------------------------------------------------------------------------------------------------------
# Schema
# --------------------------------------------------------------------------------------------------------------------


def _parse_version(text: object) -> tuple[int, int] | None:
    # MAJOR.MINOR without leading zeros; parts compare by value at any length, as in Core and the P2.07 checker.
    if not isinstance(text, str) or text.count(".") != 1:
        return None
    parts = text.split(".")
    if not all(part.isascii() and part.isdigit() and (part == "0" or not part.startswith("0")) for part in parts):
        return None
    return int(parts[0]), int(parts[1])


class ControlSchema:
    """The control JSON schema and the contract rules around it (version policy, overrides, defaults)."""

    def __init__(self, document: Mapping[str, Any], origin: str):
        try:
            self._subset = JsonSchemaSubset(document)
            self.contract = self._subset.resolve(document["properties"]["schema"])["const"]
            versions = [_parse_version(v) for v in self._subset.resolve(document["properties"]["schema_version"])["enum"]]
        except UnsupportedSchemaError as error:
            raise MismatchError(f"{origin}: this rby1_sim cannot read the control JSON schema ({error}); use an "
                                "rby1_sim release made for this Core image") from None
        except (KeyError, TypeError) as error:
            raise ConfigError(f"{origin}: not a control JSON schema (missing {error})") from None
        if self.contract != CONTRACT_NAME or not any(versions):
            raise ConfigError(f"{origin}: not a {CONTRACT_NAME} schema")
        self.origin = origin
        self.reader_version: tuple[int, int] = max(v for v in versions if v is not None)

    @classmethod
    def load(cls, path: Path) -> ControlSchema:
        try:
            data = path.read_bytes()
        except OSError as error:
            raise ConfigError(f"control JSON schema {path} cannot be read: {error}") from None
        return cls(loads_strict(data, str(path)), str(path))

    @staticmethod
    def vendored() -> ControlSchema:
        """The schema snapshot shipped in this package (used where no Core image is at hand)."""
        return _vendored_schema()

    @classmethod
    def for_control_dir(cls, control_dir: Path) -> ControlSchema:
        """The schema installed next to the control JSON files, else the vendored snapshot.

        The image's schema wins: it is the one its Core was compiled with, so a newer minor version of the
        contract in a newer image is read with its own schema.
        """
        shipped = control_dir / "schema" / SCHEMA_FILE_NAME
        return cls.load(shipped) if shipped.is_file() else cls.vendored()

    @property
    def subset(self) -> JsonSchemaSubset:
        return self._subset

    @property
    def reader_version_text(self) -> str:
        return f"{self.reader_version[0]}.{self.reader_version[1]}"

    # ---- documents ---------------------------------------------------------------------------------------------

    def version_findings(self, document: Any) -> list[Finding]:
        """A well-formed version this reader cannot read (DEC-20: exit 4). Anything else wrong with ``schema`` or
        ``schema_version`` is left to the schema check: that document is invalid, not merely newer."""
        if not isinstance(document, dict) or document.get("schema") != self.contract:
            return []
        text = document.get("schema_version")
        version = _parse_version(text)
        if version is None:
            return []
        if version[0] != self.reader_version[0]:
            message = (f"{self.contract} {text} is another major version than this reader's "
                       f"{self.reader_version_text}; use an rby1_sim release that reads {version[0]}.x")
        elif version > self.reader_version:
            message = (f"{self.contract} {text} is newer than this reader's {self.reader_version_text}; it needs a "
                       f"reader >= {text}")
        else:
            return []
        return [Finding("/schema_version", "version", message)]

    def check_document(self, document: Any) -> list[Finding]:
        """Version first: a document of an unreadable version reports that alone, not the schema errors its newer
        keys cause."""
        return self.version_findings(document) or self._subset.validate(document)

    def check_override(self, patch: Any) -> list[Finding]:
        """An override is an object that leaves the identity keys alone; unknown keys are left to the merged check."""
        if not isinstance(patch, dict):
            return [Finding("", "override", "an override must be a JSON object")]
        findings: list[Finding] = []

        def walk(value: Mapping[str, Any], node: Any, pointer: str) -> None:
            for key in sorted(value):
                child = self._subset.child_schema(node, key)
                child_pointer = pointer_append(pointer, key)
                if child is None:
                    continue
                if child.get(OVERRIDE_KEYWORD) is False:
                    findings.append(Finding(child_pointer, "override", "identity key cannot be overridden"))
                elif isinstance(value[key], dict):
                    walk(value[key], child, child_pointer)

        walk(patch, self._subset.schema, "")
        return findings

    def fill_defaults(self, document: Mapping[str, Any]) -> dict[str, Any]:
        """Writes the option defaults the document leaves out (top-level options and the members of the option
        objects), so writing a default explicitly does not change the effective hash."""
        result = copy.deepcopy(dict(document))
        for key, child in self._subset.schema["properties"].items():
            child = self._subset.resolve(child)
            if "default" in child:
                result.setdefault(key, copy.deepcopy(child["default"]))
                continue
            member_defaults = {name: copy.deepcopy(member["default"])
                               for name, member in ((n, self._subset.resolve(m))
                                                    for n, m in child.get("properties", {}).items())
                               if "default" in member}
            if member_defaults:
                given = result.get(key)
                result[key] = {**member_defaults, **(given if isinstance(given, dict) else {})}
        return result

    # ---- overrides from rby1-sim's own inputs ------------------------------------------------------------------

    def patch_findings(self, patch: Any, joint_names: Iterable[str], *, public_only: bool = False) -> list[Finding]:
        """Profile step 9 and ``--control-override`` without a Core image: what can be judged on the patch alone.

        Every key exists in the schema, no identity key, leaf values have the schema's type, enum and bounds,
        numbers are finite, joint names are joints of the selected robot; with ``public_only`` (the public profile,
        DEC-40) every key is also public. ``null`` (delete) and required keys are judged on the merged document,
        which needs the image's control JSON.
        """
        if not isinstance(patch, dict):
            return [Finding("", "override", "an override must be a JSON object")]
        joints = frozenset(joint_names)
        findings: list[Finding] = []

        def walk(value: Mapping[str, Any], node: Any, pointer: str) -> None:
            for key in sorted(value):
                child_value = value[key]
                child_pointer = pointer_append(pointer, key)
                if pointer == "/joints" and key not in joints:
                    findings.append(Finding(child_pointer, "joints", f"{key!r} is not a joint of this robot"))
                    continue
                child = self._subset.child_schema(node, key)
                if child is None:
                    findings.append(Finding(child_pointer, "schema:additionalProperties", "unknown key"))
                elif public_only and child.get(PUBLIC_KEYWORD) is False:
                    findings.append(Finding(child_pointer, "public", "key is not public and cannot be overridden "
                                                                     "here"))
                elif child.get(OVERRIDE_KEYWORD) is False:
                    findings.append(Finding(child_pointer, "override", "identity key cannot be overridden"))
                elif child_value is None:
                    continue
                elif isinstance(child_value, float) and not math.isfinite(child_value):
                    findings.append(Finding(child_pointer, "parse", "not a finite number"))
                elif isinstance(child_value, dict) and child.get("type") == "object":
                    walk(child_value, child, child_pointer)
                else:
                    findings.extend(self._subset.validate_node(child, child_value, child_pointer))

        walk(patch, self._subset.schema, "")
        return findings

    def public_findings(self, value: Any) -> list[Finding]:
        """Keys that are not public (``x-rby1-public: false``), wherever they appear in ``value``."""
        findings: list[Finding] = []

        def walk(item: Any, node: Any, pointer: str) -> None:
            if not isinstance(item, dict) or node is None:
                return
            for key in sorted(item):
                child = self._subset.child_schema(node, key)
                child_pointer = pointer_append(pointer, key)
                if child is not None and child.get(PUBLIC_KEYWORD) is False:
                    findings.append(Finding(child_pointer, "public", "key is not public"))
                else:
                    walk(item[key], child, child_pointer)

        walk(value, self._subset.schema, "")
        return findings


@lru_cache(maxsize=1)
def _vendored_schema() -> ControlSchema:
    resource = resources.files(_VENDORED_PACKAGE).joinpath(_VENDORED_DIR, SCHEMA_FILE_NAME)
    origin = f"{_VENDORED_PACKAGE}/{_VENDORED_DIR}/{SCHEMA_FILE_NAME}"
    return ControlSchema(loads_strict(resource.read_bytes(), origin), origin)


# --------------------------------------------------------------------------------------------------------------------
# The robot model a document must match
# --------------------------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class ControlModel:
    """What a control JSON must match for one robot model: Core's compile-time identity of that model."""

    robot: str
    model_version: str
    joint_names: tuple[str, ...]
    # Joints without a protection model (Dynamixel heads, DEC-32); their protection switch must be off.
    joints_without_protection_model: tuple[str, ...] = ()
    dt: float = CONTROL_PERIOD_S

    @classmethod
    def of(cls, model: registry.ModelId) -> ControlModel:
        return cls.of_variant(model, registry.model_config(model).cpp_joint_names)

    @classmethod
    def of_variant(cls, model: registry.ModelId, joint_names: Sequence[str]) -> ControlModel:
        """Any Core variant, also one the plant does not run (the MuJoCo mapping is compared on all of them)."""
        # Core drives head_0/head_1 as Dynamixel servos on UB and on v1.0/v1.1 of A and M (Core HAL).
        dynamixel_heads = model.robot == "ub" or model.version in ("1.0", "1.1")
        return cls(
            robot=model.robot,
            model_version=model.version,
            joint_names=tuple(joint_names),
            joints_without_protection_model=("head_0", "head_1") if dynamixel_heads else (),
        )

    @property
    def file_name(self) -> str:
        """``<robot>_<version>.json``, the installed file name (DEC-10)."""
        return f"{self.robot}_{self.model_version}.json"

    def model_findings(self, document: Mapping[str, Any]) -> list[Finding]:
        robot, version = document["robot"], document["model_version"]
        if (robot, version) != (self.robot, self.model_version):
            return [Finding("/robot", "model", f"control JSON for robot {robot} v{version}, but the simulated robot "
                                               f"is {self.robot} v{self.model_version} (use {self.file_name})")]
        if tuple(document["joint_order"]) != self.joint_names:
            return [Finding("/joint_order", "joints", "joint_order differs from the robot's joint order")]
        return []

    def dt_findings(self, document: Mapping[str, Any]) -> list[Finding]:
        if float(document["dt"]) != self.dt:
            return [Finding("/dt", "dt", f"dt {document['dt']} s differs from the control period {self.dt} s")]
        return []

    def protection_model_findings(self, document: Mapping[str, Any]) -> list[Finding]:
        return [Finding(f"/joints/{joint}/protection/enabled", "protection_model",
                        f"{joint} has no protection model on this robot; protection.enabled must be false")
                for joint in self.joints_without_protection_model
                if document["joints"][joint]["protection"]["enabled"]]


# --------------------------------------------------------------------------------------------------------------------
# The effective control JSON
# --------------------------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class ControlOverride:
    """One merge patch layer and where it came from (for messages). ``text`` is set for JSON given as text, so it
    is parsed by the same strict rules as in Core.

    ``public_only`` marks a layer of the public typed profile (``[control_override]``, DEC-40): reader step 9
    refuses its non-public keys. Other layers follow Core, which accepts any schema key in an override (the
    system-identification overrides of P6.03 carry ``provenance.identification``).
    """

    source: str
    patch: Mapping[str, Any] | None = None
    text: str | None = None
    public_only: bool = False

    def parsed(self) -> Any:
        return loads_strict(self.text, self.source) if self.text is not None else self.patch


@dataclass(frozen=True)
class JointPhysics:
    """The control JSON values the plant applies to one joint (units as in the control JSON)."""

    name: str
    armature: float  # [kg*m^2], applied by the plant in every friction model
    static_friction: float  # [N*m]
    dynamic_friction: float  # [N*m]
    viscous_friction: float  # [N*m*s/rad]
    torque_mode_friction: bool  # Core adds friction to this joint's torque when friction.model is "torque"
    torque_limit: float  # [N*m], Core's driver clip


@dataclass(frozen=True)
class EngineFriction:
    """Joint friction the physics engine applies (PhysX joint friction, MuJoCo frictionloss/damping)."""

    static: float
    dynamic: float
    viscous: float


_NO_ENGINE_FRICTION = EngineFriction(0.0, 0.0, 0.0)


@dataclass(frozen=True)
class EffectiveControl:
    """The control JSON after the overrides, with the defaults filled: the document Core hashes and runs."""

    source: Path  # the control JSON that was read
    overrides: tuple[ControlOverride, ...]
    # Read only: ``sha256`` is its hash. A plain dict, so it serializes as it is.
    document: Mapping[str, Any]
    sha256: str
    schema_origin: str  # the schema file the document was checked with

    @property
    def friction_model(self) -> str:
        return self.document["friction"]["model"]

    @property
    def joint_names(self) -> tuple[str, ...]:
        return tuple(self.document["joint_order"])

    def joint(self, name: str) -> JointPhysics:
        entry = self.document["joints"][name]
        servo, physics = entry["servo"], entry["physics"]
        return JointPhysics(
            name=name,
            armature=float(physics["armature"]),
            static_friction=float(physics["static_friction"]),
            dynamic_friction=float(physics["dynamic_friction"]),
            viscous_friction=float(physics["viscous_friction"]),
            torque_mode_friction=bool(physics["torque_mode_friction"]),
            torque_limit=float(servo["torque_limit"]),
        )

    def joints(self) -> tuple[JointPhysics, ...]:
        """Every joint in Core's joint order (``joint_order``)."""
        return tuple(self.joint(name) for name in self.joint_names)

    def engine_friction(self, name: str) -> EngineFriction:
        """What the engine must apply (DEC-03): the joint's friction with ``engine``, nothing with ``torque`` (Core
        adds it to the commanded torque) or ``none``."""
        if self.friction_model != "engine":
            return _NO_ENGINE_FRICTION
        joint = self.joint(name)
        return EngineFriction(joint.static_friction, joint.dynamic_friction, joint.viscous_friction)

    def safety_torque_bound(self, name: str, urdf_velocity_limit: float) -> float:
        """P3.02 bound on a commanded torque: ``torque_limit + fc + fv * 1.5 * v_max`` [N*m].

        A torque beyond it cannot come from a healthy Core (driver clip plus the largest torque-mode friction it
        can add), so the plant treats it as a fault instead of applying it.
        """
        joint = self.joint(name)
        return (joint.torque_limit + joint.dynamic_friction
                + joint.viscous_friction * SAFETY_VELOCITY_FACTOR * abs(urdf_velocity_limit))

    def effective_json(self) -> str:
        """The effective document as JSON text that reads back to the same values (Core's hash of it is ``sha256``).

        Python writes each float as its shortest round-trip decimal, so every binary64 survives the round trip.
        """
        return json.dumps(self.document, indent=2, sort_keys=True, ensure_ascii=False, allow_nan=False) + "\n"

    def write_effective(self, path: Path) -> Path:
        """Write :meth:`effective_json` atomically (a temporary file renamed into place)."""
        path.parent.mkdir(parents=True, exist_ok=True)
        fd, temporary = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as stream:
                stream.write(self.effective_json())
            os.replace(temporary, path)
        except BaseException:
            Path(temporary).unlink(missing_ok=True)
            raise
        return path

    def core_arguments(self, work_dir: Path) -> list[str]:
        """``app_main`` arguments that make Core run this document.

        Without overrides Core reads the file the plant read. With overrides the effective document is written to
        ``work_dir`` and passed whole: ``app_main`` takes one ``--control-override``, the plant may have several
        layers, and RFC 7386 patches cannot always be folded into one (a deletion followed by a re-creation).
        """
        if not self.overrides:
            return ["--control-json", str(self.source)]
        name = f"{self.source.stem}.effective.json"
        return ["--control-json", str(self.write_effective(work_dir / name))]


def effective_file_name(model: ControlModel) -> str:
    """Name of the effective document :meth:`EffectiveControl.core_arguments` writes for ``model``."""
    return f"{Path(model.file_name).stem}.effective.json"


def image_control_dir(exe_dir: Path = IMAGE_EXE_DIR) -> Path:
    """``<exe_dir>/sim/control`` (DEC-10)."""
    return exe_dir / "sim" / "control"


def image_core_has_control_json(exe_dir: Path = IMAGE_EXE_DIR) -> bool:
    """Whether the Core installed next to the plant reads control JSON (DEC-05: and speaks plant protocol v1).

    Core's own ``build_info.json`` (contract ``rby1.core.build_info`` 1.0 or 1.1) names its control JSON, null when
    it has none; the version string cannot tell (a P2 Core still reports 0.12.0). No readable document: an older
    Core.
    """
    try:
        document = json.loads((exe_dir / "build_info.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return False
    return isinstance(document, dict) and isinstance(document.get("control_json"), dict)


def _start_up_findings(effective: Mapping[str, Any]) -> list[Finding]:
    """Core's start-up policy beyond the loader that needs no build constants (``LoadControlConfigForRun``)."""
    servo_model = effective.get("servo_model")
    if servo_model in CORE_SERVO_MODELS:
        return []
    return [Finding("/servo_model", "servo_model", f"servo_model {servo_model!r} is not implemented in Core yet "
                                                    "(P2.32); use 'v1'")]


def load_control(
    model: registry.ModelId | ControlModel,
    *,
    control_json: Path | None = None,
    control_dir: Path | None = None,
    overrides: Sequence[ControlOverride] = (),
    schema: ControlSchema | None = None,
) -> EffectiveControl:
    """Read, check, merge and hash a control JSON as Core's loader does (``LoadControlConfig``).

    ``control_json`` names the file; else it is ``<control_dir>/<robot>_<version>.json``, ``control_dir`` being
    the image's (:func:`image_control_dir`) by default. ``schema`` defaults to the one installed in
    ``control_dir``, else the vendored snapshot, also for a ``control_json`` elsewhere (a user's copy, the plant's
    own effective file in a session directory): the image's Core reads every document with its own schema.

    One reason per defect, in Core's order: parse (3), contract version (4), schema (3), robot/model
    version/joint order (4), dt (3), each override's parse and identity keys (3), the merged document (3),
    protection of joints without a protection model (3); then Core's start-up refusal of a servo model it does
    not implement (4). The parameter checks of Core's driver, observation and protection constructors need its
    compiled constants and stay Core's (exit 3 from ``app_main``).

    An image without ``<robot>_<version>.json`` is an older Core image than this rby1_sim needs (exit 4); a named
    ``control_json`` that cannot be read is a configuration error (3), as in Core.
    """
    expected = model if isinstance(model, ControlModel) else ControlModel.of(model)
    directory = control_dir if control_dir is not None else image_control_dir()
    path = control_json if control_json is not None else directory / expected.file_name
    if schema is None:
        schema = ControlSchema.for_control_dir(directory)
    source = str(path)
    try:
        data = path.read_bytes()
    except FileNotFoundError:
        if control_json is None:
            raise MismatchError(f"no control JSON at {path}: the Core image has no simulator control files (Core "
                                "0.12.0 or older, or not an engine image); use a newer Core image") from None
        raise ControlJsonError(Finding("", "parse", "cannot read the file: no such file"), source) from None
    except OSError as error:
        raise ControlJsonError(Finding("", "parse", f"cannot read the file: {error}"), source) from None

    base = loads_strict(data, source)
    _refuse_if_any(schema.check_document(base), source)
    _refuse_if_any(expected.model_findings(base), source)
    _refuse_if_any(expected.dt_findings(base), source)

    document = base
    for layer in overrides:
        patch = layer.parsed()
        _refuse_if_any(schema.check_override(patch), layer.source)
        document = merge_patch(document, patch)
    merged_source = source if not overrides else f"{source} with {', '.join(o.source for o in overrides)}"
    if overrides:
        _refuse_if_any(schema.check_document(document), merged_source)
    _refuse_if_any(expected.protection_model_findings(document), merged_source)

    effective = schema.fill_defaults(document)
    _refuse_if_any(_start_up_findings(effective), merged_source)
    return EffectiveControl(source=path, overrides=tuple(overrides), document=effective,
                            sha256=canonical_sha256(effective), schema_origin=schema.origin)
