# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Validator for the JSON Schema 2020-12 keywords the control JSON schema uses (``rby1.sim.control``).

The simulator image has no ``jsonschema`` package, and the contract must be judged the same way the rby1
Core loader judges it. This module is the Python twin of Core's ``JsonSchemaSubset``: the same keyword set,
the same rule names (``schema:<keyword>``), the same JSON pointers, the same evaluation order and the same
sort, so the shared fixture manifest pins both to one finding per defect.

Interpreter pattern: the schema document itself is walked at validation time instead of being translated
into Python checks by hand, so the validator cannot drift from the schema file. A schema with a keyword
outside the subset is refused when it is loaded (:class:`UnsupportedSchemaError`): a newer schema that needs
a new keyword fails loudly instead of being half checked.
"""
from __future__ import annotations

import math
import re
from collections.abc import Mapping
from dataclasses import dataclass
from functools import lru_cache
from typing import Any

_REF_PREFIX = "#/$defs/"

# Keywords that only describe; x-* keys are the contract's own annotations (x-rby1-public, ...).
_ANNOTATIONS = frozenset({"$schema", "$id", "$defs", "$comment", "title", "description", "default", "examples"})
_ASSERTIONS = frozenset({
    "$ref", "type", "const", "enum", "minimum", "maximum", "exclusiveMinimum", "exclusiveMaximum", "minLength",
    "maxLength", "pattern", "items", "uniqueItems", "minItems", "maxItems", "properties", "additionalProperties",
    "required", "propertyNames", "allOf", "if", "then", "else",
})
_SUBSCHEMA_KEYWORDS = ("additionalProperties", "items", "propertyNames", "if", "then", "else")
_SHORTEN_AT = 80


class UnsupportedSchemaError(ValueError):
    """The schema uses a keyword or a reference this validator does not implement."""


@dataclass(frozen=True)
class Finding:
    """One contract violation: where it is (JSON pointer, "" for the root) and which rule it breaks."""

    pointer: str
    rule: str
    message: str

    def __str__(self) -> str:
        return f"{self.pointer or '/'}: [{self.rule}] {self.message}"


def is_number(value: object) -> bool:
    # bool is an int in Python, but true is not a number in JSON.
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _is_integer(value: object) -> bool:
    # Draft 2020-12: any number with a zero fractional part is an integer (2.0 too).
    if isinstance(value, bool):
        return False
    if isinstance(value, int):
        return True
    return isinstance(value, float) and math.isfinite(value) and value.is_integer()


_TYPE_CHECKS = {
    "object": lambda v: isinstance(v, dict),
    "array": lambda v: isinstance(v, list),
    "string": lambda v: isinstance(v, str),
    "boolean": lambda v: isinstance(v, bool),
    "null": lambda v: v is None,
    "number": is_number,
    "integer": _is_integer,
}


def json_values_equal(a: object, b: object) -> bool:
    """JSON equality as JSON Schema defines it: numbers by value (2000 == 2000.0), booleans are not numbers."""
    if is_number(a) and is_number(b):
        if isinstance(a, int) and isinstance(b, int):
            return a == b
        return float(a) == float(b)
    if is_number(a) or is_number(b) or type(a) is not type(b):
        return False
    if isinstance(a, list):
        return len(a) == len(b) and all(json_values_equal(x, y) for x, y in zip(a, b))
    if isinstance(a, dict):
        return a.keys() == b.keys() and all(json_values_equal(a[key], b[key]) for key in a)
    return a == b


def pointer_append(pointer: str, token: str) -> str:
    """``pointer`` + ``/token`` with RFC 6901 escaping of '~' and '/'."""
    return f"{pointer}/{token.replace('~', '~0').replace('/', '~1')}"


@lru_cache(maxsize=64)
def _ecmascript_pattern(pattern: str) -> re.Pattern[str]:
    """Compile a JSON Schema pattern with ECMAScript anchor meaning, as Core's std::regex does.

    Python's ``$`` also matches before a final newline, ECMAScript's does not, so "abc\\n" would pass
    ``^abc$`` here and fail in Core. An unescaped ``$`` outside a character class becomes ``\\Z``.
    """
    out: list[str] = []
    in_class = escaped = False
    for char in pattern:
        if escaped:
            out.append(char)
            escaped = False
        elif char == "\\":
            out.append(char)
            escaped = True
        elif in_class:
            out.append(char)
            in_class = char != "]"
        elif char == "[":
            out.append(char)
            in_class = True
        else:
            out.append(r"\Z" if char == "$" else char)
    return re.compile("".join(out))


def _shorten(value: object) -> str:
    text = repr(value)
    return text if len(text) <= _SHORTEN_AT else text[:_SHORTEN_AT] + "..."


class JsonSchemaSubset:
    """Validates documents against one schema of the supported keyword subset (see the module doc)."""

    def __init__(self, schema: Mapping[str, Any]):
        if not isinstance(schema, dict):
            raise UnsupportedSchemaError("JSON schema: the root is not an object")
        self._schema = schema
        self._check_supported(schema, "")
        for name, node in schema.get("$defs", {}).items():
            self._check_supported(node, f"/$defs/{name}")

    @property
    def schema(self) -> Mapping[str, Any]:
        return self._schema

    # ---- schema navigation -------------------------------------------------------------------------------------

    def resolve(self, node: Any) -> Any:
        """``node`` with a local ``$ref`` replaced by its target; sibling keywords of the ``$ref`` win."""
        if not isinstance(node, dict) or "$ref" not in node:
            return node
        merged = {**self._ref_target(node["$ref"]), **{k: v for k, v in node.items() if k != "$ref"}}
        return self.resolve(merged)

    def child_schema(self, node: Any, key: str) -> dict[str, Any] | None:
        """Schema of member ``key`` of an object validated by ``node`` (resolved), or None if it has none."""
        resolved = self.resolve(node)
        if not isinstance(resolved, dict):
            return None
        properties = resolved.get("properties", {})
        if key in properties:
            return self.resolve(properties[key])
        additional = resolved.get("additionalProperties")
        return self.resolve(additional) if isinstance(additional, dict) else None

    # ---- validation --------------------------------------------------------------------------------------------

    def validate(self, instance: Any) -> list[Finding]:
        """Every finding against the whole schema, sorted by (pointer, rule) as Core sorts them."""
        return self.validate_node(self._schema, instance, "")

    def validate_node(self, node: Any, instance: Any, pointer: str = "") -> list[Finding]:
        """Findings of ``instance`` against one subschema (for a merge patch's leaf values), sorted."""
        findings: list[Finding] = []
        self._validate(node, instance, pointer, findings)
        # A stable sort, so findings at one (pointer, rule) keep their evaluation order, as std::stable_sort does.
        findings.sort(key=lambda finding: (finding.pointer, finding.rule))
        return findings

    # ---- internals ---------------------------------------------------------------------------------------------

    def _ref_target(self, ref: object) -> dict[str, Any]:
        if not isinstance(ref, str) or not ref.startswith(_REF_PREFIX):
            raise UnsupportedSchemaError(f"JSON schema: unsupported $ref {ref!r} (only #/$defs/<name>)")
        target = self._schema.get("$defs", {}).get(ref.removeprefix(_REF_PREFIX))
        if target is None:
            raise UnsupportedSchemaError(f"JSON schema: $ref {ref!r} has no target")
        return target

    def _check_supported(self, node: Any, where: str) -> None:
        if isinstance(node, bool):
            return
        if not isinstance(node, dict):
            raise UnsupportedSchemaError(f"JSON schema: {where or '/'} is not a schema")
        for keyword, value in node.items():
            if keyword in _ANNOTATIONS or keyword.startswith("x-"):
                continue
            if keyword not in _ASSERTIONS:
                raise UnsupportedSchemaError(
                    f"JSON schema: keyword {keyword!r} at {where or '/'} is not implemented by the rby1_sim "
                    "control JSON validator")
            if keyword == "properties":
                for name, child in value.items():
                    self._check_supported(child, f"{where}/properties/{name}")
            elif keyword == "allOf":
                for index, child in enumerate(value):
                    self._check_supported(child, f"{where}/allOf/{index}")
            elif keyword in _SUBSCHEMA_KEYWORDS:
                self._check_supported(value, f"{where}/{keyword}")
            elif keyword == "$ref":
                self._ref_target(value)
            elif keyword == "pattern":
                try:
                    _ecmascript_pattern(value)
                except re.error as error:
                    raise UnsupportedSchemaError(f"JSON schema: pattern at {where}: {error}") from None

    # Keyword order is Core's (ValidateNode); the final sort only reorders across (pointer, rule).
    def _validate(self, node: Any, instance: Any, pointer: str, findings: list[Finding]) -> None:
        def add(keyword: str, message: str) -> None:
            findings.append(Finding(pointer, f"schema:{keyword}", message))

        if isinstance(node, bool):
            if not node:
                add("false", "no value is allowed here")
            return
        if "$ref" in node:
            self._validate(self._ref_target(node["$ref"]), instance, pointer, findings)
        if "type" in node:
            types = [node["type"]] if isinstance(node["type"], str) else node["type"]
            if not any(_TYPE_CHECKS[name](instance) for name in types):
                add("type", f"{_shorten(instance)} is not of type {node['type']!r}")
        if "const" in node and not json_values_equal(instance, node["const"]):
            add("const", f"{_shorten(node['const'])} was expected, got {_shorten(instance)}")
        if "enum" in node and not any(json_values_equal(instance, value) for value in node["enum"]):
            add("enum", f"{_shorten(instance)} is not one of {_shorten(node['enum'])}")
        if is_number(instance):
            self._validate_number(node, float(instance), instance, add)
        if isinstance(instance, str):
            self._validate_string(node, instance, add)
        if isinstance(instance, list):
            self._validate_array(node, instance, pointer, findings, add)
        if isinstance(instance, dict):
            self._validate_object(node, instance, pointer, findings, add)
        for sub in node.get("allOf", ()):
            self._validate(sub, instance, pointer, findings)
        if "if" in node:
            probe: list[Finding] = []
            self._validate(node["if"], instance, pointer, probe)
            branch = node.get("then" if not probe else "else")
            if branch is not None:
                self._validate(branch, instance, pointer, findings)

    @staticmethod
    def _validate_number(node: Mapping[str, Any], value: float, instance: object, add) -> None:
        # Core compares binary64 values; float() makes an integer literal compare the same way.
        if "minimum" in node and value < float(node["minimum"]):
            add("minimum", f"{_shorten(instance)} is less than the minimum of {node['minimum']}")
        if "maximum" in node and value > float(node["maximum"]):
            add("maximum", f"{_shorten(instance)} is greater than the maximum of {node['maximum']}")
        if "exclusiveMinimum" in node and value <= float(node["exclusiveMinimum"]):
            add("exclusiveMinimum", f"{_shorten(instance)} is less than or equal to the minimum of "
                                    f"{node['exclusiveMinimum']}")
        if "exclusiveMaximum" in node and value >= float(node["exclusiveMaximum"]):
            add("exclusiveMaximum", f"{_shorten(instance)} is greater than or equal to the maximum of "
                                    f"{node['exclusiveMaximum']}")

    @staticmethod
    def _validate_string(node: Mapping[str, Any], text: str, add) -> None:
        # len() counts code points, as Core's CodePointCount does.
        if "minLength" in node and len(text) < node["minLength"]:
            add("minLength", f"{_shorten(text)} is too short")
        if "maxLength" in node and len(text) > node["maxLength"]:
            add("maxLength", f"{_shorten(text)} is too long")
        # Patterns are unanchored searches; the contract's patterns carry their own ^...$.
        if "pattern" in node and _ecmascript_pattern(node["pattern"]).search(text) is None:
            add("pattern", f"{_shorten(text)} does not match {node['pattern']!r}")

    def _validate_array(self, node: Mapping[str, Any], items: list, pointer: str, findings: list[Finding],
                        add) -> None:
        if "minItems" in node and len(items) < node["minItems"]:
            add("minItems", "too few items")
        if "maxItems" in node and len(items) > node["maxItems"]:
            add("maxItems", "too many items")
        if node.get("uniqueItems") is True and any(
            json_values_equal(items[i], items[j]) for i in range(len(items)) for j in range(i + 1, len(items))
        ):
            add("uniqueItems", f"{_shorten(items)} has non-unique elements")  # one finding per array
        if "items" in node:
            for index, item in enumerate(items):
                self._validate(node["items"], item, pointer_append(pointer, str(index)), findings)

    def _validate_object(self, node: Mapping[str, Any], instance: Mapping[str, Any], pointer: str,
                         findings: list[Finding], add) -> None:
        for key in node.get("required", ()):
            if key not in instance:
                add("required", f"{key!r} is a required property")
        properties = node.get("properties", {})
        additional = node.get("additionalProperties")
        unexpected = []
        # Core's objects iterate in key order (std::map); the same order keeps ties in the same sequence.
        for key in sorted(instance):
            if key in properties:
                self._validate(properties[key], instance[key], pointer_append(pointer, key), findings)
            elif additional is False:
                unexpected.append(key)
            elif isinstance(additional, dict):
                self._validate(additional, instance[key], pointer_append(pointer, key), findings)
        if unexpected:
            names = ", ".join(repr(name) for name in unexpected)
            add("additionalProperties", f"Additional properties are not allowed ({names} unexpected)")
        if "propertyNames" in node:
            for key in sorted(instance):
                probe: list[Finding] = []
                self._validate(node["propertyNames"], key, pointer, probe)
                # The rule names the keyword the key broke, not the inner one (Core and the P2.07 checker).
                findings.extend(Finding(pointer, "schema:propertyNames", f"property name {key!r}: {finding.message}")
                                for finding in probe)
