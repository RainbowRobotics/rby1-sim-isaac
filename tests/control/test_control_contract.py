# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The control JSON contract rules of rby1_sim against rby1 Core's shared fixtures (P3.05).

The fixture manifest (vendored from Core, tests/control/fixtures/manifest.json) names, for every invalid case,
the one rule, JSON pointer and DEC-08 exit code that Core's loader and Core's Python checker report. The
validator here must report the same, so the plant and Core refuse the same documents for the same reason.
"""
from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from rby1_sim.models import control
from rby1_sim.models.json_schema_subset import Finding, JsonSchemaSubset, UnsupportedSchemaError, json_values_equal

FIXTURES = Path(__file__).resolve().parent / "fixtures"
MANIFEST = json.loads((FIXTURES / "manifest.json").read_text(encoding="utf-8"))
SCHEMA = control.ControlSchema.vendored()

# Installed-file rules of Core's checker; Core's loader does not apply them (identification overrides carry
# private keys and float64 values on purpose), so neither does the plant's loader.
INSTALLED_FILE_RULES = frozenset({"public", "float32"})


def cases(kind: str) -> list[dict]:
    return [case for case in MANIFEST["cases"] if case["kind"] == kind]


def read(name: str):
    return control.loads_strict((FIXTURES / name).read_bytes(), name)


def document_findings(name: str) -> list[Finding]:
    try:
        return SCHEMA.check_document(read(name))
    except control.ControlJsonError as error:
        return [error.finding]


def exit_code(findings: list[Finding]) -> int:
    return 0 if not findings else 4 if any(f.rule in ("version", "model", "joints") for f in findings) else 3


@pytest.mark.parametrize("case", cases("document"), ids=lambda case: case["id"])
def test_document_fixture_gives_the_manifest_finding(case):
    findings = document_findings(case["file"])
    if case["expect"] == "valid" or case["rule"] in INSTALLED_FILE_RULES:
        assert findings == []
        return
    # Core's checker requires exactly one finding per invalid fixture, so it cannot fail for an unrelated reason.
    assert [(f.rule, f.pointer) for f in findings] == [(case["rule"], case["path"])]
    assert exit_code(findings) == case["exit"]


@pytest.mark.parametrize("case", [c for c in cases("document") if c.get("rule") == "public"], ids=lambda c: c["id"])
def test_public_rule_finds_the_private_key(case):
    assert [(f.rule, f.pointer) for f in SCHEMA.public_findings(read(case["file"]))] == [("public", case["path"])]


@pytest.mark.parametrize("case", cases("override"), ids=lambda case: case["id"])
def test_override_fixture_gives_the_manifest_finding(case):
    document, findings = read(case["base"]), []
    for name in case["patches"]:
        patch = read(name)
        findings = SCHEMA.check_override(patch)
        if findings:
            break
        document = control.merge_patch(document, patch)
    else:
        findings = SCHEMA.check_document(document)
    if case["expect"] == "valid":
        assert findings == []
    else:
        assert (findings[0].rule, findings[0].pointer) == (case["rule"], case["path"])
        assert exit_code(findings) == case["exit"]


@pytest.mark.parametrize("case", cases("same_hash"), ids=lambda case: case["id"])
def test_effective_hash_ignores_spelling_and_explicit_defaults(case):
    hashes = {control.canonical_sha256(SCHEMA.fill_defaults(read(name))) for name in case["files"]}
    assert hashes == {case["sha256"]}


def test_canonical_vectors():
    (case,) = cases("canonical")
    vectors = json.loads((FIXTURES / case["file"]).read_text(encoding="utf-8"))
    assert vectors
    for vector in vectors:
        assert control.canonical_text(vector["value"]) == vector["text"]
        assert control.canonical_sha256(vector["value"]) == vector["sha256"]


def test_merge_patch_rfc7386_vectors():
    (case,) = cases("merge_patch")
    vectors = json.loads((FIXTURES / case["file"]).read_text(encoding="utf-8"))
    for vector in vectors:
        target = copy.deepcopy(vector["target"])
        assert control.merge_patch(target, vector["patch"]) == vector["result"]
        assert target == vector["target"]  # inputs are not modified


def test_every_manifest_kind_is_covered():
    # sysid cases belong to the identification tooling (P6.01), not to the plant.
    assert {case["kind"] for case in MANIFEST["cases"]} <= {"document", "same_hash", "canonical", "override",
                                                            "merge_patch", "sysid"}


# --- strict parsing ----------------------------------------------------------------------------------------------


@pytest.mark.parametrize("text", [
    b'\xef\xbb\xbf{"a": 1}',  # byte order mark
    b'{"a": 1} x',  # trailing text
    b'{"a": 1} // c',  # comment
    b'{"a": NaN}', b'{"a": -Infinity}', b'{"a": 1e999}', b'{"a": ' + b"9" * 400 + b"}",
    b'{"a": 1, "a": 2}', b'{"o": {"k": 1, "k": 1}}',
    b'{"a": "\\ud800"}', b'\xff{}',
])
def test_strict_parse_refuses_what_core_refuses(text):
    with pytest.raises(control.ControlJsonError) as caught:
        control.loads_strict(text, "doc.json")
    assert caught.value.finding.rule == "parse"
    assert caught.value.exit_code == 3


def test_strict_parse_keeps_paired_surrogates_and_number_types():
    assert control.loads_strict('{"s": "\\ud83d\\ude00", "i": 2000, "f": 2000.0}', "x") == {
        "s": "\U0001F600", "i": 2000, "f": 2000.0}


# --- validator details ---------------------------------------------------------------------------------------------


def test_pattern_dollar_has_ecmascript_meaning():
    # Python's $ also matches before a final newline; Core's std::regex does not.
    subset = JsonSchemaSubset({"type": "string", "pattern": "^[0-9a-f]{4}$"})
    assert subset.validate("abcd") == []
    assert [f.rule for f in subset.validate("abcd\n")] == ["schema:pattern"]
    assert JsonSchemaSubset({"pattern": "^[$]x$"}).validate("$x") == []


def test_unsupported_keyword_or_reference_is_refused():
    with pytest.raises(UnsupportedSchemaError, match="oneOf"):
        JsonSchemaSubset({"oneOf": [{"type": "string"}]})
    with pytest.raises(UnsupportedSchemaError, match="only #/\\$defs"):
        JsonSchemaSubset({"$ref": "other.json#/x"})
    with pytest.raises(UnsupportedSchemaError, match="no target"):
        JsonSchemaSubset({"$ref": "#/$defs/missing"})


def test_a_schema_with_a_new_keyword_is_a_mismatch_not_a_crash():
    schema = copy.deepcopy(dict(SCHEMA.subset.schema))
    schema["properties"]["servo_model"]["oneOf"] = [{"const": "v1"}]
    with pytest.raises(control.MismatchError, match="cannot read the control JSON schema"):
        control.ControlSchema(schema, "image schema")


def test_json_equality_follows_json_schema():
    assert json_values_equal(2000, 2000.0)
    assert not json_values_equal(True, 1)
    assert not json_values_equal(0, False)
    assert json_values_equal({"a": [1, 2.0]}, {"a": [1.0, 2]})
    assert not json_values_equal({"a": 1}, {"a": 1, "b": 2})
    assert not json_values_equal("1", 1)


def test_integer_type_accepts_integral_floats_like_core():
    subset = JsonSchemaSubset({"type": "integer"})
    assert subset.validate(2.0) == [] and subset.validate(2) == []
    assert [f.rule for f in subset.validate(2.5)] == ["schema:type"]
    assert [f.rule for f in subset.validate(True)] == ["schema:type"]


def test_reader_version_comes_from_the_schema():
    assert SCHEMA.contract == control.CONTRACT_NAME
    assert SCHEMA.reader_version_text == "1.0"


# --- agreement with the reference implementation (jsonschema, Draft 2020-12) ---------------------------------------

@pytest.fixture(scope="module")
def reference():
    """jsonschema is a dev extra (the image has none): only the agreement tests need it, so only they skip."""
    jsonschema = pytest.importorskip("jsonschema")
    return jsonschema.Draft202012Validator(dict(SCHEMA.subset.schema))


def reference_findings(reference, document) -> set[tuple[str, str]]:
    """What Core's P2.07 checker reports, computed with jsonschema as it does (rule = keyword, propertyNames named)."""
    found = set()
    for error in reference.iter_errors(document):
        keyword = "propertyNames" if "propertyNames" in error.schema_path else error.validator
        found.add(("".join(f"/{part}" for part in error.absolute_path), f"schema:{keyword}"))
    return found


MUTATED_JOINTS = ("torso_1", "right_arm_6")


def mutations() -> list[tuple[str, object]]:
    """Every leaf of the full Model M v1.3 fixture replaced by values of other types and out-of-range numbers.

    Joint entries share one schema, so two joints (a gear joint and the wrist-end joint) stand for all of them.
    """
    base = read("valid/full_m_1.3.json")
    result = []

    def walk(value, path):
        if isinstance(value, dict):
            for key, child in value.items():
                if path == ("joints",) and key not in MUTATED_JOINTS:
                    continue
                walk(child, (*path, key))
            for extra in ("unknown_key",):
                result.append(("/".join(map(str, (*path, extra))), (path, extra, 1)))
        elif isinstance(value, list):
            result.append(("/".join(map(str, path)) + "[]", (path, None, [*value, value[0]] if value else [1])))
        else:
            for replacement in ("text", -1, 0, 1e9, 2.5, True, None, [], {}):
                result.append(("/".join(map(str, path)) + f"={replacement!r}", (path, None, replacement)))

    walk(base, ())
    return result


def apply_mutation(base, mutation):
    path, extra, value = mutation
    document = copy.deepcopy(base)
    target = document
    for key in path[:-1] if extra is None else path:
        target = target[key]
    if extra is None:
        target[path[-1]] = value
    else:
        target[extra] = value
    return document


def test_validator_agrees_with_jsonschema_on_every_fixture(reference):
    for case in cases("document"):
        try:
            document = read(case["file"])
        except control.ControlJsonError:
            continue  # parse errors never reach a schema validator
        if control.ControlSchema.version_findings(SCHEMA, document):
            continue
        ours = {(f.pointer, f.rule) for f in SCHEMA.check_document(document)}
        assert ours == reference_findings(reference, document), case["id"]


def test_validator_agrees_with_jsonschema_on_mutated_documents(reference):
    base = read("valid/full_m_1.3.json")
    checked = 0
    for name, mutation in mutations():
        if mutation[0][:1] == ("schema_version",):
            continue  # version rules come before the schema (DEC-20), jsonschema has no such step
        document = apply_mutation(base, mutation)
        ours = {(f.pointer, f.rule) for f in SCHEMA.subset.validate(document)}
        assert ours == reference_findings(reference, document), name
        checked += 1
    assert checked > 250
