# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Loading the image's control JSON, merging overrides and hashing the effective document (P3.05).

The acceptance of P3.05: the effective sha256 the plant computes equals the one rby1 Core logs. The cases of
core_logged_sha256.json were run through a Core app_main (Model M v1.3, isaac mode) and carry the hash it
logged; the plant must compute the same, and Core must read the plant's effective file back to it.
"""
from __future__ import annotations

import json
import shutil
from pathlib import Path

import pytest

from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError
from rby1_sim.models import control, registry

HERE = Path(__file__).resolve().parent
FIXTURES = HERE / "fixtures"
CORE_LOGGED = json.loads((HERE / "core_logged_sha256.json").read_text(encoding="utf-8"))
FULL_M13 = FIXTURES / "valid" / "full_m_1.3.json"


def text_override(text: str, source: str = "--control-override") -> control.ControlOverride:
    return control.ControlOverride(source=source, text=text)


@pytest.fixture
def image_dir(tmp_path: Path) -> Path:
    """An image's <exe_dir>/sim/control with the Model M v1.3 file (fixture values) and the shipped schema."""
    directory = tmp_path / "app" / "sim" / "control"
    (directory / "schema").mkdir(parents=True)
    shutil.copy(FULL_M13, directory / "m_1.3.json")
    shutil.copy(Path(control.__file__).parent / "control_contract" / control.SCHEMA_FILE_NAME,
                directory / "schema" / control.SCHEMA_FILE_NAME)
    return directory


# --- the hash Core logs ------------------------------------------------------------------------------------------


@pytest.mark.parametrize("case", CORE_LOGGED["cases"], ids=lambda case: case["id"])
def test_effective_hash_equals_the_hash_core_logged(case, tmp_path):
    model = registry.ModelId(CORE_LOGGED["robot"], CORE_LOGGED["model_version"])
    layers = [text_override(text, f"layer {i}") for i, text in enumerate(case["overrides"], start=1)]
    effective = control.load_control(model, control_json=HERE / case["base"], overrides=layers)
    assert effective.sha256 == case["core_sha256"]

    # What Core is given (core_arguments) is a document that Core, and this loader, hash to the same value.
    arguments = effective.core_arguments(tmp_path)
    assert arguments[0] == "--control-json"
    reread = control.load_control(model, control_json=Path(arguments[1]))
    assert reread.sha256 == case["core_sha256"]


def test_core_logged_cases_cover_multi_layer_and_core_merge():
    runs = {run for case in CORE_LOGGED["cases"] for run in case["core_runs"]}
    assert runs == {"file", "effective", "core-merge"}
    assert any(len(case["overrides"]) > 1 for case in CORE_LOGGED["cases"])
    # Each case must change the effective document, else it adds no cross-check.
    hashes = [case["core_sha256"] for case in CORE_LOGGED["cases"]]
    assert len(set(hashes)) == len(hashes)


# --- where the document comes from -------------------------------------------------------------------------------


def test_image_path_is_dec10():
    assert control.image_control_dir() == Path("/opt/rby1/core/app/sim/control")
    assert control.ControlModel.of(registry.M_1_3).file_name == "m_1.3.json"


def test_default_file_is_the_models_file_in_the_control_dir(image_dir):
    effective = control.load_control(registry.M_1_3, control_dir=image_dir)
    assert effective.source == image_dir / "m_1.3.json"
    assert effective.schema_origin == str(image_dir / "schema" / control.SCHEMA_FILE_NAME)
    assert effective.joint_names == registry.model_config(registry.M_1_3).cpp_joint_names


def test_vendored_schema_when_the_image_has_none(image_dir):
    shutil.rmtree(image_dir / "schema")
    effective = control.load_control(registry.M_1_3, control_dir=image_dir)
    assert effective.schema_origin.endswith(f"control_contract/{control.SCHEMA_FILE_NAME}")


def test_an_image_without_control_files_is_a_mismatch_and_names_the_path(tmp_path):
    # Core 0.12.0 and older images have no sim/control: an image/checkout mismatch (DEC-08), not a bad input.
    with pytest.raises(MismatchError, match="no control JSON at .*m_1.3.json.*newer Core image") as caught:
        control.load_control(registry.M_1_3, control_dir=tmp_path)
    assert caught.value.exit_code == ExitCode.MISMATCH


def test_a_named_control_json_that_is_missing_is_exit_3_as_in_core(tmp_path):
    with pytest.raises(control.ControlJsonError, match=r"user.json: /: \[parse\] cannot read the file") as caught:
        control.load_control(registry.M_1_3, control_json=tmp_path / "user.json")
    assert caught.value.exit_code == ExitCode.CONFIG


def newer_minor_image(image_dir: Path) -> dict:
    """Turns the image into one whose Core reads contract 1.1, and returns its 1.1 document."""
    schema_path = image_dir / "schema" / control.SCHEMA_FILE_NAME
    newer = json.loads(schema_path.read_text(encoding="utf-8"))
    newer["properties"]["schema_version"]["enum"] = ["1.0", "1.1"]
    schema_path.write_text(json.dumps(newer), encoding="utf-8")
    document = json.loads(FULL_M13.read_text(encoding="utf-8"))
    document["schema_version"] = "1.1"
    (image_dir / "m_1.3.json").write_text(json.dumps(document), encoding="utf-8")
    return document


def test_a_file_outside_the_image_is_read_with_the_image_schema(image_dir, tmp_path):
    document = newer_minor_image(image_dir)
    user_copy = tmp_path / "user.json"
    user_copy.write_text(json.dumps(document), encoding="utf-8")
    from_image = control.load_control(registry.M_1_3, control_dir=image_dir)
    from_copy = control.load_control(registry.M_1_3, control_json=user_copy, control_dir=image_dir)
    assert from_copy.schema_origin == from_image.schema_origin == str(image_dir / "schema" / control.SCHEMA_FILE_NAME)
    assert from_copy.sha256 == from_image.sha256


def test_the_plants_own_effective_file_rereads_with_the_image_schema(image_dir, tmp_path):
    newer_minor_image(image_dir)
    effective = control.load_control(registry.M_1_3, control_dir=image_dir,
                                     overrides=[text_override('{"protection": {"enabled": false}}')])
    arguments = effective.core_arguments(tmp_path / "session")
    reread = control.load_control(registry.M_1_3, control_json=Path(arguments[1]), control_dir=image_dir)
    assert reread.sha256 == effective.sha256


def test_the_vendored_reader_still_refuses_a_newer_minor_without_an_image(image_dir, tmp_path):
    newer_minor_image(image_dir)
    with pytest.raises(control.ControlJsonMismatchError, match="newer than this reader's 1.0"):
        control.load_control(registry.M_1_3, control_json=image_dir / "m_1.3.json", control_dir=tmp_path)


def test_a_servo_model_core_does_not_implement_is_a_mismatch(image_dir):
    # Core's start-up (ToVirtualJointDriverParams) exits 4 for servo_model "firmware" until P2.32.
    with pytest.raises(control.ControlJsonMismatchError, match=r"\[servo_model\].*'firmware'") as caught:
        control.load_control(registry.M_1_3, control_dir=image_dir,
                             overrides=[text_override('{"servo_model": "firmware"}')])
    assert caught.value.exit_code == ExitCode.MISMATCH
    assert caught.value.finding.pointer == "/servo_model"
    document = json.loads(FULL_M13.read_text(encoding="utf-8"))
    document["servo_model"] = "firmware"
    (image_dir / "m_1.3.json").write_text(json.dumps(document), encoding="utf-8")
    with pytest.raises(control.ControlJsonMismatchError, match="servo_model"):
        control.load_control(registry.M_1_3, control_dir=image_dir)


def test_document_for_another_robot_is_a_mismatch(image_dir):
    shutil.copy(FULL_M13, image_dir / "m_1.2.json")
    with pytest.raises(control.ControlJsonMismatchError, match=r"\[model\].*use m_1.2.json") as caught:
        control.load_control(registry.M_1_2, control_dir=image_dir)
    assert caught.value.exit_code == ExitCode.MISMATCH
    assert caught.value.finding.pointer == "/robot"


def test_other_joint_order_is_a_mismatch(image_dir):
    model = control.ControlModel.of(registry.M_1_3)
    swapped = (model.joint_names[1], model.joint_names[0], *model.joint_names[2:])
    with pytest.raises(control.ControlJsonMismatchError, match=r"\[joints\]"):
        control.load_control(control.ControlModel("m", "1.3", swapped), control_dir=image_dir)


def test_newer_contract_minor_is_a_mismatch(image_dir):
    path = image_dir / "m_1.3.json"
    document = json.loads(path.read_text())
    path.write_text(json.dumps({**document, "schema_version": "1.1"}))
    with pytest.raises(control.ControlJsonMismatchError, match="needs a reader >= 1.1"):
        control.load_control(registry.M_1_3, control_dir=image_dir)


# --- overrides -----------------------------------------------------------------------------------------------------


def test_overrides_apply_in_order(image_dir):
    effective = control.load_control(registry.M_1_3, control_dir=image_dir, overrides=[
        control.ControlOverride(source="profile", patch={"observation": {"current": "ideal"}}),
        text_override('{"observation": {"current": "firmware"}, "protection": {"enabled": false}}'),
    ])
    assert effective.document["observation"]["current"] == "firmware"
    assert effective.document["protection"]["enabled"] is False


@pytest.mark.parametrize(("patch", "rule", "pointer"), [
    ('{"robot": "a"}', "override", "/robot"),
    ('{"joint_order": []}', "override", "/joint_order"),
    ('{"protection": {"big_error_limit": 3}}', "schema:additionalProperties", "/protection"),
    ('{"joints": {"torso_1": {"servo": null}}}', "schema:required", "/joints/torso_1"),
    ('{"joints": {"torso_1": {"servo": {"kp": -1}}}}', "schema:minimum", "/joints/torso_1/servo/kp"),
    ('[1]', "override", ""),
    ('{"a": 1, "a": 2}', "parse", ""),
])
def test_invalid_override_is_exit_3_with_cores_rule(image_dir, patch, rule, pointer):
    with pytest.raises(control.ControlJsonError) as caught:
        control.load_control(registry.M_1_3, control_dir=image_dir, overrides=[text_override(patch)])
    assert (caught.value.finding.rule, caught.value.finding.pointer) == (rule, pointer)
    assert caught.value.exit_code == ExitCode.CONFIG


def test_head_protection_on_a_dynamixel_robot_is_refused(tmp_path):
    # Model A v1.0 drives its heads as Dynamixel servos: no protection model (DEC-32).
    base = json.loads((FIXTURES / "valid" / "minimal_a_1.0.json").read_text())
    path = tmp_path / "a_1.0.json"
    path.write_text(json.dumps(base))
    model = control.ControlModel("a", "1.0", tuple(base["joint_order"]), ("head_0", "head_1"))
    assert control.load_control(model, control_json=path).sha256
    with pytest.raises(control.ControlJsonError, match="head_0 has no protection model") as caught:
        control.load_control(model, control_json=path,
                             overrides=[text_override('{"joints": {"head_0": {"protection": {"enabled": true}}}}')])
    assert caught.value.finding.rule == "protection_model"


def test_dynamixel_heads_follow_cores_rule():
    assert control.ControlModel.of(registry.M_1_3).joints_without_protection_model == ()
    assert control.ControlModel.of(registry.A_1_2).joints_without_protection_model == ()


# --- what the plant gets -------------------------------------------------------------------------------------------


def test_defaults_are_filled(image_dir):
    path = image_dir / "m_1.3.json"
    document = json.loads(path.read_text())
    for option in ("servo_model", "pd_velocity_window", "friction", "observation", "protection"):
        document.pop(option, None)
    path.write_text(json.dumps(document))
    effective = control.load_control(registry.M_1_3, control_dir=image_dir)
    assert effective.document["friction"] == {"model": "engine", "velocity_eps": 0.03}
    assert effective.document["protection"] == {"enabled": True}
    assert effective.document["servo_model"] == "v1"


def test_joint_physics_in_core_joint_order(image_dir):
    effective = control.load_control(registry.M_1_3, control_dir=image_dir)
    joints = effective.joints()
    assert tuple(joint.name for joint in joints) == effective.joint_names
    entry = json.loads(FULL_M13.read_text())["joints"]["right_arm_6"]
    right_arm_6 = effective.joint("right_arm_6")
    assert right_arm_6.armature == entry["physics"]["armature"]
    assert right_arm_6.torque_limit == entry["servo"]["torque_limit"]
    assert right_arm_6.torque_mode_friction is entry["physics"]["torque_mode_friction"]


@pytest.mark.parametrize("model", ["engine", "torque", "none"])
def test_engine_friction_follows_the_friction_model(image_dir, model):
    effective = control.load_control(registry.M_1_3, control_dir=image_dir,
                                     overrides=[text_override(f'{{"friction": {{"model": "{model}"}}}}')])
    joint = effective.joint("torso_1")
    friction = effective.engine_friction("torso_1")
    if model == "engine":
        assert friction == control.EngineFriction(joint.static_friction, joint.dynamic_friction,
                                                  joint.viscous_friction)
    else:  # torque: Core adds friction to the command; none: nobody applies it (DEC-03)
        assert friction == control.EngineFriction(0.0, 0.0, 0.0)


def test_safety_torque_bound(image_dir):
    effective = control.load_control(registry.M_1_3, control_dir=image_dir)
    joint = effective.joint("right_arm_5")
    bound = effective.safety_torque_bound("right_arm_5", urdf_velocity_limit=2.0)
    assert bound == joint.torque_limit + joint.dynamic_friction + joint.viscous_friction * 1.5 * 2.0
    assert bound >= joint.torque_limit


def test_core_arguments_without_overrides_name_the_read_file(image_dir, tmp_path):
    effective = control.load_control(registry.M_1_3, control_dir=image_dir)
    assert effective.core_arguments(tmp_path / "work") == ["--control-json", str(image_dir / "m_1.3.json")]
    assert not (tmp_path / "work").exists()


def test_effective_file_round_trips_every_value(image_dir, tmp_path):
    effective = control.load_control(registry.M_1_3, control_dir=image_dir, overrides=[
        text_override('{"joints": {"torso_1": {"physics": {"armature": 0.1}, "servo": {"kp": 1e-7}}}}')])
    work = tmp_path / "work"
    _, path = effective.core_arguments(work)
    assert Path(path).name == "m_1.3.effective.json"
    assert control.loads_strict(Path(path).read_bytes(), path) == effective.document
    assert [p.name for p in work.iterdir()] == ["m_1.3.effective.json"]  # no temporary left behind


def test_canonical_number_and_string_forms():
    assert control.canonical_text({"b": -0.0, "a": 2e3, "c": 0.1}) == '{"a":2000,"b":0,"c":0.10000000000000001}'
    assert control.canonical_text(["é/\x01\"\\"]) == '["é/\\u0001\\"\\\\"]'
    with pytest.raises(ValueError):
        control.canonical_text(float("nan"))


def test_errors_carry_dec08_codes():
    assert issubclass(control.ControlJsonError, ConfigError)
    assert issubclass(control.ControlJsonMismatchError, MismatchError)
