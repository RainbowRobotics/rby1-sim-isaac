# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Profile ``[control_override]``, ``[protection]`` and the control flags as control JSON merge patches (P3.05).

docs/profile-schema.md: the layers merge in precedence order, and reader step 9 checks them against the control
JSON schema (exit 3). In this release step 7 still refuses these keys (they need the torque plant and a P2 Core
image), so the resolver tests lift step 7 to reach step 9, as the release that honours them will.
"""
from __future__ import annotations

import json
import textwrap
from pathlib import Path

import pytest

from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError, UsageError
from rby1_sim.config import schema
from rby1_sim.config.profile import build_entry_parser, check_control_overrides, resolve_config
from rby1_sim.models import control, registry

M13_ENV = {"ROBOT_MODEL_NAME": "m", "ROBOT_MODEL_VERSION": "1.3"}


def resolve(*argv: str, env: dict[str, str] | None = None):
    return resolve_config(build_entry_parser("test").parse_args(list(argv)), env or M13_ENV, warn=lambda _: None)


@pytest.fixture
def honour_core_keys(monkeypatch):
    """Step 7 as in the release that runs a P2 Core with the torque plant: control keys are available."""
    monkeypatch.setattr(schema, "check_availability", lambda values, describe, honoured=(): None)


def write_profile(tmp_path: Path, body: str) -> str:
    path = tmp_path / "p.toml"
    path.write_text('schema_version = "1.0"\n' + textwrap.dedent(body))
    return str(path)


def test_this_release_still_refuses_control_keys_at_step_7(tmp_path):
    profile = write_profile(tmp_path, "[control_override.observation]\ncurrent = 'ideal'\n")
    with pytest.raises(MismatchError, match="control_override"):
        resolve("--profile", profile)
    assert resolve().control_overrides == ()


def test_layers_follow_the_documented_precedence(honour_core_keys, tmp_path):
    profile = write_profile(tmp_path, """
        [control_override.observation]
        current = "ideal"
        [protection]
        enabled = true
        [protection.joints]
        torso_3 = false
    """)
    config = resolve("--profile", profile, "--control-override", '{"pd_velocity_window": 2}',
                     "--control-override", '{"friction": {"model": "torque"}}', "--no-protection")
    layers = config.control_overrides
    assert [layer.source for layer in layers] == [
        f"{profile}: [control_override]", f"{profile}: [protection]", "--control-override #1", "--control-override #2",
        "--no-protection"]
    assert layers[1].patch == {"protection": {"enabled": True}, "joints": {"torso_3": {"protection": {"enabled": False}}}}
    assert layers[2].text == '{"pd_velocity_window": 2}'
    assert layers[4].patch == {"protection": {"enabled": False}}


def test_layers_merge_into_the_image_document(honour_core_keys, tmp_path):
    directory = tmp_path / "control"
    directory.mkdir()
    (directory / "m_1.3.json").write_bytes(
        (Path(__file__).parent / "fixtures" / "valid" / "full_m_1.3.json").read_bytes())
    profile = write_profile(tmp_path, "[protection.joints]\ntorso_3 = false\n")
    config = resolve("--profile", profile, "--control-override", '{"observation": {"current": "ideal"}}',
                     "--no-protection")
    effective = control.load_control(config.profile.robot.model, control_dir=directory,
                                     overrides=config.control_overrides)
    assert effective.document["joints"]["torso_3"]["protection"]["enabled"] is False
    assert effective.document["observation"]["current"] == "ideal"
    assert effective.document["protection"]["enabled"] is False


@pytest.mark.parametrize(("body", "message"), [
    ("[control_override.observation]\ncurrent = 'firmware2'\n", "observation.current: 'firmware2' is not one of"),
    ("[control_override]\npd_velocity_window = 99\n", "pd_velocity_window: 99 is greater than the maximum"),
    ("[control_override]\npd_velocity_window = 1.5\n", "pd_velocity_window: 1.5 is not of type 'integer'"),
    ("[control_override]\nrobot = 'a'\n", "robot: identity key cannot be overridden"),
    ("[control_override]\nservo_profile = 'no_delay'\n", "servo_profile: unknown key"),
    ("[control_override.provenance.identification]\nresult_sha256 = '00'\n",
     "provenance.identification: key is not public"),
    ("[control_override.joints.right_wheel.servo]\nkp = 1.0\n", "joints.right_wheel: 'right_wheel' is not a joint"),
    ("[control_override.joints.torso_1.servo]\nkp = nan\n", "joints.torso_1.servo.kp: not a finite number"),
    ("[control_override.joints.torso_1.servo]\nkp = 2020-01-01\n", "joints.torso_1.servo.kp:"),
    ("[control_override.friction]\nmodel = 'physx'\n", "friction.model: 'physx' is not one of"),
    ("[control_override]\nfriction = 3\n", "friction: 3 is not of type 'object'"),
])
def test_step_9_refuses_an_invalid_profile_override(honour_core_keys, tmp_path, body, message):
    profile = write_profile(tmp_path, body)
    with pytest.raises(ConfigError, match="invalid control JSON override") as caught:
        resolve("--profile", profile)
    assert message in str(caught.value)
    assert f"{profile}: [control_override]" in str(caught.value)
    assert caught.value.exit_code == ExitCode.CONFIG


def test_step_9_reports_every_error_at_once(honour_core_keys, tmp_path):
    profile = write_profile(tmp_path, "[control_override]\npd_velocity_window = 0\nservo_model = 'v2'\n")
    with pytest.raises(ConfigError, match=r"\(2 errors\)"):
        resolve("--profile", profile)


def test_step_9_checks_protection_joints_against_the_robot(honour_core_keys, tmp_path):
    # right_wheel is a joint name of Model A, not of the image's Model M v1.3.
    profile = write_profile(tmp_path, "[protection.joints]\nright_wheel = false\n")
    with pytest.raises(ConfigError, match=r"\[protection\]: joints.right_wheel"):
        resolve("--profile", profile)


def test_step_9_checks_cli_overrides(honour_core_keys):
    with pytest.raises(ConfigError, match="--control-override: observation.current"):
        resolve("--control-override", '{"observation": {"current": 1}}')
    with pytest.raises(ConfigError, match="not valid JSON: duplicate key"):
        resolve("--control-override", '{"a": 1, "a": 2}')
    # null deletes a key; whether the result stays complete is judged on the image's document.
    assert resolve("--control-override", '{"observation": null}').control_overrides[0].patch == {"observation": None}


SYSID_OVERRIDES = sorted((Path(__file__).parent / "fixtures" / "sysid").glob("expected_override_*.json"))


@pytest.mark.parametrize("path", SYSID_OVERRIDES, ids=lambda path: path.stem)
def test_step_9_lets_identified_cli_overrides_through_like_core(honour_core_keys, path, tmp_path):
    # P6.03 restarts Core with these; they carry the non-public provenance.identification, which Core accepts.
    assert "identification" in path.read_text(encoding="utf-8")
    config = resolve("--control-override", path.read_text(encoding="utf-8"))
    directory = tmp_path / "control"
    directory.mkdir()
    (directory / "m_1.3.json").write_bytes(
        (Path(__file__).parent / "fixtures" / "valid" / "full_m_1.3.json").read_bytes())
    effective = control.load_control(config.profile.robot.model, control_dir=directory,
                                     overrides=config.control_overrides)
    assert "identification" in effective.document["provenance"]


def test_only_the_profile_layer_is_held_to_public_keys():
    patch = json.loads(SYSID_OVERRIDES[0].read_text(encoding="utf-8"))
    profile_layer = control.ControlOverride(source="p.toml: [control_override]", patch=patch, public_only=True)
    with pytest.raises(ConfigError, match=r"\[control_override\]: provenance.identification: key is not public"):
        check_control_overrides((profile_layer,), registry.M_1_3)
    check_control_overrides((control.ControlOverride(source="--control-override", patch=patch),), registry.M_1_3)


def test_no_protection_contradicting_an_override_is_a_usage_error(honour_core_keys):
    with pytest.raises(UsageError):
        resolve("--no-protection", "--control-override", '{"protection": {"enabled": true}}')


def test_step_9_uses_the_image_schema_when_installed(tmp_path):
    installed = tmp_path / "control" / "schema"
    installed.mkdir(parents=True)
    (installed / control.SCHEMA_FILE_NAME).write_text('{"properties": {}}')
    layer = control.ControlOverride(source="x", patch={"observation": {"current": "ideal"}})
    with pytest.raises(ConfigError, match="not a control JSON schema"):
        check_control_overrides((layer,), registry.M_1_3, control_dir=tmp_path / "control")
    check_control_overrides((layer,), registry.M_1_3, control_dir=tmp_path / "nowhere")  # vendored snapshot


# --- F1 of P3.16 (wave 8): the plant honours the Core keys when the Core beside it reads control JSON --------------


def _build_info(tmp_path: Path, control_json: object) -> Path:
    exe_dir = tmp_path / "app"
    exe_dir.mkdir(parents=True)
    (exe_dir / "build_info.json").write_text(json.dumps({"schema": "rby1.core.build_info", "core_version": "0.12.0",
                                                         "control_json": control_json}))
    return exe_dir


def test_core_build_info_decides_whether_the_image_reads_control_json(tmp_path) -> None:
    assert control.image_core_has_control_json(_build_info(tmp_path / "p2", {"file": "sim/control/m_1.3.json"}))
    assert not control.image_core_has_control_json(_build_info(tmp_path / "old", None))
    assert not control.image_core_has_control_json(tmp_path / "missing")
    broken = tmp_path / "broken"
    broken.mkdir()
    (broken / "build_info.json").write_text("{not json")
    assert not control.image_core_has_control_json(broken)


def test_the_isaac_plant_takes_control_overrides_with_a_p2_core_of_version_0_12_0(tmp_path) -> None:
    app = pytest.importorskip("rby1_sim.isaac.app")
    honoured = app.plant_honoured_needs(_build_info(tmp_path / "p2", {"file": "sim/control/m_1.3.json"}))
    namespace = build_entry_parser("test").parse_args(
        ["--udp", "--control-override", '{"protection":{"enabled":false}}'])
    config = resolve_config(namespace, M13_ENV, warn=lambda _: None, honoured=honoured)
    assert [layer.patch for layer in config.control_overrides] == [{"protection": {"enabled": False}}]
    old = app.plant_honoured_needs(_build_info(tmp_path / "old", None))
    assert old == schema.P1_HONOURED
    with pytest.raises(MismatchError, match="needs a Core image"):
        resolve_config(namespace, M13_ENV, warn=lambda _: None, honoured=old)
