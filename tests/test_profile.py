# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Typed profile (P1.06): reader steps and exit codes, precedence, legacy environment, strict flags, --print-config.

docs/profile-schema.md is the specification; each test names the rule it checks.
"""
from __future__ import annotations

import json
import os
import shlex
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError, SimError, UsageError
from rby1_sim.common.usage_data import NO_CONSENT_FILE
from rby1_sim.config import flags, legacy_env, schema
from rby1_sim.config.profile import (
    SourceKind,
    build_entry_parser,
    describe_run_options as describe,
    load_profile,
    profile_path,
    render_toml,
    resolve_config,
)

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10
    import tomli as tomllib

REPO = Path(__file__).resolve().parents[1]
SRC = REPO / "src"
TESTS = REPO / "tests"
SCHEMA_DIR = REPO / "docs" / "schemas"
FIXTURES = SCHEMA_DIR / "fixtures"

M13_IMAGE = {"ROBOT_MODEL_NAME": "M", "ROBOT_MODEL_VERSION": "1.3"}


def resolve(*argv: str, env: dict[str, str] | None = None, warnings: list[str] | None = None):
    args = build_entry_parser("test").parse_args(list(argv))
    sink = warnings if warnings is not None else []
    return resolve_config(args, env or {}, warn=sink.append)


def write_profile(tmp_path: Path, body: str, name: str = "p.toml") -> Path:
    path = tmp_path / name
    path.write_text(textwrap.dedent(body))
    return path


def exit_code(error: SimError) -> int:
    return int(error.exit_code)


def json_schema_validator():
    """The profile JSON schema validator. In CI (CI set) a missing jsonschema fails instead of skipping,
    because these tests are the CI check of docs/profile-schema.md (jsonschema is a dev dependency)."""
    if os.environ.get("CI"):
        import jsonschema
    else:
        jsonschema = pytest.importorskip("jsonschema")
    return jsonschema.Draft202012Validator(json.loads((SCHEMA_DIR / "profile.schema.json").read_text()))


# --- reader steps 1-4: the profile file -------------------------------------------------------------------------------

@pytest.mark.parametrize("fixture", ["valid_minimal.toml", "valid_full.toml"])
def test_valid_fixtures_pass_the_document_checks(fixture: str) -> None:
    load_profile(FIXTURES / fixture)


def test_unknown_key_names_file_key_and_suggestion() -> None:
    with pytest.raises(ConfigError) as caught:
        load_profile(FIXTURES / "invalid_unknown_key.toml")
    assert exit_code(caught.value) == ExitCode.CONFIG
    assert 'engine.physics_devcie: unknown key (did you mean "physics_device"?)' in str(caught.value)
    assert str(FIXTURES / "invalid_unknown_key.toml") in str(caught.value)


def test_a_key_newer_than_the_files_version_names_the_version_it_needs() -> None:
    with pytest.raises(ConfigError) as caught:
        load_profile(FIXTURES / "invalid_key_newer_than_version.toml")
    assert exit_code(caught.value) == ExitCode.CONFIG
    assert 'core.sdk_host: needs schema_version = "1.1" (the file says "1.0")' in str(caught.value)


def test_protection_joint_must_be_on_or_off() -> None:
    with pytest.raises(ConfigError, match=r"protection\.joints\.right_arm_6: must be true or false"):
        load_profile(FIXTURES / "invalid_protection_number.toml")


def test_every_error_of_a_step_is_reported(tmp_path: Path) -> None:
    path = write_profile(tmp_path, """
        schema_version = "1.0"
        [engine]
        headles = true
        render_hz = 900
        [link]
        state_port = 5005.0
        [gripers]
        enabled = true
    """)
    with pytest.raises(ConfigError) as caught:
        load_profile(path)
    message = str(caught.value)
    assert "4 errors" in message
    assert 'engine.headles: unknown key (did you mean "headless"?)' in message
    assert "engine.render_hz: must be from 0 to 500" in message
    assert "link.state_port: must be a port number" in message  # a float port is rejected (rule outside schema)
    assert 'gripers: unknown section (did you mean "gripper"?)' in message


@pytest.mark.parametrize("body, code, text", [
    ("[engine]\nheadless = true\n", ExitCode.CONFIG, "schema_version: missing"),
    ("schema_version = 1.0\n", ExitCode.CONFIG, "must be a version string"),
    ('schema_version = "1.2"\n', ExitCode.MISMATCH, "not supported by this release"),
    ('schema_version = "2.0"\n', ExitCode.MISMATCH, "not supported by this release"),
    ('schema_version = "1.00"\n', ExitCode.CONFIG, "must be a version string"),
    ('schema_version = "01.0"\n', ExitCode.CONFIG, "must be a version string"),
    ('schema_version = "\u0661.0"\n', ExitCode.CONFIG, "must be a version string"),
])
def test_schema_version_is_checked_first(tmp_path: Path, body: str, code: int, text: str) -> None:
    with pytest.raises(SimError) as caught:
        load_profile(write_profile(tmp_path, body + "[bogus]\nx = 1\n"))
    assert exit_code(caught.value) == code
    assert text in str(caught.value)
    assert "bogus" not in str(caught.value)


@pytest.mark.parametrize("body, text", [
    ('schema_version = "1.0"\n[engine\n', "not valid TOML"),
    ('schema_version = "1.0"\n[engine]\nheadless = yes\n', "not valid TOML"),
    ('schema_version = "1.0"\n[robot]\nversion = "1.3"\n', "robot.version: needs robot.model"),
    ('schema_version = "1.0"\n[engine]\nrender_hz = nan\n', "must be a finite number"),
    ('schema_version = "1.0"\n[engine]\nheadless = 1\n', "must be a boolean"),
    ('schema_version = "1.0"\n[engine]\nname = "mujoco"\nphysics_device = "cpu"\n', "Isaac only"),
    ('schema_version = "1.0"\n[engine]\nkit_args = [""]\n', "array of non-empty strings"),
    ('schema_version = "1.0"\n[gripper]\nname = "../x"\n', "gripper.name: must be a name"),
    ('schema_version = "1.0"\n[control_override.protection]\nenabled = false\n', "use the [protection] section"),
    ('schema_version = "1.0"\n[protection.joints]\nright_arm_7 = false\n', "unknown joint"),
    ('schema_version = "1.0"\n[servo_legacy]\nprofile = "delayed"\n', "servo_legacy: unknown section"),
])
def test_invalid_profiles_exit_3(tmp_path: Path, body: str, text: str) -> None:
    with pytest.raises(ConfigError) as caught:
        load_profile(write_profile(tmp_path, body))
    assert exit_code(caught.value) == ExitCode.CONFIG
    assert text in str(caught.value)


def test_missing_profile_exits_3(tmp_path: Path) -> None:
    with pytest.raises(ConfigError, match="not found"):
        resolve("--profile", str(tmp_path / "none.toml"))


def test_bare_profile_name_is_looked_up_in_the_user_config_directory(tmp_path: Path) -> None:
    directory = tmp_path / "rby1-sim" / "profiles"
    directory.mkdir(parents=True)
    (directory / "fast.toml").write_text('schema_version = "1.0"\n[engine]\nphysics_device = "cpu"\n')
    env = {"XDG_CONFIG_HOME": str(tmp_path)}
    assert profile_path("fast", env) == directory / "fast.toml"
    assert profile_path("./fast", env) == Path("./fast")
    assert profile_path("fast.toml", env) == Path("fast.toml")
    assert resolve("--profile", "fast", env=env).profile.engine.physics_device == "cpu"


# --- the JSON schema and the hand-written reader agree ----------------------------------------------------------------

AGREEMENT_CASES = [
    'schema_version = "1.0"\n[engine]\nrender_hz = 501\n',
    'schema_version = "1.0"\n[engine]\nrender_hz = -1\n',
    'schema_version = "1.0"\n[core]\nreset_settle_s = 61\n',
    'schema_version = "1.0"\n[core]\ngrpc_address = "localhost:50051"\n',
    'schema_version = "1.0"\n[core]\ngrpc_address = "[::1]:50051"\n',
    'schema_version = "1.0"\n[core]\ngrpc_address = "127.0.0.1"\n',
    'schema_version = "1.0"\n[core]\ngrpc_address = "127.0.0.1:99999"\n',
    'schema_version = "1.0"\n[core]\ngrpc_address = "127.0.0.1:65535"\n',
    'schema_version = "1.0"\n[core]\ngrpc_address = "127.0.0.1:65536"\n',
    'schema_version = "1.0"\n[core]\ngrpc_address = "127.0.0.1:0"\n',
    'schema_version = "1.0"\n[core]\ngrpc_address = "127.0.0.1:050051"\n',
    'schema_version = "1.0"\n[core]\ngrpc_address = 50051\n',
    'schema_version = "1.1"\n[core]\nsdk_host = "0.0.0.0"\n',
    'schema_version = "1.1"\n[core]\nsdk_host = "2001:db8::1"\n',
    'schema_version = "1.1"\n[core]\nsdk_host = "[::1]"\n',
    'schema_version = "1.1"\n[core]\nsdk_host = "192.0.2.256"\n',
    'schema_version = "1.1"\n[core]\nsdk_host = "192.0.2.1:50051"\n',
    'schema_version = "1.1"\n[core]\nsdk_host = "localhost"\n',
    'schema_version = "1.1"\n[core]\nsdk_host = true\n',
    'schema_version = "1.0"\n[core]\nallow_shared_host = "true"\n',
    'schema_version = "1.0"\n[link]\ncmd_port = 0\n',
    'schema_version = "1.0"\n[link]\nplant_protocol = "udp"\n',
    'schema_version = "1.0"\n[robot]\nmodel = "x"\n',
    'schema_version = "1.0"\n[robot]\nmodel = "m"\nversion = 1.3\n',
    'schema_version = "1.0"\n[gripper]\nname = "a" \n',
    'schema_version = "1.0"\n[gripper]\nname = "_x"\n',
    'schema_version = "1.0"\n[gripper]\ndir = ""\n',
    'schema_version = "1.0"\n[debug]\ntiming_log = "1"\n',
    'schema_version = "1.0"\n[protection]\nenabled = true\n[protection.joints]\ntorso_1 = false\n',
    'schema_version = "1.0"\n[control_override.observation]\ncurrent = "ideal"\n',
    'schema_version = "1.0"\n[control_override]\nBad = 1\n',
    'schema_version = "1.0"\nextra = 1\n',
    'schema_version = "1.0"\n[engine]\nname = "core_mujoco"\nkit_args = ["--x"]\n',
    'schema_version = "1.0"\n[engine]\nname = "core_mujoco"\nheadless = true\n',
    'schema_version = "1.0"\n[engine]\nkit_args = "--x"\n',
    'schema_version = "1.00"\n',
    'schema_version = "01.0"\n',
    'schema_version = "1.0 "\n',
]


@pytest.mark.parametrize("path", sorted(FIXTURES.glob("*.toml")), ids=lambda path: path.name)
def test_reader_and_json_schema_agree_on_every_fixture(path: Path) -> None:
    validator = json_schema_validator()
    document = tomllib.loads(path.read_text())
    reader_ok = _reader_accepts(document)
    assert reader_ok == validator.is_valid(document) == path.name.startswith("valid_")


@pytest.mark.parametrize("body", AGREEMENT_CASES)
def test_reader_and_json_schema_agree(body: str) -> None:
    validator = json_schema_validator()
    document = tomllib.loads(body)
    assert _reader_accepts(document) == validator.is_valid(document)


def _reader_accepts(document: dict) -> bool:
    try:
        schema.validate_document(document, "doc")
    except ConfigError:
        return False
    return True


# --- precedence: defaults < profile < legacy env < CLI ----------------------------------------------------------------

def test_each_layer_overrides_the_one_below(tmp_path: Path) -> None:
    path = write_profile(tmp_path, """
        schema_version = "1.0"
        [engine]
        physics_device = "cpu"
        realtime = false
        [gripper]
        cmd_port = 6000
        state_port = 6001
    """)
    profile_only = resolve("--profile", str(path))
    assert profile_only.profile.engine.physics_device == "cpu"
    assert profile_only.sources["engine.physics_device"].kind is SourceKind.PROFILE
    assert profile_only.profile.gripper.cmd_port == 6000

    env = {"RBY1_PHYSICS_DEVICE": "gpu", "RBY1_SIM_GRIPPER_CMD_PORT": "7000"}
    with_env = resolve("--profile", str(path), env=env)
    assert with_env.profile.engine.physics_device == "gpu"
    assert with_env.sources["engine.physics_device"].label == "env RBY1_PHYSICS_DEVICE"
    assert with_env.profile.gripper.cmd_port == 7000
    assert with_env.profile.gripper.state_port == 6001  # not in the env: the profile still counts

    with_cli = resolve("--profile", str(path), "--physics-device", "cpu", "--gripper-cmd-port", "8000", env=env)
    assert with_cli.profile.engine.physics_device == "cpu"
    assert with_cli.sources["engine.physics_device"].label == "cli --physics-device"
    assert with_cli.profile.gripper.cmd_port == 8000
    assert with_cli.profile.engine.realtime is False
    assert with_cli.sources["engine.realtime"].kind is SourceKind.PROFILE


def test_defaults_without_anything() -> None:
    config = resolve()
    engine, link, gripper = config.profile.engine, config.profile.link, config.profile.gripper
    assert (engine.name, engine.physics_device, engine.headless, engine.render_hz, engine.realtime, engine.kit_args) \
        == ("isaac", "gpu", False, 30.0, False, ())
    assert (link.state_port, link.cmd_port, link.inline_recv) == (5005, 5006, True)
    assert config.profile.core.reset_settle_s == 0.5
    assert (config.profile.core.grpc_address, config.profile.core.allow_shared_host) == ("127.0.0.1:50051", False)
    assert (gripper.enabled, gripper.name, gripper.bridge, gripper.cmd_port, gripper.state_port) \
        == (False, "rb_gripper", True, 5007, 5008)
    assert config.profile.debug.timing_log is False
    assert (config.run.udp, config.run.state_ip, config.run.gripper_state_host) == (False, "127.0.0.1", "127.0.0.1")
    assert all(source.kind is SourceKind.DEFAULT for key, source in config.sources.items())


@pytest.mark.parametrize("argv, render_hz, realtime", [
    ((), 30.0, False),
    (("--headless",), 0.0, False),
    (("--udp",), 30.0, True),
    (("--udp", "--headless", "--render-hz", "10", "--no-realtime"), 10.0, False),
])
def test_derived_defaults(argv: tuple[str, ...], render_hz: float, realtime: bool) -> None:
    engine = resolve(*argv).profile.engine
    assert (engine.render_hz, engine.realtime) == (render_hz, realtime)


def test_robot_precedence_and_image_check(tmp_path: Path) -> None:
    path = write_profile(tmp_path, 'schema_version = "1.0"\n[robot]\nmodel = "m"\nversion = "1.3"\n')
    assert str(resolve(env=M13_IMAGE).profile.robot.model) == "m_1.3"
    assert resolve(env=M13_IMAGE).sources["robot.model"].kind is SourceKind.IMAGE
    assert str(resolve("--profile", str(path)).profile.robot.model) == "m_1.3"
    assert resolve("--profile", str(path)).profile.robot.legacy_key == "m_v1.3"
    assert str(resolve("--profile", str(path), "--model", "a").profile.robot.model) == "a_1.2"
    with pytest.raises(MismatchError, match=r"p\.toml: robot m_1\.3 \(Model M v1\.3\) does not match this image"):
        resolve("--profile", str(path), env={"ROBOT_MODEL_NAME": "M", "ROBOT_MODEL_VERSION": "1.2"})


@pytest.mark.parametrize("robot", ['model = "ub"', 'model = "a"\nversion = "1.3"', 'model = "m"\nversion = "1.0"'])
def test_unsupported_robot_in_a_profile_exits_4(tmp_path: Path, robot: str) -> None:
    path = write_profile(tmp_path, f'schema_version = "1.0"\n[robot]\n{robot}\n')
    with pytest.raises(MismatchError, match="Unsupported RBY1 model"):
        resolve("--profile", str(path))


# --- legacy environment (step 5) --------------------------------------------------------------------------------------

def test_each_legacy_variable_prints_one_deprecation_line_naming_its_key() -> None:
    warnings: list[str] = []
    env = {var.name: value for var, value in zip(legacy_env.LEGACY_ENV_VARS,
                                                  ("cpu", "1", "0", "true", "2", "6000", "6001", "10.0.0.2"))}
    config = resolve(env=env, warnings=warnings)
    assert len(warnings) == len(legacy_env.LEGACY_ENV_VARS)
    for var, line in zip(legacy_env.LEGACY_ENV_VARS, warnings):
        assert var.name in line and legacy_env.LEGACY_ENV_REMOVED_IN in line
        assert (var.key in line) or (var.key == legacy_env.GRIPPER_STATE_HOST and "--gripper-state-ip" in line)
    assert config.profile.engine.physics_device == "cpu"
    assert config.profile.engine.realtime is True
    assert config.profile.link.inline_recv is False
    assert config.profile.debug.timing_log is True
    assert config.profile.core.reset_settle_s == 2.0
    assert (config.profile.gripper.cmd_port, config.profile.gripper.state_port) == (6000, 6001)
    assert config.run.gripper_state_host == "10.0.0.2"
    assert config.sources["run.gripper_state_host"].label == "env RBY1_SIM_GRIPPER_HOST"


def test_empty_legacy_variable_counts_as_unset() -> None:
    warnings: list[str] = []
    config = resolve(env={"RBY1_REALTIME": "", "RBY1_TIMING_LOG": "  "}, warnings=warnings)
    assert warnings == []
    assert config.sources["engine.realtime"].kind is SourceKind.DEFAULT


@pytest.mark.parametrize("value, expected", [("0", False), ("1", True), ("TRUE", True), (" false ", False)])
def test_boolean_variables_accept_0_1_true_false_in_any_case(value: str, expected: bool) -> None:
    assert resolve(env={"RBY1_REALTIME": value}).profile.engine.realtime is expected


def test_invalid_environment_values_exit_3_together() -> None:
    env = {"RBY1_REALTIME": "yes", "RBY1_GRPC_RESET_SETTLE_SECONDS": "-1", "RBY1_PHYSICS_DEVICE": "tpu",
           "RBY1_SIM_GRIPPER_STATE_PORT": "70000", "RBY1_TIMING_LOG": "on"}
    with pytest.raises(ConfigError) as caught:
        resolve(env=env)
    message = str(caught.value)
    assert exit_code(caught.value) == ExitCode.CONFIG
    for name in env:
        assert name in message


@pytest.mark.parametrize("value", ["nan", "inf", "61", "x"])
def test_reset_settle_seconds_no_longer_falls_back(value: str) -> None:
    with pytest.raises(ConfigError, match="RBY1_GRPC_RESET_SETTLE_SECONDS"):
        resolve(env={"RBY1_GRPC_RESET_SETTLE_SECONDS": value})


def test_environment_does_not_beat_the_command_line() -> None:
    config = resolve("--gripper-state-ip", "10.0.0.9", "--realtime", env={"RBY1_SIM_GRIPPER_HOST": "10.0.0.2",
                                                                          "RBY1_REALTIME": "0"})
    assert config.run.gripper_state_host == "10.0.0.9"
    assert config.profile.engine.realtime is True


# --- command line (step 6) --------------------------------------------------------------------------------------------

@pytest.mark.parametrize("argv", [
    ("--headles",),
    ("--gripper-n", "rb_gripper"),
    ("--state-port", "0"),
    ("--state-port", "5005.0"),
    ("--render-hz", "nan"),
    ("--render-hz", "1000"),
    ("--physics-device", "tpu"),
    ("--model", "m_1.4"),
    ("--kit-args", "'unbalanced"),
    ("--kit-args", "''"),
    ("--gripper-name", "../x"),
    ("positional",),
])
def test_invalid_command_lines_are_usage_errors(argv: tuple[str, ...]) -> None:
    with pytest.raises(SystemExit) as caught:
        build_entry_parser("test").parse_args(list(argv))
    assert caught.value.code == ExitCode.USAGE


@pytest.mark.parametrize("argv, kit_args", [
    (("--kit-args", "--/app/window/width=1280"), ("--/app/window/width=1280",)),
    (("--kit-args", "--no-window"), ("--no-window",)),
    (("--kit-args", "-v"), ("-v",)),
    (("--kit-args=--/a=1",), ("--/a=1",)),
    (("--kit-args", "--headless", "--udp"), ("--headless",)),  # the next token is the value, whatever it is
    (("--kit-args", "--/a=1", "--kit-args", "--/b=2"), ("--/b=2",)),  # the last one wins
])
def test_kit_args_take_the_next_token_even_when_it_looks_like_a_flag(argv, kit_args) -> None:
    config = resolve(*argv)
    assert config.profile.engine.kit_args == kit_args
    assert config.sources["engine.kit_args"].label == "cli --kit-args"


def test_kit_args_without_a_value_is_a_usage_error(capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(SystemExit) as caught:
        build_entry_parser("test").parse_args(["--headless", "--kit-args"])
    assert caught.value.code == ExitCode.USAGE
    assert "argument --kit-args: expected one argument" in capsys.readouterr().err


def test_kit_args_value_binding_leaves_other_tokens_alone() -> None:
    assert flags.bind_option_values(["--udp", "--kit-args", "--x", "--state-port", "5005", "--kit-args"]) == \
        ["--udp", "--kit-args=--x", "--state-port", "5005", "--kit-args"]


def test_kit_args_split_with_shell_rules_and_replace_the_profile(tmp_path: Path) -> None:
    path = write_profile(tmp_path, 'schema_version = "1.0"\n[engine]\nkit_args = ["--/a=1"]\n')
    assert resolve("--profile", str(path)).profile.engine.kit_args == ("--/a=1",)
    config = resolve("--profile", str(path), "--kit-args", "--/b=2 '--/c=x y'")
    assert config.profile.engine.kit_args == ("--/b=2", "--/c=x y")


@pytest.mark.parametrize("argv, bridge", [
    ((), True),
    (("--sim-gripper",), True),
    (("--no-sim-gripper",), False),
    (("--no-sim-gripper", "--sim-gripper"), False),
    (("--sim-gripper", "--no-sim-gripper"), False),
])
def test_no_sim_gripper_wins_in_any_order(argv: tuple[str, ...], bridge: bool) -> None:
    config = resolve("--gripper", *argv)
    assert config.profile.gripper.bridge is bridge
    assert config.sim_gripper_enabled is bridge


def test_last_flag_of_a_boolean_pair_wins() -> None:
    assert resolve("--headless", "--no-headless").profile.engine.headless is False
    config = resolve("--no-headless", "--headless")
    assert config.profile.engine.headless is True
    assert config.sources["engine.headless"].label == "cli --headless"


def test_bridge_runs_only_with_a_gripper() -> None:
    assert resolve().sim_gripper_enabled is False
    assert resolve("--gripper").sim_gripper_enabled is True


@pytest.mark.parametrize("argv, env, code", [
    (("--state-port", "5006"), {}, ExitCode.USAGE),
    (("--gripper-cmd-port", "6000", "--gripper-state-port", "6000"), {}, ExitCode.USAGE),
    ((), {"RBY1_SIM_GRIPPER_CMD_PORT": "5008"}, ExitCode.CONFIG),
])
def test_port_pairs_must_differ(argv: tuple[str, ...], env: dict[str, str], code: int) -> None:
    with pytest.raises(SimError, match="they must differ") as caught:
        resolve(*argv, env=env)
    assert exit_code(caught.value) == code


def test_port_pair_conflict_in_a_profile_exits_3(tmp_path: Path) -> None:
    path = write_profile(tmp_path, 'schema_version = "1.0"\n[link]\nstate_port = 6000\ncmd_port = 6000\n')
    with pytest.raises(ConfigError, match="they must differ"):
        resolve("--profile", str(path))


@pytest.mark.parametrize("section", ["[link]\nstate_port = 6000\ncmd_port = 6000\n",
                                     "[gripper]\ncmd_port = 6000\nstate_port = 6000\n"])
def test_port_pair_conflict_makes_the_profile_itself_invalid(tmp_path: Path, section: str) -> None:
    """Step 4 on the document: a shared profile is invalid even if every run overrides one of the ports."""
    path = write_profile(tmp_path, f'schema_version = "1.0"\n{section}')
    with pytest.raises(ConfigError, match="are both 6000; they must differ") as caught:
        load_profile(path)
    assert exit_code(caught.value) == ExitCode.CONFIG
    with pytest.raises(ConfigError, match="they must differ"):
        resolve("--profile", str(path), "--state-port", "7000", "--gripper-cmd-port", "7001")


# --- availability (step 7) --------------------------------------------------------------------------------------------

@pytest.mark.parametrize("argv", [
    ("--engine", "mujoco"),
    ("--sdk-port", "50681"),
    ("--no-protection",),
    ("--control-override", '{"observation": {"current": "ideal"}}'),
])
def test_settings_this_release_cannot_honour_exit_4(argv: tuple[str, ...]) -> None:
    with pytest.raises(MismatchError, match="needs") as caught:
        resolve(*argv)
    assert exit_code(caught.value) == ExitCode.MISMATCH


@pytest.mark.parametrize("argv", [("--engine", "isaac"), ("--core-restart-ok",), ("--sdk-port", "50051")])
def test_later_keys_are_accepted_at_their_default(argv: tuple[str, ...]) -> None:
    resolve(*argv)


def test_the_gripper_dir_is_honoured_from_p3_12b(tmp_path: Path) -> None:
    """P3.12b: the plant entry point takes gripper.dir from the flag or the profile; unset it is None."""
    assert resolve().profile.gripper.dir is None
    config = resolve("--gripper-dir", "grippers")
    assert (config.profile.gripper.dir, config.sources["gripper.dir"].label) == ("grippers", "cli --gripper-dir")
    body = 'schema_version = "1.0"\n[gripper]\ndir = "/srv/grippers"\n'
    assert resolve("--profile", str(write_profile(tmp_path, body))).profile.gripper.dir == "/srv/grippers"


def test_a_relative_gripper_dir_of_a_profile_is_next_to_the_profile(tmp_path: Path) -> None:
    """A profile's relative gripper.dir resolves against the profile's folder; the flag's stays as typed (cwd)."""
    body = 'schema_version = "1.0"\n[gripper]\ndir = "grippers"\n'
    profile_file = write_profile(tmp_path, body)
    assert resolve("--profile", str(profile_file)).profile.gripper.dir == str(tmp_path / "grippers")
    assert resolve("--profile", str(profile_file), "--gripper-dir", "mine").profile.gripper.dir == "mine"


def test_print_config_writes_the_gripper_dir_only_when_set() -> None:
    assert "dir =" not in render_toml(resolve())
    assert 'dir = "grippers"  # cli --gripper-dir' in render_toml(resolve("--gripper-dir", "grippers"))


@pytest.mark.parametrize(("argv", "protocol", "restart_ok"), [
    ((), "auto", True),
    (("--plant-protocol", "torque"), "torque", True),
    (("--plant-protocol", "legacy", "--no-core-restart-ok"), "legacy", False),
])
def test_the_plant_protocol_keys_are_honoured_from_p3_01(argv, protocol: str, restart_ok: bool) -> None:
    """P3.01: the plant runs plant protocol v1 with --plant-protocol torque, and core_restart_ok applies to it."""
    link = resolve(*argv).profile.link
    assert (link.plant_protocol, link.core_restart_ok) == (protocol, restart_ok)


def test_full_fixture_names_every_key_it_cannot_honour() -> None:
    with pytest.raises(MismatchError) as caught:
        resolve("--profile", str(FIXTURES / "valid_full.toml"))
    message = str(caught.value)
    for key in ("core.sdk_port = 50681", "protection.enabled", "protection.joints", "control_override"):
        assert key in message
    assert "link.plant_protocol" not in message and "link.core_restart_ok" not in message  # honoured since P3.01
    assert "gripper.dir" not in message  # honoured since P3.12b


def test_control_override_must_be_a_json_object_exit_3() -> None:
    for text in ("{", "[1]"):
        with pytest.raises(ConfigError, match="--control-override"):
            resolve("--control-override", text)


def test_no_protection_contradicting_an_override_is_a_usage_error() -> None:
    with pytest.raises(UsageError):
        resolve("--no-protection", "--control-override", '{"protection": {"enabled": true}}')


def test_core_address_and_shared_host_come_from_the_profile(tmp_path: Path) -> None:
    body = 'schema_version = "1.0"\n[core]\ngrpc_address = "[::1]:50061"\nallow_shared_host = true\n'
    core = resolve("--profile", str(write_profile(tmp_path, body))).profile.core
    assert (core.grpc_address, core.allow_shared_host) == ("[::1]:50061", True)


@pytest.mark.parametrize("address", ["127.0.0.1:99999", "127.0.0.1", "core:", "::1:50051", "a b:1"])
def test_invalid_core_address_exits_3(tmp_path: Path, address: str) -> None:
    body = f'schema_version = "1.0"\n[core]\ngrpc_address = "{address}"\n'
    with pytest.raises(ConfigError) as caught:
        load_profile(write_profile(tmp_path, body))
    assert exit_code(caught.value) == ExitCode.CONFIG
    assert "core.grpc_address" in str(caught.value)


# --- --print-config ---------------------------------------------------------------------------------------------------

def test_print_config_output_is_a_profile_that_reproduces_the_settings(tmp_path: Path) -> None:
    env = {**M13_IMAGE, "RBY1_REALTIME": "0", "RBY1_SIM_GRIPPER_CMD_PORT": "6007"}
    config = resolve("--udp", "--headless", "--gripper", "--kit-args", "--/a=1 '--/b=x \"y\"'", env=env)
    text = render_toml(config)
    assert "realtime = false  # env RBY1_REALTIME" in text
    assert "headless = true  # cli --headless" in text
    assert '# model = "m"  # default (image): the image\'s model, else m' in text
    assert "sdk_port" not in text and "protection" not in text
    assert 'plant_protocol = "auto"  # default' in text and "core_restart_ok = true  # default" in text
    assert 'grpc_address = "127.0.0.1:50051"' in text and "allow_shared_host = false" in text

    path = tmp_path / "printed.toml"
    path.write_text(text)
    again = resolve("--profile", str(path), env=M13_IMAGE)
    assert again.profile == config.profile
    # Same values; only the source comments change (now "profile").
    assert [line.split("  #")[0] for line in render_toml(again).splitlines()] == \
        [line.split("  #")[0] for line in text.splitlines()]

    validator = json_schema_validator()
    validator.validate(tomllib.loads(text))


def test_print_config_comments_out_derived_defaults(tmp_path: Path) -> None:
    """render_hz, realtime and the image's robot keep following their rule when the output is reused."""
    text = render_toml(resolve(env=M13_IMAGE))
    assert "# render_hz = 30.0  # default: 30 with the GUI, 0 headless" in text
    assert "# realtime = false  # default: on with --udp" in text
    assert '# version = "1.3"  # default (image)' in text
    path = tmp_path / "printed.toml"
    path.write_text(text)
    assert tomllib.loads(text).get("robot", {}) == {}
    reused = resolve("--profile", str(path), "--headless", "--udp", env={"ROBOT_MODEL_NAME": "A"})
    assert (reused.profile.engine.render_hz, reused.profile.engine.realtime) == (0.0, True)
    assert str(reused.profile.robot.model) == "a_1.2"

    explicit = render_toml(resolve("--render-hz", "10", "--no-realtime", "--model", "m_v1.3"))
    assert "\nrender_hz = 10.0  # cli --render-hz" in explicit
    assert "\nrealtime = false  # cli --no-realtime" in explicit
    assert '\nmodel = "m"  # cli --model' in explicit


@pytest.mark.parametrize("kit_arg", ["--/a=caf\u00e9", "--/a=\U0001F600", '--/a="q" \\ \t \x01 \x7f'])
def test_print_config_writes_any_kit_argument_as_valid_toml(tmp_path: Path, kit_arg: str) -> None:
    config = resolve(f"--kit-args={shlex.quote(kit_arg)}")
    assert config.profile.engine.kit_args == (kit_arg,)
    path = tmp_path / "printed.toml"
    path.write_text(render_toml(config), encoding="utf-8")
    assert resolve("--profile", str(path)).profile.engine.kit_args == (kit_arg,)


def test_kit_args_that_are_not_utf_8_are_a_usage_error() -> None:
    with pytest.raises(SystemExit) as caught:
        build_entry_parser("test").parse_args(["--kit-args", "--/a=\udcff"])
    assert caught.value.code == ExitCode.USAGE


def test_example_profile_is_valid_and_available() -> None:
    config = resolve("--profile", str(REPO / "examples" / "profiles" / "headless_sdk.toml"))
    assert config.profile.engine.headless is True


# --- entry point (subprocesses: Isaac Sim stubbed, no ports bound) ----------------------------------------------------

ENTRY = f"""
import os, runpy, sys
sys.path[:0] = [{str(SRC)!r}, {str(TESTS)!r}]
import isaac_stubs
isaac_stubs.install()
import isaacsim

def must_not_start(*args, **kwargs):
    raise AssertionError("SimulationApp started")

isaacsim.SimulationApp = must_not_start
sys.argv = [os.path.join(sys.path[0], "simulation.py"), *sys.argv[1:]]
runpy.run_path(sys.argv[0], run_name="__main__")
"""


def run_entry(*argv: str, env: dict[str, str] | None = None) -> subprocess.CompletedProcess:
    base = {key: value for key, value in os.environ.items() if not key.startswith(("RBY1_", "ROBOT_MODEL_"))}
    return subprocess.run([sys.executable, "-c", ENTRY, *argv], capture_output=True, text=True,
                          env={**base, **(env or {})}, check=False)


@pytest.mark.parametrize("argv, env, code, text", [
    (("--headles",), {}, ExitCode.USAGE, "unrecognized arguments: --headles"),
    (("--udp", "--/app/window/width=1280"), {}, ExitCode.USAGE, "unrecognized arguments"),
    (("--profile", "/nonexistent/p.toml"), {}, ExitCode.CONFIG, "not found"),
    ((), {"RBY1_REALTIME": "yes"}, ExitCode.CONFIG, "RBY1_REALTIME='yes': not a boolean"),
    ((), {"RBY1_PD_VELOCITY_WINDOW": "0"}, ExitCode.CONFIG, "RBY1_PD_VELOCITY_WINDOW='0': the variable was removed"),
    ((), {"RBY1_FRICTION_VELOCITY_EPS": "nan"}, ExitCode.CONFIG, "Set friction.velocity_eps in the control JSON"),
    ((), {}, ExitCode.USAGE, "standalone mode (no rby1 core, the built-in PD trajectory) was removed"),
    (("--udp", "--plant-protocol", "legacy"), {}, ExitCode.MISMATCH, "--plant-protocol legacy needs a plant"),
    ((), {"RBY1_SIM_GRIPPER_CMD_PORT": "x"}, ExitCode.CONFIG, "not a port number"),
    (("--engine", "mujoco"), {}, ExitCode.MISMATCH, "needs the rby1-sim release with the MuJoCo engines"),
])
def test_entry_point_fails_before_isaac_starts(argv, env, code, text) -> None:
    result = run_entry(*argv, env=env)
    assert result.returncode == code, result.stderr
    assert text in result.stderr
    assert "Traceback" not in result.stderr


def test_entry_point_print_config_exits_0_without_isaac() -> None:
    result = run_entry("--print-config", "--udp", env=M13_IMAGE)
    assert result.returncode == 0, result.stderr
    document = tomllib.loads(result.stdout)
    assert document["robot"] == {}  # the image's robot is a derived default, written as a comment
    assert '# model = "m"  # default (image)' in result.stdout
    assert "realtime" not in document["engine"]  # derived from --udp
    assert "# realtime = true  # default: on with --udp" in result.stdout
    assert "udp = true (cli --udp)" in result.stderr
    assert "RBY1_" not in result.stderr  # no servo environment report: the servo runs in rby1 core (P3.03)


@pytest.mark.parametrize("argv", [("--kit-args", "--/app/window/width=1280"),
                                  ("--kit-args=--/app/window/width=1280",)])
def test_entry_point_takes_a_single_kit_argument(argv: tuple[str, ...]) -> None:
    result = run_entry("--print-config", *argv)
    assert result.returncode == 0, result.stderr
    assert tomllib.loads(result.stdout)["engine"]["kit_args"] == ["--/app/window/width=1280"]


@pytest.mark.parametrize("value, refused", [("physx", True), (" PhysX ", True), ("torque", True), ("", False)])
def test_friction_model_variable_is_refused_naming_the_json_key(value: str, refused: bool) -> None:
    """P3.03 replaced RBY1_FRICTION_MODEL (and its physx warning) with the control JSON key friction.model."""
    result = run_entry("--print-config", env={"RBY1_FRICTION_MODEL": value})
    assert result.returncode == (ExitCode.CONFIG if refused else 0), result.stderr
    assert ("friction.model" in result.stderr) is refused


def test_kit_args_reach_simulation_app_as_extra_args() -> None:
    code = f"""
import sys
sys.path[:0] = [{str(SRC)!r}, {str(TESTS)!r}]
import isaac_stubs
isaac_stubs.install()
from rby1_sim.isaac import app
from rby1_sim.config.profile import resolve_config
parse = app.build_argparser().parse_args
print(app.simulation_app_config(resolve_config(parse(["--headless"]), {{}})))
print(app.simulation_app_config(resolve_config(parse(["--kit-args", "--/a=1 --/b=2"]), {{}})))
print(app.simulation_app_config(resolve_config(parse(["--kit-args", "--/a=1"]), {{}}), ("--/a=3",)))
"""
    result = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=False)
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines() == [
        "{'headless': True}",
        "{'headless': False, 'extra_args': ['--/a=1', '--/b=2']}",
        "{'headless': False, 'extra_args': ['--/a=1', '--/a=3']}",
    ]


def test_simulation_app_sees_only_the_kit_arguments() -> None:
    """Isaac Sim 6.2's SimulationApp forwards sys.argv to Kit; the entry point's own flags must not reach it."""
    code = f"""
import os, runpy, sys
sys.path[:0] = [{str(SRC)!r}, {str(TESTS)!r}]
import isaac_stubs
isaac_stubs.install()
import isaacsim
from rby1_sim.isaac import app

# A BaseException: a stop of this test, not an error of the start, which the app would turn into exit 70.
class Reached(BaseException):
    pass

def fake_simulation_app(config):
    print("argv", sys.argv)
    print("config", config)
    return object()

def fake_simulation(*args, **kwargs):
    print("argv after", sys.argv[1:])
    raise Reached()

isaacsim.SimulationApp = fake_simulation_app
app.Simulation = fake_simulation
# The control JSON is read before Isaac starts; this checkout is not a Core image.
from pathlib import Path
from rby1_sim.models import control, registry
app.load_torque_plant_control = lambda model, overrides=(): control.load_control(
    registry.M_1_3, control_json=Path({str(TESTS / "control" / "fixtures" / "valid" / "full_m_1.3.json")!r}))
sys.argv = [os.path.join(sys.path[0], "simulation.py"), "--headless", "--udp", "--kit-args", "--/a=1 --/b=2"]
try:
    runpy.run_path(sys.argv[0], run_name="__main__")
except Reached:
    pass
"""
    result = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=False)
    assert result.returncode == 0, result.stderr
    lines = [line for line in result.stdout.splitlines() if not line.startswith("[Simulation]")]
    assert lines == [
        f"argv [{str(SRC / 'simulation.py')!r}]",
        # Ours comes last, so it wins over a --kit-args of the same setting (DEC-88).
        "config " + str({"headless": True, "extra_args": [
            "--/a=1", "--/b=2", f"--/structuredLog/privacySettingsFile={NO_CONSENT_FILE}"]}),
        "argv after ['--headless', '--udp', '--kit-args', '--/a=1 --/b=2']",
    ]


def test_physics_thread_options_are_run_options_with_sources() -> None:
    """P5.01: not profile keys (schema 1.0 stays), but run options with their sources like --udp."""
    config = resolve()
    assert (config.run.physics_thread, config.run.fifo_priority, config.run.pose_stream) == (False, 0, None)
    assert "physics_thread" not in describe(config)
    config = resolve("--physics-thread", "--fifo-priority", "70", "--pose-stream", "off")
    assert (config.run.physics_thread, config.run.fifo_priority, config.run.pose_stream) == (True, 70, "off")
    assert config.sources["run.fifo_priority"].kind is SourceKind.CLI
    assert "physics_thread = true, fifo_priority = 70, pose_stream = off" in describe(config)


@pytest.mark.parametrize("argv", [("--fifo-priority", "10"), ("--pose-stream", "127.0.0.1:5010")])
def test_physics_thread_options_need_the_physics_thread(argv: tuple[str, ...]) -> None:
    with pytest.raises(UsageError, match="needs --physics-thread"):
        resolve(*argv)


@pytest.mark.parametrize("value", ["-1", "100", "high"])
def test_fifo_priority_is_0_to_99(value: str, capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(SystemExit) as caught:
        build_entry_parser("test").parse_args(["--physics-thread", "--fifo-priority", value])
    assert caught.value.code == 2 and "is not a FIFO priority from 0 (off) to 99" in capsys.readouterr().err
