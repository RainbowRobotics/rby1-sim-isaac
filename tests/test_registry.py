# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Robot model registry (P1.05): names, image env, and the image-vs---model check (DEC-08 exit 4)."""
from __future__ import annotations

import os
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

from rby1_sim.common.errors import ExitCode, MismatchError
from rby1_sim.models import registry
from rby1_sim.models.registry import A_1_2, M_1_2, M_1_3, ModelId, UnsupportedModelError

REPO = Path(__file__).resolve().parents[1]
SRC = REPO / "src"
TESTS = REPO / "tests"


def image_env(name: str | None, version: str | None = None) -> dict[str, str]:
    env = {}
    if name is not None:
        env["ROBOT_MODEL_NAME"] = name
    if version is not None:
        env["ROBOT_MODEL_VERSION"] = version
    return env


def old_default_model_from_env(environ: dict[str, str]) -> str:
    """``_default_model_from_env`` of simulation.py before the registry, kept to prove parity."""
    name = environ.get("ROBOT_MODEL_NAME", "m").strip().lower() or "m"
    version = environ.get("ROBOT_MODEL_VERSION", "").strip()
    versioned = f"{name}_v{version}" if version else ""
    return versioned if versioned in ("m", "a", "m_v1.3") else name


# --- names -------------------------------------------------------------------------------------------------------

def test_registry_holds_the_three_supported_models() -> None:
    assert registry.registered_models() == (A_1_2, M_1_2, M_1_3)
    assert dict(registry.LEGACY_KEYS) == {"a": A_1_2, "m": M_1_2, "m_v1.3": M_1_3}
    assert [str(model) for model in registry.registered_models()] == ["a_1.2", "m_1.2", "m_1.3"]


def test_legacy_table_is_the_task_table_with_the_old_keys() -> None:
    table = registry.MODEL_CONFIGS_BY_LEGACY_KEY
    assert list(table) == ["a", "m", "m_v1.3"]
    for key, model in registry.LEGACY_KEYS.items():
        assert table[key] is registry.model_config(model)
        assert registry.legacy_key(model) == key


def test_model_configs_keep_their_values() -> None:
    a, m, m13 = (registry.model_config(model) for model in (A_1_2, M_1_2, M_1_3))
    assert (a.base_usd_file_name, m.base_usd_file_name, m13.base_usd_file_name) == (
        "model_v_1_2_a.usd", "model_v_1_2_m.usd", "model_v_1_3_m.usd")
    assert (a.usd_relative_path, m.usd_relative_path, m13.usd_relative_path) == (
        "robots/a/1.2/isaac/interface.usda", "robots/m/1.2/isaac/interface.usda", "robots/m/1.3/isaac/interface.usda")
    assert a.cpp_joint_names[:2] == ("right_wheel", "left_wheel") and len(a.cpp_joint_names) == 24
    assert m.cpp_joint_names[:4] == ("wheel_fr", "wheel_fl", "wheel_rr", "wheel_rl") and len(m.cpp_joint_names) == 26
    assert m13.cpp_joint_names == m.cpp_joint_names
    assert (a.mobility_dof, m.mobility_dof, m13.mobility_dof) == (2, 4, 4)
    assert (a.base_model, m.base_model, m13.base_model) == ("a", "m", "m")
    assert (a.integrated_gripper, m13.integrated_gripper, m13.modular_gripper_supported) == (False, True, False)
    assert (a.finger_open_sign, m13.finger_open_sign) == (-1.0, 1.0)
    assert m13.motor_group_overrides == {"arm_6": "arm_wrist"} and a.motor_group_overrides == {}


@pytest.mark.parametrize("name, expected", [
    ("a", A_1_2), ("A", A_1_2), ("m", M_1_2), ("M", M_1_2), ("m_v1.3", M_1_3), ("M_V1.3", M_1_3),
    ("a_1.2", A_1_2), ("a_v1.2", A_1_2), ("m_1.2", M_1_2), ("m_v1.2", M_1_2), ("m_1.3", M_1_3), (" m_1.3 ", M_1_3),
])
def test_parse_model_takes_legacy_and_canonical_names(name: str, expected: ModelId) -> None:
    assert registry.parse_model(name) == expected


@pytest.mark.parametrize("name", ["", "b", "m_1.4", "a_1.3", "m1.3", "m_v", "model_m", "m_1.3.0"])
def test_parse_model_rejects_unknown_names_as_a_mismatch(name: str) -> None:
    with pytest.raises(UnsupportedModelError, match="Valid models: a, m, m_v1.3, a_1.2, m_1.2, m_1.3") as raised:
        registry.parse_model(name)
    # A ValueError as before the registry, and exit 4: the checkout does not support that model.
    assert isinstance(raised.value, ValueError) and raised.value.exit_code == ExitCode.MISMATCH


# --- image env ---------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("env", [
    image_env(None), image_env("A"), image_env("a"), image_env("A", "1.2"), image_env("M"), image_env("M", ""),
    image_env("M", "1.2"), image_env("M", "1.3"), image_env(" m ", " 1.3 "),
])
def test_default_model_matches_the_pre_registry_choice(env: dict[str, str]) -> None:
    assert registry.legacy_key(registry.select_model(None, env)) == old_default_model_from_env(env)


@pytest.mark.parametrize("env", [image_env("M", "1.4"), image_env("A", "1.3"), image_env("X"), image_env("B", "1.2")])
def test_image_built_for_an_unsupported_model_is_a_mismatch(env: dict[str, str]) -> None:
    with pytest.raises(UnsupportedModelError, match="does not support") as raised:
        registry.select_model(None, env)
    assert raised.value.exit_code == ExitCode.MISMATCH


# --- --model against the image -----------------------------------------------------------------------------------

@pytest.mark.parametrize("requested, env, expected", [
    ("m_v1.3", image_env(None), M_1_3),
    ("a", image_env(None), A_1_2),
    ("a", image_env("A", "1.2"), A_1_2),
    ("A", image_env("A"), A_1_2),
    ("m", image_env("M", "1.2"), M_1_2),
    ("m_v1.3", image_env("M", "1.3"), M_1_3),
    ("m_1.3", image_env("M", "1.3"), M_1_3),
])
def test_model_matching_the_image_is_selected(requested: str, env: dict[str, str], expected: ModelId) -> None:
    assert registry.select_model(requested, env) == expected


@pytest.mark.parametrize("requested, env", [
    ("m_v1.3", image_env("M", "1.2")),  # same DoF: only the env can catch this one
    ("m", image_env("M", "1.3")),
    ("m", image_env("A", "1.2")),
    ("a", image_env("M")),
])
def test_model_differing_from_the_image_is_a_mismatch(requested: str, env: dict[str, str]) -> None:
    with pytest.raises(MismatchError, match="does not match this image") as raised:
        registry.select_model(requested, env)
    assert raised.value.exit_code == ExitCode.MISMATCH


def test_task_normalize_robot_model_keeps_its_contract() -> None:
    """``rby1_task.normalize_robot_model`` returns the legacy key and raises ValueError for unknown models."""
    result = run_entry_python("""
        from rby1_sim.isaac import task
        assert [task.normalize_robot_model(n) for n in ("a", "M", "m_v1.3", "m_1.3")] == ["a", "m", "m_v1.3", "m_v1.3"]
        assert task.RBY1_MODEL_CONFIGS is registry.MODEL_CONFIGS_BY_LEGACY_KEY
        assert task.RBY1ModelConfig is registry.RBY1ModelConfig
        try:
            task.normalize_robot_model("x")
        except ValueError as error:
            assert "Unsupported RBY1 model 'x'" in str(error)
            print("ok")
    """)
    assert result.returncode == 0 and result.stdout.strip().endswith("ok"), result.stderr


# --- entry point -------------------------------------------------------------------------------------------------

ENTRY_PRELUDE = f"""
import os, runpy, sys
sys.path[:0] = [{str(SRC)!r}, {str(TESTS)!r}]
import isaac_stubs
isaac_stubs.install()
from rby1_sim.models import registry
"""

# Replaces SimulationApp and Simulation, so a run that gets past the model check prints the model it would load.
RUN_UNTIL_SIMULATION = """
import isaacsim
from rby1_sim.isaac import app

# A BaseException: a stop of this test, not an error of the start, which the app would turn into exit 70.
class Reached(BaseException):
    pass

isaacsim.SimulationApp = lambda config, *args, **kwargs: object()

def fake_simulation(*args, **kwargs):
    raise Reached(kwargs["robot_model"])

app.Simulation = fake_simulation
# The plant needs rby1 core (--udp, DEC-22) and reads its control JSON before Isaac starts; a checkout has none.
app.load_torque_plant_control = lambda *args, **kwargs: None
app.describe_torque_plant_control = lambda *args, **kwargs: "control JSON (none in this test)"
sys.argv = [os.path.join(sys.path[0], "simulation.py"), "--udp", *sys.argv[1:]]
try:
    runpy.run_path(sys.argv[0], run_name="__main__")
except Reached as reached:
    print("model=" + reached.args[0])
"""


def run_entry_python(body: str, *args: str, env: dict[str, str] | None = None) -> subprocess.CompletedProcess:
    code = ENTRY_PRELUDE + textwrap.dedent(body)
    base = {key: value for key, value in os.environ.items() if not key.startswith(("RBY1_", "ROBOT_MODEL_"))}
    return subprocess.run([sys.executable, "-c", code, *args], capture_output=True, text=True,
                          env={**base, **(env or {})}, check=False)


@pytest.mark.parametrize("args, env, model", [
    ((), image_env("M", "1.3"), "m_v1.3"),
    ((), image_env("A", "1.2"), "a"),
    ((), image_env(None), "m"),
    (("--model", "m_1.3"), image_env("M", "1.3"), "m_v1.3"),
    (("--model", "a"), image_env(None), "a"),
])
def test_entry_point_loads_the_selected_model(args: tuple[str, ...], env: dict[str, str], model: str) -> None:
    result = run_entry_python(RUN_UNTIL_SIMULATION, *args, env=env)
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip().endswith(f"model={model}")


def test_entry_point_exits_4_before_isaac_starts_on_a_model_mismatch() -> None:
    result = run_entry_python("""
        import isaacsim

        def must_not_start(*args, **kwargs):
            raise AssertionError("SimulationApp started despite the model mismatch")

        isaacsim.SimulationApp = must_not_start
        sys.argv = [os.path.join(sys.path[0], "simulation.py"), "--model", "m_v1.3", "--headless"]
        runpy.run_path(sys.argv[0], run_name="__main__")
    """, env=image_env("M", "1.2"))
    assert result.returncode == ExitCode.MISMATCH, result.stderr
    assert "[Simulation] ERROR: --model m_v1.3 (Model M v1.3) does not match this image" in result.stderr
    assert "Traceback" not in result.stderr


def test_entry_point_exits_4_for_an_image_of_an_unsupported_model() -> None:
    result = run_entry_python(RUN_UNTIL_SIMULATION, env=image_env("M", "1.4"))
    assert result.returncode == ExitCode.MISMATCH, result.stderr
    assert "ROBOT_MODEL_VERSION='1.4'" in result.stderr


def test_entry_point_rejects_an_unknown_model_name_as_usage_error() -> None:
    result = subprocess.run([sys.executable, str(SRC / "simulation.py"), "--model", "m_1.4"],
                            capture_output=True, text=True, check=False)
    assert result.returncode == ExitCode.USAGE, result.stderr
    assert "Unsupported RBY1 model 'm_1.4'" in result.stderr


# ------------------------------------------------------------------
# Where the robot USD is found (P5.04 layered assets)
# ------------------------------------------------------------------

@pytest.mark.parametrize("model", [A_1_2, M_1_2, M_1_3], ids=str)
def test_model_usd_resolves_to_the_interface_layer(model: ModelId, monkeypatch: pytest.MonkeyPatch) -> None:
    from rby1_sim.common import paths

    monkeypatch.delenv("RBY1_USD_PATH", raising=False)
    config = registry.model_config(model)
    resolved = Path(paths.resolve_model_usd_path(config.usd_relative_path, config.base_usd_file_name))
    assert resolved == REPO / "assets" / config.usd_relative_path
    assert resolved.is_file() and (REPO / "assets" / config.base_usd_file_name).is_file()


def test_rby1_usd_path_takes_a_layered_or_an_old_flat_directory_or_a_file(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    from rby1_sim.common import paths

    config = registry.model_config(M_1_3)
    layered = tmp_path / "layered" / config.usd_relative_path
    layered.parent.mkdir(parents=True)
    layered.write_text("#usda 1.0\n")
    flat = tmp_path / "flat"
    flat.mkdir()
    (flat / config.base_usd_file_name).write_text("#usda 1.0\n")
    for env, expected in ((tmp_path / "layered", layered), (flat, flat / config.base_usd_file_name),
                          (layered, layered)):
        monkeypatch.setenv("RBY1_USD_PATH", str(env))
        assert Path(paths.resolve_model_usd_path(config.usd_relative_path, config.base_usd_file_name)) == expected


def test_a_config_without_usd_relative_path_resolves_by_its_flat_file_name(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """A config built before P5.04 (usd_relative_path left at its default) still finds its USD."""
    from rby1_sim.common import paths

    config = registry.model_config(M_1_3)
    monkeypatch.delenv("RBY1_USD_PATH", raising=False)
    assert Path(paths.resolve_model_usd_path("", config.base_usd_file_name)) == \
        REPO / "assets" / config.base_usd_file_name
    monkeypatch.setenv("RBY1_USD_PATH", str(tmp_path))
    assert Path(paths.resolve_model_usd_path("", config.base_usd_file_name)) == tmp_path / config.base_usd_file_name


def test_task_honours_old_configs_and_a_patched_flat_resolver() -> None:
    result = run_entry_python("""
        import dataclasses
        from rby1_sim.isaac import task
        os.environ.pop("RBY1_USD_PATH", None)
        layered = task.RBY1_MODEL_CONFIGS["m_v1.3"]
        old = dataclasses.replace(layered, usd_relative_path="")
        assert task._robot_usd_path(layered).endswith("/assets/robots/m/1.3/isaac/interface.usda")
        assert task._robot_usd_path(old).endswith("/assets/model_v_1_3_m.usd")
        import rby1_task
        rby1_task._resolve_usd_path = lambda name: "/patched/" + name  # what tools did before P5.04
        assert task._robot_usd_path(layered) == "/patched/model_v_1_3_m.usd"
        print("ok")
    """)
    assert result.returncode == 0 and result.stdout.strip().endswith("ok"), result.stderr
