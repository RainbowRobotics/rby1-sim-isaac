# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""P3.03: the servo selection variables of the removed Python servo stop the simulator with exit 3.

Each error names the control JSON key that replaces the variable. Where one override carries the old meaning it
gives a ``--control-override`` example, checked against Core's schema here, so a user who copies it gets a document
Core accepts; an old default says that no override is needed, and a per-joint value says what to set per joint.
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

from rby1_sim.common.errors import ExitCode
from rby1_sim.config import legacy_env
from rby1_sim.models import control, registry

REPO = Path(__file__).resolve().parents[1]
SRC = REPO / "src"
FULL_M13 = REPO / "tests" / "control" / "fixtures" / "valid" / "full_m_1.3.json"
REMOVED = {var.name: var for var in legacy_env.REMOVED_SERVO_ENV_VARS}
# The servo variables 4bb8828 read (src/config.py, README "Joint servo model"); P3.03 removes exactly these.
SERVO_VARIABLES_OF_4BB8828 = {"RBY1_SERVO_PROFILE", "RBY1_FF_DELAY", "RBY1_PD_VELOCITY_WINDOW", "RBY1_FRICTION_MODEL",
                              "RBY1_FRICTION_VELOCITY_EPS"}
# The documented values of 4bb8828 and values it refused.
VALUES = {
    "RBY1_SERVO_PROFILE": ("delayed", "no_delay", "Bogus"),
    "RBY1_FF_DELAY": ("fitted", "measured", "equal", "Bogus"),
    "RBY1_PD_VELOCITY_WINDOW": ("1", "3", "10", "0", "-2", "x"),
    "RBY1_FRICTION_MODEL": ("physx", "torque", "none", "Bogus"),
    "RBY1_FRICTION_VELOCITY_EPS": ("0.03", "0.05", "0", "-1", "nan", "inf", "x"),
}


def clean_env(**settings: str) -> dict[str, str]:
    env = {key: value for key, value in os.environ.items() if not key.startswith(("RBY1_", "ROBOT_MODEL_"))}
    return {**env, "PYTHONPATH": str(SRC), **settings}


def run_simulation(*argv: str, **env: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run([sys.executable, str(SRC / "simulation.py"), *argv], capture_output=True, text=True,
                          env=clean_env(**env), check=False, timeout=60)


def override_in(message: str) -> dict:
    start = message.index("--control-override '") + len("--control-override '")
    return json.loads(message[start:message.index("'", start)])


def test_the_removed_variables_are_the_servo_variables_of_4bb8828() -> None:
    assert set(REMOVED) == SERVO_VARIABLES_OF_4BB8828


# Values whose old meaning one --control-override carries; the others get a note instead of an example.
WITH_EXAMPLE = [(name, value) for name, values in VALUES.items() for value in values
                if name not in ("RBY1_SERVO_PROFILE", "RBY1_FF_DELAY")] + [("RBY1_SERVO_PROFILE", "no_delay")]
WITHOUT_EXAMPLE = [(name, value) for name, values in VALUES.items() for value in values
                   if (name, value) not in WITH_EXAMPLE]


@pytest.mark.parametrize("name", sorted(REMOVED))
def test_a_removed_variable_stops_the_simulator_with_exit_3_naming_the_key(name: str) -> None:
    value = VALUES[name][0]
    result = run_simulation("--headless", "--udp", **{name: value})
    assert result.returncode == ExitCode.CONFIG, result.stderr
    assert "Traceback" not in result.stderr
    assert f"{name}='{value}': the variable was removed" in result.stderr
    assert REMOVED[name].keys in result.stderr


def test_print_config_also_refuses_a_removed_variable() -> None:
    result = run_simulation("--print-config", RBY1_FF_DELAY="measured")
    assert result.returncode == ExitCode.CONFIG, result.stderr
    assert "RBY1_FF_DELAY" in result.stderr and "feedforward_delay_ticks" in result.stderr


def test_every_removed_variable_is_listed_in_one_run() -> None:
    result = run_simulation("--headless", "--udp", **{name: values[0] for name, values in VALUES.items()})
    assert result.returncode == ExitCode.CONFIG
    for name in REMOVED:
        assert f"{name}=" in result.stderr, name


@pytest.mark.parametrize("value", ["", "   "])
def test_an_empty_value_counts_as_unset(value: str) -> None:
    assert legacy_env.removed_servo_env_errors({name: value for name in REMOVED}) == []


@pytest.mark.parametrize("name, value", WITH_EXAMPLE)
def test_the_example_override_is_a_control_json_core_accepts(name: str, value: str) -> None:
    (message,) = legacy_env.removed_servo_env_errors({name: value})
    patch = override_in(message)
    effective = control.load_control(registry.M_1_3, control_json=FULL_M13,
                                     overrides=[control.ControlOverride(source=name, patch=patch)])
    assert effective.document  # schema, merge and start-up checks passed


def test_the_examples_carry_the_old_meaning_where_the_json_can() -> None:
    def example(name: str, value: str) -> dict:
        return override_in(legacy_env.removed_servo_env_errors({name: value})[0])

    assert example("RBY1_SERVO_PROFILE", "no_delay") == {
        "joints": {"right_arm_6": {"servo": {"command_delay_ticks": 0, "feedforward_delay_ticks": 0}}}}
    # no_delay meant every joint: the message says that the example shows one joint
    assert "every joint" in legacy_env.removed_servo_env_errors({"RBY1_SERVO_PROFILE": "no_delay"})[0]
    assert example("RBY1_PD_VELOCITY_WINDOW", "3") == {"pd_velocity_window": 3}
    assert example("RBY1_FRICTION_MODEL", "physx") == {"friction": {"model": "engine"}}  # DEC-03
    assert example("RBY1_FRICTION_MODEL", " Torque ") == {"friction": {"model": "torque"}}
    assert example("RBY1_FRICTION_VELOCITY_EPS", "0.05") == {"friction": {"velocity_eps": 0.05}}


@pytest.mark.parametrize("name, value", WITHOUT_EXAMPLE)
def test_values_one_override_cannot_carry_get_no_example(name: str, value: str) -> None:
    (message,) = legacy_env.removed_servo_env_errors({name: value})
    assert "--control-override" not in message and REMOVED[name].keys in message


@pytest.mark.parametrize("name, value", [("RBY1_SERVO_PROFILE", "delayed"), ("RBY1_FF_DELAY", " Fitted ")])
def test_an_old_default_needs_no_override(name: str, value: str) -> None:
    (message,) = legacy_env.removed_servo_env_errors({name: value})
    assert "no override is needed, unset the variable" in message


@pytest.mark.parametrize("value, hint", [("equal", "equal to its command_delay_ticks"),
                                         ("measured", "its own feedforward_delay_ticks")])
def test_a_per_joint_feedforward_delay_says_what_to_set_per_joint(value: str, hint: str) -> None:
    (message,) = legacy_env.removed_servo_env_errors({"RBY1_FF_DELAY": value})
    assert hint in message and "every joint" in message
