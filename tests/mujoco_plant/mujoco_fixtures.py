# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Shared data and helpers of the MuJoCo plant tests (P4.01, P4.02, P4.06); the pytest fixtures are in conftest.py.

Two inputs are optional, so the unit job runs the rest without them:

- the ``mujoco`` package (``pip install -e ".[dev,mujoco]"``);
- an rby1-sdk checkout with ``models/*/mujoco/`` at the release pin: ``RBY1_SIM_SDK_DIR``, else ``_deps/rby1-sdk``
  (``python -m rby1_sim.mujoco.sdk_models --dest _deps/rby1-sdk``).

A test that needs a missing one skips; ``RBY1_SIM_REQUIRE_MUJOCO=1`` (the CI mujoco job) turns the skip into a
failure, so a broken install or fetch cannot pass there as skips.

``fixtures/core`` holds what rby1 Core itself wrote for every variant it builds: its control JSON (byte for byte the
installed file) and three ``app_main sim --dump-physics`` documents (the control JSON, the control JSON with friction
model ``torque``, and no control JSON), plus a fourth for two variants (:data:`STICTION_OVERRIDE`). ``provenance.json`` names the Core commit and pins each file's sha256.
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path

import pytest

from rby1_sim.models import registry
from rby1_sim.models.registry import ModelId

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[1]
CORE_FIXTURES = HERE / "fixtures" / "core"
PROVENANCE = json.loads((CORE_FIXTURES / "provenance.json").read_text(encoding="utf-8"))
# Dump name suffix -> the control JSON override Core ran it with (None: no control JSON at all).
DUMP_CASES = {"": {}, ".torque": {"friction": {"model": "torque"}}, ".legacy": None}
# A fourth dump, of two variants: one joint whose static and dynamic friction differ (every shipped control JSON has
# them equal), so a mapping that took the static value would show.
STICTION_CASE = ".stiction"
STICTION_OVERRIDE = {"joints": {"right_arm_3": {"physics": {
    "armature": 0.125, "static_friction": 1.5, "dynamic_friction": 0.75, "viscous_friction": 0.25}}}}
STICTION_MODELS = (registry.A_1_2, registry.M_1_3)


def required() -> bool:
    return os.environ.get("RBY1_SIM_REQUIRE_MUJOCO") == "1"


def missing(reason: str) -> None:
    if required():
        pytest.fail(f"{reason}; RBY1_SIM_REQUIRE_MUJOCO=1 needs it")
    pytest.skip(reason)


def fixture_name(model: ModelId) -> str:
    return f"{model.robot}_{model.version}"


def core_dump(model: ModelId, case: str) -> dict:
    return json.loads((CORE_FIXTURES / f"{fixture_name(model)}{case}.physics.json").read_text(encoding="utf-8"))


def core_control_json(model: ModelId) -> Path:
    return CORE_FIXTURES / f"{fixture_name(model)}.json"


def sha256_of(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()
