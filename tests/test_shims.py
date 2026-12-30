# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The flat module names of the layout before ``rby1_sim`` keep working (P1.01).

``motor_profiles`` and ``rby1_controller`` named the Python servo, which P3.03 removed (the joint servo runs in
rby1 core). Until the flat names go in 2.0.0 (DEC-16), importing them fails with a ModuleNotFoundError that names
the replacement, and the servo constants of ``config`` fail with an AttributeError that does the same.

Every case runs in a fresh interpreter, because the shims act on ``sys.modules``.
Isaac Sim and the private UDP codec are replaced by import-only stubs (``isaac_stubs``).
"""
from __future__ import annotations

import importlib.util
import os
import shutil
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
SRC = REPO / "src"
TESTS = REPO / "tests"

REMOVED_FLAT_NAMES = ("motor_profiles", "rby1_controller")
FLAT_TO_PACKAGE = {
    "config": "rby1_sim.common.constants",
    "rby1_task": "rby1_sim.isaac.task",
    "rby1_robot": "rby1_sim.isaac.robot",
    "rby1_udp_bridge": "rby1_sim.common.udp_link",
    "sim_gripper_bridge": "rby1_sim.devices.sim_dynamixel_bus",
    "gripper_servers": "rby1_sim.devices.gripper_servers",
    "simulation": "rby1_sim.isaac.app",
}

PRELUDE = f"""
import importlib, json, os, runpy, sys, warnings
sys.path[:0] = [{str(SRC)!r}, {str(TESTS)!r}]
import isaac_stubs
isaac_stubs.install()
SRC = {str(SRC)!r}
"""


def run_python(body: str, *args: str) -> subprocess.CompletedProcess:
    code = PRELUDE + textwrap.dedent(body)
    env = {key: value for key, value in os.environ.items() if not key.startswith("RBY1_")}
    return subprocess.run([sys.executable, "-c", code, *args], capture_output=True, text=True, env=env, check=False)


def assert_ok(result: subprocess.CompletedProcess) -> None:
    assert result.returncode == 0 and result.stdout.strip().endswith("ok"), result.stderr


@pytest.mark.parametrize("flat, target", FLAT_TO_PACKAGE.items())
def test_flat_name_is_the_package_module_and_warns_once(flat: str, target: str) -> None:
    result = run_python(f"""
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            import {flat} as first
            import {flat} as second
        real = importlib.import_module("{target}")
        assert first is real and second is real and sys.modules["{flat}"] is real
        deprecations = [w for w in caught if issubclass(w.category, FutureWarning)]
        assert len(deprecations) == 1, [str(w.message) for w in deprecations]
        message = str(deprecations[0].message)
        assert "'{flat}'" in message and "'{target}'" in message and "rby1-sim 2.0.0" in message, message
        # attributed to the importing line, not to the shim or importlib
        assert deprecations[0].filename == "<string>", deprecations[0].filename
        print("ok")
    """)
    assert_ok(result)


def test_the_warning_shows_by_default_when_an_imported_module_uses_the_old_name(tmp_path: Path) -> None:
    # Python's default filters hide a DeprecationWarning there, which is where most user code imports from.
    (tmp_path / "user_module.py").write_text("import config\n")
    result = run_python(f"""
        sys.path.insert(0, {str(tmp_path)!r})
        import user_module
        print("ok")
    """)
    assert_ok(result)
    assert "user_module.py:1: FutureWarning: 'config' is deprecated" in result.stderr, result.stderr
    assert "rby1-sim 2.0.0" in result.stderr


@pytest.mark.parametrize("flat", REMOVED_FLAT_NAMES)
def test_flat_names_of_the_removed_servo_do_not_import(flat: str) -> None:
    result = run_python(f"""
        for attempt in range(2):  # a failed import leaves nothing in sys.modules, so it fails every time
            try:
                import {flat}
            except ModuleNotFoundError as error:
                message = str(error)
                assert error.name == "{flat}" and "{flat}" not in sys.modules
                assert "'{flat}' is no longer available" in message and "rby1 core" in message, message
                assert "control JSON" in message and "tools/golden/reference_servo.py" in message, message
                assert "rby1-sim 2.0.0" in message, message
            else:
                raise AssertionError("imported")
        try:  # probes written as "except ImportError" see a missing module too
            import {flat}
        except ImportError:
            print("ok")
    """)
    assert_ok(result)


def test_removed_servo_constants_of_config_name_their_replacement() -> None:
    result = run_python("""
        from rby1_sim._compat import FLAT_MODULES_REMOVED_IN
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", FutureWarning)
            import config
        expected = {"PD_CONTROL_DT": "control JSON dt", "SERVO_PROFILE": "servo.command_delay_ticks",
                    "FEEDFORWARD_DELAY_MODE": "servo.feedforward_delay_ticks",
                    "PD_VELOCITY_AVG_WINDOW": "pd_velocity_window", "FRICTION_MODEL": "friction.model",
                    "FRICTION_VELOCITY_EPS": "friction.velocity_eps"}
        for name, replacement in expected.items():
            try:
                getattr(config, name)
            except AttributeError as error:
                message = str(error)
                assert name in message and replacement in message and FLAT_MODULES_REMOVED_IN in message, message
            else:
                raise AssertionError(name)
        assert not hasattr(config, "NO_SUCH_NAME") and config.PHYSICS_DT == 1.0 / 500.0
        try:
            config.NO_SUCH_NAME
        except AttributeError as error:
            assert "has no attribute 'NO_SUCH_NAME'" in str(error)
        print("ok")
    """)
    assert_ok(result)


def test_patches_through_the_flat_name_reach_the_package_and_back() -> None:
    result = run_python("""
        import config
        import rby1_task
        from rby1_sim.common import constants
        from rby1_sim.isaac import task

        rby1_task.DEFAULT_GRIPPER_NAME = "patched"
        assert task.DEFAULT_GRIPPER_NAME == "patched"

        class ReplayTask(task.RBY1Task):
            pass

        rby1_task.RBY1Task = ReplayTask  # what replay tools do before the Simulation builds its task
        assert task.RBY1Task is ReplayTask
        assert config is constants and config.PHYSICS_DT == constants.PHYSICS_DT
        assert task._resolve_usd_path is importlib.import_module("rby1_sim.common.paths").resolve_usd_path
        print("ok")
    """)
    assert_ok(result)


def test_modules_loaded_from_file_by_name_are_the_package_modules() -> None:
    """External tools pin the flat modules with spec_from_file_location before importing them."""
    result = run_python("""
        import importlib.util
        names = ("config", "rby1_udp_bridge", "rby1_robot", "rby1_task")
        for name in names:
            spec = importlib.util.spec_from_file_location(name, os.path.join(SRC, f"{name}.py"))
            module = importlib.util.module_from_spec(spec)
            sys.modules[name] = module
            spec.loader.exec_module(module)
        import rby1_task
        from config import PHYSICS_DT
        assert rby1_task is importlib.import_module("rby1_sim.isaac.task")
        assert PHYSICS_DT == 1.0 / 500.0
        print("ok")
    """)
    assert_ok(result)


def test_gripper_submodules_are_not_loaded_twice() -> None:
    result = run_python("""
        import gripper_servers.rb_gripper as flat_rb
        from gripper_servers import RbGripperServer, create_gripper_server
        from gripper_servers.base import BaseGripperServer
        import sim_gripper_bridge
        from rby1_sim.devices import gripper_servers as package
        from rby1_sim.devices.gripper_servers import base, rb_gripper
        assert flat_rb is rb_gripper and RbGripperServer is rb_gripper.RbGripperServer
        assert BaseGripperServer is base.BaseGripperServer
        assert sim_gripper_bridge.SimGripperServer is rb_gripper.RbGripperServer
        assert create_gripper_server is package.create_gripper_server
        print("ok")
    """)
    assert_ok(result)


def test_image_entry_point_runs_the_package_app_without_deprecation() -> None:
    result = subprocess.run([sys.executable, "-W", "error::FutureWarning", str(SRC / "simulation.py"), "--help"],
                            capture_output=True, text=True, check=False)
    assert result.returncode == 0, result.stderr
    assert "--model" in result.stdout and "--udp" in result.stdout


def test_entry_point_takes_simulation_app_at_run_time() -> None:
    """Tools replace isaacsim.SimulationApp and then run simulation.py as __main__."""
    fixture = TESTS / "control" / "fixtures" / "valid" / "full_m_1.3.json"
    result = run_python(f"""
        import isaacsim
        from pathlib import Path
        from rby1_sim.isaac import app
        from rby1_sim.models import control, registry

        # The control JSON is read before Isaac starts; this checkout is not a Core image.
        app.load_torque_plant_control = lambda model, overrides=(): control.load_control(
            registry.M_1_3, control_json=Path({str(fixture)!r}), overrides=overrides)

        class Started(Exception):
            pass

        def fake_simulation_app(config, *args, **kwargs):
            raise Started(config)

        isaacsim.SimulationApp = fake_simulation_app
        sys.argv = [os.path.join(SRC, "simulation.py"), "--headless", "--udp", "--model", "m_v1.3"]
        try:
            runpy.run_path(sys.argv[0], run_name="__main__")
        except Started as started:
            assert started.args[0]["headless"] is True, started.args
            print("ok")
    """)
    assert_ok(result)


def test_assets_resolve_beside_src_in_the_checkout(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv("RBY1_USD_PATH", raising=False)
    from rby1_sim.common import paths

    assert Path(paths.SRC_DIR) == SRC
    assert Path(paths.repo_assets_dir()) == REPO / "assets"
    for usd in ("model_v_1_2_a.usd", "model_v_1_2_m.usd", "model_v_1_3_m.usd"):
        assert Path(paths.resolve_usd_path(usd)) == REPO / "assets" / usd
        assert (REPO / "assets" / usd).is_file()
    assert (Path(paths.repo_assets_dir()) / "gripper" / "rb_gripper" / "gripper.json").is_file()


def test_assets_resolve_beside_the_image_source_mount(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """The image mounts src/ at <root>/app and assets/ at <root>/assets."""
    monkeypatch.delenv("RBY1_USD_PATH", raising=False)
    common = tmp_path / "opt" / "app" / "rby1_sim" / "common"
    common.mkdir(parents=True)
    shutil.copy(SRC / "rby1_sim" / "common" / "paths.py", common / "paths.py")
    (tmp_path / "opt" / "assets").mkdir()
    (tmp_path / "opt" / "assets" / "model_v_1_2_a.usd").write_bytes(b"")
    spec = importlib.util.spec_from_file_location("image_paths", common / "paths.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert Path(module.repo_assets_dir()) == tmp_path / "opt" / "assets"
    assert Path(module.resolve_usd_path("model_v_1_2_a.usd")) == tmp_path / "opt" / "assets" / "model_v_1_2_a.usd"
    monkeypatch.setenv("RBY1_USD_PATH", str(tmp_path / "opt" / "assets"))
    assert Path(module.resolve_usd_path("model_v_1_3_m.usd")) == tmp_path / "opt" / "assets" / "model_v_1_3_m.usd"
