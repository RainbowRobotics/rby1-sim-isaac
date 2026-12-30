# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The release's ``tests/test_device_slots.py`` (P4.10): the selected gripper travels by name, not as an RB literal.

The release read the name from ``run.py --dry-run`` and its Isaac profile payload; here it is the session plan
(rby1.sim.session-plan 1.1) and the profile file the session hands the plant. The folder convention is
:mod:`rby1_sim.devices.gripper_catalog` (P3.12b). The Isaac task is read as source, not imported: importing it
needs Isaac Sim, and the import stubs (tests/isaac_stubs.py) would replace pxr for the rest of the process.
"""
from __future__ import annotations

import ast
import sys
from pathlib import Path

import pytest
from mujoco_fixtures import REPO_ROOT
from release_port import launch, parse_run, plan_session

from rby1_sim.cli import session
from rby1_sim.devices import gripper_catalog

if sys.version_info >= (3, 11):
    import tomllib
else:  # Python 3.10
    import tomli as tomllib

SRC = REPO_ROOT / "src" / "rby1_sim"
ENGINES = ["isaac", "mujoco"]


def _gripper_folder(parent: Path, name: str) -> Path:
    folder = parent / name
    folder.mkdir(parents=True)
    for file_name in (gripper_catalog.GRIPPER_CONFIG_FILE, f"{name}_left.usd", f"{name}_right.usd"):
        (folder / file_name).write_text("{}\n", encoding="utf-8")
    return folder


def _module_constant(path: Path, name: str) -> object:
    """A literal assigned at module level in ``path``."""
    for node in ast.parse(path.read_text(encoding="utf-8")).body:
        if isinstance(node, ast.Assign) and any(getattr(target, "id", None) == name for target in node.targets):
            return ast.literal_eval(node.value)
    raise AssertionError(f"{path} assigns no {name}")


@pytest.mark.parametrize("engine", ENGINES)
def test_execution_names_the_selected_gripper(tmp_path, engine) -> None:
    def settings(*argv: str) -> dict:
        plan = plan_session(tmp_path, "--engine", engine, "--headless", *argv)
        return session.plan_document(plan, "test")["settings"]["gripper"]

    assert (settings("--gripper")["enabled"], settings("--gripper")["name"]) == (True, "rb_gripper")
    # The release printed no name without a gripper; here the name stays and enabled says it is not loaded.
    assert settings("--no-gripper")["enabled"] is False


def test_isaac_profile_payload_carries_the_name_to_the_containers(tmp_path) -> None:
    shipped = tomllib.loads(launch(tmp_path, "--headless", "--gripper").container_profile())["gripper"]
    assert (shipped["enabled"], shipped["name"]) == (True, "rb_gripper")
    _gripper_folder(tmp_path / "grippers", "custom_gripper")
    user = launch(tmp_path, "--headless", "--gripper", "--gripper-name", "custom_gripper", "--gripper-dir",
                  str(tmp_path / "grippers"))
    assert tomllib.loads(user.container_profile())["gripper"]["name"] == "custom_gripper"
    assert user.gripper_asset.name == "custom_gripper"


def test_asset_paths_follow_the_gripper_folder_convention(tmp_path, capsys) -> None:
    folder = _gripper_folder(tmp_path, "custom_gripper")
    located = gripper_catalog.locate_gripper("custom_gripper", gripper_dir=tmp_path, entry_points=[])
    assert located.left_usd_path == folder / "custom_gripper_left.usd"
    assert located.right_usd_path == folder / "custom_gripper_right.usd"
    assert gripper_catalog.locate_gripper("rb_gripper", entry_points=[]).right_usd_path.is_file()
    # A name that leaves the gripper folder never reaches the lookup: the profile refuses it (usage error, 2).
    with pytest.raises(SystemExit) as error:
        parse_run("--gripper", "--gripper-name", "../rb_gripper")
    assert error.value.code == 2 and "'../rb_gripper'" in capsys.readouterr().err


def test_gripper_dof_role_comes_from_the_mount_roots() -> None:
    """The mount roots per side; the release's path-to-side helper has no counterpart: the gripper's joints are
    the ones its server names (``controlled_joint_names``, P3.12b), not found under a root."""
    task = SRC / "isaac" / "task.py"
    assert _module_constant(task, "GRIPPER_ROOT_NAMES") == {"left": "left_gripper", "right": "right_gripper"}
    assert _module_constant(task, "GRIPPER_MOUNT_BODIES") == {"left": "link_left_arm_6",
                                                              "right": "link_right_arm_6"}


def test_physics_and_viewport_no_longer_fix_the_rb_name() -> None:
    """The Isaac task composes whichever gripper is selected; rb_gripper appears there only as the default name.

    The MuJoCo plant drives the RB gripper alone on purpose (P4.04; the session refuses another name, exit 4), so
    only the release's per-side name building is checked there; see PORTING.md."""
    task = (SRC / "isaac" / "task.py").read_text(encoding="utf-8")
    assert task.count('"rb_gripper"') == 1 and 'DEFAULT_GRIPPER_NAME = "rb_gripper"' in task
    for literal in ("rb_gripper_{side}", '"/left_gripper/"', '"/right_gripper/"'):
        assert literal not in task
    for path in sorted((SRC / "mujoco").glob("*.py")):
        source = path.read_text(encoding="utf-8")
        assert "rb_gripper_{side}" not in source and "'gripper_' + s" not in source, path
