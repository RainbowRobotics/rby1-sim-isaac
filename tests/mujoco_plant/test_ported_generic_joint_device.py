# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The release's ``tests/test_generic_joint_device.py`` (P4.10).

The release had a generic joint device: joints declared in ``gripper.json``, a little-endian UDP protocol ("RBJD"
v1) with a server in the simulator and a host client, and a registry entry with its own ``ready.json`` record. It
is not brought over, by decision (DEC-83): P3.12b gives a user gripper its own command server through an entry point
instead (``GripperDevice.server``). Its tests stay here as expected failures, so the gap stays visible.

What maps is ported: a gripper folder that lacks the engine's assets, and the gripper selection on the command
line. Rows that existing tests already cover, or that the design changed on purpose, are in PORTING.md only.
"""
from __future__ import annotations

from pathlib import Path

import pytest
from release_port import BY_DECISION, launch, not_ported, release_test

from rby1_sim.common.errors import ConfigError, MismatchError
from rby1_sim.devices import gripper_catalog

GENERIC = "the generic joint device"
RELEASE_FILE = "tests/test_generic_joint_device.py"


def _locator(assets: Path):
    """The real lookup with this test's assets/ and no installed plugins."""
    def locate(name, *, gripper_dir=None):
        return gripper_catalog.locate_gripper(name, gripper_dir=gripper_dir, assets_dir=assets, entry_points=[])
    return locate


# --- gripper.json joints ---------------------------------------------------------------------------------------------

@not_ported(BY_DECISION, f"{GENERIC}: joints and drive values declared in gripper.json")
def test_test_gripper_declares_four_joints_with_their_drive_values() -> None:
    release_test(f"{RELEASE_FILE}::test_test_gripper_declares_four_joints_with_their_drive_values")


@not_ported(BY_DECISION, f"{GENERIC}: validation of the gripper.json joint entries")
def test_invalid_joint_entries_are_rejected_with_the_field() -> None:
    release_test(f"{RELEASE_FILE}::test_invalid_joint_entries_are_rejected_with_the_field")


@not_ported(BY_DECISION, f"{GENERIC}: initial targets clamped into the joint range")
def test_initial_target_is_zero_clamped_into_the_range() -> None:
    release_test(f"{RELEASE_FILE}::test_initial_target_is_zero_clamped_into_the_range")


@not_ported(BY_DECISION, f"{GENERIC}: telling a generic gripper.json from the RB gripper's")
def test_rb_gripper_json_is_not_a_generic_device() -> None:
    release_test(f"{RELEASE_FILE}::test_rb_gripper_json_is_not_a_generic_device")


# --- declarations ----------------------------------------------------------------------------------------------------

@not_ported(BY_DECISION, f"{GENERIC}: its registry declaration (one 'joint' channel on 5009/udp) and ready.json record")
def test_declaration_is_host_exposed_with_one_channel_and_no_return_port() -> None:
    release_test(f"{RELEASE_FILE}::test_declaration_is_host_exposed_with_one_channel_and_no_return_port")


def test_a_device_with_one_engine_assets_fails_on_the_other_naming_the_files(tmp_path) -> None:
    """Isaac half: a folder with only MuJoCo files is refused before launch (exit 3), naming both USD files."""
    folder = tmp_path / "grippers" / "epg"
    folder.mkdir(parents=True)
    for file_name in ("gripper.json", "epg_left.xml", "epg_right.xml"):
        (folder / file_name).write_text("{}\n", encoding="utf-8")
    with pytest.raises(ConfigError, match=r"gripper 'epg' .* lacks epg_left\.usd, epg_right\.usd") as error:
        launch(tmp_path, "--headless", "--gripper", "--gripper-name", "epg", "--gripper-dir", str(tmp_path / "grippers"),
               locate_gripper=_locator(tmp_path / "no-assets"))
    assert error.value.exit_code == 3


# The MuJoCo half (a folder with only USD files refused naming the MJCF files) is superseded: the MuJoCo session
# refuses every user gripper with exit 4 before it looks at files (test_the_mujoco_session_refuses_a_user_gripper).


@not_ported(BY_DECISION, f"{GENERIC}: its package names no RB client, joint or port")
def test_generic_package_references_no_rb_client_joint_or_port() -> None:
    release_test(f"{RELEASE_FILE}::test_generic_package_references_no_rb_client_joint_or_port")


# --- codec, server and client ----------------------------------------------------------------------------------------

@not_ported(BY_DECISION, f"{GENERIC}: the RBJD v1 command and state layout")
def test_command_and_state_layout_is_little_endian_with_a_12_byte_header() -> None:
    release_test(f"{RELEASE_FILE}::test_command_and_state_layout_is_little_endian_with_a_12_byte_header")


@not_ported(BY_DECISION, f"{GENERIC}: RBJD v1 rejection of malformed commands")
def test_malformed_commands_are_rejected() -> None:
    release_test(f"{RELEASE_FILE}::test_malformed_commands_are_rejected")


@not_ported(BY_DECISION, f"{GENERIC}: its UDP server holds and clamps targets and answers the sender")
def test_targets_are_held_clamped_and_state_returns_to_the_sender() -> None:
    release_test(f"{RELEASE_FILE}::test_targets_are_held_clamped_and_state_returns_to_the_sender")


@not_ported(BY_DECISION, f"{GENERIC}: its UDP server counts bad packets")
def test_bad_packets_are_counted_and_do_not_change_targets() -> None:
    release_test(f"{RELEASE_FILE}::test_bad_packets_are_counted_and_do_not_change_targets")


# --- product command line --------------------------------------------------------------------------------------------

def test_gripper_name_selects_the_gripper_but_does_not_enable_it(tmp_path) -> None:
    """The release's test_gripper_device_selects_the_name_and_implies_gripper. The name reaches the plant, but
    unlike the release's --gripper-device, --gripper-name alone does not load a gripper (gripper.name and
    gripper.enabled are separate profile keys); see PORTING.md."""
    folder = tmp_path / "grippers" / "epg"
    folder.mkdir(parents=True)
    for file_name in ("gripper.json", "epg_left.usd", "epg_right.usd"):
        (folder / file_name).write_text("{}\n", encoding="utf-8")
    session = launch(tmp_path, "--headless", "--gripper", "--gripper-name", "epg",
                     "--gripper-dir", str(tmp_path / "grippers"), locate_gripper=_locator(tmp_path / "no-assets"))
    assert session.plan.config.profile.gripper.name == "epg" and session.gripper_bridge
    assert session.gripper_asset.container_dir.endswith("/epg")
    assert launch(tmp_path, "--headless", "--gripper-name", "epg").gripper is None


def test_the_mujoco_session_refuses_a_user_gripper(tmp_path) -> None:
    """The MuJoCo case of the release test: the MuJoCo plant drives the RB gripper alone (P4.04), so another name
    (or a user gripper folder) is refused with exit 4 instead of reaching the plant; see PORTING.md."""
    with pytest.raises(MismatchError, match="drives only 'rb_gripper'"):
        launch(tmp_path, "--engine", "mujoco", "--headless", "--gripper", "--gripper-name", "epg")


def test_rb_selection_keeps_the_previous_command(tmp_path) -> None:
    explicit = launch(tmp_path, "--headless", "--gripper", "--gripper-name", "rb_gripper")
    implicit = launch(tmp_path, "--headless", "--gripper")
    assert explicit.run_args() == implicit.run_args() and explicit.core_exec_args() == implicit.core_exec_args()
    assert explicit.container_profile() == implicit.container_profile()


def test_invalid_device_selection_fails_before_launch(tmp_path) -> None:
    """An unknown gripper is a configuration error (exit 3, DEC-08) before anything starts. The release's other
    case (a device together with --no-gripper) is accepted here on purpose; see PORTING.md."""
    with pytest.raises(ConfigError, match="gripper 'robotiq' was not found") as error:
        launch(tmp_path, "--headless", "--gripper", "--gripper-name", "robotiq",
               locate_gripper=_locator(tmp_path / "no-assets"))
    assert error.value.exit_code == 3


# --- MuJoCo assembly -------------------------------------------------------------------------------------------------

@not_ported(BY_DECISION, f"a user gripper attached at the wrist mount and driven in MuJoCo: the P4.04 plant drives the RB "
                    f"gripper alone, and the test gripper is {GENERIC}")
def test_mujoco_attaches_the_test_gripper_at_its_mount_and_drives_it() -> None:
    release_test(f"{RELEASE_FILE}::test_mujoco_attaches_the_test_gripper_at_its_mount_and_drives_it")
