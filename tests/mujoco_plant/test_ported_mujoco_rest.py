# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The release's MuJoCo tests that P4.03 had not ported (P4.10 rest), one function per release test.

The first 13 are in test_mujoco_torque_plant.py, test_mujoco_runner.py, test_mujoco_runner_cli.py and
test_loop_runtime.py. Of the other 20, the reset one is in test_mujoco_reset.py and the five Core owner ones are
MuJoCo session tests (tests/cli/test_mujoco_session.py); the rest are here, ported or kept as expected failures
naming why (release_port.py). PORTING.md has the table. Test names keep the release's, so a release test is found
by name.
"""
from __future__ import annotations

import json
import os
import resource
import socket
import subprocess
import sys

import numpy as np
import pytest
from mock_core_v1 import MockCoreV1, core_identity
from plant_rig import core_install
from release_port import BY_DECISION, NO_SCENE_API, not_ported, release_test
from test_mujoco_runner_cli import own_reset_marker

from rby1_sim.common import loop_runtime
from rby1_sim.models import registry

M13 = registry.M_1_3
COMMAND = [sys.executable, "-B", "-m", "rby1_sim.mujoco"]
FIFO_PRIORITY = 10


def _free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))  # the autouse guard moves it off the host session's ports
        return sock.getsockname()[1]


# --- test_mujoco_simulation.py ---------------------------------------------------------------------------------------

# test_reset_future_cancellation_during_stop_is_not_a_simulator_failure: test_mujoco_reset.py::
# test_a_stop_during_the_core_reset_is_no_failure_and_sends_core_nothing_more.

@not_ported(BY_DECISION, "the P4.04 viewer is mujoco.viewer.launch_passive with its own perturbation defaults; the plant "
                     "has no stiffness setting to keep or override")
def test_custom_viewer_stiffness_is_preserved_or_overridden_before_viewer_launch() -> None:
    release_test("tests/test_mujoco_simulation.py::test_custom_viewer_stiffness_is_preserved_or_overridden_before_"
                 "viewer_launch")


# --- test_mujoco_scene.py --------------------------------------------------------------------------------------------

@not_ported(NO_SCENE_API, "a Python box added to the robot scene")
def test_python_box_configuration_adds_a_real_movable_object() -> None:
    release_test("tests/test_mujoco_scene.py::test_python_box_configuration_adds_a_real_movable_object")


@pytest.mark.parametrize("gripper", [False, True], ids=["no_gripper", "gripper"])
def test_official_model_m_scene_and_gripper_are_independent_of_sdk_mapping(mujoco, sdk_root, gripper) -> None:
    """The gripper half (the binding half is test_mujoco_torque_plant.py::test_model_m_binds_in_core_order_whatever_
    the_mjcf_order). M v1.2 keeps the SDK hands either way (EE_BODY_L is the palm the fingers hang on); the gripper
    adds the two finger drives and leaves every Core joint bound as without it. The finger slides do not take the
    SDK joint default, as in the release."""
    from plant_rig import make_plant

    model = registry.M_1_2
    joints = registry.model_config(model).cpp_joint_names
    plant = make_plant(model, sdk_root, gripper=gripper)
    m = plant.model
    assert plant.joint_names == joints and joints[:4] == ("wheel_fr", "wheel_fl", "wheel_rr", "wheel_rl")
    assert mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "EE_BODY_L") >= 0
    drives = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, name) for name in ("gripper_left", "gripper_right")]
    assert (min(drives) >= 0) == gripper and m.nu == len(joints) + 2 * gripper
    if gripper:
        for name in ("gripper_finger_l1", "gripper_finger_l2", "gripper_finger_r1", "gripper_finger_r2"):
            dof = m.jnt_dofadr[m.joint(name).id]
            assert (m.dof_armature[dof], m.dof_damping[dof]) == (0.0, 0.0)
    reference = make_plant(model, sdk_root, gripper=not gripper)
    assert reference.joint_names == joints
    for values in ("dof_armature", "dof_damping", "dof_frictionloss"):
        np.testing.assert_array_equal(_core_dof_values(plant, values), _core_dof_values(reference, values))


def _core_dof_values(plant, name: str) -> np.ndarray:
    """A dof property of the Core joints, in Core order (the hands may shift the dof addresses)."""
    return getattr(plant.model, name)[[binding.dof_address for binding in plant.plant_model.bindings]]


def _palm_frame_fingers(d, side: str) -> np.ndarray:
    """Each finger body's position and rotation in its palm frame (EE_BODY_L/R of the SDK hand)."""
    palm = d.body(f"EE_BODY_{side.upper()}")
    to_palm = palm.xmat.reshape(3, 3).T
    rows = []
    for finger in ("1", "2"):
        body = d.body(f"ee_finger_{side}{finger}")
        rows.append(np.concatenate([to_palm @ (body.xpos - palm.xpos), (to_palm @ body.xmat.reshape(3, 3)).ravel()]))
    return np.array(rows)


@pytest.mark.parametrize("model", [registry.A_1_2, registry.M_1_2], ids=str)
def test_left_rb_fingers_match_the_right_hand_in_the_palm_frame(mujoco, sdk_root, model) -> None:
    """The plan's 'left and right finger frame fix' (P4.04): the SDK MJCF's left hand is not the mirror of the right
    one, so the RB gripper model the plant drives takes the right hand's finger frames on both hands."""
    from rby1_sim.mujoco import mjcf

    m = mjcf.load_model(model, sdk_root, gripper=True)
    d = mujoco.MjData(m)
    for opening in (-0.05, -0.025, 0.0):  # open, half, closed
        for side in ("l", "r"):
            d.joint(f"gripper_finger_{side}1").qpos[0] = opening
            d.joint(f"gripper_finger_{side}2").qpos[0] = -opening
        mujoco.mj_kinematics(m, d)
        np.testing.assert_allclose(_palm_frame_fingers(d, "l"), _palm_frame_fingers(d, "r"), atol=1e-9)
    for finger in ("1", "2"):
        left, right = m.body(f"ee_finger_l{finger}"), m.body(f"ee_finger_r{finger}")
        np.testing.assert_allclose(left.ipos, right.ipos)
        np.testing.assert_allclose(left.inertia, right.inertia)
        np.testing.assert_allclose(left.iquat, right.iquat)


# --- test_mujoco_cli.py ----------------------------------------------------------------------------------------------

def test_optional_gripper_scene_keeps_the_body_sdk_interface(mujoco, sdk_root, tmp_path) -> None:
    """``--gripper`` through the command line: the report says the gripper ran, and its joint positions are still
    Core's joints only (the fingers are not Core joints). The release's box scene has no counterpart (no scene API);
    without a bridge the fingers take no commands, as the release's grippers started with their force off."""
    model = registry.A_1_2
    core_dir = core_install(tmp_path, sdk_root, model)
    cmd_port = _free_udp_port()
    output = tmp_path / "grippers.json"
    joints = registry.model_config(model).cpp_joint_names
    with MockCoreV1(("127.0.0.1", cmd_port), identity=core_identity("A", (1, 2), joints),
                    ff_rule=lambda epoch, k, joint: 0.0) as core:
        process = subprocess.run(
            [*COMMAND, "--model", "a_1.2", "--core-dir", str(core_dir), "--state-port", str(core.address[1]),
             "--cmd-port", str(cmd_port), "--no-realtime", "--steps", "30", "--gripper", "--no-gripper-bridge",
             "--output", str(output), *own_reset_marker(tmp_path)],
            capture_output=True, text=True, timeout=60.0)
    assert process.returncode == 0, process.stderr
    result = json.loads(output.read_text())
    assert (result["steps"], result["gripper"], result["status"]) == (30, True, "ok")
    assert result["joint_names"] == list(joints) and len(result["joint_positions"]) == len(joints) == 24


@not_ported(NO_SCENE_API, "--scene with a Python box through the command line")
def test_python_box_scene_runs_through_the_simulator_cli() -> None:
    release_test("tests/test_mujoco_cli.py::test_python_box_scene_runs_through_the_simulator_cli")


# test_default_process_opens_viewer_and_advances_physics: test_mujoco_viewer.py (the window opens on the live model;
# physics with the window equals physics without it; closing it ends the run). The process opens no window by
# default here: --viewer, or a session without --headless.


# --- test_mujoco_scheduler.py ----------------------------------------------------------------------------------------

def _fifo_run(tmp_path, sdk_root) -> tuple[subprocess.CompletedProcess, dict | None]:
    """The plant on ``--fifo-priority`` for 30 unpaced steps against the mock Core, and its report if written."""
    core_dir = core_install(tmp_path, sdk_root, M13)
    cmd_port = _free_udp_port()
    output = tmp_path / "fifo.json"
    joints = registry.model_config(M13).cpp_joint_names
    with MockCoreV1(("127.0.0.1", cmd_port), identity=core_identity("M", (1, 3), joints),
                    ff_rule=lambda epoch, k, joint: 0.0) as core:
        process = subprocess.run(
            [*COMMAND, "--model", "m_1.3", "--core-dir", str(core_dir), "--state-port", str(core.address[1]),
             "--cmd-port", str(cmd_port), "--no-realtime", "--steps", "30", "--fifo-priority", str(FIFO_PRIORITY),
             "--output", str(output), *own_reset_marker(tmp_path)],
            capture_output=True, text=True, timeout=60.0)
    return process, (json.loads(output.read_text()) if output.is_file() else None)


def _fifo_allowed() -> bool:
    return loop_runtime.fifo_supported() and (
        os.geteuid() == 0 or resource.getrlimit(resource.RLIMIT_RTPRIO)[0] >= FIFO_PRIORITY)


@pytest.mark.skipif(not _fifo_allowed(), reason=f"needs Linux and an rtprio soft limit >= {FIFO_PRIORITY}")
def test_fifo_cli_runs_and_reports_its_effective_policy(mujoco, sdk_root, tmp_path) -> None:
    """With a Core to link to, as the torque plant has no standalone mode (DEC-22)."""
    process, result = _fifo_run(tmp_path, sdk_root)
    assert process.returncode == 0, process.stderr
    assert result["steps"] == 30 and result["status"] == "ok"
    assert result["scheduler"] == {"policy": "SCHED_FIFO", "priority": FIFO_PRIORITY}
    assert result["simulation_time_s"] == pytest.approx(0.06)


@pytest.mark.skipif(not loop_runtime.fifo_supported() or _fifo_allowed(),
                    reason=f"needs Linux without the right to SCHED_FIFO priority {FIFO_PRIORITY}")
def test_fifo_cli_refused_by_the_kernel_exits_3_and_steps_nothing(mujoco, sdk_root, tmp_path) -> None:
    """The other half of the release test on hosts without rtprio (CI): the command line, not only the function
    (test_loop_runtime.py), turns the refusal into exit 3 (DEC-08) instead of running on SCHED_OTHER."""
    process, result = _fifo_run(tmp_path, sdk_root)
    assert process.returncode == 3, process.stderr
    assert f"Cannot apply SCHED_FIFO priority {FIFO_PRIORITY}" in process.stderr
    assert "Traceback" not in process.stderr and result is None


# --- test_mujoco_core_owner.py ---------------------------------------------------------------------------------------
# The five tests are MuJoCo session tests in tests/cli/test_mujoco_session.py: the session runner is the owner that
# starts Core and the plant and stops both.


# --- test_mujoco_gripper.py ------------------------------------------------------------------------------------------

@pytest.mark.parametrize("model", [registry.A_1_2, registry.M_1_2], ids=str)
def test_optional_grippers_open_symmetrically_without_changing_body_sdk_joints(mujoco, sdk_root, model) -> None:
    """Both fingers of each RB hand move apart about a fixed middle, and the Core joints read the same open or
    closed: the hands are not Core joints."""
    from plant_rig import make_plant

    plant = make_plant(model, sdk_root, gripper=True)
    m, d = plant.model, plant.data
    assert plant.joint_names == registry.model_config(model).cpp_joint_names
    open_sign = registry.model_config(model).finger_open_sign
    body = d.qpos[[binding.qpos_address for binding in plant.plant_model.bindings]].copy()
    middles = {}
    for opening in (0.0, 0.05):
        for side in "lr":
            d.joint(f"gripper_finger_{side}1").qpos[0] = open_sign * opening
            d.joint(f"gripper_finger_{side}2").qpos[0] = -open_sign * opening
        mujoco.mj_forward(m, d)
        for side in "lr":
            one, two = d.body(f"ee_finger_{side}1").xpos.copy(), d.body(f"ee_finger_{side}2").xpos.copy()
            middle = (one + two) / 2
            if opening == 0.0:
                middles[side], closed_gap = middle, np.linalg.norm(one - two)
            else:
                np.testing.assert_allclose(middle, middles[side], atol=1e-10)
                assert np.linalg.norm(one - two) == pytest.approx(closed_gap + 2 * opening, abs=1e-9)
    np.testing.assert_array_equal(d.qpos[[binding.qpos_address for binding in plant.plant_model.bindings]], body)


def test_left_and_right_openings_move_independently_and_disable_releases_force(mujoco, sdk_root) -> None:
    """The independence half: each hand follows its own target. The release's "disable releases force" has no
    counterpart: the MuJoCo drive always holds its target (P4.04; a released finger would need a torque-enable path
    the plan has no task for)."""
    from plant_rig import make_plant

    from rby1_sim.mujoco.gripper import GripperDrive

    plant = make_plant(registry.A_1_2, sdk_root, gripper=True)
    plant.model.opt.gravity[:] = 0.0
    plant.reset()
    drive = GripperDrive(plant.model, plant.data)
    zero = np.zeros(plant.dof)
    for targets in ([0.0, -0.05], [-0.025, 0.0]):  # (left, right): closed and open, then half and closed
        drive.set_targets(targets)
        for _ in range(500):
            plant.step(zero)
        drive.observe()
        np.testing.assert_allclose(drive.positions, targets, atol=2e-3)


# test_gripper_initial_reset_is_open_with_real_drive_force_disabled: superseded. The drive starts holding the MJCF
# pose (closed, test_mujoco_gripper.py::test_the_drive_opens_and_closes_both_fingers_of_each_hand) until a client
# homes it, and a world reset holds the start pose again (the runner's reset observer is GripperDrive.hold).


@not_ported(NO_SCENE_API, "a box held between the right fingers; the finger contact itself needs no new code")
def test_right_fingers_contact_the_supported_box_for_three_seconds_then_open() -> None:
    release_test("tests/test_mujoco_gripper.py::test_right_fingers_contact_the_supported_box_for_three_seconds_"
                 "then_open")


# --- test_mujoco_gripper_sdk.py: the host gripper client against a running simulator ---------------------------------
# Both partly ported: a client closing and opening each gripper through the bridge is test_mujoco_gripper.py::
# test_the_bridge_closes_and_opens_the_gripper_for_a_client and ::test_the_command_line_drives_the_gripper_with_a_core;
# the SDK body motion and the reset in one session are tools/acceptance/mujoco_reset.py [sim]. Not ported: the
# window (the release ran it in the GUI), torque disable (no counterpart, above) and the box contact (no scene API).


# --- test_mujoco_sdk.py ----------------------------------------------------------------------------------------------
# test_sdk_position_resets_resumes_and_moves_again: tools/acceptance/mujoco_reset.py, against a MuJoCo session (a
# simulation run, not CI): SDK position control, rby1-sim reset back to the start pose with Core idle and powered
# off, then position control again.
