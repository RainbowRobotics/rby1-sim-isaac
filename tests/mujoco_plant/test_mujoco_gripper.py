# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The RB gripper of the MuJoCo plant (P4.04): finger frames, drive, bridge and command line.

Ported in spirit from the release's ``test_mujoco_gripper*.py`` and ``left_rb_fingers_match_the_right_hand``
(P4.10): the hands now come from the robot MJCF, so the frame fix is checked on the SDK files themselves.
"""
from __future__ import annotations

import json
import socket
import threading
import time

import numpy as np
import pytest
from mock_core_v1 import MockCoreV1, core_identity
from plant_rig import MODELS, core_install, make_plant
from test_mujoco_runner_cli import free_udp_port, run_plant

from rby1_sim.common.errors import ConfigError
from rby1_sim.devices import rb_gripper_protocol as protocol
from rby1_sim.devices.gripper_servers.rb_gripper import RbGripperServer
from rby1_sim.models import registry

MODULAR = (registry.A_1_2, registry.M_1_2)
FINGERS = ("ee_finger_{}1", "ee_finger_{}2")


def finger_frames(plant, side: str) -> list[tuple[np.ndarray, np.ndarray]]:
    """Each finger body's position and orientation in its wrist link's frame (``link_<side>_arm_6``)."""
    import mujoco

    model, data = plant.model, plant.data
    mujoco.mj_forward(model, data)
    wrist = model.body(f"link_{side}_arm_6").id
    rotation = data.xmat[wrist].reshape(3, 3)
    frames = []
    for template in FINGERS:
        body = model.body(template.format(side[0])).id
        frames.append((rotation.T @ (data.xpos[body] - data.xpos[wrist]),
                       rotation.T @ data.xmat[body].reshape(3, 3)))
    return frames


def body_inertia(plant, name: str) -> tuple:
    body = plant.model.body(name).id
    return (float(plant.model.body_mass[body]), tuple(plant.model.body_inertia[body]),
            tuple(plant.model.body_ipos[body]))


@pytest.mark.parametrize("model", MODULAR, ids=str)
def test_the_sdk_left_hand_swaps_its_finger_frames(mujoco, sdk_root, model) -> None:
    """The defect the gripper model fixes: without it the left fingers sit where the right hand has the other one."""
    plant = make_plant(model, sdk_root)
    left, right = finger_frames(plant, "left"), finger_frames(plant, "right")
    np.testing.assert_allclose(left[0][0], right[1][0], atol=1e-12)
    np.testing.assert_allclose(left[1][0], right[0][0], atol=1e-12)


@pytest.mark.parametrize("model", MODULAR, ids=str)
def test_both_rb_hands_use_the_right_hand_finger_frames(mujoco, sdk_root, model) -> None:
    plant = make_plant(model, sdk_root, gripper=True)
    for (left_pos, left_rot), (right_pos, right_rot) in zip(finger_frames(plant, "left"),
                                                            finger_frames(plant, "right")):
        np.testing.assert_allclose(left_pos, right_pos, atol=1e-12)
        np.testing.assert_allclose(left_rot, right_rot, atol=1e-9)
    for template in FINGERS:
        assert body_inertia(plant, template.format("l")) == body_inertia(plant, template.format("r"))


def test_m13_keeps_its_built_in_hands(mujoco, sdk_root) -> None:
    plain = make_plant(registry.M_1_3, sdk_root)
    driven = make_plant(registry.M_1_3, sdk_root, gripper=True)
    for side in ("left", "right"):
        for (plain_pos, plain_rot), (pos, rot) in zip(finger_frames(plain, side), finger_frames(driven, side)):
            np.testing.assert_array_equal(plain_pos, pos)
            np.testing.assert_array_equal(plain_rot, rot)


@pytest.mark.parametrize("model", MODELS, ids=str)
def test_the_gripper_leaves_the_core_joints_bound_and_their_physics_as_they_were(mujoco, sdk_root, model) -> None:
    plain = make_plant(model, sdk_root)
    driven = make_plant(model, sdk_root, gripper=True)
    assert driven.plant_model.bindings == plain.plant_model.bindings
    assert driven.plant_model.physics_dump() == plain.plant_model.physics_dump()
    assert driven.model.nu == plain.model.nu + 2
    names = [driven.model.actuator(index).name for index in range(plain.model.nu, driven.model.nu)]
    assert names == ["gripper_left", "gripper_right"]


@pytest.mark.parametrize("model", MODELS, ids=str)
def test_the_drive_has_the_gripper_assets_gains_and_the_finger_range(mujoco, sdk_root, model) -> None:
    from rby1_sim.mujoco import gripper

    plant = make_plant(model, sdk_root, gripper=True)
    for side in ("left", "right"):
        actuator = plant.model.actuator(gripper.DRIVE_ACTUATORS[side])
        joint = plant.model.joint(gripper.DRIVEN_FINGER_JOINTS[side])
        assert actuator.gainprm[0] == gripper.FINGER_STIFFNESS_N_PER_M
        assert tuple(actuator.biasprm[:3]) == (0.0, -gripper.FINGER_STIFFNESS_N_PER_M,
                                               -gripper.FINGER_DAMPING_N_S_PER_M)
        assert tuple(actuator.forcerange) == (-gripper.FINGER_FORCE_LIMIT_N, gripper.FINGER_FORCE_LIMIT_N)
        np.testing.assert_array_equal(actuator.ctrlrange, joint.range)


def test_a_model_without_hands_is_refused(mujoco, sdk_root) -> None:
    from rby1_sim.mujoco.mjcf import load_model

    with pytest.raises(ConfigError, match="no RB gripper"):
        load_model(registry.ModelId("ub", "1.0"), sdk_root, gripper=True)
    with pytest.raises(ConfigError, match="keep_sdk_hands"):
        load_model(registry.A_1_2, sdk_root, keep_sdk_hands=False, gripper=True)


def without_gravity(plant):
    plant.model.opt.gravity[:] = 0.0
    plant.reset()
    return plant


def step_for(plant, seconds: float, observer=None) -> None:
    zero = np.zeros(plant.dof)
    for _ in range(round(seconds / plant.dt)):
        plant.step(zero)
        if observer is not None:
            observer(plant)


@pytest.mark.parametrize("model", MODELS, ids=str)
def test_the_drive_opens_and_closes_both_fingers_of_each_hand(mujoco, sdk_root, model) -> None:
    from rby1_sim.mujoco.gripper import GripperDrive

    open_sign = registry.model_config(model).finger_open_sign
    plant = without_gravity(make_plant(model, sdk_root, gripper=True))
    drive = GripperDrive(plant.model, plant.data)
    np.testing.assert_array_equal(drive.positions, [0.0, 0.0])  # closed at qpos0, and held there
    drive.set_targets([open_sign * 0.05] * 2)
    step_for(plant, 1.0)
    drive.observe()
    np.testing.assert_allclose(drive.positions, [open_sign * 0.05] * 2, atol=2e-3)
    for side in "lr":  # the follower mirrors the driven finger through the MJCF equality
        follower = plant.data.qpos[plant.model.jnt_qposadr[plant.model.joint(f"gripper_finger_{side}2").id]]
        assert follower == pytest.approx(-open_sign * 0.05, abs=2e-3)
    drive.set_targets([0.0, 0.0])
    step_for(plant, 1.0)
    drive.observe()
    np.testing.assert_allclose(drive.positions, [0.0, 0.0], atol=2e-3)


def test_targets_are_clipped_to_the_finger_range(mujoco, sdk_root) -> None:
    from rby1_sim.mujoco.gripper import GripperDrive

    plant = make_plant(registry.A_1_2, sdk_root, gripper=True)
    drive = GripperDrive(plant.model, plant.data)
    drive.set_targets([1.0, -1.0])
    ctrl = plant.data.ctrl[[plant.model.actuator("gripper_left").id, plant.model.actuator("gripper_right").id]]
    np.testing.assert_array_equal(ctrl, [0.0, -0.05])


def test_a_model_without_the_drive_is_a_mismatch(mujoco, sdk_root) -> None:
    from rby1_sim.common.errors import MismatchError
    from rby1_sim.mujoco.gripper import GripperDrive

    plant = make_plant(registry.A_1_2, sdk_root)
    with pytest.raises(MismatchError, match="gripper drive"):
        GripperDrive(plant.model, plant.data)


# ---------------------------------------------------------------------------------------------- the UDP bridge


class GripperClient:
    """What SimDynamixelBus sends and receives, reduced to one socket: commands ask for the state as replies."""

    def __init__(self, server_address):
        self.server_address = server_address
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.05)

    def command(self, left: float, right: float) -> None:
        flags = (protocol.CommandFlag.HOMED | protocol.CommandFlag.LEFT_TORQUE_ENABLE
                 | protocol.CommandFlag.RIGHT_TORQUE_ENABLE | protocol.CommandFlag.REPLY_TO_SENDER)
        self.sock.sendto(protocol.encode_command(flags, left, right), self.server_address)

        self.latest: protocol.GripperState | None = None

    def latest_state(self) -> protocol.GripperState | None:
        """The newest state received so far (reads what is queued; at 500 Hz the socket buffer fills in a second)."""
        while True:
            try:
                data = self.sock.recv(protocol.MAX_PACKET_SIZE)
            except (socket.timeout, BlockingIOError):
                return self.latest
            self.latest = protocol.decode_state(data, len(data)) or self.latest

    def close(self) -> None:
        self.sock.close()


def wait_for(predicate, seconds: float = 2.0) -> None:
    deadline = time.monotonic() + seconds
    while not predicate():
        assert time.monotonic() < deadline
        time.sleep(0.01)


@pytest.mark.parametrize("model", [registry.A_1_2, registry.M_1_3], ids=str)
def test_the_bridge_closes_and_opens_the_gripper_for_a_client(mujoco, sdk_root, model) -> None:
    from rby1_sim.mujoco.gripper import GripperBridge, GripperDrive

    plant = without_gravity(make_plant(model, sdk_root, gripper=True))
    server = RbGripperServer(cmd_bind_host="127.0.0.1", cmd_bind_port=0, state_send_host="127.0.0.1",
                             state_send_port=9, open_sign=registry.model_config(model).finger_open_sign)
    server.start()
    client = GripperClient(server.command_address)
    try:
        bridge = GripperBridge(server, GripperDrive(plant.model, plant.data))

        def observe(plant) -> None:
            bridge(plant)
            if plant.steps % 50 == 0:
                client.latest_state()

        client.command(0.0, 0.0)  # open
        wait_for(lambda: server.get_targets()["homed"])
        step_for(plant, 1.0, observe)
        opened = client.latest_state()
        client.command(1.0, 1.0)  # close
        wait_for(lambda: server.get_targets()["left"] == 1.0)
        step_for(plant, 1.0, observe)
        closed = client.latest_state()
    finally:
        client.close()
        server.close()
    assert opened is not None and closed is not None
    assert opened.has_dynamics and closed.has_dynamics
    assert (opened.left_closeness, opened.right_closeness) == pytest.approx((0.0, 0.0), abs=0.05)
    assert (closed.left_closeness, closed.right_closeness) == pytest.approx((1.0, 1.0), abs=0.05)
    assert closed.sim_time == pytest.approx(2.0, abs=0.1)


def test_the_fingers_hold_until_the_client_homes_the_gripper(mujoco, sdk_root) -> None:
    from rby1_sim.mujoco.gripper import GripperBridge, GripperDrive

    plant = without_gravity(make_plant(registry.A_1_2, sdk_root, gripper=True))
    server = RbGripperServer(cmd_bind_host="127.0.0.1", cmd_bind_port=0, state_send_host="127.0.0.1",
                             state_send_port=9)
    server.start()
    try:
        drive = GripperDrive(plant.model, plant.data)
        step_for(plant, 0.2, GripperBridge(server, drive))
    finally:
        server.close()
    np.testing.assert_allclose(drive.positions, [0.0, 0.0], atol=1e-6)


def test_the_command_line_drives_the_gripper_with_a_core(mujoco, sdk_root, tmp_path) -> None:
    """``--gripper``: the bridge serves a client while the plant steps with Core; the report says so."""
    model = registry.A_1_2
    core_dir = core_install(tmp_path, sdk_root, model)
    cmd_port, gripper_port = free_udp_port(), free_udp_port()
    output = tmp_path / "result.json"
    joints = registry.model_config(model).cpp_joint_names
    client = GripperClient(("127.0.0.1", gripper_port))
    try:
        with MockCoreV1(("127.0.0.1", cmd_port), identity=core_identity("A", (1, 2), joints),
                        ff_rule=lambda epoch, k, joint: 0.0) as core:
            # Commands sent before the plant binds its port are lost: keep sending while it runs.
            stop = threading.Event()

            def keep_closing() -> None:
                while not stop.is_set():
                    client.command(1.0, 1.0)
                    time.sleep(0.05)

            sender = threading.Thread(target=keep_closing, daemon=True)
            sender.start()
            try:
                process = run_plant("--model", "a_1.2", "--core-dir", str(core_dir), "--state-port",
                                    str(core.address[1]), "--cmd-port", str(cmd_port), "--no-realtime", "--steps",
                                    "600", "--gripper", "--gripper-cmd-bind", "127.0.0.1", "--gripper-cmd-port",
                                    str(gripper_port), "--output", str(output))
            finally:
                stop.set()
                sender.join()
        state = client.latest_state()
    finally:
        client.close()
    assert process.returncode == 0, process.stderr
    result = json.loads(output.read_text())
    assert (result["steps"], result["gripper"], result["viewer"]) == (600, True, False)
    assert "RB gripper driven, bridge on UDP 127.0.0.1:" in process.stdout
    assert state is not None and state.has_dynamics


def test_a_gripper_port_in_use_exits_3(mujoco, sdk_root, tmp_path) -> None:
    core_dir = core_install(tmp_path, sdk_root, registry.A_1_2)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as taken:
        taken.bind(("127.0.0.1", 0))
        process = run_plant("--model", "a_1.2", "--core-dir", str(core_dir), "--state-port", str(free_udp_port()),
                            "--cmd-port", str(free_udp_port()), "--gripper", "--gripper-cmd-bind", "127.0.0.1",
                            "--gripper-cmd-port", str(taken.getsockname()[1]))
    assert process.returncode == 3, process.stderr
    assert "gripper command port" in process.stderr


def test_state_packets_carry_the_drive_force(mujoco, sdk_root) -> None:
    """The reported effort is the drive's force along the finger joint (the bridge turns it into closing force)."""
    from rby1_sim.mujoco.gripper import GripperDrive

    plant = without_gravity(make_plant(registry.A_1_2, sdk_root, gripper=True))
    drive = GripperDrive(plant.model, plant.data)
    drive.set_targets([-0.05, -0.05])
    plant.step(np.zeros(plant.dof))
    drive.observe()
    # kp * (target - q) on a finger at 0 opening along -x: -5 N along the joint axis.
    np.testing.assert_allclose(drive.forces, [-5.0, -5.0], rtol=1e-9)
