# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The RB gripper of the MuJoCo plant (plan task P4.04): its model, its drive and its UDP bridge.

The two-finger gripper is not a Core joint: Core neither commands nor reports it. ``SimDynamixelBus`` drives it
over the ``rb_gripper`` UDP bridge (``rby1_sim.devices``), as on the Isaac plant, and the plant moves the fingers
with a position drive that has the gains of the shipped gripper asset.

.. code-block:: text

    each hand    gripper_finger_<s>1  driven: position actuator gripper_<side> (kp, kv, force limit)
                 gripper_finger_<s>2  follows through the MJCF equality (q2 = -q1)
    per step     state of the driven fingers -> RbGripperServer -> client;  latest target -> ctrl (next step)

The hands come from the robot MJCF itself (Core's ``<exe_dir>/models`` in an image, the sparse rby1-sdk fetch on a
host), so the plant carries no copy of the meshes:

- Model A v1.2 and Model M v1.2 (modular wrist): the SDK left hand swaps its two finger frames (``ee_finger_l1``
  sits where the right hand has ``ee_finger_r2``), so its fingers cross and overlap when closed. Both hands take
  the right hand's finger frames and inertials (:func:`use_right_finger_frames`), as the Isaac gripper asset does.
- Model M v1.3 (built-in end effector): both hands are already alike; the MJCF is used as it is.

Without ``--gripper`` the plant loads the MJCF unchanged, exactly as Core's own MuJoCo does.
"""
from __future__ import annotations

import xml.etree.ElementTree as ElementTree
from collections.abc import Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING, Final

import numpy as np

from rby1_sim.common.errors import ConfigError, MismatchError

if TYPE_CHECKING:
    import mujoco

    from rby1_sim.devices.gripper_servers.rb_gripper import RbGripperServer
    from rby1_sim.mujoco.plant import MujocoTorquePlant

__all__ = [
    "DRIVEN_FINGER_JOINTS",
    "DRIVE_ACTUATORS",
    "FINGER_DAMPING_N_S_PER_M",
    "FINGER_FORCE_LIMIT_N",
    "FINGER_STIFFNESS_N_PER_M",
    "GripperBridge",
    "GripperDrive",
    "add_finger_drives",
    "use_right_finger_frames",
]

SIDES: Final = ("left", "right")
# Joint order of the bridge (RbGripperServer.JOINT_NAMES): left, then right.
DRIVEN_FINGER_JOINTS: Final = {"left": "gripper_finger_l1", "right": "gripper_finger_r1"}
DRIVE_ACTUATORS: Final = {"left": "gripper_left", "right": "gripper_right"}
# The driven finger's linear drive in the shipped gripper assets (assets/gripper/rb_gripper/*.usd and the Model M
# v1.3 robot USD): the two engines move the fingers alike. Simulation tuning, not a measured robot value.
FINGER_STIFFNESS_N_PER_M: Final = 100.0
FINGER_DAMPING_N_S_PER_M: Final = 1.0
FINGER_FORCE_LIMIT_N: Final = 75.0

_PALMS: Final = {"left": "EE_BODY_L", "right": "EE_BODY_R"}
_FINGER_JOINT_PREFIX: Final = "gripper_finger_"


def _bodies(root: ElementTree.Element) -> dict[str, ElementTree.Element]:
    return {body.get("name", ""): body for body in root.iter("body")}


def _floats(element: ElementTree.Element, key: str, default: str) -> tuple[float, ...]:
    return tuple(float(value) for value in element.get(key, default).split())


def use_right_finger_frames(root: ElementTree.Element) -> None:
    """Give the left hand of an expanded SDK MJCF (A or M v1.2) the right hand's finger frames, in place.

    The palms and fingers are siblings under each wrist link, and both palms sit at the same pose in their wrist
    frame, so each left finger takes its right counterpart's ``pos``, ``quat``, inertial and joint (with its own
    joint name). Exit 3 for an MJCF whose palms differ or that lacks a finger: the fix would not be the mirror.
    """
    bodies = _bodies(root)
    missing = [name for name in (*_PALMS.values(), "ee_finger_l1", "ee_finger_l2", "ee_finger_r1", "ee_finger_r2")
               if name not in bodies]
    if missing:
        raise ConfigError(f"the robot MJCF has no RB hand to mount the gripper on (missing {', '.join(missing)})")
    left_palm, right_palm = bodies[_PALMS["left"]], bodies[_PALMS["right"]]
    if (_floats(left_palm, "pos", "0 0 0"), _floats(left_palm, "quat", "1 0 0 0")) != (
            _floats(right_palm, "pos", "0 0 0"), _floats(right_palm, "quat", "1 0 0 0")):
        raise ConfigError("the SDK palms EE_BODY_L and EE_BODY_R sit at different poses in their wrist links; the "
                          "right hand's finger frames cannot be reused for the left hand")
    for index in ("1", "2"):
        left, right = bodies[f"ee_finger_l{index}"], bodies[f"ee_finger_r{index}"]
        for key in ("pos", "quat"):
            if key in right.attrib:
                left.set(key, right.get(key))
            else:
                left.attrib.pop(key, None)
        _replace_child(left, right, "inertial")
        joint_name = left.find("joint").get("name") if left.find("joint") is not None else None
        _replace_child(left, right, "joint")
        if joint_name is not None:
            left.find("joint").set("name", joint_name)


def _replace_child(target: ElementTree.Element, source: ElementTree.Element, tag: str) -> None:
    template = source.find(tag)
    if template is None:
        raise ConfigError(f"the SDK finger {source.get('name')} has no <{tag}>")
    current = target.find(tag)
    index = list(target).index(current) if current is not None else 0
    if current is not None:
        target.remove(current)
    copy = ElementTree.Element(template.tag, dict(template.attrib))
    target.insert(index, copy)


def add_finger_drives(root: ElementTree.Element) -> None:
    """Add a position actuator on each hand's driven finger; its command range is the finger joint's range.

    The follower finger keeps the MJCF equality and gets no actuator, as in the gripper asset. All four finger
    slides get zero armature, damping and friction loss: the SDK's joint default (10 kg of armature, 50 N*s/m) is
    meant for the arm joints, whose values the control JSON replaces, and would let the 100 N/m drive move a
    finger only a few millimetres per second.
    """
    joints = {joint.get("name"): joint for joint in root.iter("joint")}
    for name, joint in joints.items():
        if name and name.startswith(_FINGER_JOINT_PREFIX):
            joint.attrib.update(armature="0", damping="0", frictionloss="0")
    actuator = root.find("actuator")
    if actuator is None:
        actuator = ElementTree.SubElement(root, "actuator")
    for side in SIDES:
        joint = joints.get(DRIVEN_FINGER_JOINTS[side])
        if joint is None or "range" not in joint.attrib:
            raise ConfigError(f"the robot MJCF has no finger joint {DRIVEN_FINGER_JOINTS[side]} with a range")
        ElementTree.SubElement(actuator, "position", {
            "name": DRIVE_ACTUATORS[side], "joint": DRIVEN_FINGER_JOINTS[side],
            "kp": repr(FINGER_STIFFNESS_N_PER_M), "kv": repr(FINGER_DAMPING_N_S_PER_M),
            "ctrllimited": "true", "ctrlrange": joint.get("range"),
            "forcelimited": "true", "forcerange": f"{-FINGER_FORCE_LIMIT_N!r} {FINGER_FORCE_LIMIT_N!r}",
        })


@dataclass(frozen=True)
class _Finger:
    actuator: int
    qpos: int
    dof: int


class GripperDrive:
    """The two driven fingers of a compiled model: targets in, positions, speeds and drive forces out.

    Order is the bridge's (left, right). The buffers are owned and updated in place by :meth:`observe`.
    """

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData):
        import mujoco

        fingers = []
        for side in SIDES:
            actuator = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, DRIVE_ACTUATORS[side])
            joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, DRIVEN_FINGER_JOINTS[side])
            if actuator < 0 or joint < 0:
                raise MismatchError(f"[MuJoCo plant] the model has no gripper drive {DRIVE_ACTUATORS[side]} on "
                                    f"{DRIVEN_FINGER_JOINTS[side]} (load it with gripper=True)")
            fingers.append(_Finger(actuator, int(model.jnt_qposadr[joint]), int(model.jnt_dofadr[joint])))
        self._data = data
        self._actuators = np.array([finger.actuator for finger in fingers], dtype=np.intp)
        self._qpos_index = np.array([finger.qpos for finger in fingers], dtype=np.intp)
        self._dof_index = np.array([finger.dof for finger in fingers], dtype=np.intp)
        self._ctrl_low = model.actuator_ctrlrange[self._actuators, 0].copy()
        self._ctrl_high = model.actuator_ctrlrange[self._actuators, 1].copy()
        self.positions = np.zeros(len(SIDES))
        self.velocities = np.zeros(len(SIDES))
        self.forces = np.zeros(len(SIDES))
        self._target = np.zeros(len(SIDES))
        self.hold()

    def hold(self) -> None:
        """Target the present finger positions (the drive's state before any command, and after a reset)."""
        self.observe()
        self.set_targets(self.positions)

    def set_targets(self, positions: Sequence[float] | np.ndarray) -> None:
        """Finger joint targets [m], clipped to the actuators' command range."""
        np.clip(positions, self._ctrl_low, self._ctrl_high, out=self._target)
        self._data.ctrl[self._actuators] = self._target

    def observe(self) -> None:
        data = self._data
        data.qpos.take(self._qpos_index, out=self.positions, mode="clip")
        data.qvel.take(self._dof_index, out=self.velocities, mode="clip")
        # The drive's own force, which carries the grip load at a steady grasp (DEC-37 "load"). Not the Isaac plant's
        # quantity (PhysX's measured joint effort), so the two may differ in transients and at constraints
        # (docs/mujoco.md). qfrc_constraint is not added: it holds the contact force on the finger, which opposes
        # the drive and cancels it at a steady grasp (drive + constraint = 0 there).
        data.actuator_force.take(self._actuators, out=self.forces, mode="clip")


class GripperBridge:
    """Device observer that connects a :class:`GripperDrive` with the ``rb_gripper`` server (Adapter pattern: the
    server speaks the device protocol of both engines, this class maps it onto MuJoCo's actuators).

    After each physics step, once Core has its state, it publishes the driven fingers' state and applies the latest
    target to ``ctrl``, which the next step uses. Until the client homes the gripper (``SimDynamixelBus``) the
    fingers hold where they are. A call makes no array and takes no lock (the server's physics-loop methods); its one
    system call is the state datagram.
    """

    def __init__(self, server: RbGripperServer, drive: GripperDrive):
        self.server = server
        self.drive = drive
        self._targets = np.zeros(len(SIDES))

    def __call__(self, plant: MujocoTorquePlant) -> None:
        drive = self.drive
        drive.observe()
        self.server.publish_finger_state(drive.positions, drive.velocities, drive.forces, plant.time)
        if self.server.finger_targets_into(self._targets):
            drive.set_targets(self._targets)
