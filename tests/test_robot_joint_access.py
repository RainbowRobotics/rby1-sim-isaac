# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The joint reads and writes of ``RBY1Robot`` that the 2 ms loop uses, without Isaac Sim.

``FakeTensors`` behaves like ``omni.physics.tensors``' ArticulationView on the numpy frontend: every read fills and
returns the same float32 array. The inherited calls are replaced by recorders, so the tests also see when a call
falls back to them. Runs in a subprocess because Isaac Sim is stubbed (``tests/isaac_stubs.py``).
"""
from __future__ import annotations

import json
import subprocess
import sys
import textwrap
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]

_SCRIPT = textwrap.dedent(
    """
    import json, sys
    from types import SimpleNamespace
    import numpy as np
    sys.path[:0] = [sys.argv[1], sys.argv[2]]
    import isaac_stubs
    isaac_stubs.install()
    from rby1_sim.isaac import robot as robot_module

    DOF = 6
    inherited = []
    base = robot_module.SingleArticulation
    base.initialize = lambda self, physics_sim_view=None: None
    base.num_dof = property(lambda self: DOF)
    base.set_joint_efforts = lambda self, efforts, joint_indices=None: inherited.append("set_joint_efforts")
    for name in ("get_joint_positions", "get_joint_velocities", "get_measured_joint_efforts"):
        setattr(base, name, lambda self, joint_indices=None, _name=name: inherited.append(_name))

    class FakeTensors:
        def __init__(self):
            self.engine = {name: np.arange(DOF) * step + 0.1 for name, step in
                           (("positions", 0.3), ("velocities", 0.7), ("forces", -1.1), ("targets", 0.0))}
            self.arrays = {name: np.zeros((1, DOF), np.float32) for name in self.engine}
            self.efforts, self.writes = None, []

        def _read(self, name):
            self.arrays[name][0] = self.engine[name]
            return self.arrays[name]

        get_dof_positions = lambda self: self._read("positions")
        get_dof_velocities = lambda self: self._read("velocities")
        get_dof_projected_joint_forces = lambda self: self._read("forces")
        get_dof_position_targets = lambda self: self._read("targets")

        def set_dof_actuation_forces(self, rows, indices):
            assert rows.shape == (1, DOF) and rows.dtype == np.float32
            assert indices.dtype == np.uint32 and indices.tolist() == [0]
            self.efforts = rows.copy()

        def set_dof_position_targets(self, rows, indices):
            assert rows.dtype == np.float32 and indices.tolist() == [0]
            self.writes.append(rows[0].tolist())
            self.engine["targets"] = rows[0].astype(float)

    robot = object.__new__(robot_module.RBY1Robot)
    robot._backend = "numpy"
    robot._articulation_rows = np.zeros(1, np.uint32)
    robot._torso_5 = robot._link_left_arm_6 = robot._link_right_arm_6 = None
    tensors = FakeTensors()
    slow_targets = []
    robot._articulation_view = SimpleNamespace(
        _physics_view=tensors,
        set_joint_position_targets=lambda q, joint_indices=None: slow_targets.append(list(q)))
    robot.prim_path, robot.name = "/World/RBY1", "RBY1"
    robot_module.SingleRigidPrim.initialize = lambda self, physics_sim_view=None: None
    robot.initialize()

    report = {}
    index = np.array([4, 1])
    kept = robot.get_joint_positions(joint_indices=index)
    whole = robot.get_joint_positions()
    report["positions"] = kept.tobytes() == np.float32(tensors.engine["positions"][index]).tobytes()
    tensors.engine["positions"] = tensors.engine["positions"] + 5.0
    robot.get_joint_positions(joint_indices=index)
    report["owned"] = float(kept[0]) < 2.0 and float(whole[4]) < 2.0
    report["velocities"] = robot.get_joint_velocities(joint_indices=index).tolist() == np.float32(
        tensors.engine["velocities"][index]).tolist()
    report["measured"] = robot.get_measured_joint_efforts(joint_indices=index).tolist() == np.float32(
        tensors.engine["forces"][index]).tolist()
    efforts = np.linspace(-3.0, 3.0, DOF) / 7.0
    robot.set_joint_efforts(efforts)
    report["efforts"] = tensors.efforts[0].tobytes() == efforts.astype(np.float32).tobytes()
    report["inherited_direct"] = list(inherited)

    target = np.array([0.05, -0.035])
    report["updates"] = [robot.update_joint_position_targets(target, index),
                         robot.update_joint_position_targets(target, index)]
    tensors.engine["targets"] = np.zeros(DOF)  # a reset or a stop and play: the engine lost the target
    report["updates"] += [robot.update_joint_position_targets(target, index),
                          robot.update_joint_position_targets(np.array([0.05, np.nan]), index)]
    report["last_good_write"] = tensors.writes[-2]
    report["writes"] = len(tensors.writes)

    robot.set_joint_efforts(np.ones(2), joint_indices=index)  # a part of the joints: the inherited read and write
    robot._articulation_view._physics_view = None               # the timeline was stopped
    robot.get_joint_positions(joint_indices=index)
    robot.get_joint_velocities()
    robot.get_measured_joint_efforts()
    robot.set_joint_efforts(efforts)
    robot.update_joint_position_targets(target, index)
    robot._articulation_view._physics_view, robot._backend = tensors, "warp"
    robot.get_joint_positions()
    report["inherited"], report["slow_targets"] = inherited, slow_targets
    print("RESULT " + json.dumps(report))
    """
)


def _report() -> dict:
    completed = subprocess.run([sys.executable, "-c", _SCRIPT, str(REPO / "src"), str(REPO / "tests")],
                               capture_output=True, text=True, timeout=120)
    assert completed.returncode == 0, completed.stderr
    line = next(line for line in completed.stdout.splitlines() if line.startswith("RESULT "))
    return json.loads(line.removeprefix("RESULT "))


def test_direct_joint_access_gives_the_engine_values_and_falls_back_to_the_inherited_calls() -> None:
    report = _report()
    # The engine's float32 values, bit for bit, in arrays the next read does not overwrite.
    assert report["positions"] and report["velocities"] and report["measured"] and report["efforts"]
    assert report["owned"]
    assert report["inherited_direct"] == []
    # A target is written when the engine holds another one: first, after the engine lost it, and always for NaN.
    assert report["updates"] == [True, False, True, True] and report["writes"] == 3
    assert [round(value, 6) for value in report["last_good_write"]] == [0.0, -0.035, 0.0, 0.0, 0.05, 0.0]
    # Without a physics view, for a part of the efforts and on another array backend the inherited call answers.
    assert report["inherited"] == ["set_joint_efforts", "get_joint_positions", "get_joint_velocities",
                                   "get_measured_joint_efforts", "set_joint_efforts", "get_joint_positions"]
    assert report["slow_targets"] == [[0.05, -0.035]]
