# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The Isaac task as the torque-only plant (P3.01 link, P3.02 plant): HELLO before any step, state 0 before any
step, Core's feedforward applied bit for bit, the applied torque echoed in the next state, a reset starting a new
epoch, the engine effort limit raised to the safety bound, and a command beyond the bound or not finite turned
into FAULT instead of a step.

The real task code runs on the torque rig (torque_task_rig.py, Isaac Sim stubbed) with the real CoreLink and the
v1 mock Core on ephemeral ports. Runs in a subprocess because the rig stubs Isaac Sim; the subprocess installs
the same reserved-port guard as conftest.py.
"""
from __future__ import annotations

import json
import subprocess
import sys
import textwrap
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

# Shared set-up: the rig, a link to the mock Core, the fixture control JSON (friction model torque, so the mock's
# ACK and the plant agree), and the two Isaac calls the torque plant adds (velocity limits, max efforts).
_PRELUDE = textwrap.dedent(
    """
    import json
    import socket
    import sys
    import time
    from pathlib import Path

    import numpy as np

    repo = Path(sys.argv[1])
    sys.path[:0] = [str(repo / "tests" / "link")]
    import conftest

    original_bind = socket.socket.bind
    socket.socket.bind = lambda self, address: conftest.bind_avoiding_reserved(self, address, original_bind)

    import torque_task_rig
    from mock_core_v1 import M13_JOINTS, MockCoreV1
    from rby1_sim.common.core_link import CoreLink, CoreLinkTimeouts, PlantIdentity
    from rby1_sim.models import control, registry
    from rby1_sim.vendor.plant_protocol import plant_protocol as pp

    DT = 0.002
    CONTROL = control.load_control(registry.M_1_3,
                                   control_json=repo / "tests" / "control" / "fixtures" / "valid" / "full_m_1.3.json")
    VELOCITY_LIMITS = {name: 2.0 + 0.1 * i for i, name in enumerate(M13_JOINTS)}  # the URDF's
    # The asset's joint speed limits differ on right_arm_5 (as on Model A v1.2 right_arm_6): the bound must not use it.
    ASSET_VELOCITY_LIMITS = VELOCITY_LIMITS | {"right_arm_5": 3.0 * VELOCITY_LIMITS["right_arm_5"]}
    # A continuous joint without <limit> in the URDF (the Model M wheels) takes the asset's limit.
    URDF_VELOCITY_LIMITS = VELOCITY_LIMITS | {"wheel_fr": None}
    identity = PlantIdentity("M", (1, 3), M13_JOINTS, engine_friction=False, plant_kind="test")
    link = CoreLink(identity, "127.0.0.1", 9, 0, timeouts=CoreLinkTimeouts(resend_s=0.01, relink_s=0.5))


    def build_task(core):
        link.state_send_addr = core.address
        task, robot = torque_task_rig.build_task(link, CONTROL, velocity_limits=ASSET_VELOCITY_LIMITS,
                                                 urdf_velocity_limits=URDF_VELOCITY_LIMITS)
        return task, robot, robot._articulation_view.max_effort_calls


    def record_efforts(task, robot, core):
        efforts = []
        set_efforts = robot.set_joint_efforts
        in_step = []

        def recording_set_efforts(values):
            if in_step:  # post_reset also zeroes the efforts; only the steps' efforts count
                if not core.received.of("hello"):
                    raise AssertionError("a physics step before HELLO")
                efforts.append(np.array(values)[task.joint_indices])
            set_efforts(values)

        robot.set_joint_efforts = recording_set_efforts
        pre_step = task.pre_step

        def stepping(*args):
            in_step.append(1)
            try:
                pre_step(*args)
            finally:
                in_step.clear()

        task.pre_step = stepping
        return efforts
    """
)

_LOCKSTEP = _PRELUDE + textwrap.dedent(
    """
    def ff_small(epoch, k, joint):
        # Within every bound of the fixture (the smallest is above 25 N*m), not exactly representable in float32.
        return epoch + 0.01 * k + joint / 1000.0 + 1e-9

    report = {}
    with MockCoreV1(link.command_recv_address, friction_model=pp.FrictionModel.TORQUE, ff_rule=ff_small) as core:
        task, robot, max_effort_calls = build_task(core)
        q0 = np.linspace(-0.5, 0.5, len(M13_JOINTS))
        robot.set_positions_sdk_order(task.joint_indices, q0)
        efforts = record_efforts(task, robot, core)
        for k in range(20):
            assert task.prepare_torque_step(k * DT)
            task.pre_step(k, k * DT)
            q0[:] += 0.001 * (k + 1)
            robot.set_positions_sdk_order(task.joint_indices, q0)
            task.post_physics_step(DT)
        task.post_reset()  # world reset: new epoch, new state 0
        for k in range(3):
            task.pre_step(k, k * DT)  # without prepare_torque_step: pre_step prepares itself
            task.post_physics_step(DT)
        time.sleep(0.05)
        states = core.received.of("state")
        bound = task._safety_bound
        limits = robot._articulation_view.get_max_efforts()[0, task.joint_indices].astype(np.float64)
        report = {
            "steps": len(efforts),
            "efforts_exact": all(
                e.tobytes() == np.array([ff_small(1 if i < 20 else 2, i if i < 20 else i - 20, j)
                                         for j in range(len(M13_JOINTS))]).tobytes()
                for i, e in enumerate(efforts)),
            "state0_q": states[0].position == np.linspace(-0.5, 0.5, len(M13_JOINTS)).tolist(),
            "state0_torque": states[0].torque,
            "state1_torque_exact": states[1].torque == [ff_small(1, 0, j) for j in range(len(M13_JOINTS))],
            "state2_velocity": states[2].velocity,
            "status": sorted(set(b for s in states for b in s.status)),
            "current_zero": all(c == 0.0 for s in states for c in s.current),
            "hello_epochs": sorted(set(h.epoch for h in core.received.of("hello"))),
            "resets": core.resets,
            "ticks": core.ticks,
            "faults": core.faults,
            "max_effort_calls": len(max_effort_calls),
            "limits_cover_bound": bool(np.all(limits >= bound.bounds)),
            "limits_dtype": str(max_effort_calls[-1].dtype),
            "bound_right_arm_5": float(bound.bounds[M13_JOINTS.index("right_arm_5")]),
            "no_servo_attributes": [name for name in ("pd_controller", "udp_bridge", "kp", "kd")
                                    if hasattr(task, name)],
        }
    link.close()
    print("RESULT " + json.dumps(report))
    """
)

_FAULT = _PRELUDE + textwrap.dedent(
    """
    RIGHT_ARM_5 = M13_JOINTS.index("right_arm_5")
    TORSO_1 = M13_JOINTS.index("torso_1")
    bound_right_arm_5 = CONTROL.safety_torque_bound("right_arm_5", VELOCITY_LIMITS["right_arm_5"])
    BAD = {"bound": (RIGHT_ARM_5, np.nextafter(bound_right_arm_5, np.inf)), "nan": (TORSO_1, float("nan"))}
    case = sys.argv[2]
    joint, bad_value = BAD[case]

    def ff_rule(epoch, k, j):
        # Epoch 1 breaks the rule at state 5; the link after the reset (epoch 2) stays within the bound.
        return bad_value if (epoch == 1 and k == 5 and j == joint) else 1.0

    report = {}
    with MockCoreV1(link.command_recv_address, friction_model=pp.FrictionModel.TORQUE, ff_rule=ff_rule) as core:
        task, robot, _ = build_task(core)
        efforts = record_efforts(task, robot, core)
        prepared = []
        for k in range(8):
            ready = task.prepare_torque_step(k * DT)
            prepared.append(ready)
            if not ready:
                link.hold_fault(timeout=0.03)  # what the Simulation loop does instead of World.step
                continue
            task.pre_step(k, k * DT)
            task.post_physics_step(DT)
        time.sleep(0.05)
        fault_states = [s for s in core.received.of("state") if any(b & 0x06 for b in s.status)]
        report["prepared"] = prepared
        report["steps"] = len(efforts)
        report["in_fault"] = link.in_fault
        report["fault_states"] = len(fault_states)
        report["fault_status"] = fault_states[0].status if fault_states else None
        distinct_t = list(dict.fromkeys(s.t for s in core.received.of("state")))  # resends repeat a t
        report["fault_t_is_state_5"] = bool(fault_states) and fault_states[0].t == distinct_t[5]
        report["applied_never_bad"] = all(abs(e[joint]) <= 1.0 for e in efforts)
        report["mock_faults"] = len(core.faults)
        steps_in_fault = len(efforts)
        try:
            task.pre_step(8, 8 * DT)  # a caller that steps the world in FAULT without prepare_torque_step
            report["pre_step_in_fault"] = "returned"
        except RuntimeError as error:
            report["pre_step_in_fault"] = str(error)
        report["efforts_in_fault"] = len(efforts) - steps_in_fault
        task.post_reset()  # a world reset leaves FAULT: new epoch
        report["after_reset_ready"] = task.prepare_torque_step(0.0)
        task.pre_step(0, 0.0)
        report["steps_after_reset"] = len(efforts)
    link.close()
    print("RESULT " + json.dumps(report))
    """
)


_GRIPPER = _PRELUDE + textwrap.dedent(
    """
    from rby1_sim.devices.gripper_servers.base import BaseGripperServer

    class RecordingServer(BaseGripperServer):
        def __init__(self):
            self.states, self.seen, self.target = [], [], None

        def controlled_joint_names(self):
            return ("gripper_finger_l1", "gripper_finger_r1")

        def get_target_positions(self, current_positions, simulation_time):
            self.seen.append(current_positions)
            return self.target

        def publish_joint_state(self, state):
            self.states.append(state)  # kept without a copy, as a plugin with a thread of its own may do

    server = RecordingServer()
    with MockCoreV1(link.command_recv_address, friction_model=pp.FrictionModel.TORQUE,
                    ff_rule=lambda epoch, k, j: 1.0) as core:
        link.state_send_addr = core.address
        task, robot = torque_task_rig.build_task(link, CONTROL, velocity_limits=ASSET_VELOCITY_LIMITS,
                                                 urdf_velocity_limits=URDF_VELOCITY_LIMITS, gripper_server=server)
        fingers = task.gripper_command_indices
        expected = []
        for k in range(12):
            present = [0.01 * k, -0.02 * k]
            robot._positions[fingers] = present
            robot.velocities[fingers] = [0.5 + k, -0.25 * k]
            robot.measured[fingers] = [3.0 * k, -1.5]
            if k:
                task.post_physics_step(DT)
            server.target = None if k < 4 else np.array([0.05, 0.0 if k < 8 else 0.05])
            assert task.prepare_torque_step(k * DT)
            task.pre_step(k, k * DT)
            expected.append([k * DT, *present, 0.5 + k, -0.25 * k, 3.0 * k, -1.5])
        states = core.received.of("state")
        report = {
            "published": [[s.simulation_time, *s.positions, *s.velocities, *s.efforts] for s in server.states],
            "expected": expected,
            "seen_is_present": all(np.array_equal(a, s.positions) for a, s in zip(server.seen, server.states)),
            "dtypes": sorted({str(a.dtype) for s in server.states for a in (s.positions, s.velocities, s.efforts)}),
            "position_reads": robot.position_reads,
            "target_updates": robot.target_updates,
            "core_dof": len(states[0].position), "finger_indices": fingers,
        }
        robot._positions[fingers] = [0.04, 0.04]
        task.post_reset()
        report["finger_positions_after_reset"] = task._finger_positions.tolist()
    link.close()
    print("RESULT " + json.dumps(report))
    """
)


def _run(script: str, *args: str) -> dict:
    result = subprocess.run([sys.executable, "-c", script, str(REPO), *args], capture_output=True, text=True,
                            check=False, timeout=60)
    assert result.returncode == 0, result.stdout[-3000:] + result.stderr[-4000:]
    line = next(line for line in result.stdout.splitlines() if line.startswith("RESULT "))
    return json.loads(line.removeprefix("RESULT ")) | {"stdout": result.stdout}


def test_torque_plant_applies_core_feedforward_bit_for_bit() -> None:
    report = _run(_LOCKSTEP)
    assert report["steps"] == 23  # one step per command, none before the first ACK
    assert report["efforts_exact"]  # input tau == effort written, bit for bit (no PD, no clipping, no rounding)
    assert report["state0_q"]  # state 0 is the pose before any step
    assert set(report["state0_torque"]) == {0.0}
    assert report["state1_torque_exact"]  # T = the effort applied in the step that produced the sample
    # Raw 1-step difference (spec 7.1): q moved by 0.002 between state 1 and state 2, so v = 1.0 rad/s exactly-ish.
    assert all(abs(v - 1.0) < 1e-9 for v in report["state2_velocity"])
    assert report["status"] == [0x81] and report["current_zero"]
    assert report["hello_epochs"] == [1, 2] and report["resets"] == 2
    # Core answered every new state: 21 in epoch 1 (the last answer arrives after the reset and is never used) and
    # 4 in epoch 2 (the state after the last step is answered too).
    assert report["ticks"] == 25
    assert report["faults"] == []
    # The engine effort limit is set at every reset, as float32, to at least the bound (spec 11, P3.02).
    assert report["max_effort_calls"] == 2 and report["limits_dtype"] == "float32"
    assert report["limits_cover_bound"]
    # v_max is the URDF limit given to the task, not the asset's (3x larger on right_arm_5), which is reported.
    assert report["bound_right_arm_5"] == 25.0 + 1.5 + 4.0 * 1.5 * (2.0 + 0.1 * 15)
    assert "asset joint speed limit differs from the URDF velocity limit (right_arm_5 URDF" in report["stdout"]
    assert "no URDF velocity limit for wheel_fr;" in report["stdout"]
    assert report["no_servo_attributes"] == []  # no PD and no legacy link in the torque plant (P3.03)
    assert "torque plant: control JSON full_m_1.3.json" in report["stdout"]


def _check_fault(report: dict, status_bit: int, joint: str) -> None:
    from rby1_sim.models import registry

    index = registry.model_config(registry.M_1_3).cpp_joint_names.index(joint)
    assert report["prepared"] == [True] * 5 + [False] * 3  # command 5 broke the rule; no step from then on
    assert report["steps"] == 5 and report["applied_never_bad"]
    assert report["in_fault"] and report["fault_states"] >= 2  # state 5 again, resent while holding
    assert report["fault_t_is_state_5"]
    assert report["fault_status"][index] == 0x81 | status_bit
    assert all(b == 0x81 for i, b in enumerate(report["fault_status"]) if i != index)
    assert report["mock_faults"] >= 1  # Core sees the bits (spec 10.3)
    # pre_step reached in FAULT raises before any effort is written, so World.step never steps (spec 11, item 1).
    assert report["pre_step_in_fault"].startswith("[RBY1Task] World.step in FAULT")
    assert report["efforts_in_fault"] == 0
    assert report["after_reset_ready"] and report["steps_after_reset"] == 6
    assert "FAULT: rby1 core commanded a joint torque beyond" in report["stdout"] and joint in report["stdout"]


def test_a_torque_one_ulp_beyond_the_bound_faults_bound_without_a_step() -> None:
    _check_fault(_run(_FAULT, "bound"), 0x02, "right_arm_5")


def test_a_nan_torque_faults_nonfinite_without_a_step() -> None:
    _check_fault(_run(_FAULT, "nan"), 0x04, "torso_1")


def test_the_gripper_server_gets_the_present_finger_state_from_the_one_read_of_the_step() -> None:
    """One position read per state serves Core and the gripper; every step publishes that step's own values."""
    report = _run(_GRIPPER)
    assert report["published"] == report["expected"]
    assert report["seen_is_present"] and report["dtypes"] == ["float64"]
    assert report["position_reads"] == 12  # state 0 and the 11 states after a step, nothing for the gripper
    assert report["core_dof"] == 26 and report["finger_indices"] == [3, 4]  # Core never sees the finger joints
    # Each target of the server goes to the fingers, and none while it has none (steps 0 to 3).
    assert report["target_updates"] == [[[0.05, 0.0], [3, 4]]] * 4 + [[[0.05, 0.05], [3, 4]]] * 4
    assert report["finger_positions_after_reset"] == [0.0, 0.0]
