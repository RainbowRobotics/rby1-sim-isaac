# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""RBY1Robot applies the joint physics (P3.02, DEC-03): the control JSON's armature and engine friction (the only
plant since P3.03), fixed values for a driven joint the JSON does not name, and the asset's joint speed limit.

USD prims are recorded fakes; runs in a subprocess because importing the robot module needs
``tests/isaac_stubs.py``.
"""
from __future__ import annotations

import json
import subprocess
import sys
import textwrap
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

_SCRIPT = textwrap.dedent(
    """
    import json, math, sys
    from pathlib import Path

    sys.path[:0] = [sys.argv[1], sys.argv[2]]
    import isaac_stubs
    isaac_stubs.install()
    from rby1_sim.isaac.robot import RBY1Robot
    from rby1_sim.models import control, registry
    from rby1_sim.models.torque_plant import engine_joint_physics


    class Attr:
        def __init__(self, store, name):
            self.store, self.name = store, name

        def Set(self, value):
            self.store[self.name] = value

        def Get(self):
            return self.store.get(self.name)

        def __bool__(self):
            return True


    class Prim:
        def __init__(self, name):
            self.name, self.attrs, self.apis = name, {}, []

        def GetName(self):
            return self.name

        def GetAttribute(self, name):
            return Attr(self.attrs, name)

        def ApplyAPI(self, api, instance):
            self.apis.append((api, instance))


    class JointApi:
        def __init__(self, prim, max_velocity_deg):
            self.prim = prim
            prim.attrs["physxJoint:maxJointVelocity"] = max_velocity_deg

        def CreateJointFrictionAttr(self):
            return Attr(self.prim.attrs, "physxJoint:jointFriction")

        def GetMaxJointVelocityAttr(self):
            return Attr(self.prim.attrs, "physxJoint:maxJointVelocity")


    def configure(robot, name, max_velocity_deg=360.0):
        prim = Prim(name)
        joint_api = JointApi(prim, max_velocity_deg)
        robot._apply_joint_motor_model(prim, joint_api, "angular")
        robot._record_velocity_limit(prim, joint_api)
        return {k.split(":")[-1]: v for k, v in prim.attrs.items()}


    def new_robot(engine_physics):
        robot = object.__new__(RBY1Robot)
        robot._engine_physics = engine_physics
        robot._velocity_limits = {}
        return robot


    fixture = Path(sys.argv[2]) / "control" / "fixtures" / "valid" / "full_m_1.3.json"
    report = {}
    for model in ("engine", "torque"):
        effective = control.load_control(registry.M_1_3, control_json=fixture, overrides=[
            control.ControlOverride("test", patch={"friction": {"model": model}})])
        robot = new_robot(engine_joint_physics(effective))
        report[model] = {"right_arm_5": configure(robot, "right_arm_5"), "outside": configure(robot, "not_in_json")}
        report[model + "_velocity"] = dict(robot.joint_velocity_limits)
        report[model + "_json"] = effective.document["joints"]["right_arm_5"]["physics"]
    print("RESULT " + json.dumps(report))
    """
)


def test_joint_physics_come_from_the_control_json_in_the_torque_plant() -> None:
    result = subprocess.run([sys.executable, "-c", _SCRIPT, str(REPO / "src"), str(REPO / "tests")],
                            capture_output=True, text=True, check=False, timeout=60)
    assert result.returncode == 0, result.stderr[-4000:] + result.stdout[-2000:]
    report = json.loads(next(line for line in result.stdout.splitlines() if line.startswith("RESULT "))[7:])
    import math

    physics = report["engine_json"]
    engine = report["engine"]["right_arm_5"]
    assert engine["armature"] == physics["armature"]
    assert engine["staticFrictionEffort"] == physics["static_friction"]
    assert engine["dynamicFrictionEffort"] == physics["dynamic_friction"]
    assert engine["viscousFrictionCoefficient"] == math.radians(physics["viscous_friction"])  # PhysX: per degree
    assert engine["jointFriction"] == 0.0
    torque = report["torque"]["right_arm_5"]
    assert torque["armature"] == physics["armature"]  # armature in every friction model (DEC-03)
    assert torque["staticFrictionEffort"] == torque["dynamicFrictionEffort"] == 0.0
    assert torque["viscousFrictionCoefficient"] == 0.0
    # A driven joint the control JSON does not name keeps the values of the removed Python servo's "default"
    # motor profile with its default friction model (physx), whatever the JSON's friction model is.
    for model in ("engine", "torque"):
        outside = report[model]["outside"]
        assert (outside["armature"], outside["staticFrictionEffort"], outside["dynamicFrictionEffort"]) == (0.5, 2.0, 2.0)
        assert outside["viscousFrictionCoefficient"] == math.radians(3.0)
        assert outside["jointFriction"] == 0.0
    # The asset's maxJointVelocity (deg/s), read as is; the safety bound compares it with the URDF and uses the URDF.
    assert report["engine_velocity"]["right_arm_5"] == math.radians(360.0)
