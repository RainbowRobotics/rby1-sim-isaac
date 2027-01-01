# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The power-on half of ``rby1-sim reset`` (P3.10), run by the image's Python inside the session container.

``rby1-sim reset`` sends this file's source with ``docker exec <container> python.sh -c``, so it runs in the
session's network namespace and reaches only the session's own Core at 127.0.0.1:50051, never a Core of the host
or of another session. Sending the source instead of importing it from the image keeps a reset working with any
engine image that carries rby1_sdk; that is also why it imports nothing but the standard library (and rby1_sdk,
when it runs). It sits in the ``isaac`` area, the one that may use rby1_sdk (tests/test_import_boundaries.py): the
host command reads it as text and never imports it. ``rby1-reset`` (rby1_sim.container.reset), which runs in the image,
imports it.

By the time it runs, the plant has reset Core (cancel, disable the control manager, power off; P1.08) and the world
(epoch + 1). It powers the robot on again, which clears the simulated boards' protection latches as a power cycle
of the robot does (DEC-31), then clears a control manager fault (a robot that is powered off and on again starts a
new Core, whose control manager is Idle), and reports what it finds: one line ``RESULT_PREFIX`` + JSON on stdout.
Without the power-on (``--no-power-on``) it only reports: the robot stays as the plant's reset left it, a fault
included.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from collections.abc import Callable

RESULT_PREFIX = "rby1-sim-reset-result: "
CORE_ADDRESS = "127.0.0.1:50051"
POWER_DEVICES = ".*"
CONNECT_TIMEOUT_MS = 2000
# Wall time for Core to report the boards powered (it ticks with the plant's physics steps, 2 ms each).
POWER_TIMEOUT_S = 5.0
POLL_S = 0.05
# The protection trip bits of the SDK's JointState.motor_state, as the control manager checks them.
TRIP_BITS = {8: "JAM", 9: "CUR", 10: "BIG", 11: "INP"}
# motor_type of the joints whose boards report that status word.
RB_MOTOR_TYPE = 1
FAULT_STATES = ("MinorFault", "MajorFault")


def _enum_name(value) -> str:
    """``State.Idle`` -> "Idle" for an rby1_sdk (pybind11) enum."""
    return getattr(value, "name", None) or str(value).rpartition(".")[2]


def observe(robot) -> dict:
    """The control manager state, the power state and the latched protection trips, by joint name."""
    manager = _enum_name(robot.get_control_manager_state().state)
    state = robot.get_state()
    names = list(robot.model().robot_joint_names)
    trips = {}
    for index, joint in enumerate(state.joint_states):
        if int(joint.motor_type) != RB_MOTOR_TYPE:
            continue
        bits = [name for bit, name in TRIP_BITS.items() if (int(joint.motor_state) >> bit) & 1]
        if bits:
            trips[names[index] if index < len(names) else str(index)] = bits
    return {"control_manager": manager, "powered": bool(robot.is_power_on(POWER_DEVICES)), "trips": trips}


def has_fault(observation: dict) -> bool:
    return observation["control_manager"] in FAULT_STATES or bool(observation["trips"])


def finish_reset(robot, *, model: str, version: str, power_on: bool = True,
                 clock: Callable[[], float] = time.monotonic, sleep: Callable[[float], None] = time.sleep) -> dict:
    """Power on, clear a control manager fault and report; ``robot`` is an unconnected rby1_sdk robot.

    ``power_on=False`` changes nothing on Core and only reports: clearing the fault is part of the power cycle.

    ``model`` and ``version`` are the robot of the session ("m", "1.3"): a Core built for another robot is left as
    it is (the session's container never holds one; the check guards a wrong image).
    """
    result = {"connected": False, "powered_on": False, "fault_reset": False, "before": None, "after": None,
              "fault": True, "error": None}
    if not robot.connect(max_retries=1, timeout_ms=CONNECT_TIMEOUT_MS):
        result["error"] = f"no Core answered at {CORE_ADDRESS} within {CONNECT_TIMEOUT_MS / 1000:g} s"
        return result
    result["connected"] = True
    try:
        info = robot.get_robot_info()
        actual = (str(info.robot_model_name).strip().lower(),
                  str(info.robot_model_version).strip().lower().removeprefix("v"))
        if actual != (model.lower(), version):
            result["error"] = (f"Core at {CORE_ADDRESS} runs Model {actual[0].upper()} v{actual[1]}, the session "
                               f"Model {model.upper()} v{version}: left as it is")
            return result
        result["before"] = observe(robot)
        if power_on:
            if not robot.power_on(POWER_DEVICES):
                result["error"] = "Core refused power_on"
                result["after"] = observe(robot)
                return result
            result["powered_on"] = _wait_until(lambda: robot.is_power_on(POWER_DEVICES), clock, sleep)
        observation = observe(robot)
        if power_on and observation["control_manager"] in FAULT_STATES:
            result["fault_reset"] = bool(robot.reset_fault_control_manager())
            observation = observe(robot)
        result["after"] = observation
        result["fault"] = has_fault(observation)
        if power_on and not result["powered_on"]:
            result["error"] = f"the robot did not report power on within {POWER_TIMEOUT_S:g} s"
        return result
    except Exception as error:  # noqa: BLE001 - the SDK raises RuntimeError; the host reports every outcome
        result["error"] = f"{type(error).__name__}: {error}"
        return result
    finally:
        try:
            robot.disconnect()
        except Exception:  # noqa: BLE001 - nothing left to report
            pass


def _wait_until(condition: Callable[[], bool], clock: Callable[[], float], sleep: Callable[[float], None]) -> bool:
    deadline = clock() + POWER_TIMEOUT_S
    while True:
        if condition():
            return True
        if clock() >= deadline:
            return False
        sleep(POLL_S)


def finish_session_reset(model: str, version: str, power_on: bool = True) -> dict:
    """:func:`finish_reset` with the image's own rby1_sdk."""
    try:
        from rby1_sdk import create_robot
    except ImportError as error:
        return {"error": f"rby1_sdk is not importable in the session image: {error}", "fault": True}
    return finish_reset(create_robot(CORE_ADDRESS, model), model=model, version=version, power_on=power_on)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Power the session's Core on after a reset and report it")
    parser.add_argument("--model", required=True, help="Robot model of the session: a, m")
    parser.add_argument("--version", required=True, help="Hardware version of the session: 1.2, 1.3")
    parser.add_argument("--no-power-on", dest="power_on", action="store_false",
                        help="Leave the robot powered off; only report")
    args = parser.parse_args(argv)
    result = finish_session_reset(args.model, args.version, args.power_on)
    print(RESULT_PREFIX + json.dumps(result, sort_keys=True), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
